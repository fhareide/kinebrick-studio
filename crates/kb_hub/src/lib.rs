//! Programmable hubs (plan `docs/plans/programmable-hubs.md` §13): a Pybricks program runs on the
//! real Pybricks firmware, built for the desktop as the *Kinebrick hub* (`kinebrick-hub`, from the
//! `kinebrick` brick of our pybricks-micropython fork), in lockstep with the simulation.
//!
//! The app starts one hub process per hub in the model. Each step it tells the hub where its
//! motors are and what its sensors see, and lets the hub's clock run to the step's end; the hub
//! answers with each motor's duty. The program's own output (`print`) comes back line by line.
//!
//! The link (the fork's `lib/pbio/drv/kinebrick/link.h`), on the hub's standard input and output:
//!
//! - app → hub, a step: `"KBHS"`, u32 until (ms), the hub's own inputs ([`HubIn`]), then per port
//!   (6) what its device senses ([`PortIn`]).
//! - hub → app, a report: `"KBHR"`, u32 now (ms), u8 state, then per port what the hub drives
//!   ([`PortOut`]: the motor's duty, the device's lights), then the hub's own outputs ([`HubOut`]).
//!   The hub sends one at start (0 ms) and one each time its clock reaches a step's end.
//!
//! The byte layout is in `docs/plans/hub-sensors.md` (the link, version 2).
//!
//! Programs are compiled with `mpy-cross` and packed as Pybricks packs them for a hub: per module,
//! u32 size, its name and a zero byte, then the module.

use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, ChildStdout, Command, Stdio};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::{Arc, Mutex};

/// Ports on a hub (A–F).
pub const PORTS: usize = 6;
/// LEGO device type ids the hub knows (Powered Up).
pub const INTERACTIVE_MOTOR: u8 = 38;
pub const COLOR_DISTANCE_SENSOR: u8 = 37;
pub const MOVE_HUB_MOTOR: u8 = 39;
pub const WEDO_TILT_SENSOR: u8 = 34;
pub const WEDO_MOTION_SENSOR: u8 = 35;
pub const LIGHT: u8 = 8;
pub const COLOR_SENSOR: u8 = 61;
pub const DISTANCE_SENSOR: u8 = 62;
pub const FORCE_SENSOR: u8 = 63;
pub const COLOR_LIGHT_MATRIX: u8 = 64;
pub const SMALL_ANGULAR_MOTOR: u8 = 65;
/// Bytes of a port's part of a step and of a report, and of the hub's own parts of them.
const PORT_IN: usize = 8 + 8 + 4 + 6 + 4 + 2 + 3 + 2;
const PORT_OUT: usize = 3 + LIGHTS;
const HUB_IN: usize = 1 + 24 + 2;
const HUB_OUT: usize = 3 + 25 + 2;
/// A device's lights in a report.
pub const LIGHTS: usize = 9;
/// Output lines kept until taken.
const KEEP_LINES: usize = 1000;

/// What is plugged into a port.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Device {
    #[default]
    None,
    /// A motor with an encoder, by LEGO type id.
    Motor(u8),
    /// A sensor, by LEGO type id.
    Sensor(u8),
}

/// What a port's device reads at the start of a step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PortIn {
    /// A motor's angle (degrees, as far as it has turned since the start) and speed (deg/s).
    pub angle_deg: f64,
    pub speed_dps: f64,
    /// The Colour and Distance Sensor's proximity: 0 (touching) to 10 (nothing in range), about
    /// a centimetre each. Pybricks' `distance()` is ten times it, in mm.
    pub prox: u8,
    /// Its colour (LEGO colour number, −1 none), reflection and ambient light (%), raw RGB.
    pub color: i8,
    pub reflection: u8,
    pub ambient: u8,
    pub rgb: [u16; 3],
    /// The colour as hue (0–359), saturation and value (0–100).
    pub hsv: (u16, u8, u8),
    /// The Distance Sensor's distance (mm; 2000: nothing in range).
    pub distance_mm: u16,
    /// The Force Sensor's force (mN) and its plunger's travel (tenths of a mm, 0–80).
    pub force_mn: u16,
    pub travel: u8,
    /// The WeDo Tilt Sensor's pitch and roll (degrees).
    pub tilt: [i8; 2],
}

impl Default for PortIn {
    fn default() -> Self {
        Self {
            angle_deg: 0.0,
            speed_dps: 0.0,
            prox: 10,
            color: -1,
            reflection: 0,
            ambient: 0,
            rgb: [0; 3],
            hsv: (0, 0, 0),
            distance_mm: 2000,
            force_mn: 0,
            travel: 0,
            tilt: [0; 2],
        }
    }
}

impl PortIn {
    fn write(&self, b: &mut Vec<u8>) {
        b.extend(self.angle_deg.to_le_bytes());
        b.extend(self.speed_dps.to_le_bytes());
        b.extend([self.prox, self.color as u8, self.reflection, self.ambient]);
        for c in self.rgb {
            b.extend(c.to_le_bytes());
        }
        b.extend(self.hsv.0.to_le_bytes());
        b.extend([self.hsv.1, self.hsv.2]);
        b.extend(self.distance_mm.to_le_bytes());
        b.extend(self.force_mn.to_le_bytes());
        b.push(self.travel);
        b.extend([self.tilt[0] as u8, self.tilt[1] as u8]);
    }
}

/// What the hub itself senses at the start of a step.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct HubIn {
    /// Its buttons pressed: Pybricks' button flags (left 1<<4, centre 1<<5, right 1<<6, left up
    /// 1<<7 the stop button, …), with its right up (1<<9) in bit 0.
    pub buttons: u8,
    /// Its acceleration (mm/s², gravity included: level, +9806.65 on z) and turn rate (deg/s,
    /// right-handed), in its own frame (x forward, y left, z up). Pybricks fuses the two: a tilt
    /// needs its turn rate as well, or it only creeps there.
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
    /// A Powered Up Remote's buttons, and whether the model has one for the program to find.
    pub remote_buttons: u8,
    pub remote_on: bool,
}

impl HubIn {
    fn write(&self, b: &mut Vec<u8>) {
        b.push(self.buttons);
        for v in self.accel.iter().chain(&self.gyro) {
            b.extend(v.to_le_bytes());
        }
        b.extend([self.remote_buttons, u8::from(self.remote_on)]);
    }
}

/// What the hub itself shows, as the program last set it.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct HubOut {
    /// The status light (0–255 each).
    pub light: [u8; 3],
    /// The 5×5 light matrix (Prime, Inventor), brightness 0–100, row by row from the top left.
    pub matrix: [u8; 25],
    /// The speaker's tone (Hz; 0: silent).
    pub beep_hz: u16,
}

/// What the hub does with a port's motor over the next step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PortOut {
    /// −1000…1000 of full power; 0 and not coasting: braked.
    pub duty: i16,
    /// The motor is let go.
    pub coast: bool,
    /// What the program wrote to the device's lights: the Distance Sensor's 4 and the Colour
    /// Sensor's 3 (brightness 0–100); the Colour Light Matrix's 9 (each brightness 0–10 << 4 |
    /// LEGO colour id: red 0xA9); the Colour and Distance Sensor's LED colour (a LEGO colour id)
    /// in the first, and the Power Functions motors it drives over infrared after it (channel 1–4,
    /// red then blue output: `lights[1 + 2 * (channel - 1) + output]`, signed percent).
    pub lights: [u8; LIGHTS],
}

impl Default for PortOut {
    fn default() -> Self {
        Self { duty: 0, coast: true, lights: [0; LIGHTS] }
    }
}

/// `KB_HUB_PORTS` for the hub: `A:m38,B:s37`.
pub fn ports_env(devices: &[Device; PORTS]) -> String {
    let mut out = Vec::new();
    for (i, d) in devices.iter().enumerate() {
        let letter = (b'A' + i as u8) as char;
        match d {
            Device::None => {}
            Device::Motor(t) => out.push(format!("{letter}:m{t}")),
            Device::Sensor(t) => out.push(format!("{letter}:s{t}")),
        }
    }
    out.join(",")
}

/// The `pybricks.pupdevices` class of a sensor or light by its LEGO type id.
pub fn device_class(id: u8) -> &'static str {
    match id {
        COLOR_SENSOR => "ColorSensor",
        DISTANCE_SENSOR => "UltrasonicSensor",
        FORCE_SENSOR => "ForceSensor",
        COLOR_LIGHT_MATRIX => "ColorLightMatrix",
        WEDO_TILT_SENSOR => "TiltSensor",
        WEDO_MOTION_SENSOR => "InfraredSensor",
        LIGHT => "Light",
        _ => "ColorDistanceSensor",
    }
}

/// A new program for a hub with `devices` on its ports: each device set up by its port, and a
/// loop that drives the first motor (from the first sensor's distance, when there is one).
pub fn template(devices: &[Device; PORTS]) -> String {
    template_for(devices, None)
}

/// [`template`] for a hub of class `hub` (`TechnicHub`, …), set up as `hub` when given.
pub fn template_for(devices: &[Device; PORTS], hub: Option<&str>) -> String {
    let mut classes = Vec::new();
    let mut setup = Vec::new();
    // The first motor, and the first device that reads a distance: its name, and the reading
    // under which something is near.
    let (mut motor, mut dc, mut eye) = (None, false, None::<(String, &str, &str)>);
    for (i, d) in devices.iter().enumerate() {
        let letter = (b'A' + i as u8) as char;
        let l = letter.to_ascii_lowercase();
        let (class, name) = match d {
            Device::None => continue,
            // No encoder (a plain DC motor, a train motor): `DCMotor`.
            Device::Motor(1 | 2) => ("DCMotor", format!("motor_{l}")),
            Device::Motor(_) => ("Motor", format!("motor_{l}")),
            Device::Sensor(LIGHT) => ("Light", format!("light_{l}")),
            Device::Sensor(COLOR_LIGHT_MATRIX) => ("ColorLightMatrix", format!("matrix_{l}")),
            Device::Sensor(t) => (device_class(*t), format!("eye_{l}")),
        };
        if !classes.contains(&class) {
            classes.push(class);
        }
        match d {
            Device::Sensor(COLOR_DISTANCE_SENSOR | WEDO_MOTION_SENSOR) if eye.is_none() => {
                eye = Some((name.clone(), "50", "distance(): 0 (touching) to 100 (nothing within 10 cm)."));
            }
            Device::Sensor(DISTANCE_SENSOR) if eye.is_none() => {
                eye = Some((name.clone(), "200", "distance(): millimetres (2000: nothing in range)."));
            }
            Device::Motor(t) if motor.is_none() => (motor, dc) = (Some(name.clone()), matches!(t, 1 | 2)),
            _ => {}
        }
        setup.push(format!("{name} = {class}(Port.{letter})"));
    }
    let mut s = String::new();
    if let Some(h) = hub {
        s += &format!(
            "from pybricks.hubs import {h}
"
        );
    }
    if !classes.is_empty() {
        s += &format!(
            "from pybricks.pupdevices import {}
",
            classes.join(", ")
        );
    }
    s += "from pybricks.parameters import Port\nfrom pybricks.tools import wait, StopWatch\n\n";
    if let Some(h) = hub {
        s += &format!("hub = {h}()\n");
    }
    if !setup.is_empty() {
        s += "# What is on the hub's ports.\n";
        s += &setup.join("\n");
        s += "\n\n";
    } else if hub.is_some() {
        s += "\n";
    }
    // A motor without an encoder takes a duty (%); one with an encoder a speed (deg/s).
    let go = |power: &str| match &motor {
        Some(m) if dc => format!("{m}.dc({power})"),
        Some(m) => format!("{m}.run({power} * 10)"),
        None => "pass".to_string(),
    };
    s += "watch = StopWatch()\nlast = 0\n\n# The program runs while the model plays; wait() lets the hub's time go by.\nwhile True:\n";
    match &eye {
        Some((e, near, says)) => {
            s += &format!("    # {says}\n    d = {e}.distance()\n");
            s += &format!("    if d > {near}:\n        {}\n    else:\n        {}\n", go("60"), go("0"));
        }
        None => s += &format!("    {}\n", go("60")),
    }
    s += "    if watch.time() - last >= 1000:\n        last = watch.time()\n";
    s += match &eye {
        Some(_) => "        print(\"distance\", d)\n",
        None => "        print(\"running\", last // 1000, \"s\")\n",
    };
    s += "    wait(20)\n";
    s
}

/// A program the app ships beside itself (`kinebrick-hub`, `mpy-cross`), or where an environment
/// variable says (`KB_HUB_EXE`, `KB_MPY_CROSS`: a build of one's own).
fn tool(env: &str, name: &str) -> Option<PathBuf> {
    if let Some(p) = std::env::var_os(env) {
        let p = PathBuf::from(p);
        return p.is_file().then_some(p);
    }
    let file = format!("{name}{}", std::env::consts::EXE_SUFFIX);
    let exe = std::env::current_exe().ok()?;
    // Beside the app, or (tests: target/<profile>/deps) one folder up.
    exe.ancestors().skip(1).take(2).map(|d| d.join(&file)).find(|p| p.is_file())
}

/// The hub program, if there is one to run.
pub fn hub_exe() -> Option<PathBuf> {
    tool("KB_HUB_EXE", "kinebrick-hub")
}

/// The MicroPython compiler, if there is one.
pub fn mpy_cross() -> Option<PathBuf> {
    tool("KB_MPY_CROSS", "mpy-cross")
}

/// Modules `source` imports that sit beside it (`import x`, `from x import y` with an `x.py`).
fn local_imports(source: &str, dir: &Path) -> Vec<String> {
    let mut out = Vec::new();
    for line in source.lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        let names: Vec<&str> = match words.first() {
            Some(&"import") => words[1..].iter().flat_map(|w| w.split(',')).filter(|w| !w.is_empty() && *w != "as").collect(),
            Some(&"from") => words.get(1).copied().into_iter().collect(),
            _ => continue,
        };
        for n in names {
            if dir.join(format!("{n}.py")).is_file() && !out.iter().any(|o| o == n) {
                out.push(n.to_string());
            }
        }
    }
    out
}

static SERIAL: AtomicUsize = AtomicUsize::new(0);

/// A file name of our own in the temp folder.
fn temp_file(stem: &str, ext: &str) -> PathBuf {
    let dir = std::env::temp_dir().join("kinebrick-hub");
    let _ = std::fs::create_dir_all(&dir);
    dir.join(format!("{stem}-{}-{}.{ext}", std::process::id(), SERIAL.fetch_add(1, Ordering::Relaxed)))
}

/// Compiles one module with `mpy-cross`.
fn compile_module(mpy_cross: &Path, src: &Path, name: &str, file: &str) -> Result<Vec<u8>, String> {
    let out = temp_file(name, "mpy");
    let mut cmd = Command::new(mpy_cross);
    cmd.arg("-o").arg(&out).arg("-s").arg(file).arg(src);
    no_window(&mut cmd);
    let r = cmd.output().map_err(|e| format!("can't run {}: {e}", mpy_cross.display()))?;
    if !r.status.success() {
        let _ = std::fs::remove_file(&out);
        return Err(String::from_utf8_lossy(&r.stderr).trim().to_string());
    }
    let bytes = std::fs::read(&out).map_err(|e| format!("{}: {e}", out.display()))?;
    let _ = std::fs::remove_file(&out);
    Ok(bytes)
}

/// Compiles program `main` (a `.py` file) and the modules beside it that it imports, and packs
/// them for the hub. Errors are the compiler's (a syntax error, with its line).
pub fn package(main: &Path) -> Result<Vec<u8>, String> {
    let mpy_cross = mpy_cross().ok_or("mpy-cross was not found (set KB_MPY_CROSS)")?;
    let dir = main.parent().unwrap_or(Path::new("."));
    let mut todo = vec![("__main__".to_string(), main.to_path_buf())];
    let mut done: Vec<String> = Vec::new();
    let mut pkg = Vec::new();
    while let Some((name, path)) = todo.pop() {
        let source = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        for m in local_imports(&source, dir) {
            if !done.contains(&m) && !todo.iter().any(|t| t.0 == m) && m != name {
                todo.push((m.clone(), dir.join(format!("{m}.py"))));
            }
        }
        // Errors and tracebacks name the file as it is called beside the model (not `__main__`).
        let file = path.file_name().map_or(format!("{name}.py"), |f| f.to_string_lossy().into_owned());
        let mpy = compile_module(&mpy_cross, &path, &name, &file)?;
        pkg.extend((mpy.len() as u32).to_le_bytes());
        pkg.extend(name.as_bytes());
        pkg.push(0);
        pkg.extend(mpy);
        done.push(name);
    }
    Ok(pkg)
}

#[cfg(windows)]
fn no_window(cmd: &mut Command) {
    use std::os::windows::process::CommandExt;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;
    cmd.creation_flags(CREATE_NO_WINDOW);
}

#[cfg(not(windows))]
fn no_window(_: &mut Command) {}

/// A hub running a program.
#[derive(Debug)]
pub struct Hub {
    child: Child,
    stdin: ChildStdin,
    stdout: ChildStdout,
    output: Arc<Mutex<Vec<String>>>,
    package: PathBuf,
    /// The hub's clock (ms).
    pub now_ms: u32,
    /// The program has ended (or the hub stopped): its motors are let go.
    pub ended: bool,
    last: [PortOut; PORTS],
    /// What the hub itself shows, from the last report.
    pub out: HubOut,
    /// A step was sent and its report not read yet.
    pending: bool,
}

impl Hub {
    /// Compiles `main` and starts it on a hub with `devices` on its ports, at 0 ms.
    pub fn start(main: &Path, devices: &[Device; PORTS]) -> Result<Self, String> {
        let exe = hub_exe().ok_or("the Kinebrick hub (kinebrick-hub) was not found (set KB_HUB_EXE)")?;
        let pkg = package(main)?;
        let stem = main.file_stem().map_or("program".into(), |s| s.to_string_lossy().into_owned());
        let path = temp_file(&stem, "mpk");
        std::fs::write(&path, pkg).map_err(|e| format!("{}: {e}", path.display()))?;
        Self::start_package(&exe, &path, devices)
    }

    /// Starts hub `exe` on a packed program.
    pub fn start_package(exe: &Path, package: &Path, devices: &[Device; PORTS]) -> Result<Self, String> {
        let mut cmd = Command::new(exe);
        cmd.arg(package).env("KB_HUB_PORTS", ports_env(devices)).stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped());
        no_window(&mut cmd);
        let mut child = cmd.spawn().map_err(|e| format!("can't start {}: {e}", exe.display()))?;
        let (Some(stdin), Some(stdout), Some(stderr)) = (child.stdin.take(), child.stdout.take(), child.stderr.take()) else {
            let _ = child.kill();
            return Err("the hub has no pipes".into());
        };
        let output = Arc::new(Mutex::new(Vec::new()));
        let sink = output.clone();
        std::thread::Builder::new()
            .name("hub output".into())
            .spawn(move || {
                for line in BufReader::new(stderr).lines() {
                    let Ok(line) = line else { break };
                    let mut v = sink.lock().unwrap_or_else(|e| e.into_inner());
                    if v.len() >= KEEP_LINES {
                        v.remove(0);
                    }
                    v.push(line.trim_end().to_string());
                }
            })
            .map_err(|e| e.to_string())?;
        let mut hub = Self {
            child,
            stdin,
            stdout,
            output,
            package: package.to_path_buf(),
            now_ms: 0,
            ended: false,
            last: [PortOut::default(); PORTS],
            out: HubOut::default(),
            pending: false,
        };
        if !hub.read_report() {
            return Err(format!("the hub stopped before it began: {}", hub.take_output().join("\n")));
        }
        Ok(hub)
    }

    fn read_report(&mut self) -> bool {
        let mut b = [0u8; 9 + PORTS * PORT_OUT + HUB_OUT];
        if self.stdout.read_exact(&mut b).is_err() || &b[..4] != b"KBHR" {
            self.ended = true;
            self.last = [PortOut::default(); PORTS];
            return false;
        }
        self.now_ms = u32::from_le_bytes([b[4], b[5], b[6], b[7]]);
        for (i, p) in self.last.iter_mut().enumerate() {
            let o = 9 + i * PORT_OUT;
            let mut lights = [0; LIGHTS];
            lights.copy_from_slice(&b[o + 3..o + 3 + LIGHTS]);
            *p = PortOut { duty: i16::from_le_bytes([b[o], b[o + 1]]), coast: b[o + 2] != 0, lights };
        }
        let h = &b[9 + PORTS * PORT_OUT..];
        let mut matrix = [0; 25];
        matrix.copy_from_slice(&h[3..28]);
        self.out = HubOut { light: [h[0], h[1], h[2]], matrix, beep_hz: u16::from_le_bytes([h[28], h[29]]) };
        true
    }

    /// Runs the hub to `until_ms` with the hub sensing `hub` and its ports `ins`: what its motors
    /// do from then on. A hub that has ended lets its motors go.
    pub fn step(&mut self, until_ms: u32, hub: &HubIn, ins: &[PortIn; PORTS]) -> [PortOut; PORTS] {
        self.send(until_ms, hub, ins);
        self.receive()
    }

    /// The first half of [`Hub::step`]: the hub starts on the step. Several hubs run their steps
    /// at once this way, each then [`Hub::receive`]d.
    pub fn send(&mut self, until_ms: u32, hub: &HubIn, ins: &[PortIn; PORTS]) {
        self.pending = false;
        if self.ended || until_ms <= self.now_ms {
            return;
        }
        let b = step_bytes(until_ms, hub, ins);
        if self.stdin.write_all(&b).and_then(|()| self.stdin.flush()).is_err() {
            self.ended = true;
            self.last = [PortOut::default(); PORTS];
            return;
        }
        self.pending = true;
    }

    /// The second half of [`Hub::step`]: waits for the hub to finish the step sent, and gives what
    /// its motors do from then on.
    pub fn receive(&mut self) -> [PortOut; PORTS] {
        if std::mem::take(&mut self.pending) {
            self.read_report();
        }
        self.last
    }

    /// The program's output since the last call, a line each.
    pub fn take_output(&self) -> Vec<String> {
        std::mem::take(&mut *self.output.lock().unwrap_or_else(|e| e.into_inner()))
    }
}

/// A step as the link carries it.
fn step_bytes(until_ms: u32, hub: &HubIn, ins: &[PortIn; PORTS]) -> Vec<u8> {
    let mut b = Vec::with_capacity(8 + HUB_IN + PORTS * PORT_IN);
    b.extend(b"KBHS");
    b.extend(until_ms.to_le_bytes());
    hub.write(&mut b);
    for p in ins {
        p.write(&mut b);
    }
    b
}

impl Drop for Hub {
    fn drop(&mut self) {
        let _ = self.child.kill();
        let _ = self.child.wait();
        let _ = std::fs::remove_file(&self.package);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_step_is_as_long_as_the_link_says() {
        let b = step_bytes(10, &HubIn::default(), &[PortIn::default(); PORTS]);
        assert_eq!(b.len(), 8 + HUB_IN + PORTS * PORT_IN);
        assert_eq!((HUB_IN, PORT_IN, PORT_OUT, HUB_OUT), (27, 37, 12, 30));
    }

    #[test]
    fn ports_are_named_by_letter_kind_and_type() {
        let mut d = [Device::None; PORTS];
        d[0] = Device::Motor(INTERACTIVE_MOTOR);
        d[1] = Device::Sensor(COLOR_DISTANCE_SENSOR);
        assert_eq!(ports_env(&d), "A:m38,B:s37");
    }

    #[test]
    fn local_imports_are_the_modules_beside_the_program() {
        let dir = std::env::temp_dir().join(format!("kb_hub_imports_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("gap.py"), "").unwrap();
        let src = "from pybricks.pupdevices import Motor\nimport gap\nfrom gap import keep\nimport math\n";
        assert_eq!(local_imports(src, &dir), vec!["gap".to_string()]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_template_sets_up_each_port_by_its_kind() {
        let mut d = [Device::None; PORTS];
        d[0] = Device::Motor(1);
        d[1] = Device::Sensor(COLOR_DISTANCE_SENSOR);
        d[3] = Device::Motor(INTERACTIVE_MOTOR);
        let t = template(&d);
        assert!(t.contains("from pybricks.pupdevices import DCMotor, ColorDistanceSensor, Motor"), "{t}");
        assert!(t.contains("motor_a = DCMotor(Port.A)") && t.contains("eye_b = ColorDistanceSensor(Port.B)"), "{t}");
        assert!(t.contains("motor_d = Motor(Port.D)") && t.contains("motor_a.dc(60)"), "{t}");
        let Some(mpy_cross) = mpy_cross() else {
            eprintln!("skipped compiling: no mpy-cross");
            return;
        };
        let dir = std::env::temp_dir().join(format!("kb_hub_template_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for d in [
            d,
            [Device::None; PORTS],
            [Device::Motor(INTERACTIVE_MOTOR), Device::None, Device::None, Device::None, Device::None, Device::None],
        ] {
            let src = dir.join("t.py");
            std::fs::write(&src, template(&d)).unwrap();
            compile_module(&mpy_cross, &src, "t", "t.py").unwrap_or_else(|e| panic!("{e}\n{}", template(&d)));
        }
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The real firmware: an error names the program's file and line, as tracebacks do.
    #[test]
    fn an_error_while_it_runs_names_its_line() {
        if hub_exe().is_none() || mpy_cross().is_none() {
            eprintln!("skipped: no kinebrick-hub or mpy-cross");
            return;
        }
        let dir = std::env::temp_dir().join(format!("kb_hub_error_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let main = dir.join("oops.py");
        std::fs::write(&main, "from pybricks.tools import wait\nprint('hello')\nwait(100)\nnot_there()\n").unwrap();
        let mut hub = Hub::start(&main, &[Device::None; PORTS]).unwrap();
        let mut said = Vec::new();
        for ms in (10..=500).step_by(10) {
            hub.step(ms, &HubIn::default(), &[PortIn::default(); PORTS]);
            said.extend(hub.take_output());
        }
        let text = said.join("\n");
        assert!(text.contains("hello"), "{text}");
        assert!(text.contains("File \"oops.py\", line 4"), "{text}");
        assert!(text.contains("NameError"), "{text}");
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The real firmware: a motor follows the distance sensor. Runs where the hub and mpy-cross
    /// are found (`KB_HUB_EXE`, `KB_MPY_CROSS`); skipped otherwise.
    #[test]
    fn a_program_drives_its_motor_from_its_distance_sensor() {
        if hub_exe().is_none() || mpy_cross().is_none() {
            eprintln!("skipped: no kinebrick-hub or mpy-cross");
            return;
        }
        let dir = std::env::temp_dir().join(format!("kb_hub_test_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let main = dir.join("acc.py");
        std::fs::write(
            &main,
            "from pybricks.pupdevices import Motor, ColorDistanceSensor\n\
             from pybricks.parameters import Port\n\
             from pybricks.tools import wait\n\
             motor = Motor(Port.A)\n\
             eye = ColorDistanceSensor(Port.B)\n\
             while True:\n    \
                 motor.run(500 if eye.distance() > 50 else 0)\n    \
                 wait(10)\n",
        )
        .unwrap();
        let mut d = [Device::None; PORTS];
        d[0] = Device::Motor(INTERACTIVE_MOTOR);
        d[1] = Device::Sensor(COLOR_DISTANCE_SENSOR);
        let mut hub = Hub::start(&main, &d).unwrap();
        // A first-order motor: 1000 deg/s at full duty, 50 ms to get there.
        let (mut angle, mut speed) = (0.0f64, 0.0f64);
        let mut speeds = Vec::new();
        for ms in (4..=3000).step_by(4) {
            let mut ins = [PortIn::default(); PORTS];
            ins[0].angle_deg = angle;
            ins[0].speed_dps = speed;
            ins[1].prox = if (1500..2500).contains(&ms) { 3 } else { 10 };
            let out = hub.step(ms, &HubIn::default(), &ins);
            let target = if out[0].coast { 0.0 } else { f64::from(out[0].duty) };
            for _ in 0..4 {
                speed += (target - speed) / 50.0;
                angle += speed / 1000.0;
            }
            speeds.push((ms, speed));
        }
        let at = |t: u32| speeds.iter().find(|s| s.0 >= t).unwrap().1;
        assert!((at(1400) - 500.0).abs() < 40.0, "runs at 500 deg/s while the way is clear: {}", at(1400));
        assert!(at(2400).abs() < 40.0, "stops while something is close: {}", at(2400));
        assert!((at(2990) - 500.0).abs() < 40.0, "runs on once it is clear: {}", at(2990));
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// What a run of the real firmware gave: per 10 ms step, the ports and the hub's outputs, and
    /// the program's output.
    struct Run {
        steps: Vec<(u32, ([PortOut; PORTS], HubOut))>,
        text: String,
    }

    impl Run {
        fn at(&self, ms: u32) -> &([PortOut; PORTS], HubOut) {
            &self.steps.iter().find(|s| s.0 >= ms).unwrap().1
        }

        /// The numbers the program printed after `key`.
        fn values(&self, key: &str) -> Vec<f64> {
            let line = self.text.lines().find(|l| l.starts_with(&format!("{key} "))).unwrap_or_else(|| panic!("no {key}:\n{}", self.text));
            line.split_whitespace().skip(1).filter_map(|w| w.trim_matches(|c| c == '(' || c == ')' || c == ',').parse().ok()).collect()
        }

        fn line(&self, key: &str) -> &str {
            self.text.lines().find(|l| l.starts_with(&format!("{key} "))).unwrap_or_else(|| panic!("no {key}:\n{}", self.text))
        }
    }

    /// Runs `src` on the real firmware to `until` ms with the inputs `feed` gives each step;
    /// `None` where the hub or mpy-cross is not found.
    fn run(
        name: &str,
        src: &str,
        devices: &[Device; PORTS],
        until: u32,
        mut feed: impl FnMut(u32) -> (HubIn, [PortIn; PORTS]),
    ) -> Option<Run> {
        if hub_exe().is_none() || mpy_cross().is_none() {
            eprintln!("skipped: no kinebrick-hub or mpy-cross");
            return None;
        }
        let dir = std::env::temp_dir().join(format!("kb_hub_{name}_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let main = dir.join(format!("{name}.py"));
        std::fs::write(&main, src).unwrap();
        let mut hub = Hub::start(&main, devices).unwrap();
        let mut steps = Vec::new();
        let mut said = Vec::new();
        for ms in (10..=until).step_by(10) {
            let (h, ins) = feed(ms);
            let out = hub.step(ms, &h, &ins);
            steps.push((ms, (out, hub.out)));
            said.extend(hub.take_output());
        }
        drop(hub);
        let _ = std::fs::remove_dir_all(&dir);
        Some(Run { steps, text: said.join("\n") })
    }

    const LEVEL: [f32; 3] = [0.0, 0.0, 9806.65];

    fn still() -> HubIn {
        HubIn { accel: LEVEL, ..HubIn::default() }
    }

    /// The real firmware: each sensor reads back what the simulation feeds it, and what the
    /// program shows on the sensors' lights comes back in the report.
    #[test]
    fn each_sensor_reads_what_it_is_fed_and_its_lights_come_back() {
        let src = "from pybricks.pupdevices import ColorSensor, UltrasonicSensor, ForceSensor, TiltSensor, InfraredSensor, ColorDistanceSensor\n\
                   from pybricks.parameters import Port, Color\n\
                   from pybricks.tools import wait\n\
                   cs = ColorSensor(Port.A)\n\
                   us = UltrasonicSensor(Port.B)\n\
                   fs = ForceSensor(Port.C)\n\
                   ts = TiltSensor(Port.D)\n\
                   ir = InfraredSensor(Port.E)\n\
                   cds = ColorDistanceSensor(Port.F)\n\
                   wait(200)\n\
                   h = cs.hsv()\n\
                   print('cs_hsv', h.h, h.s, h.v)\n\
                   print('cs_color', cs.color() == Color.GREEN)\n\
                   print('cs_refl', cs.reflection())\n\
                   print('us', us.distance())\n\
                   print('fs', fs.force(), fs.distance(), fs.pressed(), fs.touched())\n\
                   print('ts', *ts.tilt())\n\
                   print('ir', ir.distance())\n\
                   h = cds.hsv()\n\
                   print('cds_hsv', h.h, h.s, h.v)\n\
                   print('cds_color', cds.color() == Color.BLUE)\n\
                   print('cds_dist', cds.distance())\n\
                   cs.lights.on([10, 20, 30])\n\
                   us.lights.on([40, 50, 60, 70])\n\
                   cds.light.on(Color.RED)\n\
                   print('done', 1)\n\
                   while True:\n    \
                       wait(10)\n";
        let d = [
            Device::Sensor(COLOR_SENSOR),
            Device::Sensor(DISTANCE_SENSOR),
            Device::Sensor(FORCE_SENSOR),
            Device::Sensor(WEDO_TILT_SENSOR),
            Device::Sensor(WEDO_MOTION_SENSOR),
            Device::Sensor(COLOR_DISTANCE_SENSOR),
        ];
        let Some(r) = run("sensors", src, &d, 2500, |_| {
            let mut ins = [PortIn::default(); PORTS];
            ins[0].hsv = (120, 80, 60);
            ins[1].distance_mm = 345;
            ins[2].force_mn = 4000;
            ins[3].tilt = [10, -5];
            ins[4].prox = 4;
            ins[5].hsv = (240, 90, 70);
            ins[5].prox = 3;
            (still(), ins)
        }) else {
            return;
        };
        assert_eq!(r.values("cs_hsv"), vec![120.0, 80.0, 60.0], "{}", r.text);
        assert_eq!(r.line("cs_color"), "cs_color True", "{}", r.text);
        assert!(r.values("cs_refl")[0] > 0.0, "{}", r.text);
        assert_eq!(r.values("us"), vec![345.0], "{}", r.text);
        let f = r.values("fs");
        assert!((f[0] - 4.0).abs() < 0.01 && (f[1] - 4.0).abs() < 0.05, "force 4 N, 4 mm in: {}", r.text);
        assert!(r.line("fs").ends_with("True True"), "pressed and touched: {}", r.text);
        assert_eq!(r.values("ts"), vec![10.0, -5.0], "{}", r.text);
        assert!((r.values("ir")[0] - 40.0).abs() <= 3.0, "{}", r.text);
        assert_eq!(r.values("cds_hsv"), vec![240.0, 90.0, 70.0], "{}", r.text);
        assert_eq!(r.line("cds_color"), "cds_color True", "{}", r.text);
        assert_eq!(r.values("cds_dist"), vec![30.0], "{}", r.text);
        let (ports, _) = r.at(2500);
        assert_eq!(ports[0].lights[..3], [10, 20, 30], "the Colour Sensor's lights");
        assert_eq!(ports[1].lights[..4], [40, 50, 60, 70], "the Distance Sensor's lights");
        assert_eq!(ports[5].lights[0], 9, "the Colour and Distance Sensor's light: LEGO red");
    }

    /// The real firmware: the hub's IMU, light matrix, speaker, status light and buttons.
    #[test]
    fn the_hub_senses_its_tilt_and_buttons_and_shows_its_light_matrix_speaker_and_light() {
        let src = "from pybricks.hubs import ThisHub\n\
                   from pybricks.parameters import Color\n\
                   from pybricks.tools import wait\n\
                   hub = ThisHub()\n\
                   wait(100)\n\
                   print('level', *hub.imu.tilt())\n\
                   print('up', hub.imu.up())\n\
                   hub.display.pixel(1, 3, 70)\n\
                   hub.light.on(Color.RED)\n\
                   wait(700)\n\
                   print('tilted', *hub.imu.tilt())\n\
                   print('buttons', sorted(str(b) for b in hub.buttons.pressed()))\n\
                   hub.speaker.beep(440, 500)\n\
                   print('done', 1)\n\
                   while True:\n    \
                       wait(10)\n";
        let Some(r) = run("hub", src, &[Device::None; PORTS], 2000, |ms| {
            let mut h = still();
            if ms > 250 {
                // Nose up to 30° over 300 ms, turning about y (left) the negative way, and so
                // gravity's reaction leaning toward the hub's front.
                let t = ((ms - 250) as f32 / 300.0).min(1.0);
                let tilt = (30.0 * t).to_radians();
                h.accel = [9806.65 * tilt.sin(), 0.0, 9806.65 * tilt.cos()];
                h.gyro = [0.0, if t < 1.0 { -100.0 } else { 0.0 }, 0.0];
                // Centre, left and (bit 0) the Bluetooth button.
                h.buttons = (1 << 5) | (1 << 4) | 1;
            }
            (h, [PortIn::default(); PORTS])
        }) else {
            return;
        };
        let level = r.values("level");
        assert!(level[0].abs() < 1.0 && level[1].abs() < 1.0, "level: {}", r.text);
        assert_eq!(r.line("up"), "up Side.TOP", "{}", r.text);
        let tilted = r.values("tilted");
        assert!((tilted[0].abs() - 30.0).abs() < 2.0 && tilted[1].abs() < 1.0, "pitched 30°: {}", r.text);
        assert!(r.line("buttons").contains("Button.CENTER") && r.line("buttons").contains("Button.LEFT'"), "{}", r.text);
        assert!(r.line("buttons").contains("Button.BLUETOOTH"), "{}", r.text);
        let (_, hub) = r.at(1100);
        assert_eq!(hub.matrix[5 + 3], 70, "pixel (1, 3): {:?}", hub.matrix);
        assert_eq!(hub.matrix.iter().filter(|&&b| b != 0).count(), 1, "{:?}", hub.matrix);
        assert_eq!(hub.light, [255, 0, 0], "the status light");
        assert_eq!(hub.beep_hz, 440, "beeping");
        assert_eq!(r.at(1900).1.beep_hz, 0, "and quiet after");
    }

    /// The real firmware: a Light, a Move hub and a small angular motor, a Colour Light Matrix,
    /// a Power Functions motor through the Colour and Distance Sensor's infrared, and a remote.
    #[test]
    fn lights_motors_power_functions_and_a_remote_answer_the_program() {
        let src = "from pybricks.pupdevices import Light, Motor, ColorLightMatrix, ColorDistanceSensor, PFMotor, Remote\n\
                   from pybricks.parameters import Port, Color, Button\n\
                   from pybricks.tools import wait\n\
                   light = Light(Port.A)\n\
                   m39 = Motor(Port.B)\n\
                   m65 = Motor(Port.C)\n\
                   clm = ColorLightMatrix(Port.D)\n\
                   pf1 = PFMotor(ColorDistanceSensor(Port.E), 1, Color.RED)\n\
                   remote = Remote(timeout=2000)\n\
                   print('remote', remote.name())\n\
                   light.on(50)\n\
                   m39.dc(40)\n\
                   m65.dc(-70)\n\
                   clm.on([Color.RED, Color.GREEN, Color.BLUE, Color.NONE, Color.WHITE, Color.RED, Color.RED, Color.RED, Color.RED])\n\
                   pf1.dc(100)\n\
                   wait(300)\n\
                   print('angles', m39.angle(), m65.angle())\n\
                   print('remote_buttons', sorted(str(b) for b in remote.buttons.pressed()))\n\
                   print('done', 1)\n\
                   while True:\n    \
                       wait(10)\n";
        let d = [
            Device::Sensor(LIGHT),
            Device::Motor(MOVE_HUB_MOTOR),
            Device::Motor(SMALL_ANGULAR_MOTOR),
            Device::Sensor(COLOR_LIGHT_MATRIX),
            Device::Sensor(COLOR_DISTANCE_SENSOR),
            Device::None,
        ];
        let Some(r) = run("actuators", src, &d, 3000, |_| {
            let mut ins = [PortIn::default(); PORTS];
            ins[1].angle_deg = 90.0;
            ins[2].angle_deg = -45.0;
            // Left + and (bit 0) right +.
            let h = HubIn { remote_buttons: (1 << 7) | 1, remote_on: true, ..still() };
            (h, ins)
        }) else {
            return;
        };
        assert!(r.text.contains("remote "), "the remote connects: {}", r.text);
        assert_eq!(r.values("angles"), vec![90.0, -45.0], "{}", r.text);
        let b = r.line("remote_buttons");
        assert!(b.contains("Button.LEFT_PLUS") && b.contains("Button.RIGHT_PLUS") && !b.contains("MINUS"), "{}", r.text);
        let (ports, _) = r.at(2900);
        assert!(!ports[0].coast && (ports[0].duty - 500).abs() <= 20, "the light at half: {:?}", ports[0]);
        assert!(!ports[1].coast && (ports[1].duty - 400).abs() <= 20, "{:?}", ports[1]);
        assert!(!ports[2].coast && (ports[2].duty + 700).abs() <= 20, "{:?}", ports[2]);
        assert_ne!(ports[3].lights, [0; LIGHTS], "the matrix lights: {:?}", ports[3].lights);
        assert_eq!(ports[3].lights[5..], ports[3].lights[..1].repeat(4)[..], "red as red: {:?}", ports[3].lights);
        assert_eq!(ports[4].lights[1], 100, "channel 1 red at full: {:?}", ports[4].lights);
    }
}

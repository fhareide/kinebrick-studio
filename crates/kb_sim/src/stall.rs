//! A watchdog for the UI thread: the frame loop and slow steps (saving) mark where they are, and a
//! background thread writes a line to `stall.log` (in the log folder, [`crate::crash::log_dir`])
//! when no frame has finished for [`STALL`]: how long, and the last step marked. It also writes a
//! hang report there with the UI thread's last steps, so a forced quit still leaves one. A frame
//! slower than [`slow`] is written too, with the time each step took. A freeze can then be found
//! without a debugger.

use std::collections::VecDeque;
use std::io::Write as _;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{Duration, Instant};

/// No frame for this long is a stall.
const STALL: Duration = Duration::from_secs(5);

/// A frame this slow is written down with its steps (`KB_SLOW_MS` sets another limit).
fn slow() -> Duration {
    static SLOW: std::sync::OnceLock<Duration> = std::sync::OnceLock::new();
    *SLOW.get_or_init(|| {
        let ms = std::env::var("KB_SLOW_MS").ok().and_then(|v| v.parse().ok()).unwrap_or(300);
        Duration::from_millis(ms)
    })
}

struct State {
    /// The last step marked, and when.
    step: &'static str,
    at: Instant,
    /// When the last frame finished.
    frame: Instant,
    /// A stall already written for the current step.
    reported: bool,
    /// The steps of this frame so far, with the time each took.
    steps: Vec<(&'static str, Duration)>,
    /// The last steps marked, and when (for a hang report).
    history: VecDeque<(&'static str, Instant)>,
    /// The hang report written for the stall under way.
    hang: Option<PathBuf>,
}

/// How many steps a hang report shows.
const HISTORY: usize = 100;

impl State {
    fn mark(&mut self, name: &'static str, now: Instant) {
        if self.history.len() == HISTORY {
            self.history.pop_front();
        }
        self.history.push_back((name, now));
    }

    /// The last steps, oldest first: how long before `now` each began.
    fn history_text(&self, now: Instant) -> String {
        self.history.iter().map(|(n, at)| format!("{:>8.3} s  {n}\n", -(now - *at).as_secs_f64())).collect()
    }
}

static STATE: Mutex<Option<State>> = Mutex::new(None);

/// The log's path.
pub fn log_path() -> PathBuf {
    crate::crash::stall_log()
}

fn write(line: &str) {
    let line = format!("[{}] {line}", std::process::id());
    let path = log_path();
    if let Some(dir) = path.parent() {
        let _ = std::fs::create_dir_all(dir);
    }
    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&path) {
        let _ = f.write_all(line.as_bytes());
    }
    eprintln!("{}", line.trim_end());
}

/// Starts the watchdog (once).
pub fn start() {
    let mut s = STATE.lock().expect("stall state poisoned");
    if s.is_some() {
        return;
    }
    let now = Instant::now();
    *s = Some(State {
        step: "start",
        at: now,
        frame: now,
        reported: false,
        steps: Vec::new(),
        history: VecDeque::with_capacity(HISTORY),
        hang: None,
    });
    drop(s);
    std::thread::spawn(|| {
        loop {
            std::thread::sleep(Duration::from_secs(1));
            let mut s = STATE.lock().expect("stall state poisoned");
            let Some(st) = s.as_mut() else { continue };
            // Between frames the thread waits for events ("idle"), and a file dialog waits for
            // the user: neither is a stall.
            let idle = st.frame.elapsed();
            if idle >= STALL && !st.reported && st.step != IDLE && st.step != DIALOG {
                st.reported = true;
                let line = format!(
                    "UI stalled {:.1} s: last step `{}`, marked {:.1} s ago",
                    idle.as_secs_f64(),
                    st.step,
                    st.at.elapsed().as_secs_f64()
                );
                let steps = st.history_text(Instant::now());
                // Written without the lock: the UI thread may come back meanwhile.
                drop(s);
                write(&format!("{line}\n"));
                let hang = crate::crash::write_hang(&format!("The window stopped answering.\n{line}"), &steps);
                let mut s = STATE.lock().expect("stall state poisoned");
                match s.as_mut() {
                    Some(st) if st.reported => st.hang = hang,
                    // It came back while the report was written.
                    _ => {
                        drop(s);
                        if let Some(path) = hang {
                            recovered(&path, idle);
                        }
                    }
                }
            }
        }
    });
}

/// A hang report's window answered again, after `after`.
fn recovered(path: &std::path::Path, after: Duration) {
    if let Ok(mut f) = std::fs::OpenOptions::new().append(true).open(path) {
        let _ = writeln!(f, "\n{} {:.1} s.", crate::crash::RECOVERED, after.as_secs_f64());
    }
}

/// Marks the step the UI thread is in now.
pub fn step(name: &'static str) {
    if let Some(st) = STATE.lock().expect("stall state poisoned").as_mut() {
        let now = Instant::now();
        let took = now - st.at;
        st.steps.push((st.step, took));
        st.step = name;
        st.at = now;
        st.mark(name, now);
    }
}

/// Writes `line` to the stall log (something the frames alone don't show).
pub fn note(line: &str) {
    write(&format!("{line}\n"));
}

/// A file dialog is open: the frame waits for the user, which is no stall (nor a slow frame).
pub const DIALOG: &str = "dialog";

/// A frame finished: the UI thread is alive, and waits for the next event.
pub fn frame_done() {
    let mut s = STATE.lock().expect("stall state poisoned");
    let Some(st) = s.as_mut() else { return };
    let now = Instant::now();
    let took = now - st.at;
    st.steps.push((st.step, took));
    let steps = std::mem::take(&mut st.steps);
    let total = now - st.frame;
    st.frame = now;
    st.step = IDLE;
    st.at = now;
    st.reported = false;
    st.mark(IDLE, now);
    let hang = st.hang.take();
    drop(s);
    // The window answers again: the hang report says so, and is no sign of a forced quit.
    if let Some(path) = hang {
        recovered(&path, total);
    }
    // The time waiting for events and in dialogs is not the frame's own.
    let own: Duration = steps.iter().filter(|(n, _)| *n != IDLE && *n != DIALOG).map(|(_, d)| *d).sum();
    if own < slow() {
        return;
    }
    let mut parts: Vec<String> = steps
        .iter()
        .filter(|(n, d)| *n != IDLE && *d >= Duration::from_millis(5))
        .map(|(n, d)| format!("{n} {} ms", d.as_millis()))
        .collect();
    if parts.is_empty() {
        parts.push("no step over 5 ms".into());
    }
    write(&format!("Slow frame {} ms ({} ms since the last): {}\n", own.as_millis(), total.as_millis(), parts.join(", ")));
}

/// The step between frames.
const IDLE: &str = "idle";

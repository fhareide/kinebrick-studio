//! `sim-bench [--no-build] [--sim-time S] [--models <file>] [--kinematic | --dynamics] [--log]`:
//! where a simulation step's time goes on a few fixed models (`bench/sim-bench.txt`; plan
//! `docs/plans/sim-engine.md`, SE1). Each model runs headless (`--report`), one at a time so the
//! timings don't disturb each other, once with ideal motors and once with *Real motors*
//! (`--dynamics`). Prints a Markdown table; `--log` also appends it to `docs/perf-log.md`.
//!
//! The stage columns are each stage's **own** share of the stepping time (what its scopes took
//! less the stages inside them, `kb_mech::timing`), so a row adds up to 100 %.

use crate::{listed_model, workspace_root};
use serde_json::Value;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::time::{Duration, Instant};

/// Steps a second, as everywhere else.
const RATE: f64 = 240.0;
/// The stage columns, in table order (the rest is *other*).
const STAGES: [&str; 10] = ["velocity", "sensitivity", "contacts", "loops", "stops", "poses", "rebuild", "decompose", "assemble", "hang"];

struct Options {
    build: bool,
    sim_time: f64,
    models: PathBuf,
    modes: Vec<bool>,
    log: bool,
    timeout: Duration,
}

fn options(args: &[String], root: &Path) -> Result<Options, String> {
    let mut o = Options {
        build: true,
        sim_time: 5.0,
        models: root.join("bench/sim-bench.txt"),
        modes: vec![false, true],
        log: false,
        timeout: Duration::from_secs(900),
    };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut value = |what: &str| it.next().cloned().ok_or(format!("{a} needs {what}"));
        match a.as_str() {
            "--no-build" => o.build = false,
            "--sim-time" => o.sim_time = value("seconds")?.parse().map_err(|_| "--sim-time needs a number".to_string())?,
            "--models" => o.models = PathBuf::from(value("a file")?),
            "--timeout" => o.timeout = Duration::from_secs(value("seconds")?.parse().map_err(|_| "--timeout needs seconds".to_string())?),
            "--kinematic" => o.modes = vec![false],
            "--dynamics" => o.modes = vec![true],
            "--log" => o.log = true,
            _ => return Err(format!("unknown option `{a}`")),
        }
    }
    Ok(o)
}

/// The model paths of a list file (comments and blank lines left out).
fn models(list: &Path) -> Result<Vec<PathBuf>, String> {
    let text = std::fs::read_to_string(list).map_err(|e| format!("{}: {e}", list.display()))?;
    Ok(text.lines().map(|l| l.split('#').next().unwrap_or_default().trim()).filter(|l| !l.is_empty()).map(listed_model).collect())
}

/// Runs the app's report on `model`; the record, or why there is none.
fn run(exe: &Path, model: &Path, dynamics: bool, o: &Options) -> Result<Value, String> {
    let out = std::env::temp_dir().join("kb-sim-bench.json");
    let _ = std::fs::remove_file(&out);
    let mut child = Command::new(exe)
        .arg(model)
        .arg("--report")
        .arg(&out)
        .arg("--sim-time")
        .arg(o.sim_time.to_string())
        .args(dynamics.then_some("--dynamics"))
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .spawn()
        .map_err(|e| format!("could not start the app: {e}"))?;
    let t0 = Instant::now();
    loop {
        match child.try_wait() {
            Ok(Some(s)) if s.success() => break,
            Ok(Some(s)) => return Err(format!("the app exited with {s}")),
            Ok(None) if t0.elapsed() > o.timeout => {
                let _ = child.kill();
                let _ = child.wait();
                return Err(format!("timed out after {} s", o.timeout.as_secs()));
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(50)),
            Err(e) => return Err(e.to_string()),
        }
    }
    let text = std::fs::read_to_string(&out).map_err(|e| format!("no report: {e}"))?;
    serde_json::from_str(&text).map_err(|e| format!("bad report: {e}"))
}

/// One table row from a report record.
fn row(name: &str, dynamics: bool, r: &Value) -> String {
    let steps = &r["ms"]["steps"];
    let mode = if dynamics { "Real motors" } else { "kinematic" };
    let count = steps["count"].as_u64().unwrap_or(0);
    if count == 0 {
        return format!(
            "| {name} | {mode} | {} | {} | – | nothing ran (drive: {}) |",
            r["parts"],
            r["coords"],
            r["drive"].as_str().unwrap_or("?")
        );
    }
    let f = |k: &str| steps[k].as_f64().unwrap_or(0.0);
    let own = |stage: &str| {
        steps["stages"].as_array().into_iter().flatten().find(|s| s["stage"] == stage).and_then(|s| s["own_ms"].as_f64()).unwrap_or(0.0)
    };
    let total: f64 = steps["stages"].as_array().into_iter().flatten().filter_map(|s| s["own_ms"].as_f64()).sum();
    let share = |ms: f64| if total > 0.0 { format!("{:.0}%", 100.0 * ms / total) } else { "–".into() };
    let mut line = format!(
        "| {name} | {mode} | {} | {} | {} | {:.3} | {:.3} | {:.2} | {:.2}× | {:.3} |",
        r["parts"],
        r["coords"],
        steps["largest_island"],
        f("mean"),
        f("p95"),
        f("max"),
        1e3 / RATE / f("mean").max(1e-9),
        r["ms"]["snapshot"].as_f64().unwrap_or(0.0)
    );
    let mut named = 0.0;
    for s in STAGES {
        named += own(s);
        let _ = write!(line, " {} |", share(own(s)));
    }
    let _ = write!(line, " {} |", share((total - named).max(0.0)));
    line
}

pub fn sim_bench(args: &[String]) -> Result<(), String> {
    let root = workspace_root();
    let o = options(args, &root)?;
    let models = models(&o.models)?;
    if o.build {
        println!("building the app (release)…");
        let s =
            Command::new("cargo").args(["build", "--release", "-p", "kb_app"]).current_dir(&root).status().map_err(|e| e.to_string())?;
        if !s.success() {
            return Err("cargo build --release -p kb_app failed".into());
        }
    }
    let exe = root.join("target/release").join(if cfg!(windows) { "kinebrick-studio.exe" } else { "kinebrick-studio" });
    let mut table = String::from("| Model | Mode | Parts | Coords | Largest island | ms/step | p95 | max | Speed | Snapshot ms |");
    for s in STAGES {
        let _ = write!(table, " {s} |");
    }
    table.push_str(" other |\n|---|---|---|---|---|---|---|---|---|---|");
    table.push_str(&"---|".repeat(STAGES.len() + 1));
    table.push('\n');
    for model in &models {
        let name = model.file_name().map_or_else(|| model.display().to_string(), |n| n.to_string_lossy().into_owned());
        if !model.exists() {
            println!("skip  {name}: not found");
            continue;
        }
        for &dynamics in &o.modes {
            let t0 = Instant::now();
            let line = match run(&exe, model, dynamics, &o) {
                Ok(r) => row(&name, dynamics, &r),
                Err(e) => format!("| {name} | {} | – | – | – | {e} |", if dynamics { "Real motors" } else { "kinematic" }),
            };
            println!("{:>6.1} s  {name}{}", t0.elapsed().as_secs_f64(), if dynamics { " (Real motors)" } else { "" });
            table.push_str(&line);
            table.push('\n');
        }
    }
    let note = format!(
        "`cargo xtask sim-bench`: {} s simulated at {RATE:.0} Hz, release build, one model at a time. *Speed* is against real \
         time (1× is {:.2} ms a step). *Snapshot* is one copy of the mechanism. Stage columns are each stage's own share of the stepping time.",
        o.sim_time,
        1e3 / RATE
    );
    println!("\n{note}\n\n{table}");
    if o.log {
        let path = root.join("docs/perf-log.md");
        let mut text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
        let section = format!("## Simulation step: {}\n\n{note}\n\n{table}\n", today());
        // Before the list of commands the log ends with, if it is there.
        match text.find("\nCommands:") {
            Some(at) => text.insert_str(at + 1, &section),
            None => {
                if !text.ends_with('\n') {
                    text.push('\n');
                }
                text.push('\n');
                text.push_str(&section);
            }
        }
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        println!("added to {}", path.display());
    }
    Ok(())
}

/// Today's date (UTC) as `YYYY-MM-DD`.
fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (y, m, d) = civil(secs.div_euclid(86_400) as i64);
    format!("{y:04}-{m:02}-{d:02}")
}

/// The date of a day counted from 1970-01-01 (Howard Hinnant's `civil_from_days`).
fn civil(days: i64) -> (i64, i64, i64) {
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let (d, m) = (doy - (153 * mp + 2) / 5 + 1, if mp < 10 { mp + 3 } else { mp - 9 });
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn days_since_1970_give_the_date() {
        assert_eq!(civil(0), (1970, 1, 1));
        assert_eq!(civil(11_016), (2000, 2, 29));
        assert_eq!(civil(20_766), (2026, 11, 9));
    }
}

//! `regress [--no-build] [--filter <text>]`: behaviour checks on specific models
//! (`bench/regressions.ron`). Each check runs the app headless on a model with some options and
//! looks for lines its output must contain (`expect`) and must not contain (`reject`). Most models
//! live outside the repository (the author's own files, `$KB_MODELS/…`: see [`listed_model`]); a
//! missing model is reported as skipped, not as a failure. A relative model path is in the
//! repository (an example), and checks run from the workspace root. Exits with an error if any check fails.

use crate::{listed_model, workspace_root};
use serde::Deserialize;
use std::collections::BTreeMap;
use std::process::Command;
use std::time::Instant;

#[derive(Debug, Deserialize)]
struct Check {
    /// What it guards (shown when it fails).
    name: String,
    model: String,
    /// App options after the model (`--screenshot <temp>` is added if none is given).
    args: Vec<String>,
    #[serde(default)]
    env: BTreeMap<String, String>,
    #[serde(default)]
    expect: Vec<String>,
    #[serde(default)]
    reject: Vec<String>,
}

pub fn regress(args: &[String]) -> Result<(), String> {
    let root = workspace_root();
    let build = !args.iter().any(|a| a == "--no-build");
    let filter = args.iter().position(|a| a == "--filter").and_then(|i| args.get(i + 1)).map(|f| f.to_lowercase());
    let list = root.join("bench/regressions.ron");
    let text = std::fs::read_to_string(&list).map_err(|e| format!("{}: {e}", list.display()))?;
    let checks: Vec<Check> = ron::from_str(&text).map_err(|e| format!("{}: {e}", list.display()))?;
    if build {
        println!("building the app (release)…");
        let s =
            Command::new("cargo").args(["build", "--release", "-p", "kb_app"]).current_dir(&root).status().map_err(|e| e.to_string())?;
        if !s.success() {
            return Err("cargo build --release -p kb_app failed".into());
        }
    }
    let exe = root.join("target/release").join(if cfg!(windows) { "kinebrick-studio.exe" } else { "kinebrick-studio" });
    let shot = std::env::temp_dir().join("kb-regress.png");
    let (mut failed, mut skipped, mut passed) = (0, 0, 0);
    for c in &checks {
        if filter.as_ref().is_some_and(|f| !c.name.to_lowercase().contains(f)) {
            continue;
        }
        let model = listed_model(&c.model);
        if !model.exists() {
            println!("skip  {}: {} not found", c.name, model.display());
            skipped += 1;
            continue;
        }
        let mut cmd = Command::new(&exe);
        cmd.arg(&model).args(&c.args).envs(&c.env).current_dir(&root);
        if !c.args.iter().any(|a| a == "--screenshot" || a == "--report") {
            cmd.arg("--screenshot").arg(&shot);
        }
        let t0 = Instant::now();
        let out = cmd.output().map_err(|e| format!("{}: {e}", exe.display()))?;
        let output = String::from_utf8_lossy(&out.stdout).into_owned() + &String::from_utf8_lossy(&out.stderr);
        let mut why: Vec<String> = c.expect.iter().filter(|e| !output.contains(e.as_str())).map(|e| format!("missing \"{e}\"")).collect();
        why.extend(c.reject.iter().filter(|r| output.contains(r.as_str())).map(|r| format!("found \"{r}\"")));
        if !out.status.success() {
            why.push(format!("the app exited with {}", out.status));
        }
        if why.is_empty() {
            println!("ok    {} ({:.1} s)", c.name, t0.elapsed().as_secs_f64());
            passed += 1;
        } else {
            println!("FAIL  {}: {}", c.name, why.join("; "));
            failed += 1;
        }
    }
    println!("{passed} passed, {failed} failed, {skipped} skipped");
    if failed > 0 { Err(format!("{failed} regression check(s) failed")) } else { Ok(()) }
}

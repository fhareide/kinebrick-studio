//! `test-pass`: the kinematic test pass over a folder of models (plan: `docs/plans/test-pass.md`).
//!
//! Finds every `.ldr`, `.mpd` and Studio `.io` under the root (`--root`, or else the first folder in
//! `KB_MODELS`; skipping `backup` and `render`
//! folders, and an `.io` with a same-named LDraw file beside it), runs the app once per model in
//! its headless report mode (`kinebrick-studio <model> --report <json> --sim-time S`), several at a
//! time and each with a timeout, then ranks the results and writes `docs/test-pass.md` and
//! `bench/test-pass.json`. Against the previous JSON it prints what improved and what regressed,
//! last of all so a cut-off log still shows it. `--against <json>` compares with a kept run
//! instead (a change made in several steps is then measured against where it started, not against
//! its own last step).

use crate::{data_store, model_dirs, open, workspace_root};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::{Duration, Instant};

struct Options {
    root: PathBuf,
    jobs: usize,
    sim_time: f64,
    timeout: Duration,
    build: bool,
    filter: Option<String>,
    /// Run with *Real motors* (`--dynamics`, plan p6-dynamics) into reports of their own.
    dynamics: bool,
    /// The run to compare with, where not the previous one.
    against: Option<PathBuf>,
}

fn options(args: &[String]) -> Result<Options, String> {
    let mut o = Options {
        root: model_dirs().into_iter().next().unwrap_or_default(),
        jobs: std::thread::available_parallelism().map_or(4, |n| (n.get() / 2).clamp(1, 8)),
        sim_time: 5.0,
        timeout: Duration::from_secs(180),
        build: true,
        filter: None,
        dynamics: false,
        against: None,
    };
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = |n: &str| it.next().cloned().ok_or(format!("{n} needs a value"));
        match a.as_str() {
            "--root" => o.root = val("--root")?.into(),
            "--jobs" => o.jobs = val("--jobs")?.parse().map_err(|_| "bad --jobs")?,
            "--sim-time" => o.sim_time = val("--sim-time")?.parse().map_err(|_| "bad --sim-time")?,
            "--timeout" => o.timeout = Duration::from_secs(val("--timeout")?.parse().map_err(|_| "bad --timeout")?),
            "--no-build" => o.build = false,
            "--filter" => o.filter = Some(val("--filter")?.to_lowercase()),
            "--dynamics" => o.dynamics = true,
            "--against" => o.against = Some(val("--against")?.into()),
            other => return Err(format!("unknown option {other}")),
        }
    }
    if o.root.as_os_str().is_empty() {
        return Err("no models: give --root <folder>, or set KB_MODELS".into());
    }
    Ok(o)
}

/// The models to test, sorted (see the module comment for the skips).
fn discover(root: &Path) -> Vec<PathBuf> {
    let mut out = Vec::new();
    let mut stack = vec![root.to_path_buf()];
    while let Some(d) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else { continue };
        let mut files = Vec::new();
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                let name = p.file_name().map(|n| n.to_string_lossy().to_lowercase()).unwrap_or_default();
                if name != "backup" && name != "render" && !name.starts_with('.') {
                    stack.push(p);
                }
            } else {
                files.push(p);
            }
        }
        let ext = |p: &Path| p.extension().map(|e| e.to_string_lossy().to_lowercase()).unwrap_or_default();
        let ldraw_stems: BTreeSet<String> = files
            .iter()
            .filter(|p| matches!(ext(p).as_str(), "ldr" | "mpd"))
            .filter_map(|p| p.file_stem().map(|s| s.to_string_lossy().to_lowercase()))
            .collect();
        for p in files {
            let keep = match ext(&p).as_str() {
                "ldr" | "mpd" => true,
                "io" => !p.file_stem().is_some_and(|s| ldraw_stems.contains(&s.to_string_lossy().to_lowercase())),
                _ => false,
            };
            if keep {
                out.push(p);
            }
        }
    }
    out.sort();
    out
}

/// Runs one model; returns the record, or an error record (crashed / timed out / failed).
fn run_one(exe: &Path, model: &Path, work: &Path, k: usize, o: &Options) -> Value {
    let json_path = work.join(format!("{k}.json"));
    let err_path = work.join(format!("{k}.err"));
    let _ = std::fs::remove_file(&json_path);
    let t0 = Instant::now();
    let stderr = std::fs::File::create(&err_path).map_or(Stdio::null(), Stdio::from);
    let child = Command::new(exe)
        .arg(model)
        .arg("--report")
        .arg(&json_path)
        .arg("--sim-time")
        .arg(o.sim_time.to_string())
        .args(o.dynamics.then_some("--dynamics"))
        .stdout(Stdio::null())
        .stderr(stderr)
        .spawn();
    let mut child = match child {
        Ok(c) => c,
        Err(e) => return json!({ "error": "failed", "detail": format!("could not start the app: {e}") }),
    };
    let status = loop {
        match child.try_wait() {
            Ok(Some(s)) => break Some(s),
            Ok(None) if t0.elapsed() > o.timeout => {
                let _ = child.kill();
                let _ = child.wait();
                break None;
            }
            Ok(None) => std::thread::sleep(Duration::from_millis(50)),
            Err(_) => break None,
        }
    };
    let secs = t0.elapsed().as_secs_f64();
    let tail = || {
        let text = std::fs::read_to_string(&err_path).unwrap_or_default();
        let lines: Vec<&str> = text.lines().filter(|l| !l.trim().is_empty()).collect();
        lines[lines.len().saturating_sub(4)..].join(" | ")
    };
    match status {
        None => json!({ "error": "timed out", "detail": format!("still running after {:.0} s", o.timeout.as_secs_f64()), "secs": secs }),
        Some(s) if s.success() => match std::fs::read_to_string(&json_path).ok().and_then(|t| serde_json::from_str::<Value>(&t).ok()) {
            Some(mut v) => {
                v["secs"] = json!(secs);
                v
            }
            None => json!({ "error": "failed", "detail": format!("no report written; {}", tail()), "secs": secs }),
        },
        // A clean `error: ...` exit is a load failure; anything else (a panic, a crash) is ours.
        Some(s) => {
            let t = tail();
            let kind = if s.code() == Some(1) && !t.contains("panicked") { "failed" } else { "crashed" };
            json!({ "error": kind, "detail": format!("exit {:?}: {t}", s.code()), "secs": secs })
        }
    }
}

/// Verdict order (lower is worse) and label.
fn verdict(r: &Value) -> (u8, String) {
    let n = |k: &str| r[k].as_u64().unwrap_or(0);
    if let Some(e) = r["error"].as_str() {
        let rank = match e {
            "crashed" => 0,
            "timed out" => 1,
            _ => 2,
        };
        return (rank, e.to_string());
    }
    // Notes: auto drive; a swing gear left clear (a motor ran the way that drives nothing); with
    // *Real motors*, a motor stalled.
    let mut notes = Vec::new();
    if r["drive"] == "auto" {
        notes.push("auto drive");
    }
    if n("swings_clear") > 0 {
        notes.push("one-way");
    }
    if r["dynamics"]["stalled"].as_u64().unwrap_or(0) > 0 {
        notes.push("stalls");
    }
    let auto = if notes.is_empty() { String::new() } else { format!(" ({})", notes.join(", ")) };
    if n("joints_apart") > 0 {
        return (3, format!("solver failure{auto}"));
    }
    let blocker = r["problems"].as_array().is_some_and(|p| p.iter().any(|x| x["blocker"] == true));
    if blocker || n("jammed") + n("binding") + n("at_limit") + n("locked_trains") > 0 {
        return (4, format!("blocked{auto}"));
    }
    if r["drive"] == "none" {
        return (5, "no drive".into());
    }
    if n("loose_parts") > 0 || n("snap_proposals") > 0 {
        return (6, format!("runs with gaps{auto}"));
    }
    (7, format!("runs{auto}"))
}

/// Why it is blocked, in a few words.
fn blocked_by(r: &Value) -> String {
    if let Some(d) = r["detail"].as_str() {
        return d.chars().take(90).collect();
    }
    if let Some(p) = r["problems"].as_array().and_then(|p| p.iter().find(|x| x["blocker"] == true)) {
        return p["title"].as_str().unwrap_or_default().to_string();
    }
    let n = |k: &str| r[k].as_u64().unwrap_or(0);
    let mut parts = Vec::new();
    for (k, label) in [("jammed", "jammed"), ("binding", "binding"), ("at_limit", "at a limit"), ("locked_trains", "locked trains")] {
        if n(k) > 0 {
            parts.push(format!("{} {label}", n(k)));
        }
    }
    if n("strained_loops") > 0 {
        parts.push(format!("{} strained loops ({:.2} LDU)", n("strained_loops"), r["max_strain"].as_f64().unwrap_or(0.0)));
    }
    if n("joints_apart") > 0 {
        parts.push(format!("{} joints apart ({:.1} LDU)", n("joints_apart"), r["worst_apart"].as_f64().unwrap_or(0.0)));
    }
    parts.join(", ")
}

fn cell(s: &str) -> String {
    s.replace('|', "\\|").replace(['\n', '\r'], " ")
}

pub fn test_pass(args: &[String]) -> Result<(), String> {
    let o = options(args)?;
    let root = workspace_root();
    if o.build {
        println!("building the app (release)…");
        let s =
            Command::new("cargo").args(["build", "--release", "-p", "kb_app"]).current_dir(&root).status().map_err(|e| e.to_string())?;
        if !s.success() {
            return Err("cargo build --release -p kb_app failed".into());
        }
    }
    let exe = root.join("target/release").join(if cfg!(windows) { "kinebrick-studio.exe" } else { "kinebrick-studio" });
    if !exe.exists() {
        return Err(format!("{} not found; build it or drop --no-build", exe.display()));
    }
    let mut models = discover(&o.root);
    if let Some(f) = &o.filter {
        models.retain(|m| m.to_string_lossy().to_lowercase().contains(f.as_str()));
    }
    println!(
        "{} models under {} ({} at a time, {:.0} s simulated, timeout {:.0} s)",
        models.len(),
        o.root.display(),
        o.jobs,
        o.sim_time,
        o.timeout.as_secs_f64()
    );
    let work = root.join("target/test-pass");
    std::fs::create_dir_all(&work).map_err(|e| e.to_string())?;

    // A pool of workers over the model list.
    let t0 = Instant::now();
    let next = AtomicUsize::new(0);
    let results: Mutex<Vec<Option<Value>>> = Mutex::new(vec![None; models.len()]);
    let done = AtomicUsize::new(0);
    std::thread::scope(|s| {
        for _ in 0..o.jobs.max(1) {
            s.spawn(|| {
                loop {
                    let k = next.fetch_add(1, Ordering::Relaxed);
                    let Some(m) = models.get(k) else { break };
                    let r = run_one(&exe, m, &work, k, &o);
                    let (_, v) = verdict(&r);
                    let d = done.fetch_add(1, Ordering::Relaxed) + 1;
                    let rel = m.strip_prefix(&o.root).unwrap_or(m).display().to_string();
                    println!("[{d:>3}/{}] {:>6.1} s  {v:<28} {rel}", models.len(), r["secs"].as_f64().unwrap_or(0.0));
                    results.lock().expect("poisoned")[k] = Some(r);
                }
            });
        }
    });
    let wall = t0.elapsed().as_secs_f64();
    let results: Vec<Value> = results.into_inner().expect("poisoned").into_iter().map(|r| r.unwrap_or(Value::Null)).collect();

    // Records keyed by path relative to the root, for the JSON and the comparison.
    let rel = |m: &Path| m.strip_prefix(&o.root).unwrap_or(m).to_string_lossy().replace('\\', "/");
    let mut entries: Vec<(String, Value)> = models
        .iter()
        .zip(&results)
        .map(|(m, r)| {
            let mut r = r.clone();
            let (_, v) = verdict(&r);
            r["verdict"] = json!(v);
            if let Some(obj) = r.as_object_mut() {
                obj.remove("file");
                obj.remove("secs");
                // Timings vary run to run; keep them out of the committed JSON.
                obj.remove("ms");
                // The final coordinates are for comparing two runs (`target/test-pass/<n>.json`).
                obj.remove("q");
                for k in ["at", "at_off", "still_pins"] {
                    obj.remove(k);
                }
                // (The table itself is long; its counts and fingerprint stay.)
                obj.remove("inferred");
            }
            (rel(m), r)
        })
        .collect();
    entries.sort_by(|a, b| a.0.cmp(&b.0));

    // Improved / regressed against the previous run (by verdict order). A filtered run writes
    // next to its work files, so it never replaces the committed reports.
    let name = if o.dynamics { "test-pass-dynamics" } else { "test-pass" };
    let (json_out, md_out) = if o.filter.is_some() {
        (work.join(format!("{name}.json")), work.join(format!("{name}.md")))
    } else {
        (root.join(format!("bench/{name}.json")), root.join(format!("docs/{name}.md")))
    };
    let baseline = o.against.clone().unwrap_or_else(|| json_out.clone());
    if o.against.is_some() && !baseline.is_file() {
        return Err(format!("--against: no run at {}", baseline.display()));
    }
    let previous: BTreeMap<String, String> = std::fs::read_to_string(&baseline)
        .ok()
        .and_then(|t| serde_json::from_str::<BTreeMap<String, Value>>(&t).ok())
        .map(|m| m.into_iter().map(|(k, v)| (k, v["verdict"].as_str().unwrap_or_default().to_string())).collect())
        .unwrap_or_default();
    let rank_of = |label: &str| match label.split(" (").next().unwrap_or_default() {
        "crashed" => 0,
        "timed out" => 1,
        "failed" => 2,
        "solver failure" => 3,
        "blocked" => 4,
        "no drive" => 5,
        "runs with gaps" => 6,
        _ => 7,
    };
    let mut improved = Vec::new();
    let mut regressed = Vec::new();
    for (k, r) in &entries {
        let now = r["verdict"].as_str().unwrap_or_default();
        if let Some(before) = previous.get(k)
            && before != now
        {
            let line = format!("{k}: {before} → {now}");
            if rank_of(now) > rank_of(before) { improved.push(line) } else { regressed.push(line) }
        }
    }
    let map: BTreeMap<&String, &Value> = entries.iter().map(|(k, v)| (k, v)).collect();
    if let Some(dir) = json_out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    std::fs::write(&json_out, serde_json::to_string_pretty(&map).map_err(|e| e.to_string())? + "\n").map_err(|e| e.to_string())?;

    let md = markdown(&o, &entries, &results, &models, &improved, &regressed, wall)?;
    std::fs::write(&md_out, md).map_err(|e| e.to_string())?;
    println!("wall {wall:.0} s -> {}, {}", md_out.display(), json_out.display());
    if !previous.is_empty() {
        for l in improved.iter().take(30) {
            println!("  improved:  {l}");
        }
        for l in regressed.iter().take(30) {
            println!("  regressed: {l}");
        }
        let what = o.against.as_ref().map_or("the previous run".to_string(), |p| p.display().to_string());
        println!("against {what}: {} improved, {} REGRESSED", improved.len(), regressed.len());
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn markdown(
    o: &Options,
    entries: &[(String, Value)],
    results: &[Value],
    models: &[PathBuf],
    improved: &[String],
    regressed: &[String],
    wall: f64,
) -> Result<String, String> {
    let lib = open(&[])?;
    let store = data_store();
    let mut md = String::new();
    let _ = writeln!(md, "# {} test pass (generated)\n", if o.dynamics { "Real motors" } else { "Kinematic" });
    let _ = writeln!(
        md,
        "Generated by `cargo xtask test-pass` over `{}` ({} models, {:.0} s simulated each, {} at a time, {:.0} min wall). \
         Do not edit; rerun after a change and read the diff of `bench/{}.json`. Plan: \
         [`docs/plans/test-pass.md`](plans/test-pass.md).\n\n\
         {} *Auto drive*: no motor \
         drove anything, so the largest gear train that can turn was driven at 30 rpm.\n",
        o.root.file_name().unwrap_or_default().to_string_lossy(),
        models.len(),
        o.sim_time,
        o.jobs,
        wall / 60.0,
        if o.dynamics { "test-pass-dynamics" } else { "test-pass" },
        if o.dynamics {
            "*Real motors* (`--dynamics`, plan [p6-dynamics](plans/p6-dynamics.md)): motors are torque sources on a 9 V lab \
             supply, parts have mass (Low LOD meshes, solid ABS) and gravity, meshes and joints lose what `data/torque.ron` \
             says; there are no balls. *Stalls*: a powered motor stood still at the end. The Motors column gives each \
             motor's speed and current at the end."
        } else {
            "Kinematic only: motors turn at their no-load speed, nothing has weight, there are no balls."
        }
    );
    // Summary.
    let mut counts: BTreeMap<(u8, String), usize> = BTreeMap::new();
    for (_, r) in entries {
        let (rank, v) = verdict(r);
        let base = v.split(" (").next().unwrap_or_default().to_string();
        *counts.entry((rank, base)).or_default() += 1;
    }
    let _ = writeln!(md, "## Summary\n\n| Verdict | Models |\n|---|---|");
    for ((_, v), c) in &counts {
        let _ = writeln!(md, "| {v} | {c} |");
    }
    let autos = entries.iter().filter(|(_, r)| r["drive"] == "auto").count();
    let _ = writeln!(md, "\n{autos} models ran on auto drive.\n");
    if !improved.is_empty() || !regressed.is_empty() {
        let _ = writeln!(md, "## Since the previous run\n");
        for l in regressed {
            let _ = writeln!(md, "- regressed: {}", cell(l));
        }
        for l in improved {
            let _ = writeln!(md, "- improved: {}", cell(l));
        }
        let _ = writeln!(md);
    }

    // Ranked table.
    let mut ranked: Vec<(&String, &Value)> = entries.iter().map(|(k, v)| (k, v)).collect();
    ranked.sort_by(|a, b| verdict(a.1).0.cmp(&verdict(b.1).0).then(b.1["parts"].as_u64().cmp(&a.1["parts"].as_u64())).then(a.0.cmp(b.0)));
    let secs: BTreeMap<String, f64> = models
        .iter()
        .zip(results)
        .map(|(m, r)| (m.strip_prefix(&o.root).unwrap_or(m).to_string_lossy().replace('\\', "/"), r["secs"].as_f64().unwrap_or(0.0)))
        .collect();
    // One step's mean time (the JSON leaves timings out; plan `sim-engine.md`, SE1).
    let step_ms: BTreeMap<String, f64> = models
        .iter()
        .zip(results)
        .filter(|(_, r)| r["ms"]["steps"]["count"].as_u64().is_some_and(|n| n > 0))
        .map(|(m, r)| {
            (m.strip_prefix(&o.root).unwrap_or(m).to_string_lossy().replace('\\', "/"), r["ms"]["steps"]["mean"].as_f64().unwrap_or(0.0))
        })
        .collect();
    let _ = writeln!(
        md,
        "## Models, worst first\n\n| Model | Verdict | Parts | Data | Turning | Swing gears | Blocked by | Loose | Near misses | Missing | Time | ms/step |{}\n|---|---|---|---|---|---|---|---|---|---|---|---|{}",
        if o.dynamics { " Motors |" } else { "" },
        if o.dynamics { "---|" } else { "" }
    );
    for (k, r) in &ranked {
        let n = |f: &str| r[f].as_u64().map_or_else(|| "–".into(), |v| v.to_string());
        // Each motor's speed and current, with *Real motors*.
        let motors = r["dynamics"]["motors"].as_array().map(|ms| {
            ms.iter()
                .map(|m| {
                    let stall = if m["stalled"] == true { " stalled" } else { "" };
                    format!("{:.0} rpm {:.2} A{stall}", m["rpm"].as_f64().unwrap_or(0.0), m["amps"].as_f64().unwrap_or(0.0))
                })
                .collect::<Vec<_>>()
                .join("; ")
        });
        let motors = if o.dynamics { format!(" {} |", cell(&motors.unwrap_or_else(|| "–".into()))) } else { String::new() };
        let _ = writeln!(
            md,
            "| {} | {} | {} | {} | {} | {} | {} | {} | {} | {} | {:.1} s | {} |{motors}",
            cell(k),
            verdict(r).1,
            n("parts"),
            r["coverage"].as_f64().map_or_else(|| "–".into(), |c| format!("{c:.0}%")),
            n("turning"),
            n("swing_gears"),
            cell(&blocked_by(r)),
            n("loose_parts"),
            n("near_misses"),
            n("missing"),
            secs.get(*k).copied().unwrap_or(0.0),
            step_ms.get(*k).map_or_else(|| "–".into(), |v| format!("{v:.2}"))
        );
    }

    // Aggregates: loose parts, problems, missing parts.
    let mut loose: BTreeMap<String, (u64, BTreeSet<&String>)> = BTreeMap::new();
    let mut problems: BTreeMap<String, BTreeSet<&String>> = BTreeMap::new();
    let mut missing: BTreeMap<String, BTreeSet<&String>> = BTreeMap::new();
    for (k, r) in entries {
        if let Some(m) = r["loose_by_part"].as_object() {
            for (p, c) in m {
                let e = loose.entry(p.clone()).or_default();
                e.0 += c.as_u64().unwrap_or(0);
                e.1.insert(k);
            }
        }
        for p in r["problems"].as_array().into_iter().flatten() {
            problems.entry(p["title"].as_str().unwrap_or_default().to_string()).or_default().insert(k);
        }
        for m in r["missing_names"].as_array().into_iter().flatten() {
            missing.entry(m.as_str().unwrap_or_default().to_string()).or_default().insert(k);
        }
    }
    let mut loose: Vec<_> = loose.into_iter().collect();
    loose.sort_by(|a, b| b.1.1.len().cmp(&a.1.1.len()).then(b.1.0.cmp(&a.1.0)).then(a.0.cmp(&b.0)));
    let _ = writeln!(
        md,
        "\n## Parts most often loose (the data to-do list)\n\nLoose: in a group of up to 10 parts attached to nothing.\n\n| Part | Description | Models | Instances | Connector data |\n|---|---|---|---|---|"
    );
    for (p, (c, ms)) in loose.iter().take(50) {
        let name = kb_ldraw::PartName::new(&format!("{p}.dat"));
        let desc = lib.entry(&name).map(|e| e.description.to_string()).unwrap_or_default();
        let has = if store.resolve(&lib, &name).conns.is_empty() { "**none**" } else { "yes" };
        let _ = writeln!(md, "| `{p}` | {} | {} | {c} | {has} |", cell(&desc), ms.len());
    }
    let mut problems: Vec<_> = problems.into_iter().collect();
    problems.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then(a.0.cmp(&b.0)));
    let _ = writeln!(md, "\n## Most common problems\n\n| Problem | Models |\n|---|---|");
    for (t, ms) in problems.iter().take(30) {
        let _ = writeln!(md, "| {} | {} |", cell(t), ms.len());
    }
    let mut missing: Vec<_> = missing.into_iter().collect();
    missing.sort_by(|a, b| b.1.len().cmp(&a.1.len()).then(a.0.cmp(&b.0)));
    let _ = writeln!(md, "\n## Missing parts (not in the library)\n\n| File | Models |\n|---|---|");
    for (f, ms) in missing.iter().take(40) {
        let _ = writeln!(md, "| `{}` | {} |", cell(f), ms.len());
    }
    Ok(md)
}

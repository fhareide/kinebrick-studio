//! `notices [<out>]`: the licences of the crates the app is built from, as one text file for the
//! downloads (default `target/THIRD-PARTY-LICENSES.txt`). Reads `cargo metadata` and the licence
//! files in each crate's source, so it needs no network once the app has been built. Crates of
//! every platform are listed. A text several crates share is written once, above their names.

use crate::workspace_root;
use serde_json::Value;
use std::collections::{BTreeMap, HashMap, HashSet};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};
use std::process::Command;

/// Licence texts of the fonts egui brings along, in a folder of their own.
const FONT_CRATE: &str = "epaint_default_fonts";

pub fn notices(args: &[String]) -> Result<(), String> {
    let root = workspace_root();
    let out = args.first().map_or_else(|| root.join("target/THIRD-PARTY-LICENSES.txt"), PathBuf::from);
    let meta = Command::new("cargo")
        .args(["metadata", "--format-version", "1", "--locked"])
        .current_dir(&root)
        .output()
        .map_err(|e| format!("cargo metadata: {e}"))?;
    if !meta.status.success() {
        return Err(format!("cargo metadata failed: {}", String::from_utf8_lossy(&meta.stderr)));
    }
    let meta: Value = serde_json::from_slice(&meta.stdout).map_err(|e| e.to_string())?;
    let crates = shipped(&meta)?;
    // The text (as compared) → the text (as written) and the crates under it.
    let mut texts: BTreeMap<String, (String, Vec<String>)> = BTreeMap::new();
    let (mut bare, mut unlicensed) = (Vec::new(), Vec::new());
    for p in &crates {
        let name = format!("{} {}", str_of(p, "name"), str_of(p, "version"));
        let licence = str_of(p, "license");
        let dir = Path::new(str_of(p, "manifest_path")).parent().ok_or("a crate without a folder")?;
        let files = licence_files(dir, str_of(p, "name"))?;
        if files.is_empty() {
            if licence.is_empty() {
                unlicensed.push(name);
            } else {
                bare.push(format!("{name}: {licence}, {}", str_of(p, "repository")));
            }
            continue;
        }
        for f in files {
            let bytes = std::fs::read(&f).map_err(|e| format!("{}: {e}", f.display()))?;
            let text = String::from_utf8_lossy(&bytes).replace("\r\n", "\n").trim().to_string();
            let key = text.split_whitespace().collect::<Vec<_>>().join(" ");
            let under = &mut texts.entry(key).or_insert_with(|| (text, Vec::new())).1;
            if under.last() != Some(&name) {
                under.push(name.clone());
            }
        }
    }
    if !unlicensed.is_empty() {
        return Err(format!("no licence given by: {}", unlicensed.join(", ")));
    }
    let mut s = String::from(
        "Third-party licences\n\nKinebrick Studio is built from the Rust crates below. Where a crate offers a choice of \
         licences, any one of them may be used.\n\n",
    );
    let rule = "=".repeat(80);
    // The texts most crates share first.
    let mut texts: Vec<_> = texts.into_values().collect();
    texts.sort_by_key(|t| (std::cmp::Reverse(t.1.len()), t.1[0].clone()));
    for (text, under) in &texts {
        let _ = write!(s, "{rule}\n{}\n{rule}\n\n{text}\n\n", under.join(", "));
    }
    if !bare.is_empty() {
        let _ = write!(
            s,
            "{rule}\nCrates whose package has no licence file, with the licence each declares\n{rule}\n\n{}\n\n",
            bare.join("\n")
        );
        // The texts those declare; MIT's names the crates' own authors, whom the list above links to.
        for (what, text) in [
            ("MIT", include_str!("../../LICENSE-MIT").split_once("Permission is").map(|t| format!("Permission is{}", t.1))),
            ("Apache-2.0", Some(include_str!("../../LICENSE-APACHE").into())),
        ] {
            let _ = write!(s, "{what}:\n\n{}\n\n", text.ok_or("LICENSE-MIT has no permission notice")?.trim());
        }
        // No other licence may hide in the list: its text would be missing.
        let known = |l: &str| ["MIT", "Apache-2.0"].iter().any(|k| l.contains(k));
        let other: Vec<&String> = bare.iter().filter(|b| !known(b) && !b.contains("BSL-1.0")).collect();
        if !other.is_empty() {
            return Err(format!("no licence text for: {other:?}"));
        }
    }
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    std::fs::write(&out, &s).map_err(|e| format!("{}: {e}", out.display()))?;
    println!("{}: {} crates, {} texts, {} crates without a licence file", out.display(), crates.len(), texts.len(), bare.len());
    Ok(())
}

fn str_of<'a>(p: &'a Value, key: &str) -> &'a str {
    p[key].as_str().unwrap_or_default()
}

/// The registry crates linked into the app (no build scripts' or tests' own), by name.
fn shipped(meta: &Value) -> Result<Vec<&Value>, String> {
    let list = |v: &'_ Value| v.as_array().cloned().unwrap_or_default();
    let packages = meta["packages"].as_array().ok_or("cargo metadata has no packages")?;
    let by_id: HashMap<&str, &Value> = packages.iter().map(|p| (str_of(p, "id"), p)).collect();
    let nodes = list(&meta["resolve"]["nodes"]);
    let deps: HashMap<&str, &Value> = nodes.iter().map(|n| (str_of(n, "id"), &n["deps"])).collect();
    let app = packages.iter().find(|p| p["name"] == "kb_app").ok_or("no kb_app")?;
    let mut seen: HashSet<String> = HashSet::new();
    let mut todo = vec![str_of(app, "id").to_string()];
    while let Some(id) = todo.pop() {
        if !seen.insert(id.clone()) {
            continue;
        }
        for d in deps.get(id.as_str()).map(|d| list(d)).unwrap_or_default() {
            if list(&d["dep_kinds"]).iter().any(|k| k["kind"].is_null()) {
                todo.push(str_of(&d, "pkg").to_string());
            }
        }
    }
    let mut out: Vec<&Value> = seen.iter().filter_map(|id| by_id.get(id.as_str()).copied()).filter(|p| !p["source"].is_null()).collect();
    out.sort_by_key(|p| (str_of(p, "name"), str_of(p, "version")));
    Ok(out)
}

/// The licence and notice files of the crate in `dir`, sorted. A GPL text is left out: where a crate
/// has one it is one of a choice, and not the one used.
fn licence_files(dir: &Path, name: &str) -> Result<Vec<PathBuf>, String> {
    let mut out = Vec::new();
    let mut read = |dir: &Path, wanted: &dyn Fn(&str) -> bool| -> Result<(), String> {
        for e in std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?.flatten() {
            let file = e.file_name().to_string_lossy().to_lowercase();
            if e.path().is_file() && wanted(&file) {
                out.push(e.path());
            }
        }
        Ok(())
    };
    let starts = ["licen", "copying", "copyright", "notice", "unlicense"];
    read(dir, &|f| starts.iter().any(|s| f.starts_with(s)) && !f.contains("gpl"))?;
    if name == FONT_CRATE {
        read(&dir.join("fonts"), &|f| f.ends_with(".txt"))?;
    }
    out.sort();
    Ok(out)
}

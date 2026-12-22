//! LDCad's shadow library in `data/ldcad-shadow`, and our hand fixes given back to it.
//!
//! - `update-shadow`: fetches the library's current `main` from GitHub into `data/ldcad-shadow`
//!   (its `p/`, `parts/`, `LICENSE.md`, `README.md`, `CONTRIBUTING.md`), records the commit in
//!   `SOURCE.md`, and lists the files added, changed and removed. Run before a release, then
//!   `test-pass` to see what the new data changes.
//! - `shadow-giveback [--out <dir>] [--part <name>]... [--author <name>]`: for every hand fix
//!   (`data/parts`), the connectors LDCad's data lacks, written as LDCad files in a folder laid
//!   out like the library, with `CHANGES.md` (see `kb_partdata::giveback`). Default folder:
//!   `target/shadow-giveback`; default author: `git config user.name`.
//! - `shadow-missing [--out <file>]`: every library part LDCad's data says nothing about, with
//!   the shadows of its subparts and primitives counted (a shadow is a patch on the file it is
//!   named after, so most parts need none of their own). A CSV, the parts that most need data
//!   first: `anti-studs` (only anti-studs worked out from the bounds) and `automatic` (connectors
//!   worked out from the geometry), which the app warns about, `none` (nothing at all), `hand`
//!   (only our own data: a hand fix, or a chain or tread link in `data/flex.ron`). Default file:
//!   `bench/ldcad-shadow-missing.csv`.

use crate::{data_store, open, workspace_root};
use std::collections::BTreeMap;
use std::io::Read;
use std::path::{Path, PathBuf};

const REPO: &str = "RolandMelkert/LDCadShadowLibrary";

pub fn update_shadow(_args: &[String]) -> Result<(), String> {
    let get = |url: &str, accept: &str| -> Result<Vec<u8>, String> {
        let mut body = ureq::get(url)
            .header("User-Agent", "kinebrick-studio")
            .header("Accept", accept)
            .call()
            .map_err(|e| format!("{url}: {e}"))?
            .into_body();
        body.with_config().limit(128 * 1024 * 1024).read_to_vec().map_err(|e| format!("{url}: {e}"))
    };
    let sha = get(&format!("https://api.github.com/repos/{REPO}/commits/main"), "application/vnd.github.sha")?;
    let sha = String::from_utf8_lossy(&sha).trim().to_string();
    if sha.len() != 40 || !sha.chars().all(|c| c.is_ascii_hexdigit()) {
        return Err(format!("unexpected commit id from GitHub: {sha:?}"));
    }
    println!("{REPO} main is at {sha}");
    let bytes = get(&format!("https://codeload.github.com/{REPO}/zip/{sha}"), "application/zip")?;
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).map_err(|e| e.to_string())?;

    // Into a fresh folder, swapped in when complete.
    let target = workspace_root().join("data").join("ldcad-shadow");
    let part = target.with_extension("part");
    let _ = std::fs::remove_dir_all(&part);
    for i in 0..zip.len() {
        let mut f = zip.by_index(i).map_err(|e| e.to_string())?;
        if f.is_dir() {
            continue;
        }
        // Entries are `LDCadShadowLibrary-<sha>/<path>`.
        let name = f.name().map_err(|e| e.to_string())?.to_string();
        let Some((_, rel)) = name.split_once('/') else { continue };
        let keep = rel.starts_with("p/")
            || rel.starts_with("parts/")
            || ["LICENSE.md", "README.md", "CONTRIBUTING.md"].iter().any(|k| rel.eq_ignore_ascii_case(k));
        if !keep || rel.contains("..") {
            continue;
        }
        let out = part.join(rel);
        if let Some(d) = out.parent() {
            std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
        }
        let mut data = Vec::new();
        f.read_to_end(&mut data).map_err(|e| e.to_string())?;
        std::fs::write(&out, data).map_err(|e| format!("{}: {e}", out.display()))?;
    }
    let date = kb_partdata::giveback::today();
    let source = format!(
        "# LDCad Shadow Library (copy)\n\n\
         A copy of <https://github.com/{REPO}> (`p/`, `parts/` and its licence), CC BY-SA 4.0 (see `LICENSE.md`). \
         It keeps its own licence: it is not covered by the CC BY 4.0 licence of the rest of `data/`.\n\n\
         - Commit: [`{sha}`](https://github.com/{REPO}/tree/{sha})\n\
         - Fetched: {date}\n\n\
         Refresh with `cargo xtask update-shadow`; do not edit these files. Fixes go in `data/parts`, and \
         `cargo xtask shadow-giveback` writes the ones worth sending back.\n"
    );
    std::fs::write(part.join("SOURCE.md"), source).map_err(|e| e.to_string())?;

    let old = digests(&target);
    let new = digests(&part);
    let added: Vec<_> = new.keys().filter(|k| !old.contains_key(*k)).collect();
    let removed: Vec<_> = old.keys().filter(|k| !new.contains_key(*k)).collect();
    let changed: Vec<_> =
        new.iter().filter(|(k, v)| old.get(*k).is_some_and(|o| o != *v) && k.as_str() != "SOURCE.md").map(|(k, _)| k).collect();
    let _ = std::fs::remove_dir_all(&target);
    std::fs::rename(&part, &target).map_err(|e| format!("{}: {e}", target.display()))?;
    println!("{} files: {} added, {} changed, {} removed", new.len(), added.len(), changed.len(), removed.len());
    for (what, list) in [("added", &added), ("changed", &changed), ("removed", &removed)] {
        for p in list.iter().take(40) {
            println!("  {what}: {p}");
        }
        if list.len() > 40 {
            println!("  … and {} more {what}", list.len() - 40);
        }
    }
    Ok(())
}

/// Every file under `dir` (relative path, with `/`) and a hash of its bytes.
fn digests(dir: &Path) -> BTreeMap<String, u64> {
    use std::hash::{Hash, Hasher};
    let mut out = BTreeMap::new();
    let mut stack = vec![dir.to_path_buf()];
    while let Some(d) = stack.pop() {
        let Ok(rd) = std::fs::read_dir(&d) else { continue };
        for e in rd.flatten() {
            let p = e.path();
            if p.is_dir() {
                stack.push(p);
            } else if let Ok(b) = std::fs::read(&p) {
                let mut h = std::collections::hash_map::DefaultHasher::new();
                b.hash(&mut h);
                out.insert(p.strip_prefix(dir).unwrap_or(&p).to_string_lossy().replace('\\', "/"), h.finish());
            }
        }
    }
    out
}

pub fn shadow_giveback(args: &[String]) -> Result<(), String> {
    let mut out = workspace_root().join("target").join("shadow-giveback");
    let mut parts = Vec::new();
    let mut author = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        let mut val = |n: &str| it.next().cloned().ok_or(format!("{n} needs a value"));
        match a.as_str() {
            "--out" => out = PathBuf::from(val("--out")?),
            "--part" => {
                let p = val("--part")?;
                parts.push(if p.to_ascii_lowercase().ends_with(".dat") { p } else { format!("{p}.dat") });
            }
            "--author" => author = Some(val("--author")?),
            other => return Err(format!("unknown option {other}")),
        }
    }
    let author = author.or_else(git_user).unwrap_or_else(|| "Kinebrick Studio".into());
    let lib = open(&[])?;
    let store = data_store();
    if store.ldcad().is_none() {
        return Err("no LDCad shadow library in data/ldcad-shadow: run `cargo xtask update-shadow` first".into());
    }
    let names: Vec<kb_ldraw::PartName> =
        if parts.is_empty() { store.hand_fixes() } else { parts.iter().map(|p| kb_ldraw::PartName::new(p)).collect() };
    let date = kb_partdata::giveback::today();
    let items: Vec<_> = names.iter().filter_map(|n| kb_partdata::giveback::give_back_part(&store, &lib, n, &author, &date)).collect();
    let files = items.iter().filter(|g| g.file.is_some()).count();
    let review = items.iter().filter(|g| g.file.is_none()).count();
    println!("{} hand fixes: {files} with connectors to give back, {review} only with LDCad connectors we lack", names.len());
    for g in &items {
        println!(
            "  {:<14} +{} {}  {}",
            g.name.as_str(),
            g.added.len(),
            if g.ldcad_only.is_empty() { String::new() } else { format!("(LDCad has {} we lack)", g.ldcad_only.len()) },
            g.description
        );
    }
    let _ = std::fs::remove_dir_all(&out);
    let written = kb_partdata::giveback::write(&out, &items)?;
    println!("{} files in {}", written.len(), out.display());
    Ok(())
}

fn git_user() -> Option<String> {
    let o = std::process::Command::new("git").args(["config", "user.name"]).output().ok()?;
    let s = String::from_utf8_lossy(&o.stdout).trim().to_string();
    (!s.is_empty()).then_some(s)
}

/// `shadow-compare <model>...`: the parts of these models that use LDCad's connectors, with ours
/// and LDCad's counted by kind where they differ (what a shadow update or the precedence changes).
pub fn shadow_compare(args: &[String]) -> Result<(), String> {
    use kb_partdata::{ConnKind, ResolvedPart, schema::Gender, schema::SecKind};
    let lib = open(&[])?;
    let store = data_store();
    let kinds = |r: &ResolvedPart| {
        let mut m: BTreeMap<&'static str, usize> = BTreeMap::new();
        for c in &r.conns {
            let k = match &c.kind {
                ConnKind::Stud { .. } => "stud",
                ConnKind::Ball { gender: Gender::Male, .. } => "ball",
                ConnKind::Ball { .. } => "socket",
                ConnKind::Cyl { gender, sections, .. } => {
                    let axle = sections.iter().any(|s| s.kind == SecKind::Axle);
                    match (gender, axle) {
                        (Gender::Male, true) => "axle",
                        (Gender::Male, false) => "pin/bar",
                        (Gender::Female, true) => "axle hole",
                        (Gender::Female, false) => "hole",
                    }
                }
            };
            *m.entry(k).or_default() += 1;
        }
        m.iter().map(|(k, n)| format!("{n} {k}")).collect::<Vec<_>>().join(", ")
    };
    let mut models = Vec::new();
    let mut joints_of = None;
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--joints" => {
                let p = it.next().ok_or("--joints needs a part")?;
                joints_of = Some(kb_ldraw::PartName::new(&if p.ends_with(".dat") { p.clone() } else { format!("{p}.dat") }));
            }
            _ => models.push(a.clone()),
        }
    }
    for model in &models {
        let scene = crate::reports::load_scene_pub(&lib, &store, Path::new(model), false)?;
        if let Some(part) = &joints_of {
            print_joints(&lib, &store, &scene, part);
        }
        let mut names: BTreeMap<kb_ldraw::PartName, usize> = BTreeMap::new();
        for i in &scene.instances {
            if let kb_mesh::MeshKey::Library(n) = &i.mesh {
                *names.entry(n.clone()).or_default() += 1;
            }
        }
        println!("== {model}");
        for (n, count) in names {
            store.resolve(&lib, &n);
            if !store.is_from_ldcad(&n) {
                continue;
            }
            let ours = kinds(&store.resolve_with(&lib, &n, store.get(&n)));
            let theirs = kinds(&store.resolve(&lib, &n));
            if ours != theirs {
                let d = lib.entry(&n).map_or(String::new(), |e| e.description.to_string());
                println!("  {:<14} ×{count:<3} {d}\n      ours:  {ours}\n      LDCad: {theirs}", n.as_str());
            }
        }
    }
    Ok(())
}

/// `shadow-missing`: see the module comment.
pub fn shadow_missing(args: &[String]) -> Result<(), String> {
    use kb_ldraw::FileKind;
    let lib = open(&[])?;
    let store = data_store();
    if store.ldcad().is_none() {
        return Err("no LDCad data: data/ldcad-shadow is missing".into());
    }
    let out = crate::reports::out_path(args, "bench/ldcad-shadow-missing.csv");
    let uses = crate::reports::model_uses(&lib, &store)?;
    let cache = kb_mesh::MeshCache::new(Some(&workspace_root().join("cache")));
    let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
    let anti_studs = |n: &kb_ldraw::PartName, r: &kb_partdata::ResolvedPart| {
        cache.get(&lib, n, &settings).is_some_and(|m| {
            let bounds = (glam::DVec3::from(m.bounds_min.map(f64::from)), glam::DVec3::from(m.bounds_max.map(f64::from)));
            kb_editor::snap::has_anti_studs(r, bounds)
        })
    };
    let mut covered = 0;
    let mut rows = Vec::new();
    for e in lib.entries().iter().filter(|e| e.kind == FileKind::Part && e.moved_to.is_none()) {
        if store.ldcad_covers(&lib, &e.name) {
            covered += 1;
            continue;
        }
        let r = store.resolve(&lib, &e.name);
        let (rank, status) = match (store.is_automatic(&e.name), r.conns.is_empty()) {
            (true, _) => (1, "automatic"),
            (_, true) if store.is_bare(&e.name) && anti_studs(&e.name, &r) => (0, "anti-studs"),
            (_, true) => (2, "none"),
            _ => (3, "hand"),
        };
        let used = uses.get(&e.name).copied().unwrap_or(0);
        rows.push((rank, std::cmp::Reverse(used), e.name.as_str().to_string(), status, r.conns.len(), e.description.to_string()));
    }
    rows.sort();
    let mut csv = String::from("part,status,connectors,uses_in_bench_models,description\n");
    let mut counts: BTreeMap<&str, (usize, usize)> = BTreeMap::new();
    for (_, std::cmp::Reverse(used), name, status, conns, description) in &rows {
        csv.push_str(&format!("{name},{status},{conns},{used},\"{}\"\n", description.replace('"', "\"\"")));
        let c = counts.entry(status).or_default();
        c.0 += 1;
        c.1 += usize::from(*used > 0);
    }
    std::fs::write(&out, csv).map_err(|e| format!("{}: {e}", out.display()))?;
    println!("LDCad's data covers {covered} parts, with subparts and primitives; it says nothing about {}:", rows.len());
    for (status, (n, used)) in counts {
        println!("  {status:<10} {n:>6}  ({used} used in the bench models)");
    }
    println!("{}", out.display());
    Ok(())
}

/// `shadow-compare --joints <part>`: every joint of the part's instances in the model, with the
/// other part and where it is (to see what a changed connector now joins).
fn print_joints(lib: &kb_ldraw::Library, store: &kb_partdata::PartDataStore, scene: &kb_mesh::Scene, part: &kb_ldraw::PartName) {
    let cache = kb_mesh::MeshCache::new(Some(&workspace_root().join("cache")));
    let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
    let mut names = Vec::new();
    let parts: Vec<kb_connect::PartInst> = scene
        .instances
        .iter()
        .filter_map(|i| match &i.mesh {
            kb_mesh::MeshKey::Library(n) => {
                let b = cache
                    .get(lib, n, &settings)
                    .map(|m| (glam::DVec3::from(m.bounds_min.map(f64::from)), glam::DVec3::from(m.bounds_max.map(f64::from))));
                names.push((n.clone(), i.xform.translation));
                Some(kb_connect::PartInst { xform: i.xform, data: store.resolve(lib, n), bounds: b })
            }
            kb_mesh::MeshKey::Doc { .. } => None,
        })
        .collect();
    let g = kb_connect::build(&parts);
    for j in &g.joints {
        let (a, b) = (j.a as usize, j.b as usize);
        for (me, other) in [(a, b), (b, a)] {
            if names[me].0 == *part {
                let (n, p) = &names[other];
                let q = names[me].1;
                println!(
                    "  {} at ({:.0}, {:.0}, {:.0}) — {:?} — {} at ({:.0}, {:.0}, {:.0})",
                    part.as_str(),
                    q.x,
                    q.y,
                    q.z,
                    j.kind,
                    n.as_str(),
                    p.x,
                    p.y,
                    p.z
                );
            }
        }
    }
}

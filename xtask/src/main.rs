//! Project automation: `cargo xtask <command>`.
//!
//! - `library-check [--root <dir|zip>]... [--rebuild]`: parse every library file, verify the
//!   byte-identical round-trip, and report diagnostics and timings (P0 acceptance).
//! - `index-bench [--root ...]`: cold vs warm index open time.
//! - `search <text> [--root ...]`: try the part-bin search.
//! - `data-report`, `floating`: generated docs on part data and floating parts (see [`reports`]).
//! - `loose <part>`: why a part floats: its neighbours and nearest connectors (see [`loose`]).
//! - `tyres`: which part each tyre in the benchmark models sits on (see [`tyres`]).
//! - `conveyors`: the chain and tread loops in the benchmark models (see [`conveyors`]).
//! - `regress`: behaviour checks on specific models (`bench/regressions.ron`, see [`regress`]).
//! - `test-pass`: the kinematic test pass over a folder of models (see [`test_pass`]).
//! - `sim-bench`: where a simulation step's time goes on a few fixed models (see [`sim_bench`]).
//! - `update-shadow`, `shadow-giveback`: LDCad's shadow library in `data/ldcad-shadow`, and our
//!   hand fixes given back to it (see [`shadow`]).
//! - `notices`: the third-party licences the downloads carry (see [`notices`]).
//! - `playgrounds`: our developer File › Examples models, each a group of demos on one grid (see
//!   [`playgrounds`]).

mod conveyors;
mod icons;
mod loose;
mod notices;
mod playgrounds;
mod regress;
mod reports;
mod shadow;
mod sim_bench;
mod test_pass;
mod tyres;

use kb_ldraw::{DiagKind, Library, LibraryConfig, LibraryRoot, Query, RootKind, RootSource, discover, parse_document, write_document};
use rayon::prelude::*;
use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::time::Instant;

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(cmd) = args.first().map(String::as_str) else {
        eprintln!("usage: cargo xtask <library-check|index-bench|search> [--root <dir|zip>]... [--rebuild]");
        return ExitCode::from(2);
    };
    let rest = &args[1..];
    let result = match cmd {
        "library-check" => library_check(rest),
        "index-bench" => index_bench(rest),
        "search" => search(rest),
        "gen-stress" => gen_stress(rest),
        "bake-check" => bake_check(rest),
        "usage" => usage(rest),
        "bounds" => bounds(rest),
        "radial" => radial(rest),
        "conn-dump" => conn_dump(rest),
        "validate-data" => validate_data(rest),
        "coverage" => coverage(rest),
        "gen-gears" => gen_gears(rest),
        "conn-report" => conn_report(rest),
        "data-report" => reports::data_report(rest),
        "floating" => reports::floating(rest),
        "tyres" => tyres::tyres(rest),
        "loose" => loose::loose(rest),
        "conveyors" => conveyors::conveyors(rest),
        "regress" => regress::regress(rest),
        "test-pass" => test_pass::test_pass(rest),
        "sim-bench" => sim_bench::sim_bench(rest),
        "update-shadow" => shadow::update_shadow(rest),
        "shadow-giveback" => shadow::shadow_giveback(rest),
        "shadow-compare" => shadow::shadow_compare(rest),
        "shadow-missing" => shadow::shadow_missing(rest),
        "icons" => icons::icons(rest),
        "notices" => notices::notices(rest),
        "playgrounds" => playgrounds::playgrounds(rest),
        _ => Err(format!("unknown command `{cmd}`")),
    };
    match result {
        Ok(()) => ExitCode::SUCCESS,
        Err(e) => {
            eprintln!("error: {e}");
            ExitCode::FAILURE
        }
    }
}

fn workspace_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).parent().expect("xtask lives in the workspace").to_path_buf()
}

/// The folders in `KB_MODELS` (a path list, as `PATH` is): the author's models, which are not in the
/// repository.
fn model_dirs() -> Vec<PathBuf> {
    std::env::var_os("KB_MODELS").map(|v| std::env::split_paths(&v).filter(|p| !p.as_os_str().is_empty()).collect()).unwrap_or_default()
}

/// A model named in a list under `bench/`: `$KB_MODELS/…` is in the first of [`model_dirs`] that has
/// it (left as written where none does, so it is reported as missing), and any other relative path is
/// from the workspace root.
fn listed_model(path: &str) -> PathBuf {
    match path.strip_prefix("$KB_MODELS/") {
        Some(rest) => model_dirs().iter().map(|d| d.join(rest)).find(|p| p.exists()).unwrap_or_else(|| path.into()),
        None => workspace_root().join(path),
    }
}

fn config_from(args: &[String]) -> Result<LibraryConfig, String> {
    let mut roots = Vec::new();
    let mut it = args.iter();
    while let Some(a) = it.next() {
        if a == "--root" {
            let p = PathBuf::from(it.next().ok_or("--root needs a path")?);
            let source = if p.extension().is_some_and(|e| e.eq_ignore_ascii_case("zip")) { RootSource::Zip(p) } else { RootSource::Dir(p) };
            let kind = if roots.is_empty() { RootKind::Official } else { RootKind::Unofficial };
            roots.push(LibraryRoot { source, kind });
        }
    }
    if roots.is_empty() {
        let found = discover();
        if found.roots.is_empty() {
            return Err("no LDraw library found; pass --root <dir|complete.zip> or set LDRAWDIR".into());
        }
        return Ok(found);
    }
    Ok(LibraryConfig { roots })
}

fn open(args: &[String]) -> Result<Library, String> {
    let cfg = config_from(args)?;
    let cache = workspace_root().join("cache");
    if args.iter().any(|a| a == "--rebuild") {
        let _ = std::fs::remove_dir_all(&cache);
    }
    for r in &cfg.roots {
        println!("root: {:?} ({:?})", r.source, r.kind);
    }
    let lib = Library::open(cfg, Some(&cache)).map_err(|e| e.to_string())?;
    let s = lib.stats();
    println!(
        "index: {} entries in {:.0} ms ({}), {} colours, {} unreadable headers",
        s.entries,
        s.millis,
        if s.from_cache { "warm cache" } else { "cold build" },
        lib.colours().len(),
        s.unreadable
    );
    Ok(lib)
}

/// Per file: name, then (round-trip ok, diagnostic kinds) or a read error.
type FileCheck = (String, Result<(bool, Vec<DiagKind>), String>);

fn library_check(args: &[String]) -> Result<(), String> {
    let lib = open(args)?;
    let t0 = Instant::now();
    let bytes_total = AtomicUsize::new(0);
    let results: Vec<FileCheck> = lib
        .entries()
        .par_iter()
        .map(|e| {
            let r = lib.read(&e.name).map_err(|err| err.to_string()).map(|bytes| {
                bytes_total.fetch_add(bytes.len(), Ordering::Relaxed);
                let (doc, diags) = parse_document(&bytes);
                (write_document(&doc) == bytes, diags.into_iter().map(|d| d.kind).collect())
            });
            (e.name.to_string(), r)
        })
        .collect();
    let secs = t0.elapsed().as_secs_f64();

    let mut by_kind: BTreeMap<String, usize> = BTreeMap::new();
    let mut examples: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let (mut mismatches, mut read_errors) = (Vec::new(), Vec::new());
    for (name, r) in &results {
        match r {
            Ok((roundtrip_ok, kinds)) => {
                if !roundtrip_ok {
                    mismatches.push(name.clone());
                }
                for k in kinds {
                    let key = format!("{k:?}");
                    *by_kind.entry(key.clone()).or_default() += 1;
                    let ex = examples.entry(key).or_default();
                    if ex.len() < 5 && !ex.contains(name) {
                        ex.push(name.clone());
                    }
                }
            }
            Err(e) => read_errors.push(format!("{name}: {e}")),
        }
    }
    let mb = bytes_total.load(Ordering::Relaxed) as f64 / 1e6;
    println!("parsed {} files ({mb:.0} MB) in {secs:.2} s ({:.0} MB/s)", results.len(), mb / secs);
    if by_kind.is_empty() {
        println!("diagnostics: none");
    }
    for (k, n) in &by_kind {
        println!("diagnostics {k}: {n} (e.g. {})", examples[k].join(", "));
    }
    for e in read_errors.iter().take(10) {
        println!("read error: {e}");
    }
    if !mismatches.is_empty() {
        return Err(format!(
            "{} files did not round-trip byte-identically, e.g. {:?}",
            mismatches.len(),
            &mismatches[..mismatches.len().min(5)]
        ));
    }
    if !read_errors.is_empty() {
        return Err(format!("{} files could not be read", read_errors.len()));
    }
    println!("round-trip: all {} files byte-identical", results.len());
    Ok(())
}

fn index_bench(args: &[String]) -> Result<(), String> {
    let cfg = config_from(args)?;
    let tmp = std::env::temp_dir().join(format!("kb-index-bench-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&tmp);
    let cold = Library::open(cfg.clone(), Some(&tmp)).map_err(|e| e.to_string())?;
    let warm = Library::open(cfg, Some(&tmp)).map_err(|e| e.to_string())?;
    let _ = std::fs::remove_dir_all(&tmp);
    println!("entries: {}", cold.stats().entries);
    println!("cold: {:.0} ms (budget 3000 ms)", cold.stats().millis);
    println!("warm: {:.0} ms (budget 100 ms, from cache: {})", warm.stats().millis, warm.stats().from_cache);
    Ok(())
}

fn data_store() -> kb_partdata::PartDataStore {
    let store = kb_partdata::PartDataStore::load(&workspace_root().join("data"));
    for (p, e) in &store.errors {
        eprintln!("data error: {}: {e}", p.display());
    }
    store
}

fn fmt_conn(c: &kb_partdata::Conn) -> String {
    use kb_partdata::ConnKind;
    let v = |v: glam::DVec3| format!("({:.2}, {:.2}, {:.2})", v.x, v.y, v.z);
    match &c.kind {
        ConnKind::Cyl { gender, sections, caps, friction } => {
            let secs: Vec<String> = sections.iter().map(|s| format!("{:?} r{} x{:.2}", s.kind, s.radius, s.length)).collect();
            format!(
                "{:<28} {gender:?} cyl at {} axis {} [{}]{}{}",
                c.id,
                v(c.origin),
                v(c.axis),
                secs.join(", "),
                if *friction { " friction" } else { "" },
                if caps.0 || caps.1 { format!(" caps {caps:?}") } else { String::new() }
            )
        }
        ConnKind::Stud { height } => format!("{:<28} stud at {} axis {} h{height}", c.id, v(c.origin), v(c.axis)),
        ConnKind::Ball { gender, radius } => format!("{:<28} {gender:?} ball at {} r{radius}", c.id, v(c.origin)),
    }
}

/// `conn-dump <part>...`: resolved connectors and features.
fn conn_dump(args: &[String]) -> Result<(), String> {
    let lib = open(&[])?;
    let store = data_store();
    for n in args {
        let name = kb_ldraw::PartName::new(n);
        let r = store.resolve(&lib, &name);
        let d = lib.entry(&name).map(|e| e.description.to_string()).unwrap_or_default();
        println!("== {n}  {d}  ({} connectors, {} features, {} dropped)", r.conns.len(), r.features.len(), r.dropped);
        for c in &r.conns {
            println!("   {}", fmt_conn(c));
        }
        for f in &r.features {
            println!("   {f:?}");
        }
    }
    Ok(())
}

/// `validate-data`: checks every data file (S03 §6) and the flex families (`data/flex.ron`, against
/// the link parts' geometry). Fails on errors.
fn validate_data(args: &[String]) -> Result<(), String> {
    let lib = open(args)?;
    let store = data_store();
    let mut errors = store.errors.len();
    let mut warnings = 0;
    let mut names: Vec<_> = store.files().collect();
    names.sort_by(|a, b| a.0.cmp(b.0));
    for (name, d) in names {
        for i in kb_partdata::validate(name, d, Some(&lib)) {
            match i.severity {
                kb_partdata::Severity::Error => errors += 1,
                kb_partdata::Severity::Warning => warnings += 1,
            }
            println!("{:?} {}: {}", i.severity, i.part, i.message);
        }
    }
    // Flex families: the catalogue, its sprockets, and every link's pins against its geometry.
    match kb_partdata::flex::FlexCatalogue::load(&workspace_root().join("data")) {
        Ok(cat) => {
            let donors = kb_partdata::flex::check_donors(&cat, &workspace_root().join("data"));
            for p in kb_partdata::flex::check(&cat, &store).into_iter().chain(kb_partdata::flex::check_geometry(&cat, &lib)).chain(donors) {
                errors += 1;
                println!("Error flex.ron: {p}");
            }
            println!(
                "flex.ron: {} families, {} link parts, {} path parts",
                cat.families.len(),
                cat.families.iter().map(|f| f.links.len()).sum::<usize>(),
                cat.families.iter().filter_map(|f| f.path.as_ref()).map(|p| p.parts.len()).sum::<usize>()
            );
        }
        Err(e) => {
            errors += 1;
            println!("Error {e}");
        }
    }
    // Power units (S07 §2).
    match kb_partdata::power::PowerTable::load(&workspace_root().join("data")) {
        Ok(t) => {
            for p in kb_partdata::power::check(&t) {
                errors += 1;
                println!("Error power.ron: {p}");
            }
            println!("power.ron: {} units", t.units.len());
        }
        Err(e) => {
            errors += 1;
            println!("Error {e}");
        }
    }
    println!("{} data files, {errors} errors, {warnings} warnings", store.len());
    if errors > 0 { Err(format!("{errors} data errors")) } else { Ok(()) }
}

/// `coverage <model>...`: how many part instances have connector data, worst gaps first.
fn coverage(args: &[String]) -> Result<(), String> {
    use std::collections::HashMap;
    let lib = open(&[])?;
    let store = data_store();
    let mut uses: HashMap<kb_ldraw::PartName, usize> = HashMap::new();
    for m in args.iter().filter(|a| a.ends_with(".ldr") || a.ends_with(".mpd")) {
        let bytes = std::fs::read(m.as_str()).map_err(|e| e.to_string())?;
        let (doc, _) = parse_document(&bytes);
        let scene = kb_mesh::flatten_scene(&lib, std::sync::Arc::new(doc), Some(Path::new(m.as_str())));
        for i in &scene.instances {
            if let kb_mesh::MeshKey::Library(n) = &i.mesh {
                *uses.entry(n.clone()).or_default() += 1;
            }
        }
    }
    let (mut covered, mut total) = (0usize, 0usize);
    let mut gaps: Vec<(usize, String, String)> = Vec::new();
    for (n, c) in &uses {
        total += c;
        let r = store.resolve(&lib, n);
        if r.conns.is_empty() {
            gaps.push((*c, n.to_string(), lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default()));
        } else {
            covered += c;
        }
    }
    gaps.sort_by_key(|g| std::cmp::Reverse(g.0));
    println!("instances with connectors: {covered} / {total} ({:.1}%)", 100.0 * covered as f64 / total.max(1) as f64);
    println!("largest gaps:");
    for (c, n, d) in gaps.iter().take(40) {
        println!("{c:>6}  {n:<16} {d}");
    }
    Ok(())
}

/// `conn-report <model>`: builds the connectivity graph of a real model and summarises it.
fn conn_report(args: &[String]) -> Result<(), String> {
    use std::collections::HashMap;
    let lib = open(&[])?;
    let store = data_store();
    let cache = kb_mesh::MeshCache::new(Some(&workspace_root().join("cache")));
    for m in args.iter().filter(|a| a.ends_with(".ldr") || a.ends_with(".mpd")) {
        let bytes = std::fs::read(m.as_str()).map_err(|e| e.to_string())?;
        let (doc, _) = parse_document(&bytes);
        let scene = kb_mesh::flatten_scene(&lib, std::sync::Arc::new(doc), Some(Path::new(m.as_str())));
        let t0 = Instant::now();
        let settings = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
        let mut bounds: HashMap<kb_ldraw::PartName, Option<(glam::DVec3, glam::DVec3)>> = HashMap::new();
        let parts: Vec<kb_connect::PartInst> = scene
            .instances
            .iter()
            .filter_map(|i| match &i.mesh {
                kb_mesh::MeshKey::Library(n) => {
                    let b = *bounds.entry(n.clone()).or_insert_with(|| {
                        cache.get(&lib, n, &settings).map(|mesh| {
                            (glam::DVec3::from(mesh.bounds_min.map(f64::from)), glam::DVec3::from(mesh.bounds_max.map(f64::from)))
                        })
                    });
                    Some(kb_connect::PartInst { xform: i.xform, data: store.resolve(&lib, n), bounds: b })
                }
                kb_mesh::MeshKey::Doc { .. } => None,
            })
            .collect();
        let prep = t0.elapsed().as_secs_f64() * 1e3;
        let g = kb_connect::build(&parts);
        let s = g.stats;
        let rigid = g.joints.iter().filter(|j| j.kind == kb_connect::JointKind::Rigid).count();
        let mut sizes: Vec<usize> = g.clusters.iter().map(|c| c.parts.len()).collect();
        sizes.sort_unstable_by(|a, b| b.cmp(a));
        let singles = sizes.iter().filter(|&&n| n == 1).count();
        println!("== {m}");
        println!(
            "  {} parts, {} connectors, {} contacts, {} joints ({} rigid, {} revolute)",
            parts.len(),
            s.connectors,
            s.contacts,
            s.joints,
            rigid,
            s.joints - rigid
        );
        println!("  {} clusters: largest {:?}, {} single-part", g.clusters.len(), &sizes[..sizes.len().min(8)], singles);
        let bad = g.meshes.iter().filter(|m| m.phase_error.is_some_and(|e| e > 0.25)).count();
        println!(
            "  {} gear meshes ({} spur, {} bevel, {} worm; {} tooth-on-tooth)",
            g.meshes.len(),
            g.meshes.iter().filter(|m| m.kind == kb_connect::MeshKind::Spur).count(),
            g.meshes.iter().filter(|m| m.kind == kb_connect::MeshKind::Bevel).count(),
            g.meshes.iter().filter(|m| m.kind == kb_connect::MeshKind::Worm).count(),
            bad
        );
        println!("  prepare (resolve + bounds) {prep:.0} ms, build {:.0} ms", s.millis);
        if args.iter().any(|a| a == "--detail") {
            let lib_names: Vec<String> = scene
                .instances
                .iter()
                .filter_map(|i| match &i.mesh {
                    kb_mesh::MeshKey::Library(n) => Some(n.stem().to_string()),
                    _ => None,
                })
                .collect();
            for (ci, c) in g.clusters.iter().enumerate() {
                if c.parts.len() < 2 {
                    continue;
                }
                let names: Vec<&str> = c.parts.iter().map(|&p| lib_names[p as usize].as_str()).collect();
                println!("  body {ci}: {}", names.join(" "));
            }
            for j in &g.joints {
                let (ca, cb) = (g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]);
                if ca != cb && g.clusters[ca as usize].parts.len() > 1 && g.clusters[cb as usize].parts.len() > 1 {
                    println!("  joint {}({ca}) - {}({cb}): {:?}", lib_names[j.a as usize], lib_names[j.b as usize], j.kind);
                }
            }
            for j in &g.joints {
                let (ca, cb) = (g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]);
                let single = |c: u32| g.clusters[c as usize].parts.len() == 1;
                if ca != cb && (single(ca) || single(cb)) {
                    let (s, o) = if single(ca) { (j.a, j.b) } else { (j.b, j.a) };
                    let axis = match j.kind {
                        kb_connect::JointKind::Revolute { axis, .. } => format!(
                            "{:.0},{:.0},{:.0} dir {:.2},{:.2},{:.2}",
                            axis.point.x, axis.point.y, axis.point.z, axis.dir.x, axis.dir.y, axis.dir.z
                        ),
                        _ => "rigid".into(),
                    };
                    println!(
                        "  single {}#{s} - body {} ({}): {axis}",
                        lib_names[s as usize], g.cluster_of[o as usize], lib_names[o as usize]
                    );
                }
            }
        }
    }
    Ok(())
}

/// Generates `data/parts/<gear>.ron` for every Technic gear in the library from its
/// description (tooth count, kind) and baked geometry (axis, tooth-ring centre, face width,
/// tooth phase, thickness for the axle hole). Files whose provenance is `measured` are kept.
/// The tooth count is cross-checked against the geometry and mismatches are reported.
fn gen_gears(args: &[String]) -> Result<(), String> {
    use glam::DVec3;
    let lib = open(&[])?;
    let store = data_store();
    let dry = args.iter().any(|a| a == "--dry-run");
    let out_dir = workspace_root().join("data/parts");
    let mut written = 0;
    let mut flagged = Vec::new();
    let mut entries: Vec<_> = lib
        .entries()
        .iter()
        .filter(|e| {
            e.kind == kb_ldraw::FileKind::Part
                && (e.description.starts_with("Technic Gear") || e.description.starts_with("Technic Worm Gear"))
                && e.moved_to.is_none()
        })
        .collect();
    entries.sort_by(|a, b| a.name.cmp(&b.name));
    for e in entries {
        let d = e.description.as_str();
        let lower = d.to_lowercase();
        if [
            "rack",
            "gearbox",
            "differential",
            "turntable",
            "steering",
            "segment",
            "pawl",
            "shifter",
            "stepper",
            "half",
            "1/4",
            "hub",
            "with tooth",
        ]
        .iter()
        .any(|w| lower.contains(w))
        {
            continue;
        }
        // Gears with axle extensions or clutch bodies need hand-written data.
        if ["24014", "3590"].contains(&e.name.stem()) {
            continue;
        }
        let worm = lower.contains("worm");
        let teeth: Option<u32> =
            d.split_whitespace().collect::<Vec<_>>().windows(2).find(|w| w[1].starts_with("Tooth")).and_then(|w| w[0].parse().ok());
        let teeth = if worm { Some(1) } else { teeth };
        let Some(teeth) = teeth else { continue };
        if let Some(existing) = store.get(&e.name)
            && existing.provenance.as_deref() == Some("measured")
        {
            continue;
        }
        let Some(mesh) = kb_mesh::bake(&lib, &e.name, &kb_mesh::BakeSettings::default()) else { continue };
        let pts: Vec<DVec3> = mesh.vertices.iter().map(|v| DVec3::from(v.pos.map(f64::from))).collect();
        if pts.is_empty() {
            continue;
        }
        let lo = DVec3::from(mesh.bounds_min.map(f64::from));
        let hi = DVec3::from(mesh.bounds_max.map(f64::from));
        let ext = hi - lo;
        let centre = (lo + hi) * 0.5;
        let axes = [DVec3::X, DVec3::Y, DVec3::Z];
        let ei = [ext.x, ext.y, ext.z];
        // Tooth-pattern score around a candidate axis: how strongly the outermost vertices repeat
        // with period 360°/teeth.
        let pattern = |axis: DVec3, t: u32| -> (f64, f64, f64, Vec<DVec3>) {
            let ref_dir = if axis == DVec3::X {
                DVec3::Y
            } else if axis == DVec3::Y {
                DVec3::Z
            } else {
                DVec3::X
            };
            let other = axis.cross(ref_dir);
            let radial = |p: DVec3| (p - centre).reject_from(axis);
            let r_tip = pts.iter().map(|&p| radial(p).length()).fold(0.0, f64::max);
            let tips: Vec<DVec3> = pts.iter().copied().filter(|&p| radial(p).length() > r_tip - 0.6).collect();
            let (s, c) = tips.iter().fold((0.0, 0.0), |(s, c), &p| {
                let r = radial(p);
                let a = r.dot(other).atan2(r.dot(ref_dir)) * f64::from(t);
                (s + a.sin(), c + a.cos())
            });
            ((s * s + c * c).sqrt() / tips.len().max(1) as f64, s.atan2(c) / f64::from(t), r_tip, tips)
        };
        let ai = if worm {
            (0..3).max_by(|&a, &b| ei[a].total_cmp(&ei[b])).unwrap_or(2)
        } else {
            // A gear is round about its axis: the two perpendicular extents match. Tooth-pattern
            // score breaks ties (and rejects round non-gear shapes).
            let roundness = |a: usize| {
                let (b, c) = (ei[(a + 1) % 3], ei[(a + 2) % 3]);
                (b - c).abs() / b.max(c).max(1e-6)
            };
            (0..3)
                .min_by(|&a, &b| {
                    (roundness(a) - pattern(axes[a], teeth).0 * 0.01).total_cmp(&(roundness(b) - pattern(axes[b], teeth).0 * 0.01))
                })
                .unwrap_or(2)
        };
        let axis = axes[ai];
        let ref_dir = if axis == DVec3::X {
            DVec3::Y
        } else if axis == DVec3::Y {
            DVec3::Z
        } else {
            DVec3::X
        };
        let (r_score, phase, r_tip, tips) = pattern(axis, teeth);
        let kind = if lower.contains("double bevel") {
            "DoubleBevel"
        } else if lower.contains("bevel") {
            "Bevel"
        } else if lower.contains("crown") {
            "Crown"
        } else {
            "Spur"
        };
        let thickness = ei[ai];
        let along = |p: DVec3| (p - centre).dot(axis);
        let hub = format!(
            "        (
            id: \"axlehole\",
            pos: ({}),
            axis: ({}),
            shape: Cyl(gender: Female, sections: [(kind: Axle, radius: 6, length: {})]),
        ),
",
            fmt3(centre - axis * thickness * 0.5),
            fmt3(axis),
            kb_ldraw::fmt_num(thickness)
        );
        let body = if worm {
            let pitch_radius = r_tip - 2.5;
            format!(
                "    connectors: [
{hub}    ],
    features: [
        Worm((
            id: \"worm\",
            starts: 1,
            center: ({}),
            axis: ({}),
            pitch_radius: {},
            length: {},
        )),
    ],
",
                fmt3(centre),
                fmt3(axis),
                kb_ldraw::fmt_num(pitch_radius),
                kb_ldraw::fmt_num(thickness)
            )
        } else {
            if r_score < 0.45 && kind != "Bevel" {
                flagged.push(format!("{} {d}: weak {teeth}-tooth pattern (score {r_score:.2})", e.name));
            }
            let (amin, amax) = tips.iter().fold((f64::MAX, f64::MIN), |(lo, hi), &p| (lo.min(along(p)), hi.max(along(p))));
            let ring_centre = centre + axis * (amin + amax) * 0.5;
            let pitch_radius = if kind == "Spur" || kind == "DoubleBevel" { 1.25 * f64::from(teeth) } else { r_tip - 2.4 };
            format!(
                "    connectors: [
{hub}    ],
    features: [
        Gear((
            id: \"gear\",
            teeth: {teeth},
            kind: {kind},
            center: ({}),
            axis: ({}),
            pitch_radius: {},
            face_width: {},
            tooth_phase_deg: {},
            ref_dir: Some(({})),
        )),
    ],
",
                fmt3(ring_centre),
                fmt3(axis),
                kb_ldraw::fmt_num(pitch_radius),
                kb_ldraw::fmt_num((amax - amin).max(1.0)),
                kb_ldraw::fmt_num(phase.to_degrees()),
                fmt3(ref_dir)
            )
        };
        let text = format!(
            "// {d}
// Generated by `cargo xtask gen-gears` from the part description and geometry.
// Edit freely; set provenance to \"measured\" to stop regeneration.
(
    schema: 1,
    provenance: Some(\"from-geometry\"),
{body})
"
        );
        if dry {
            println!("{text}");
        } else {
            let path = out_dir.join(format!("{}.ron", e.name.stem()));
            std::fs::create_dir_all(&out_dir).map_err(|e| e.to_string())?;
            std::fs::write(&path, text).map_err(|e| e.to_string())?;
        }
        written += 1;
    }
    println!("{written} gear files {}", if dry { "(dry run)" } else { "written" });
    for f in &flagged {
        println!("CHECK {f}");
    }
    Ok(())
}

fn fmt3(v: glam::DVec3) -> String {
    format!("{}, {}, {}", kb_ldraw::fmt_num(v.x), kb_ldraw::fmt_num(v.y), kb_ldraw::fmt_num(v.z))
}

/// Prints baked bounds of parts/primitives: `bounds <name>...`
fn bounds(args: &[String]) -> Result<(), String> {
    let lib = open(&[])?;
    for n in args {
        let name = kb_ldraw::PartName::new(n);
        match kb_mesh::bake(&lib, &name, &kb_mesh::BakeSettings::default()) {
            Some(m) => {
                let d = lib.entry(&name).map(|e| e.description.to_string()).unwrap_or_default();
                println!("{n:<14} min {:?} max {:?} tris {}  {d}", m.bounds_min, m.bounds_max, m.triangle_count());
            }
            None => println!("{n:<14} not found"),
        }
    }
    Ok(())
}

/// Teeth on a round part, for writing gear data by hand: `radial <part> <axis x|y|z> [from_r]`.
/// Of the vertices at least `from_r` out from the axis (default: 90 % of the farthest), the
/// farthest radius, their range along the axis, and how many separate angular bumps they make.
fn radial(args: &[String]) -> Result<(), String> {
    use glam::DVec3;
    let lib = open(&[])?;
    let name = kb_ldraw::PartName::new(args.first().ok_or("radial <part> <axis> [from_r]")?);
    let axis = match args.get(1).map(String::as_str) {
        Some("x") => DVec3::X,
        Some("z") => DVec3::Z,
        _ => DVec3::Y,
    };
    let m = kb_mesh::bake(&lib, &name, &kb_mesh::BakeSettings::default()).ok_or("not found")?;
    let pts: Vec<DVec3> = m.vertices.iter().map(|v| DVec3::from(v.pos.map(f64::from))).collect();
    let rad = |p: DVec3| (p - axis * p.dot(axis)).length();
    let far = pts.iter().map(|&p| rad(p)).fold(0.0, f64::max);
    let from: f64 = args.get(2).and_then(|v| v.parse().ok()).unwrap_or(far * 0.9);
    let pts_all = pts.clone();
    let out: Vec<DVec3> = pts.into_iter().filter(|&p| rad(p) >= from).collect();
    let (lo, hi) = out.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), p| (a.min(p.dot(axis)), b.max(p.dot(axis))));
    let (u, v) = axis.any_orthonormal_pair();
    let mut bins = [false; 720];
    for p in &out {
        let a = p.dot(v).atan2(p.dot(u)).rem_euclid(std::f64::consts::TAU);
        bins[((a / std::f64::consts::TAU * 720.0) as usize).min(719)] = true;
    }
    let bumps = (0..720).filter(|&i| bins[i] && !bins[(i + 719) % 720]).count();
    // The middle of the tips nearest the reference direction (+Z, or +X about Z): 0° when a
    // tooth points that way.
    let refd = if axis == DVec3::Z { DVec3::X } else { DVec3::Z };
    let side = axis.cross(refd);
    let near: Vec<f64> =
        out.iter().map(|p| p.dot(side).atan2(p.dot(refd)).to_degrees()).filter(|a| a.abs() < 360.0 / bumps.max(1) as f64).collect();
    let mid = near.iter().sum::<f64>() / near.len().max(1) as f64;
    // The outline: the farthest radius in each 1° step round the axis; its least is the bottom of
    // the gaps between teeth.
    let mut outline = [0.0f64; 360];
    for p in &pts_all {
        let a = p.dot(v).atan2(p.dot(u)).rem_euclid(std::f64::consts::TAU);
        let i = ((a / std::f64::consts::TAU * 360.0) as usize).min(359);
        outline[i] = outline[i].max(rad(*p));
    }
    let valley = outline.iter().copied().filter(|&r| r > 0.0).fold(f64::INFINITY, f64::min);
    let valley_line = format!("  gaps between teeth reach in to radius {valley:.2}");
    println!(
        "{name}: farthest {far:.2}, {} vertices from r {from:.2}, along axis {lo:.2}..{hi:.2}, {bumps} bumps, tips near the reference at {mid:.2}°",
        out.len()
    );
    println!("{valley_line}");
    if std::env::var_os("KB_OUTLINE").is_some() {
        let o: Vec<String> = outline.iter().step_by(5).map(|r| format!("{r:.0}")).collect();
        println!("  outline every 5°: {}", o.join(" "));
    }
    Ok(())
}

/// Part usage across models, plus which primitives those parts are built from (to prioritise
/// metadata authoring). `usage <model>... [--top N]`
fn usage(args: &[String]) -> Result<(), String> {
    use std::collections::{HashMap, HashSet};
    let top: usize = args.iter().position(|a| a == "--top").and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok()).unwrap_or(60);
    let models: Vec<&String> = args.iter().filter(|a| a.ends_with(".ldr") || a.ends_with(".mpd")).collect();
    let lib = open(&[])?;
    let mut parts: HashMap<String, usize> = HashMap::new();
    for m in &models {
        let bytes = std::fs::read(m.as_str()).map_err(|e| e.to_string())?;
        let (doc, _) = parse_document(&bytes);
        let scene = kb_mesh::flatten_scene(&lib, std::sync::Arc::new(doc), Some(Path::new(m.as_str())));
        for i in &scene.instances {
            if let kb_mesh::MeshKey::Library(n) = &i.mesh {
                *parts.entry(n.to_string()).or_default() += 1;
            }
        }
    }
    let mut sorted: Vec<_> = parts.iter().collect();
    sorted.sort_by(|a, b| b.1.cmp(a.1));
    println!("{} distinct parts, {} instances", sorted.len(), parts.values().sum::<usize>());
    for (n, c) in sorted.iter().take(top) {
        let d = lib.entry(&kb_ldraw::PartName::new(n)).map(|e| e.description.to_string()).unwrap_or_default();
        println!("{c:>6}  {n:<16} {d}");
    }
    // Primitives reachable from each used part (counted once per part, weighted by instances).
    let mut prim: HashMap<String, (usize, usize)> = HashMap::new();
    for (n, c) in &sorted {
        let mut seen = HashSet::new();
        let mut stack = vec![kb_ldraw::PartName::new(n)];
        while let Some(p) = stack.pop() {
            let Ok(doc) = lib.load(&p) else { continue };
            for f in &doc.files {
                for (_, _, r) in f.refs() {
                    if seen.insert(r.clone()) {
                        stack.push(r.clone());
                    }
                }
            }
        }
        for r in seen {
            if lib.entry(&r).is_some_and(|e| e.kind == kb_ldraw::FileKind::Primitive) {
                let e = prim.entry(r.to_string()).or_default();
                e.0 += 1;
                e.1 += **c;
            }
        }
    }
    let mut ps: Vec<_> = prim.into_iter().collect();
    ps.sort_by_key(|p| std::cmp::Reverse(p.1.1));
    println!("\nprimitives by instance-weighted use (parts using it, instances):");
    for (n, (pc, ic)) in ps.iter().take(top) {
        let d = lib.entry(&kb_ldraw::PartName::new(n)).map(|e| e.description.to_string()).unwrap_or_default();
        println!("{ic:>7} {pc:>5}  {n:<18} {d}");
    }
    Ok(())
}

/// Bakes every library part at every LOD (no disk cache) and reports timing and anomalies (S02).
fn bake_check(args: &[String]) -> Result<(), String> {
    use kb_mesh::{BakeSettings, Lod, bake};
    let lib = open(args)?;
    // Single-thread timing on a few typical Technic parts (warm parse cache).
    for name in ["3648b.dat", "32278.dat", "2780.dat", "3001.dat", "32526.dat"] {
        let name = kb_ldraw::PartName::new(name);
        let s = BakeSettings::default();
        let _ = bake(&lib, &name, &s);
        let t0 = Instant::now();
        let n = 20;
        let mut tris = 0;
        for _ in 0..n {
            tris = bake(&lib, &name, &s).map_or(0, |m| m.triangle_count());
        }
        println!("single-thread {name}: {:.2} ms ({tris} triangles)", t0.elapsed().as_secs_f64() * 1e3 / f64::from(n));
    }
    if args.iter().any(|a| a == "--quick") {
        return Ok(());
    }
    let limit = args.iter().position(|a| a == "--limit").and_then(|i| args.get(i + 1)).and_then(|v| v.parse().ok()).unwrap_or(usize::MAX);
    let parts: Vec<_> = lib.entries().iter().filter(|e| e.kind == kb_ldraw::FileKind::Part && e.moved_to.is_none()).take(limit).collect();
    let lods: &[Lod] = if args.iter().any(|a| a == "--normal-only") { &[Lod::Normal] } else { &[Lod::Normal, Lod::Low, Lod::High] };
    for &lod in lods {
        let s = BakeSettings { lod, ..Default::default() };
        let t0 = Instant::now();
        let results: Vec<_> = parts.par_iter().map(|e| (e.name.clone(), bake(&lib, &e.name, &s))).collect();
        let secs = t0.elapsed().as_secs_f64();
        let (mut tris, mut empty, mut with_missing, mut failed) = (0u64, Vec::new(), 0usize, Vec::new());
        for (name, m) in &results {
            match m {
                Some(m) => {
                    tris += m.triangle_count() as u64;
                    if m.triangle_count() == 0 && m.edges.is_empty() {
                        empty.push(name.to_string());
                    }
                    if !m.missing.is_empty() {
                        with_missing += 1;
                    }
                }
                None => failed.push(name.to_string()),
            }
        }
        println!(
            "{lod:?}: {} parts in {secs:.2} s ({:.2} ms/part on all cores), {:.1} M triangles total, avg {:.0}/part; {} empty, {} with missing subfiles, {} failed",
            results.len(),
            secs * 1e3 / results.len() as f64,
            tris as f64 / 1e6,
            tris as f64 / results.len() as f64,
            empty.len(),
            with_missing,
            failed.len()
        );
        if !empty.is_empty() {
            println!("  empty e.g. {:?}", &empty[..empty.len().min(5)]);
        }
        lib.clear_parsed();
    }
    Ok(())
}

/// Writes a deterministic grid of common Technic parts for renderer benchmarks (S11).
/// `gen-stress --parts 20000 --out tests/models/stress/stress20k.ldr`
fn gen_stress(args: &[String]) -> Result<(), String> {
    let mut parts = 20_000usize;
    let mut out = workspace_root().join("tests/models/stress/stress20k.ldr");
    let mut it = args.iter();
    while let Some(a) = it.next() {
        match a.as_str() {
            "--parts" => parts = it.next().ok_or("--parts needs a number")?.parse().map_err(|_| "bad --parts")?,
            "--out" => out = PathBuf::from(it.next().ok_or("--out needs a path")?),
            other => return Err(format!("unknown option {other}")),
        }
    }
    // Beams, liftarms, pins, axles, gears, connectors: the mix a GBC module is made of.
    const PARTS: &[&str] = &[
        "32278.dat",
        "32524.dat",
        "40490.dat",
        "41239.dat",
        "32525.dat",
        "64179.dat",
        "2780.dat",
        "6558.dat",
        "43093.dat",
        "3705.dat",
        "32062.dat",
        "3706.dat",
        "3648b.dat",
        "3647.dat",
        "94925.dat",
        "32270.dat",
        "3649.dat",
        "32054.dat",
        "32184.dat",
        "6536.dat",
        "32140.dat",
        "32526.dat",
        "60483.dat",
        "4519.dat",
    ];
    const COLOURS: &[u32] = &[0, 1, 4, 14, 15, 71, 72, 25, 2, 320];
    const ROTS: &[&str] = &["1 0 0 0 1 0 0 0 1", "0 0 1 0 1 0 -1 0 0", "1 0 0 0 0 -1 0 1 0", "0 -1 0 1 0 0 0 0 1"];
    let mut rng = 0x9E37_79B9_7F4A_7C15u64;
    let mut next = || {
        rng ^= rng << 13;
        rng ^= rng >> 7;
        rng ^= rng << 17;
        rng
    };
    let side = (parts as f64).cbrt().ceil() as usize;
    let mut s = format!(
        "0 Kinebrick Studio stress model ({parts} parts)\r\n0 Name: {}\r\n0 Author: generated by cargo xtask gen-stress\r\n",
        out.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default()
    );
    for i in 0..parts {
        let (x, y, z) = (i % side, (i / side) % side, i / (side * side));
        let r = next();
        let part = PARTS[(r % PARTS.len() as u64) as usize];
        let colour = COLOURS[((r >> 16) % COLOURS.len() as u64) as usize];
        let rot = ROTS[((r >> 32) % ROTS.len() as u64) as usize];
        s += &format!("1 {colour} {} {} {} {rot} {part}\r\n", x as i64 * 140, -(y as i64) * 60, z as i64 * 140);
    }
    if let Some(dir) = out.parent() {
        std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    }
    std::fs::write(&out, s).map_err(|e| e.to_string())?;
    println!("wrote {} ({parts} parts)", out.display());
    Ok(())
}

fn search(args: &[String]) -> Result<(), String> {
    let (text, rest): (Vec<&String>, Vec<&String>) = {
        let mut text = Vec::new();
        let mut rest = Vec::new();
        let mut it = args.iter();
        while let Some(a) = it.next() {
            if a == "--root" {
                rest.push(a);
                if let Some(v) = it.next() {
                    rest.push(v);
                }
            } else if a.starts_with("--") {
                rest.push(a);
            } else {
                text.push(a);
            }
        }
        (text, rest)
    };
    let rest: Vec<String> = rest.into_iter().cloned().collect();
    let lib = open(&rest)?;
    let q = text.iter().map(|s| s.as_str()).collect::<Vec<_>>().join(" ");
    let t0 = Instant::now();
    let hits = lib.search(&Query { limit: 20, ..Query::new(&q) });
    println!("{} hits for `{q}` in {:.1} ms", hits.len(), t0.elapsed().as_secs_f64() * 1e3);
    for e in hits {
        println!("  {:<16} {}", e.name.as_str(), e.description);
    }
    Ok(())
}

//! Generated reports on part data and the benchmark models.
//!
//! - `data-report [--out <file>]`: every part-data file (what could not be inferred from the
//!   LDraw geometry alone), grouped, with its provenance, note and benchmark use. Writes
//!   `docs/part-data.md`.
//! - `floating [<model>...] [--out <file>]`: parts that end up attached to nothing in each
//!   benchmark model, and which parts float most across them. Writes `docs/floating-parts.md`.
//!
//! Both read the model list from `bench/models.txt` unless models are given. The outputs are
//! committed, so `git diff` on them shows what a data or code change did.

use crate::{data_store, listed_model, open, workspace_root};
use glam::DVec3;
use kb_ldraw::{Library, PartName, parse_document};
use kb_mesh::{BakeSettings, MeshCache, MeshKey, Scene};
use kb_partdata::schema::{Feature, SecKind, Shape};
use kb_partdata::{PartData, PartDataStore};
use std::collections::{BTreeMap, HashMap};
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// Models from the command line, or else from `bench/models.txt`.
fn models(args: &[String]) -> Result<Vec<PathBuf>, String> {
    let given: Vec<PathBuf> =
        args.iter().filter(|a| a.ends_with(".ldr") || a.ends_with(".mpd") || a.ends_with(".dat")).map(PathBuf::from).collect();
    if !given.is_empty() {
        return Ok(given);
    }
    let list = workspace_root().join("bench/models.txt");
    let text = std::fs::read_to_string(&list).map_err(|e| format!("{}: {e}", list.display()))?;
    Ok(text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')).map(listed_model).collect())
}

pub fn out_path(args: &[String], default: &str) -> PathBuf {
    args.iter().position(|a| a == "--out").and_then(|i| args.get(i + 1)).map_or_else(|| workspace_root().join(default), PathBuf::from)
}

fn model_name(path: &Path) -> String {
    path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default()
}

/// The model as the app sees it: one-piece assemblies split into their pieces.
fn load_scene(lib: &Library, store: &PartDataStore, path: &Path, split: bool) -> Result<Scene, String> {
    let bytes = std::fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let (doc, _) = parse_document(&bytes);
    Ok(kb_mesh::flatten_scene_with(lib, std::sync::Arc::new(doc), Some(path), &|n| split && store.is_assembly(n)))
}

/// [`models`] for other commands.
pub(crate) fn models_pub(args: &[String]) -> Result<Vec<PathBuf>, String> {
    models(args)
}

/// [`load_scene`] for other commands.
pub(crate) fn load_scene_pub(lib: &Library, store: &PartDataStore, path: &Path, split: bool) -> Result<Scene, String> {
    load_scene(lib, store, path, split)
}

fn description(lib: &Library, name: &PartName) -> String {
    lib.entry(name).map(|e| e.description.to_string()).unwrap_or_default()
}

/// Markdown table cell: no pipes or line breaks.
fn cell(s: &str) -> String {
    s.replace('|', "\\|").replace(['\n', '\r'], " ")
}

// ------------------------------------------------------------------------------------- data

/// What kind of exception a part file is.
fn part_group(d: &PartData) -> &'static str {
    let has = |f: fn(&Feature) -> bool| d.features.iter().any(f);
    if d.assembly {
        "One-piece assemblies, split so their pieces can move"
    } else if has(|f| matches!(f, Feature::Motor(_))) {
        "Motors (output position and speed)"
    } else if has(|f| matches!(f, Feature::Gear(_) | Feature::Worm(_) | Feature::Rack(_))) {
        "Gears, worms and racks (tooth count and pitch)"
    } else if has(|f| matches!(f, Feature::UJoint(_) | Feature::UJointCross(_))) {
        "Universal joint ends and crosses (cross centre and fork direction)"
    } else if has(|f| matches!(f, Feature::Sprocket(_) | Feature::Pulley(_))) {
        "Sprockets and pulleys (links per revolution, groove radius)"
    } else if has(|f| matches!(f, Feature::Track(_))) {
        "Train track (the centre line a vehicle on it follows)"
    } else if d
        .connectors
        .iter()
        .any(|c| matches!(&c.shape, Shape::Cyl { sections, .. } if sections.iter().all(|s| s.kind == SecKind::Round && s.radius <= 4.5)))
    {
        "Bars and clips drawn as plain geometry"
    } else {
        "Holes and other connectors drawn as plain geometry"
    }
}

/// A short summary of a file's connectors and features.
fn contents(d: &PartData) -> String {
    let mut parts: BTreeMap<String, usize> = BTreeMap::new();
    for c in &d.connectors {
        let n = c.grid.map_or(1, |g| (g.count[0] * g.count[1] * g.count[2]) as usize);
        let what = match &c.shape {
            Shape::Cyl { gender, sections, friction, .. } => {
                let kind = if sections.iter().any(|s| s.kind == SecKind::Axle) { "axle" } else { "round" };
                let g = if matches!(gender, kb_partdata::schema::Gender::Male) { "male" } else { "female" };
                format!("{g} {kind}{}", if *friction { " (friction)" } else { "" })
            }
            Shape::Stud { .. } => "stud".into(),
            Shape::Ball { .. } => "ball".into(),
        };
        *parts.entry(what).or_default() += n;
    }
    for f in &d.features {
        let what = match f {
            Feature::Gear(g) => format!("gear {} teeth", g.teeth),
            Feature::Worm(_) => "worm".into(),
            Feature::Motor(_) => "motor".into(),
            Feature::UJoint(_) => "U-joint end".into(),
            Feature::UJointCross(_) => "U-joint cross".into(),
            Feature::JointLimit(_) => "joint limit".into(),
            Feature::Roller(_) => "roller".into(),
            Feature::Sprocket(s) => format!("sprocket {} links/rev ({})", s.links_per_rev, s.family),
            Feature::Pulley(p) => format!("pulley groove r {}", p.groove_radius),
            Feature::Rack(r) => format!("rack {} teeth", r.teeth),
            Feature::Telescope(t) => format!("telescope {}–{} LDU", t.min, t.max),
            Feature::DrivingRing(_) => "driving ring".into(),
            Feature::Clutch(_) => "clutch".into(),
            Feature::Air(a) => format!("air {:?}, {} ports", a.kind, a.ports.len()),
            Feature::Track(t) => {
                if t.centre.is_some() {
                    "track curve".into()
                } else {
                    "track straight".into()
                }
            }
            Feature::Electric(e) => format!("electric, {} sockets{}", e.sockets.len(), if e.cable.is_some() { " and a cable" } else { "" }),
        };
        *parts.entry(what).or_default() += 1;
    }
    let mut out: Vec<String> = parts.into_iter().map(|(w, n)| if n == 1 { w } else { format!("{n} × {w}") }).collect();
    if d.assembly {
        out.push("split".into());
    }
    if let Some(t) = d.takes_studs {
        out.push(format!("takes studs: {t}"));
    }
    out.join(", ")
}

/// Instances of each part across the models, counting a split assembly and its pieces, and an
/// alias (`~Moved to`) under the part it points to. Per part: model name → count.
fn uses(lib: &Library, store: &PartDataStore, paths: &[PathBuf]) -> Result<HashMap<PartName, BTreeMap<String, usize>>, String> {
    let mut uses: HashMap<PartName, BTreeMap<String, usize>> = HashMap::new();
    for path in paths {
        let mut counts: HashMap<PartName, usize> = HashMap::new();
        for split in [false, true] {
            let mut here: HashMap<PartName, usize> = HashMap::new();
            for i in &load_scene(lib, store, path, split)?.instances {
                if let MeshKey::Library(n) = &i.mesh {
                    let n = lib.entry(n).and_then(|e| e.moved_to.clone()).unwrap_or_else(|| n.clone());
                    *here.entry(n).or_default() += 1;
                }
            }
            for (n, c) in here {
                let e = counts.entry(n).or_default();
                *e = (*e).max(c);
            }
        }
        for (n, c) in counts {
            uses.entry(n).or_default().insert(model_name(path), c);
        }
    }
    Ok(uses)
}

/// Instances of each part across the models of `bench/models.txt`, all models together.
pub fn model_uses(lib: &Library, store: &PartDataStore) -> Result<HashMap<PartName, usize>, String> {
    Ok(uses(lib, store, &models(&[])?)?.into_iter().map(|(n, m)| (n, m.values().sum())).collect())
}

/// The *LDCad* column: whose connectors the part uses, and for a hand fix how it compares with
/// LDCad's.
fn ldcad_cell(lib: &kb_ldraw::Library, store: &kb_partdata::PartDataStore, n: &PartName, d: &PartData) -> String {
    let Some(l) = store.ldcad() else { return String::new() };
    if !d.fixes_connectors() {
        store.resolve(lib, n);
        return if store.is_from_ldcad(n) { "LDCad's".into() } else { "ours".into() };
    }
    let has = !l.resolve(lib, n).conns.is_empty();
    match kb_partdata::giveback::give_back_part(store, lib, n, "", "") {
        None if has => "hand fix; LDCad agrees".into(),
        None => "hand fix; LDCad has none".into(),
        Some(g) => {
            let mut parts = Vec::new();
            if !g.added.is_empty() {
                parts.push(format!("{} to give back", g.added.len()));
            }
            store.resolve(lib, n);
            let mixed = store.mixed_from_ldcad(n);
            if mixed > 0 {
                parts.push(format!("{mixed} of LDCad's added"));
            }
            // LDCad's that overlap ours on a line: ours is kept, theirs left out.
            if g.ldcad_only.len() > mixed {
                parts.push(format!("{} of LDCad's on our lines left out", g.ldcad_only.len() - mixed));
            }
            format!("hand fix; {}", parts.join(", "))
        }
    }
}

/// `data-report`: writes `docs/part-data.md`.
pub fn data_report(args: &[String]) -> Result<(), String> {
    let lib = open(&[])?;
    let store = data_store();
    let paths = models(args)?;
    let uses = uses(&lib, &store, &paths)?;
    let data = workspace_root().join("data");
    let is_primitive = |n: &PartName| data.join("p").join(format!("{}.ron", n.stem())).exists();
    let mut files: Vec<(&PartName, &PartData)> = store.files().collect();
    files.sort_by(|a, b| a.0.cmp(b.0));

    let mut md = String::new();
    let _ = writeln!(md, "# Part data (generated)\n");
    let _ = writeln!(
        md,
        "Generated by `cargo xtask data-report` from `data/` and the models in `bench/models.txt`. \
         Do not edit: change the data files and regenerate.\n\n\
         Everything the app knows about connections beyond what it can read from the LDraw geometry \
         lives in these files (S03). Shape families in `data/p` are the general layer: any part \
         drawn with those primitives gets their connectors. Files in `data/parts` are per-part \
         exceptions. There are no part numbers in the matching code; the general rules are listed \
         at the end.\n\n\
         LDCad's shadow library (a copy in `data/ldcad-shadow`, CC BY-SA 4.0, `cargo xtask update-shadow`) \
         comes between them: a part whose `data/parts` file sets its connectors (a *hand fix*) uses ours, \
         plus LDCad's that ours neither covers nor overlaps on the same line (unless the file clears \
         everything or splits the part); otherwise a part uses LDCad's connectors whenever LDCad has any, \
         from a file for the part or through what it references. Only the rest get connectors worked out \
         from their geometry, and the app warns about those. A shadow is a patch on the file it is named after, so \
         a primitive's shadow reaches every part using it. `cargo xtask shadow-missing` lists the parts LDCad's \
         data says nothing about. The *LDCad* column says which, \
         and for a hand fix what was mixed in and what `cargo xtask shadow-giveback` would send back.\n"
    );

    // Primitive families: files with the same note form one row.
    let mut families: BTreeMap<String, Vec<(&PartName, &PartData)>> = BTreeMap::new();
    let mut groups: BTreeMap<&'static str, Vec<(&PartName, &PartData)>> = BTreeMap::new();
    for &(n, d) in &files {
        if is_primitive(n) {
            families.entry(d.notes.clone().unwrap_or_default()).or_default().push((n, d));
        } else {
            groups.entry(part_group(d)).or_default().push((n, d));
        }
    }
    let n_prim: usize = families.values().map(Vec::len).sum();
    let n_parts: usize = groups.values().map(Vec::len).sum();
    let _ = writeln!(md, "## Summary\n\n| Kind | Files |\n|---|---|");
    let _ = writeln!(md, "| Shape families (`data/p`) | {n_prim} |");
    for (g, list) in &groups {
        let _ = writeln!(md, "| Parts: {g} | {} |", list.len());
    }
    let _ = writeln!(md, "| **Total** | **{}** |\n", n_prim + n_parts);
    if let Some(l) = store.ldcad() {
        let _ = writeln!(md, "LDCad's shadow library: {} files with connectors.\n", l.len());
    }

    let _ = writeln!(md, "## Shape families (`data/p`)\n\n| Files | Gives | Provenance | Note |\n|---|---|---|---|");
    let mut rows: Vec<_> = families.iter().collect();
    rows.sort_by_key(|(_, list)| list[0].0.clone());
    for (note, list) in rows {
        let names: Vec<String> = list.iter().map(|(n, _)| format!("`{}`", n.stem())).collect();
        let prov = list[0].1.provenance.as_deref().unwrap_or("**missing**");
        let _ = writeln!(md, "| {} | {} | {prov} | {} |", names.join(" "), cell(&contents(list[0].1)), cell(note));
    }

    let _ = writeln!(md, "\n## Parts (`data/parts`)\n");
    let _ = writeln!(
        md,
        "*Benchmark use*: instances in the benchmark models (aliases counted under their target; an \
         empty cell means no benchmark model uses the part).\n"
    );
    for (g, list) in &groups {
        let _ = writeln!(
            md,
            "### {g} ({})\n\n| Part | Description | Contents | Provenance | LDCad | Benchmark use | Note |\n|---|---|---|---|---|---|---|",
            list.len()
        );
        for (n, d) in list {
            let used =
                uses.get(*n).map_or(String::new(), |m| m.iter().map(|(model, c)| format!("{model} ×{c}")).collect::<Vec<_>>().join(", "));
            let _ = writeln!(
                md,
                "| `{}` | {} | {} | {} | {} | {} | {} |",
                n.stem(),
                cell(&description(&lib, n)),
                cell(&contents(d)),
                d.provenance.as_deref().unwrap_or("**missing**"),
                ldcad_cell(&lib, &store, n, d),
                cell(&used),
                cell(d.notes.as_deref().unwrap_or(""))
            );
        }
        let _ = writeln!(md);
    }

    let _ = writeln!(
        md,
        "## General rules in code\n\n\
         These apply to every part; they are LEGO knowledge, not per-part exceptions.\n\n\
         - Contact rules: axle in axle hole locks; pin or axle in a round hole turns (an axle also \
           slides); a motor output turns with an axle in it; a bar in an axle hole is gripped. \
           Tolerances 0.5 LDU / 1° / 1 LDU overlap. (`crates/kb_connect/src/matching.rs`)\n\
         - Studs attach to the part their middle sits inside; parts with Technic connectors and no \
           studs of their own take none unless `takes_studs` says so. A `~Moved to` alias inherits \
           `takes_studs` from its target. (`matching.rs`, `crates/kb_partdata/src/lib.rs`)\n\
         - Gender follows winding for surface primitives (INVERTNEXT; mirroring does not count); \
           touching coaxial pieces of the same gender merge. (`crates/kb_partdata/src/resolve.rs`)\n\
         - Split assemblies ride with their first piece; a U-joint cross rides with its end. \
           (`kb_connect::riders`)\n\
         - `0 !KINEBRICK ID` and `0 !KINEBRICK LIMIT` lines in a model override per instance. \
           (`crates/kb_sim/src/overrides.rs`)\n\n\
         Placement fixes to the author's models are corrected copies (`_fixN`, listed in \
         `bench/models.txt`); what each changed is recorded in `docs/plans/p4s-part2.md`."
    );

    let out = out_path(args, "docs/part-data.md");
    std::fs::write(&out, md).map_err(|e| format!("{}: {e}", out.display()))?;
    println!("{} data files ({n_prim} shape families, {n_parts} parts) -> {}", n_prim + n_parts, out.display());
    Ok(())
}

// --------------------------------------------------------------------------------- floating

/// Floating groups up to this size are loose parts: missing data, a missing rule or slop. Larger
/// ones are whole modules or sub-assemblies on their own (on a baseplate, which is not probed,
/// or held by connections we cannot see yet), reported apart so they do not drown the to-do list.
const LOOSE_MAX: usize = 10;

/// One group of parts that is attached to nothing (a mechanism body tree not reaching ground).
struct Floating {
    parts: Vec<PartName>,
    centre: DVec3,
}

/// The floating groups of one model, and its part count.
fn floating_groups(lib: &Library, store: &PartDataStore, cache: &MeshCache, path: &Path) -> Result<(usize, Vec<Floating>), String> {
    let scene = load_scene(lib, store, path, true)?;
    let settings = BakeSettings::default();
    let mut bounds: HashMap<PartName, Option<(DVec3, DVec3)>> = HashMap::new();
    let mut parts = Vec::new();
    let mut names = Vec::new();
    let mut assembly_of = Vec::new();
    for i in &scene.instances {
        let MeshKey::Library(n) = &i.mesh else { continue };
        let b = *bounds.entry(n.clone()).or_insert_with(|| {
            cache.get(lib, n, &settings).map(|m| (DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))))
        });
        parts.push(kb_connect::PartInst { xform: i.xform, data: store.resolve(lib, n), bounds: b });
        names.push(n.clone());
        assembly_of.push(i.assembly.as_ref().map(|_| i.origin));
    }
    let graph = kb_connect::build_with_riders(&parts, &kb_connect::riders(&parts, &assembly_of));
    let mech = kb_mech::Mechanism::build(&graph, &parts, None);
    let root = |mut b: usize| {
        while let Some(p) = mech.bodies[b].parent {
            b = p as usize;
        }
        b
    };
    // Chain links (and what is attached to them) are free roots the chain moves: not floating.
    let mut on_chain = vec![false; mech.bodies.len()];
    for d in &mech.chains {
        for b in d.bodies() {
            on_chain[b as usize] = true;
        }
    }
    let mut groups: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
    for b in 0..mech.bodies.len() {
        let r = root(b);
        if r != mech.ground as usize && !on_chain[r] {
            groups.entry(r).or_default().extend(&mech.bodies[b].parts);
        }
    }
    let out = groups
        .into_values()
        .map(|ps| {
            let centre = ps.iter().map(|&p| parts[p as usize].xform.translation).sum::<DVec3>() / ps.len() as f64;
            Floating { parts: ps.iter().map(|&p| names[p as usize].clone()).collect(), centre }
        })
        .collect();
    Ok((parts.len(), out))
}

/// "2 × 32000, 4865b".
fn tally(names: &[PartName]) -> String {
    let mut m: BTreeMap<&str, usize> = BTreeMap::new();
    for n in names {
        *m.entry(n.stem()).or_default() += 1;
    }
    m.into_iter().map(|(n, c)| if c == 1 { n.to_string() } else { format!("{c} × {n}") }).collect::<Vec<_>>().join(", ")
}

/// `floating`: writes `docs/floating-parts.md` and prints a summary.
pub fn floating(args: &[String]) -> Result<(), String> {
    let lib = open(&[])?;
    let store = data_store();
    let cache = MeshCache::new(Some(&workspace_root().join("cache")));
    let paths = models(args)?;
    let mut per_model = Vec::new();
    for path in &paths {
        let t0 = std::time::Instant::now();
        let (n, groups) = floating_groups(&lib, &store, &cache, path)?;
        let (loose, big): (Vec<Floating>, Vec<Floating>) = groups.into_iter().partition(|g| g.parts.len() <= LOOSE_MAX);
        let k: usize = loose.iter().map(|g| g.parts.len()).sum();
        let kb: usize = big.iter().map(|g| g.parts.len()).sum();
        println!(
            "{:<34} {n:>6} parts: {:>4} loose groups ({k:>4} parts), {:>3} separate assemblies ({kb:>5} parts) ({:.1} s)",
            model_name(path),
            loose.len(),
            big.len(),
            t0.elapsed().as_secs_f64()
        );
        per_model.push((model_name(path), n, loose, big));
    }

    // Across models: which loose parts float, and whether they have connector data at all.
    let mut by_part: BTreeMap<PartName, (usize, BTreeMap<String, usize>)> = BTreeMap::new();
    for (model, _, groups, _) in &per_model {
        for g in groups {
            for p in &g.parts {
                let e = by_part.entry(p.clone()).or_default();
                e.0 += 1;
                *e.1.entry(model.clone()).or_default() += 1;
            }
        }
    }
    let mut todo: Vec<_> = by_part.into_iter().collect();
    todo.sort_by(|a, b| b.1.0.cmp(&a.1.0).then(a.0.cmp(&b.0)));

    let mut md = String::new();
    let _ = writeln!(md, "# Floating parts (generated)\n");
    let _ = writeln!(
        md,
        "Generated by `cargo xtask floating` from the models in `bench/models.txt`. Do not edit: \
         regenerate after changing part data or connection rules, and read the diff.\n\n\
         A floating group is a set of parts attached to nothing that reaches the model's frame: it \
         stays where it is while the model runs.\n\n\
         - **Loose parts** (groups of up to {LOOSE_MAX} parts): missing part data (*Connector data: \
           none* below), a connection rule we do not have yet, or a part placed a little off in the \
           model (slop, for the placement check, T9). This is the to-do list.\n\
         - **Separate assemblies** (larger groups): whole modules or sub-assemblies with no \
           connection to the main frame, e.g. standing on a baseplate (baseplates are not probed \
           for studs) or held by connections we cannot see yet. Their own mechanisms still run.\n"
    );
    let _ = writeln!(
        md,
        "## Summary\n\n| Model | Parts | Loose groups | Loose parts | Separate assemblies | Their parts |\n|---|---|---|---|---|---|"
    );
    for (model, n, loose, big) in &per_model {
        let k: usize = loose.iter().map(|g| g.parts.len()).sum();
        let kb: usize = big.iter().map(|g| g.parts.len()).sum();
        let _ = writeln!(md, "| {model} | {n} | {} | {k} | {} | {kb} |", loose.len(), big.len());
    }
    let _ = writeln!(
        md,
        "\n## Loose parts by part (the to-do list)\n\n| Part | Description | Loose | Models | Connector data |\n|---|---|---|---|---|"
    );
    for (n, (count, models)) in &todo {
        let has = if store.resolve(&lib, n).conns.is_empty() { "**none**" } else { "yes" };
        let models: Vec<String> = models.iter().map(|(m, c)| format!("{m} ×{c}")).collect();
        let _ = writeln!(md, "| `{}` | {} | {count} | {} | {has} |", n.stem(), cell(&description(&lib, n)), models.join(", "));
    }
    let _ = writeln!(md, "\n## Per model");
    fn sorted(groups: &[Floating]) -> Vec<&Floating> {
        let mut gs: Vec<&Floating> = groups.iter().collect();
        gs.sort_by(|a, b| {
            b.parts.len().cmp(&a.parts.len()).then(tally(&a.parts).cmp(&tally(&b.parts))).then(a.centre.x.total_cmp(&b.centre.x))
        });
        gs
    }
    let near = |c: DVec3| format!("({:.0}, {:.0}, {:.0})", c.x, c.y, c.z);
    for (model, _, loose, big) in &per_model {
        let _ = writeln!(md, "\n### {model}\n");
        if loose.is_empty() && big.is_empty() {
            let _ = writeln!(md, "Nothing floats.");
            continue;
        }
        if !loose.is_empty() {
            let _ = writeln!(md, "Loose parts:\n\n| Parts | Near (LDU) |\n|---|---|");
            let gs = sorted(loose);
            for g in gs.iter().take(200) {
                let _ = writeln!(md, "| {} | {} |", tally(&g.parts), near(g.centre));
            }
            if gs.len() > 200 {
                let _ = writeln!(md, "| … {} more groups | |", gs.len() - 200);
            }
            let _ = writeln!(md);
        }
        if !big.is_empty() {
            let _ = writeln!(md, "Separate assemblies:\n\n| Parts | Largest part kinds | Near (LDU) |\n|---|---|---|");
            for g in sorted(big) {
                let mut m: BTreeMap<&str, usize> = BTreeMap::new();
                for n in &g.parts {
                    *m.entry(n.stem()).or_default() += 1;
                }
                let mut kinds: Vec<(&str, usize)> = m.into_iter().collect();
                kinds.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
                let top: Vec<String> = kinds.iter().take(5).map(|(n, c)| format!("{c} × {n}")).collect();
                let _ = writeln!(
                    md,
                    "| {} | {}{} | {} |",
                    g.parts.len(),
                    top.join(", "),
                    if kinds.len() > 5 { ", …" } else { "" },
                    near(g.centre)
                );
            }
        }
    }
    let out = out_path(args, "docs/floating-parts.md");
    std::fs::write(&out, md).map_err(|e| format!("{}: {e}", out.display()))?;
    println!("-> {}", out.display());
    Ok(())
}

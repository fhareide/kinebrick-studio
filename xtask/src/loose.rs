//! `loose <part> [--all] [models…]`: why a part floats. For each floating group in the benchmark models
//! (or the models given) that holds the part, prints where its lines are in the model files, the
//! parts whose boxes touch the group, and, for each connector of the group, the nearest connector
//! of another part outside the group: how far off its axis, how far along, at what angle, of which
//! kind. A near pair that does not join names the rule or data that is missing.

use crate::reports::{load_scene_pub, models_pub};
use crate::{data_store, open, workspace_root};
use glam::DVec3;
use kb_ldraw::PartName;
use kb_mesh::{BakeSettings, MeshCache, MeshKey};
use kb_partdata::{Conn, ConnKind, Gender};
use std::collections::{BTreeMap, HashMap};

/// Parts whose boxes come within this (LDU) of the group's are its neighbours.
const TOUCH: f64 = 2.0;
/// At most this many groups are shown per model (`--all`: every one).
const MAX_GROUPS: usize = 6;

fn describe(c: &Conn) -> String {
    let g = c.group.as_deref().map(|g| format!(" [{g}]")).unwrap_or_default();
    match &c.kind {
        ConnKind::Cyl { gender, sections, .. } => {
            let s: Vec<String> = sections.iter().map(|s| format!("{:?} r{} x{}", s.kind, s.radius, s.length)).collect();
            format!("{} cyl {}{g}", if *gender == Gender::Male { "M" } else { "F" }, s.join(", "))
        }
        ConnKind::Stud { .. } => format!("stud{g}"),
        ConnKind::Ball { gender, radius } => format!("{} ball r{radius}{g}", if *gender == Gender::Male { "M" } else { "F" }),
    }
}

/// A part's connectors in model space: (connector, origin, axis).
fn world_conns(p: &kb_connect::PartInst) -> Vec<(&Conn, DVec3, DVec3)> {
    p.data.conns.iter().map(|c| (c, p.xform.transform_point3(c.origin), (p.xform.matrix3 * c.axis).normalize_or_zero())).collect()
}

/// "2 × 42610, 50951".
fn tally(ps: &[u32], names: &[PartName]) -> String {
    let mut m: BTreeMap<&str, usize> = BTreeMap::new();
    for &p in ps {
        *m.entry(names[p as usize].stem()).or_default() += 1;
    }
    m.into_iter().map(|(n, c)| if c == 1 { n.to_string() } else { format!("{c} × {n}") }).collect::<Vec<_>>().join(", ")
}

fn v(p: DVec3) -> String {
    format!("({:.1}, {:.1}, {:.1})", p.x + 0.0, p.y + 0.0, p.z + 0.0)
}

pub fn loose(args: &[String]) -> Result<(), String> {
    let Some(target) = args.iter().find(|a| !a.starts_with('-') && !a.ends_with(".ldr") && !a.ends_with(".mpd") && !a.ends_with(".io"))
    else {
        return Err("usage: cargo xtask loose <part> [--all] [models…]".into());
    };
    let target = PartName::new(&if target.contains('.') { target.clone() } else { format!("{target}.dat") });
    let lib = open(&[])?;
    let store = data_store();
    let cache = MeshCache::new(Some(&workspace_root().join("cache")));
    let settings = BakeSettings::default();
    let mut bounds: HashMap<PartName, Option<(DVec3, DVec3)>> = HashMap::new();
    let model_args: Vec<String> = args.iter().filter(|a| a.ends_with(".ldr") || a.ends_with(".mpd")).cloned().collect();
    for path in models_pub(&model_args)? {
        let scene = load_scene_pub(&lib, &store, &path, true)?;
        let mut parts = Vec::new();
        let mut names = Vec::new();
        let mut origins = Vec::new();
        let mut assembly_of = Vec::new();
        for i in &scene.instances {
            let MeshKey::Library(n) = &i.mesh else { continue };
            let b = *bounds.entry(n.clone()).or_insert_with(|| {
                cache.get(&lib, n, &settings).map(|m| (DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))))
            });
            parts.push(kb_connect::PartInst { xform: i.xform, data: store.resolve(&lib, n), bounds: b });
            names.push(n.clone());
            origins.push(i.origin);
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
        let mut groups: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
        for b in 0..mech.bodies.len() {
            let r = root(b);
            if r != mech.ground as usize {
                groups.entry(r).or_default().extend(&mech.bodies[b].parts);
            }
        }
        let with: Vec<Vec<u32>> =
            groups.into_values().filter(|g| g.len() <= 10 && g.iter().any(|&p| names[p as usize] == target)).collect();
        if with.is_empty() {
            continue;
        }
        let check = kb_connect::placement_check(&parts, &graph);
        let model = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        println!("\n# {model}: {} loose groups with {}", with.len(), target.stem());
        // World boxes, for neighbours.
        let world_box = |p: usize| {
            parts[p].bounds.map(|(lo, hi)| {
                let x = parts[p].xform;
                let corners = (0..8).map(|k| {
                    x.transform_point3(DVec3::new(
                        if k & 1 == 0 { lo.x } else { hi.x },
                        if k & 2 == 0 { lo.y } else { hi.y },
                        if k & 4 == 0 { lo.z } else { hi.z },
                    ))
                });
                corners.fold((DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)), |(a, b), c| (a.min(c), b.max(c)))
            })
        };
        let boxes: Vec<Option<(DVec3, DVec3)>> = (0..parts.len()).map(world_box).collect();
        let shown = if args.iter().any(|a| a == "--all") { usize::MAX } else { MAX_GROUPS };
        for g in with.iter().take(shown) {
            let line = |p: u32| {
                let (d, f, l) = origins[p as usize];
                let file = scene
                    .doc_file(d, f)
                    .and_then(|(_, lf)| lf.name.as_ref().map(|n| n.stem().to_string()))
                    .unwrap_or_else(|| "(main)".into());
                format!("{} at {} line {}", names[p as usize].stem(), file, l + 1)
            };
            println!("\n## {}", g.iter().map(|&p| line(p)).collect::<Vec<_>>().join("; "));
            let (glo, ghi) = g
                .iter()
                .filter_map(|&p| boxes[p as usize])
                .fold((DVec3::splat(f64::MAX), DVec3::splat(f64::MIN)), |(a, b), (lo, hi)| (a.min(lo), b.max(hi)));
            let near: Vec<usize> = (0..parts.len())
                .filter(|&p| !g.contains(&(p as u32)))
                .filter(|&p| boxes[p].is_some_and(|(lo, hi)| lo.cmple(ghi + TOUCH).all() && hi.cmpge(glo - TOUCH).all()))
                .collect();
            // What the placement check (Problems and fixes) offers for this group.
            let offers: Vec<String> = check
                .proposals
                .iter()
                .filter(|pr| {
                    pr.parts.iter().any(|p| g.contains(p))
                        || pr.fixes.iter().any(|&i| g.contains(&check.misses[i].male) || g.contains(&check.misses[i].female))
                })
                .map(|pr| {
                    format!(
                        "move {} by {} onto {} (left {:.2})",
                        tally(&pr.parts, &names),
                        v(pr.delta),
                        tally(&pr.onto, &names),
                        pr.residual
                    )
                })
                .collect();
            println!("   placement check offers: {}", if offers.is_empty() { "nothing".to_string() } else { offers.join("; ") });
            for (k, m) in check.misses.iter().enumerate().filter(|(_, m)| g.contains(&m.male) || g.contains(&m.female)) {
                println!(
                    "   near miss: {} (male) {:.2} off {} (female), {:.1}°{}",
                    line(m.male),
                    m.offset.length(),
                    line(m.female),
                    m.angle_deg,
                    if check.unresolved.contains(&k) { ", unresolved" } else { "" }
                );
            }
            println!("   touching: {}", near.iter().map(|&p| line(p as u32)).collect::<Vec<_>>().join("; "));
            for &p in g {
                for (c, o, a) in world_conns(&parts[p as usize]) {
                    // The nearest connector of a touching part, by distance between axis lines'
                    // nearest points (an approximation that is good for coaxial-ish pairs).
                    let best = near
                        .iter()
                        .flat_map(|&q| world_conns(&parts[q]).into_iter().map(move |w| (q, w)))
                        .map(|(q, (d, wo, wa))| {
                            let off = (wo - o).reject_from(a).length();
                            let along = (wo - o).dot(a);
                            let angle = a.dot(wa).abs().clamp(0.0, 1.0).acos().to_degrees();
                            (q, d, off, along, angle)
                        })
                        .min_by(|x, y| (x.2 + x.4 * 0.5).total_cmp(&(y.2 + y.4 * 0.5)));
                    let what = match best {
                        Some((q, d, off, along, angle)) => {
                            format!("nearest {} {} off-axis {off:.2}, along {along:.1}, angle {angle:.1}°", names[q].stem(), describe(d))
                        }
                        None => "no touching connector".into(),
                    };
                    println!("   {} {} at {} axis {}: {what}", names[p as usize].stem(), describe(c), v(o), v(a));
                }
            }
        }
    }
    Ok(())
}

//! `tyres`: which part each tyre in the benchmark models sits on, and where (plan
//! `docs/plans/tyres-on-rims.md` step 1). For every instance whose description starts with "Tyre"
//! or "Tire", the part whose mesh centre is nearest the tyre's (other tyres left out) is taken as its
//! rim. Prints, per (tyre, rim) pair, how often it occurs, the tyre's placement in the rim's frame,
//! whether either part has a seat connector, and both parts' mesh bounds in their own frames.

use crate::reports::{load_scene_pub, models_pub};
use crate::{data_store, open, workspace_root};
use glam::{DAffine3, DVec3};
use kb_ldraw::PartName;
use kb_mesh::{BakeSettings, MeshCache, MeshKey};
use std::collections::{BTreeMap, HashMap};

/// How often a (tyre, rim) pair occurs, the tyre's placements in the rim's frame (with counts),
/// and the models it is in (with counts).
type Pair = (usize, BTreeMap<String, usize>, BTreeMap<String, usize>);

/// A rim farther than this (LDU) from the tyre's centre is not its rim.
const NEAR: f64 = 4.0;

fn is_tyre(desc: &str) -> bool {
    let d = desc.trim_start_matches(['~', '=', '_']);
    d.starts_with("Tyre") || d.starts_with("Tire")
}

/// Rounded, with −0 shown as 0.
fn round(x: f64, places: i32) -> f64 {
    let k = 10f64.powi(places);
    (x * k).round() / k + 0.0
}

fn fmt_v(v: DVec3) -> String {
    format!("({}, {}, {})", round(v.x, 2), round(v.y, 2), round(v.z, 2))
}

pub fn tyres(args: &[String]) -> Result<(), String> {
    let lib = open(&[])?;
    let store = data_store();
    let cache = MeshCache::new(Some(&workspace_root().join("cache")));
    let settings = BakeSettings::default();
    let mut bounds: HashMap<PartName, Option<(DVec3, DVec3)>> = HashMap::new();
    let mut bounds_of = |n: &PartName| {
        *bounds.entry(n.clone()).or_insert_with(|| {
            cache.get(&lib, n, &settings).map(|m| (DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))))
        })
    };
    // (tyre, rim) -> (count, placements of the tyre in the rim's frame, models)
    let mut pairs: BTreeMap<(String, String), Pair> = BTreeMap::new();
    let mut alone: BTreeMap<String, usize> = BTreeMap::new();
    let desc = |n: &PartName| lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default();
    let mut all_bounds: BTreeMap<String, (DVec3, DVec3)> = BTreeMap::new();
    for path in models_pub(args)? {
        let model = path.file_stem().map(|s| s.to_string_lossy().into_owned()).unwrap_or_default();
        let scene = load_scene_pub(&lib, &store, &path, true)?;
        let mut inst: Vec<(PartName, DAffine3, DVec3, bool)> = Vec::new();
        for i in &scene.instances {
            let MeshKey::Library(n) = &i.mesh else { continue };
            let Some((lo, hi)) = bounds_of(n) else { continue };
            all_bounds.entry(n.stem().to_string()).or_insert((lo, hi));
            let centre = i.xform.transform_point3((lo + hi) * 0.5);
            inst.push((n.clone(), i.xform, centre, is_tyre(&desc(n))));
        }
        for (tn, tx, tc, tyre) in &inst {
            if !*tyre {
                continue;
            }
            let rim = inst
                .iter()
                .filter(|(_, _, _, t)| !*t)
                .map(|r| (r, r.2.distance(*tc)))
                .filter(|(_, d)| *d <= NEAR)
                .min_by(|a, b| a.1.total_cmp(&b.1));
            let Some(((rn, rx, _, _), _)) = rim else {
                *alone.entry(tn.stem().to_string()).or_default() += 1;
                continue;
            };
            let rel = rx.inverse() * *tx;
            let m = rel.matrix3;
            let r = |x: f64| round(x, 0);
            let key = format!(
                "pos {} rot [{} {} {} / {} {} {} / {} {} {}]",
                fmt_v(rel.translation),
                r(m.x_axis.x),
                r(m.y_axis.x),
                r(m.z_axis.x),
                r(m.x_axis.y),
                r(m.y_axis.y),
                r(m.z_axis.y),
                r(m.x_axis.z),
                r(m.y_axis.z),
                r(m.z_axis.z)
            );
            let e = pairs.entry((tn.stem().to_string(), rn.stem().to_string())).or_default();
            e.0 += 1;
            *e.1.entry(key).or_default() += 1;
            *e.2.entry(model.clone()).or_default() += 1;
        }
    }
    let name = |s: &str| PartName::new(&format!("{s}.dat"));
    let seat = |s: &str| {
        let r = store.resolve(&lib, &name(s));
        let n = r.conns.iter().filter(|c| c.group.as_deref().is_some_and(|g| g.starts_with("rim"))).count();
        format!("{} connectors, {n} rim seats", r.conns.len())
    };
    println!("\n# Tyres and the parts they sit on\n");
    for ((t, r), (n, placements, models)) in &pairs {
        let models: Vec<String> = models.iter().map(|(m, c)| format!("{m} ×{c}")).collect();
        println!("## {t} ({}) on {r} ({}): {n}  [{}]", desc(&name(t)), desc(&name(r)), models.join(", "));
        println!("   tyre: {}; rim: {}", seat(t), seat(r));
        for (k, c) in placements {
            println!("   {c:>4} × {k}");
        }
    }
    if !alone.is_empty() {
        println!("\n## Tyres with no part within {NEAR} LDU of their centre");
        for (t, c) in &alone {
            println!("   {t}: {c}");
        }
    }
    println!("\n## Mesh bounds (own frame)");
    let mut named: Vec<&String> = pairs.keys().flat_map(|(t, r)| [t, r]).collect();
    named.sort();
    named.dedup();
    for p in named {
        if let Some((lo, hi)) = all_bounds.get(p) {
            println!("   {p:<10} {} .. {}", fmt_v(*lo), fmt_v(*hi));
        }
    }
    Ok(())
}

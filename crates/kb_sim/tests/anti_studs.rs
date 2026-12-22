//! Where studs go into real parts, with the real LDraw library and our `data/` folder. Skipped
//! when no library is installed (CI sets `LDRAWDIR`).

use glam::DVec3;
use kb_editor::snap::{PortKind, ports};
use kb_mesh::{BakeSettings, bake};
use std::path::Path;

/// The downward anti-studs of a part, in the order of x, z, y; none without a library.
fn under(part: &str) -> Option<Vec<[f64; 3]>> {
    let Ok(lib) = kb_sim::paths::open_library(None) else {
        eprintln!("no LDraw library found; skipping");
        return None;
    };
    let store = kb_partdata::PartDataStore::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"));
    let name = kb_ldraw::PartName::new(&format!("{part}.dat"));
    let mesh = bake(&lib, &name, &BakeSettings::default())?;
    let bounds = (DVec3::from(mesh.bounds_min.map(f64::from)), DVec3::from(mesh.bounds_max.map(f64::from)));
    let mut out: Vec<[f64; 3]> = ports(&store.resolve(&lib, &name), Some(bounds))
        .into_iter()
        .filter(|p| p.kind == PortKind::AntiStud && p.axis.dot(DVec3::NEG_Y) > 0.99)
        .map(|p| p.origin.to_array().map(|v| v.round() + 0.0))
        .collect();
    out.sort_by(|a, b| (a[0], a[2], a[1]).partial_cmp(&(b[0], b[2], b[1])).expect("finite"));
    Some(out)
}

#[track_caller]
fn check(part: &str, expected: &[[f64; 3]]) {
    let Some(found) = under(part) else { return };
    assert_eq!(found, expected, "{part}");
}

#[test]
fn an_arch_takes_studs_only_where_it_stands() {
    // A half arch: under its end, high up, and under its foot. Nothing in the air between.
    check("6005", &[[0.0, 48.0, -40.0], [0.0, 16.0, 0.0]]);
    check("6182", &[[-30.0, 48.0, 0.0], [30.0, 48.0, 0.0]]);
    check("3659", &[[-30.0, 24.0, 0.0], [30.0, 24.0, 0.0]]);
    // Stepped undersides.
    check("30099", &[[0.0, 48.0, 0.0], [20.0, 72.0, 0.0], [40.0, 96.0, 0.0], [60.0, 96.0, 0.0], [80.0, 96.0, 0.0]]);
}

#[test]
fn a_bracket_takes_studs_under_its_plate() {
    check("99781", &[[-10.0, 8.0, 0.0], [10.0, 8.0, 0.0]]);
    check("2436b", &[[-10.0, 8.0, 0.0], [10.0, 8.0, 0.0]]);
}

#[test]
fn bricks_plates_tiles_and_technic_bricks_keep_theirs() {
    check("3005", &[[0.0, 24.0, 0.0]]);
    check("3023", &[[-10.0, 8.0, 0.0], [10.0, 8.0, 0.0]]);
    check("3003", &[[-10.0, 24.0, -10.0], [-10.0, 24.0, 10.0], [10.0, 24.0, -10.0], [10.0, 24.0, 10.0]]);
    check("3069b", &[[-10.0, 8.0, 0.0], [10.0, 8.0, 0.0]]);
    check("3701", &[[-30.0, 24.0, 0.0], [-10.0, 24.0, 0.0], [10.0, 24.0, 0.0], [30.0, 24.0, 0.0]]);
    // A corner plate has no fourth corner.
    check("2420", &[[0.0, 8.0, 0.0], [0.0, 8.0, 20.0], [20.0, 8.0, 0.0]]);
}

#[test]
fn a_cut_corner_takes_no_stud_on_the_cut() {
    // The edge runs through the middle of these plates' corner cells: LDCad's places only.
    let Some(four) = under("30503") else { return };
    assert_eq!(four.len(), 10, "{four:?}");
    let Some(three) = under("2450") else { return };
    assert_eq!(three.len(), 6, "{three:?}");
}

#[test]
fn places_ldcad_leaves_out_come_back() {
    // A gear plate LDCad gives only its centre, and a brick with an open centre whose inner
    // cells it leaves out.
    let Some(gear) = under("35442") else { return };
    assert_eq!(gear.len(), 5, "{gear:?}");
    let Some(open) = under("32324") else { return };
    assert!([[-10.0, 24.0, -30.0], [10.0, 24.0, 30.0]].iter().all(|p| open.contains(p)), "{open:?}");
}

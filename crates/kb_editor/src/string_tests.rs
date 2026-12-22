//! The string helper: its path over pulleys, sagging when slack, and its lines.

use crate::helpers::Helper;
use crate::string::{PointKind, StringHelper, StringPoint};
use glam::{DAffine3, DVec3};

/// A hook 100 below a 6.75 pulley at the origin, the string going up over it and along to a drum
/// of radius 8 at (200, 0) (+Y is down; axes along Z). Seen along +Z, left of the way up is +X:
/// the string rises on the pulley's −X side and runs over its top onto the drum's top, both
/// centres left of it.
fn winch() -> StringHelper {
    let p = |id: &str, kind, r, left| StringPoint { id: id.into(), kind, at: DVec3::ZERO, axis: DVec3::Z, r, left };
    StringHelper {
        part: "71149".into(),
        colour: 0,
        length: 400.0,
        file: "kb-s1.dat".into(),
        points: vec![p("h", PointKind::End, 0.0, true), p("p", PointKind::Pulley, 6.75, true), p("d", PointKind::Drum, 8.0, true)],
    }
}

fn poses() -> Vec<DAffine3> {
    [DVec3::new(0.0, 100.0, 0.0), DVec3::ZERO, DVec3::new(200.0, 0.0, 0.0)].map(DAffine3::from_translation).to_vec()
}

#[test]
fn a_string_runs_straight_to_the_pulley_round_it_and_on_to_the_drum() {
    let s = winch();
    let l = s.layout(&poses()).unwrap();
    // Up the pulley's side (x = ±6.75), a quarter turn round its top, along to the drum's top.
    let top_run = l.path.windows(2).map(|w| w[0].distance(w[1])).fold(0.0, f64::max);
    assert!(l.path.iter().all(|p| p.y >= -8.0 - 1e-6 && p.y <= 100.0 + 1e-6), "{:?}", l.path);
    assert!(top_run > 150.0, "the long run to the drum: {top_run}");
    assert!((l.length - (100.0 + std::f64::consts::FRAC_PI_2 * 6.75 + 200.0)).abs() < 3.0, "{}", l.length);
    assert!((l.centre_length() - 300.0).abs() < 1e-9);
}

#[test]
fn a_string_tied_at_both_ends_sags_by_what_its_path_does_not_use() {
    let path = vec![DVec3::ZERO, DVec3::new(100.0, 0.0, 0.0)];
    let sag = StringHelper::sagged(&path, 5.0);
    let len: f64 = sag.windows(2).map(|w| w[0].distance(w[1])).sum();
    assert!((len - 105.0).abs() < 0.5, "{len}");
    assert!(sag.iter().all(|p| p.y >= -1e-9), "it hangs down");
}

#[test]
fn a_string_reads_back_from_its_lines() {
    let s = winch();
    assert_eq!(StringHelper::parse(&s.intent()), Some(s.clone()));
    let g = s.generate(&poses()).unwrap();
    assert_eq!(g.files[0].0, "kb-s1.dat");
    assert!(g.files[0].1.len() > 20);
}

#[test]
fn a_strings_live_mesh_is_its_saved_tube_facing_out() {
    let s = winch();
    let path = s.layout(&poses()).unwrap().path;
    let m = StringHelper::mesh(&path);
    let quads = s.member(&path).iter().filter(|l| l.starts_with("4 ")).count();
    assert_eq!(m.indices.len(), quads * 6, "two triangles for each saved quad");
    for t in m.indices.as_chunks::<3>().0 {
        let p = t.map(|i| DVec3::from(glam::Vec3::from(m.vertices[i as usize].pos)));
        let n = (p[1] - p[0]).cross(p[2] - p[0]);
        let out = DVec3::from(glam::Vec3::from(m.vertices[t[0] as usize].normal));
        assert!(n.dot(out) > 0.0, "wound to face out");
    }
}

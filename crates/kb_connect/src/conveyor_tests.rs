//! Synthetic chain loops: links sampled along an ideal path round given wheels (plan
//! `conveyors-chains.md` C1).

use crate::{ChainPath, ConveyorProblem, ForcedJoint, JointOverride, Overrides, PartInst, PathWheel, build, build_with};
use glam::{DAffine3, DMat3, DVec3};
use kb_math::det::Det;
use kb_partdata::flex::{LinkR, pin_circle_radius};
use kb_partdata::{FeatureR, GearKind, ResolvedPart};
use std::f64::consts::PI;
use std::sync::Arc;

const PITCH: f64 = 16.0;

fn link_data() -> Arc<ResolvedPart> {
    let link = LinkR {
        family: "chain".into(),
        pitch: PITCH,
        gear_teeth_per_link: Some(2),
        rear: DVec3::ZERO,
        front: DVec3::new(0.0, 0.0, PITCH),
        axis: DVec3::X,
    };
    Arc::new(ResolvedPart { link: Some(link), ..Default::default() })
}

/// A link from pin `a` towards pin `b` (pin axis along `normal`); reversed: placed from `b`
/// back to `a`.
fn link(data: &Arc<ResolvedPart>, a: DVec3, b: DVec3, normal: DVec3, reversed: bool) -> PartInst {
    let (from, to) = if reversed { (b, a) } else { (a, b) };
    let z = (to - from).normalize();
    let x = normal;
    let xform = DAffine3::from_mat3_translation(DMat3::from_cols(x, z.cross(x), z), from);
    PartInst { xform, data: data.clone(), bounds: None }
}

/// A gear (a chain wheel at teeth / 2 links) at `c`, axis Z.
fn gear(teeth: u32, c: DVec3) -> PartInst {
    let g = FeatureR::Gear {
        id: "g".into(),
        teeth,
        kind: GearKind::Spur,
        center: DVec3::ZERO,
        axis: DVec3::Z,
        pitch_radius: 1.25 * f64::from(teeth),
        face_width: 8.0,
        ref_dir: DVec3::X,
        tooth_phase_deg: 0.0,
    };
    PartInst {
        xform: DAffine3::from_translation(c),
        data: Arc::new(ResolvedPart { features: vec![g], ..Default::default() }),
        bounds: None,
    }
}

/// A wheel on the path: centre (z = 0 plane), links per revolution, wrapped from outside.
#[derive(Clone, Copy)]
struct W {
    c: DVec3,
    n: u32,
    outside: bool,
}

/// Pins every `L / n` along the ideal path round `ws` (n the nearest whole number of links).
fn path_pins(ws: &[W]) -> Vec<DVec3> {
    let wheels: Vec<PathWheel> = ws
        .iter()
        .map(|w| PathWheel {
            centre: w.c,
            pin_radius: pin_circle_radius(PITCH, w.n),
            links_per_rev: f64::from(w.n),
            outside: w.outside,
            wrap: None,
        })
        .collect();
    let path = ChainPath::new(&wheels, DVec3::Z);
    let n = (path.length / PITCH).round() as usize;
    (0..n).map(|k| path.point(k as f64 * path.length / n as f64)).collect()
}

/// The links of a closed loop through `pins` (each from one pin to the next).
fn loop_links(pins: &[DVec3], reversed: &[usize]) -> Vec<PartInst> {
    let data = link_data();
    (0..pins.len()).map(|k| link(&data, pins[k], pins[(k + 1) % pins.len()], DVec3::Z, reversed.contains(&k))).collect()
}

fn gears(ws: &[W]) -> Vec<PartInst> {
    ws.iter().map(|w| gear(w.n * 2, w.c)).collect()
}

#[test]
fn a_loop_round_a_16t_and_a_24t_gear() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(160.0, 0.0, 0.0), n: 12, outside: false }];
    let pins = path_pins(&ws);
    let mut parts = loop_links(&pins, &[]);
    let first_gear = parts.len() as u32;
    parts.extend(gears(&ws));
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1);
    let c = &g.conveyors[0];
    assert!(c.closed && c.problems.is_empty(), "{:?}", c.problems);
    assert_eq!(c.links.len(), pins.len());
    // The plane normal is the pin axis, signed so the pins run anticlockwise about it.
    assert!(c.normal.dot(DVec3::Z).abs() > 0.999);
    let centre = c.pins.iter().sum::<DVec3>() / c.pins.len() as f64;
    let area: f64 = (0..c.pins.len()).map(|k| (c.pins[k] - centre).cross(c.pins[(k + 1) % c.pins.len()] - centre).dot(c.normal)).sum();
    assert!(area > 0.0);
    let mut found: Vec<(u32, f64, bool)> = c.wheels.iter().map(|w| (w.part.unwrap(), w.links_per_rev, w.outside)).collect();
    found.sort_by_key(|f| f.0);
    assert_eq!(found, vec![(first_gear, 8.0, false), (first_gear + 1, 12.0, false)]);
    assert!(c.wheels.iter().all(|w| w.known() && !w.on_run && (w.wrap - PI).abs() < 0.3), "{:?}", c.wheels);
    let r = c.length_residual.unwrap();
    assert!(r.abs() < 0.5 * PITCH, "residual {r}");
}

#[test]
fn reversed_links_and_small_gaps_still_close() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(128.0, 0.0, 0.0), n: 8, outside: false }];
    let pins = path_pins(&ws);
    let mut parts = loop_links(&pins, &[3, 4, 10]);
    // One link 2.5 LDU off along its pins (model slop): still joined.
    parts[7].xform.translation += DVec3::Z * 2.5;
    parts.extend(gears(&ws));
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1);
    assert!(g.conveyors[0].closed, "{:?}", g.conveyors[0].problems);
    assert_eq!(g.conveyors[0].wheels.len(), 2);
}

#[test]
fn a_wide_gap_leaves_an_open_run() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(128.0, 0.0, 0.0), n: 8, outside: false }];
    let pins = path_pins(&ws);
    let mut parts = loop_links(&pins, &[]);
    parts[5].xform.translation += DVec3::Z * 5.0;
    let g = build(&parts);
    // The moved link alone is no conveyor; the rest is one open run.
    assert_eq!(g.conveyors.len(), 1, "{:?}", g.conveyors.iter().map(|c| c.links.len()).collect::<Vec<_>>());
    let c = &g.conveyors[0];
    assert!(!c.closed);
    assert_eq!(c.links.len(), pins.len() - 1);
    let Some(ConveyorProblem::Open { ends }) = c.problems.first() else { panic!("{:?}", c.problems) };
    assert_eq!(ends.len(), 2);
    // The nearest free pin of another run is the moved link's, about 5 LDU away.
    assert!(ends.iter().all(|(_, d)| d.is_some_and(|d| (d - 5.0).abs() < 0.5)), "{ends:?}");
}

#[test]
fn a_kink_in_a_run_is_not_a_wheel() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(160.0, 0.0, 0.0), n: 8, outside: false }];
    let mut pins = path_pins(&ws);
    // Push one pin of a straight run 2 LDU sideways: a 15° kink, nothing on its axis.
    let k = pins.iter().position(|p| p.x > 70.0 && p.x < 90.0).unwrap();
    pins[k].y += 2.0 * pins[k].y.signum();
    let mut parts = loop_links(&pins, &[]);
    parts.extend(gears(&ws));
    let g = build(&parts);
    let c = &g.conveyors[0];
    assert!(c.closed && c.problems.is_empty(), "{:?}", c.problems);
    assert_eq!(c.wheels.len(), 2, "{:?}", c.wheels);
}

#[test]
fn a_third_link_on_a_pin_is_a_branch() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(128.0, 0.0, 0.0), n: 8, outside: false }];
    let pins = path_pins(&ws);
    let mut parts = loop_links(&pins, &[]);
    parts.push(link(&link_data(), pins[2], pins[2] + DVec3::new(0.0, -PITCH, 0.0), DVec3::Z, false));
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1);
    assert!(matches!(g.conveyors[0].problems[..], [ConveyorProblem::Branched { .. }]), "{:?}", g.conveyors[0].problems);
}

#[test]
fn a_tensioner_from_outside_turns_the_other_way() {
    let a = W { c: DVec3::ZERO, n: 12, outside: false };
    let b = W { c: DVec3::new(240.0, 0.0, 0.0), n: 12, outside: false };
    // An 8-link wheel pushing the bottom run up from below.
    let t = W { c: DVec3::new(120.0, -pin_circle_radius(PITCH, 12) - pin_circle_radius(PITCH, 8) + 12.0, 0.0), n: 8, outside: true };
    let ws = [a, t, b];
    let mut parts = loop_links(&path_pins(&ws), &[]);
    let first_gear = parts.len() as u32;
    parts.extend(gears(&ws));
    let g = build(&parts);
    let c = &g.conveyors[0];
    assert!(c.closed && c.problems.is_empty(), "{:?}", c.problems);
    let outside: Vec<(u32, bool)> = c.wheels.iter().map(|w| (w.part.unwrap(), w.outside)).collect();
    assert_eq!(outside.len(), 3, "{outside:?}");
    assert!(
        outside.contains(&(first_gear + 1, true)) && outside.contains(&(first_gear, false)) && outside.contains(&(first_gear + 2, false)),
        "{outside:?}"
    );
    assert!(c.length_residual.unwrap().abs() < 0.5 * PITCH, "{:?}", c.length_residual);
}

#[test]
fn an_idler_touching_a_run_is_a_wheel_and_a_guide_clear_of_it_is_not() {
    let ws = [W { c: DVec3::ZERO, n: 12, outside: false }, W { c: DVec3::new(240.0, 0.0, 0.0), n: 12, outside: false }];
    let mut parts = loop_links(&path_pins(&ws), &[]);
    let first_gear = parts.len() as u32;
    parts.extend(gears(&ws));
    let top = pin_circle_radius(PITCH, 12);
    let r8 = pin_circle_radius(PITCH, 8);
    // Inside the loop, just under the top run (engaged); and one 3.6 LDU clear of the bottom run.
    parts.push(gear(16, DVec3::new(100.0, top - r8 - 0.3, 0.0)));
    parts.push(gear(16, DVec3::new(140.0, -top + r8 + 3.6, 0.0)));
    let g = build(&parts);
    let c = &g.conveyors[0];
    assert!(c.problems.is_empty(), "{:?}", c.problems);
    let idler: Vec<_> = c.wheels.iter().filter(|w| w.on_run).collect();
    assert_eq!(idler.len(), 1, "{:?}", c.wheels);
    assert_eq!(idler[0].part, Some(first_gear + 2));
    assert!(!idler[0].outside && idler[0].links_per_rev == 8.0);
    assert!(c.length_residual.unwrap().abs() < 0.5 * PITCH, "an idler on a run adds no length: {:?}", c.length_residual);
}

#[test]
fn a_bend_without_wheel_data_is_an_unknown_wheel_and_one_wheel_is_too_few() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(128.0, 0.0, 0.0), n: 8, outside: false }];
    let mut parts = loop_links(&path_pins(&ws), &[]);
    parts.push(gear(16, ws[0].c));
    let g = build(&parts);
    let c = &g.conveyors[0];
    let unknown: Vec<_> = c.wheels.iter().filter(|w| !w.known()).collect();
    assert_eq!(unknown.len(), 1);
    assert!(unknown[0].part.is_none(), "nothing on its axis");
    assert!((unknown[0].links_per_rev - 8.0).abs() < 0.3, "fitted {}", unknown[0].links_per_rev);
    assert!(c.problems.iter().any(|p| matches!(p, ConveyorProblem::UnknownWheel { .. })), "{:?}", c.problems);
    assert!(c.problems.contains(&ConveyorProblem::TooFewWheels), "{:?}", c.problems);
}

#[test]
fn cross_bars_gang_loops_and_a_bar_on_two_links_locks_a_hinge() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(128.0, 0.0, 0.0), n: 8, outside: false }];
    let pins = path_pins(&ws);
    let mut parts = loop_links(&pins, &[]);
    let n = parts.len() as u32;
    // A second loop 40 LDU along the axes, and the wheels of both on shared gears' axes.
    let data = link_data();
    for k in 0..pins.len() {
        parts.push(link(&data, pins[k] + DVec3::Z * 40.0, pins[(k + 1) % pins.len()] + DVec3::Z * 40.0, DVec3::Z, false));
    }
    parts.extend(gears(&ws));
    parts.extend(ws.iter().map(|w| gear(16, w.c + DVec3::Z * 40.0)));
    // A bar (no data) rigid with link 0 of each loop, and another rigid with links 5 and 6 of
    // the first loop.
    let bar = parts.len() as u32;
    parts.push(PartInst { xform: DAffine3::IDENTITY, data: Arc::new(ResolvedPart::default()), bounds: None });
    parts.push(PartInst { xform: DAffine3::IDENTITY, data: Arc::new(ResolvedPart::default()), bounds: None });
    let rigid = |a: u32, b: u32| JointOverride { a, b, kind: ForcedJoint::Rigid };
    let ov = Overrides { joints: vec![rigid(bar, 0), rigid(bar, n), rigid(bar + 1, 5), rigid(bar + 1, 6)], ..Default::default() };
    let (g, problems) = build_with(&parts, &[], &ov);
    assert!(problems.is_empty(), "{problems:?}");
    assert_eq!(g.conveyors.len(), 2);
    let (c0, c1) = (&g.conveyors[0], &g.conveyors[1]);
    assert_eq!((c0.ganged.as_slice(), c1.ganged.as_slice()), (&[1usize][..], &[0usize][..]));
    assert_eq!(c0.attachments, vec![bar, bar + 1]);
    assert_eq!(c1.attachments, vec![bar]);
    assert!(c0.problems.contains(&ConveyorProblem::LocksHinge { part: bar + 1, links: (5, 6) }), "{:?}", c0.problems);
    assert!(
        !c1.problems.iter().any(|p| matches!(p, ConveyorProblem::LocksHinge { .. } | ConveyorProblem::GangMismatch { .. })),
        "{:?}",
        c1.problems
    );
}

#[test]
fn the_path_spaces_pins_one_pitch_apart_on_arcs_and_runs() {
    let ws = [W { c: DVec3::ZERO, n: 8, outside: false }, W { c: DVec3::new(160.0, 0.0, 0.0), n: 12, outside: false }];
    let pins = path_pins(&ws);
    for k in 0..pins.len() {
        let d = pins[k].distance(pins[(k + 1) % pins.len()]);
        assert!((d - PITCH).abs() < 0.2, "pin {k}: {d}");
    }
    // Two 180° wraps (8 + 12 links per turn → 10 links of arc) and two runs.
    let wheels: Vec<PathWheel> = ws
        .iter()
        .map(|w| PathWheel {
            centre: w.c,
            pin_radius: pin_circle_radius(PITCH, w.n),
            links_per_rev: f64::from(w.n),
            outside: false,
            wrap: None,
        })
        .collect();
    let path = ChainPath::new(&wheels, DVec3::Z);
    let (r8, r12) = (pin_circle_radius(PITCH, 8), pin_circle_radius(PITCH, 12));
    let run = (160.0f64.powi(2) - (r12 - r8).powi(2)).sqrt();
    let arcs = (PI + 2.0 * ((r12 - r8) / 160.0).dasin()) / std::f64::consts::TAU * 12.0 * PITCH
        + (PI - 2.0 * ((r12 - r8) / 160.0).dasin()) / std::f64::consts::TAU * 8.0 * PITCH;
    assert!((path.length - (2.0 * run + arcs)).abs() < 1e-9, "{} vs {}", path.length, 2.0 * run + arcs);
}

#[test]
fn no_links_no_conveyors() {
    let g = build(&[gear(16, DVec3::ZERO), gear(24, DVec3::new(50.0, 0.0, 0.0))]);
    assert!(g.conveyors.is_empty());
}

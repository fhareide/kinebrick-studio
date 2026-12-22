//! Golden connectivity tests on hand-built models in `tests/models/conn/`, using the real LDraw
//! library and our `data/` folder. Skipped when no LDraw library is installed (CI sets
//! `LDRAWDIR` to ldraw.org's `complete.zip`).

use kb_connect::{ConnectivityGraph, JointKind, MeshKind, PartInst, build};
use kb_ldraw::{Library, discover, parse_document};
use kb_mesh::{BakeSettings, MeshKey, bake, flatten_scene_with};
use kb_partdata::PartDataStore;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn env() -> Option<&'static (Library, PartDataStore)> {
    static ENV: OnceLock<Option<(Library, PartDataStore)>> = OnceLock::new();
    ENV.get_or_init(|| {
        let cfg = discover();
        if cfg.roots.is_empty() {
            eprintln!("no LDraw library found; skipping golden tests");
            return None;
        }
        let lib = Library::open(cfg, Some(&std::env::temp_dir().join("kb-test-cache"))).ok()?;
        Some((lib, PartDataStore::load(&root().join("data"))))
    })
    .as_ref()
}

/// Loads a test model and builds its graph; returns part names (stems) alongside.
fn load(name: &str) -> Option<(ConnectivityGraph, Vec<String>)> {
    load_parts(name).map(|(g, names, _)| (g, names))
}

/// [`load`], with the parts.
fn load_parts(name: &str) -> Option<(ConnectivityGraph, Vec<String>, Vec<PartInst>)> {
    let (lib, store) = env()?;
    let path = root().join("tests/models/conn").join(name);
    let (doc, _) = parse_document(&std::fs::read(&path).expect("test model"));
    // One-piece mechanisms are split into their pieces, as the app does.
    let scene = flatten_scene_with(lib, Arc::new(doc), Some(&path), &|n| store.is_assembly(n));
    let mut names = Vec::new();
    let parts: Vec<PartInst> = scene
        .instances
        .iter()
        .map(|i| {
            let MeshKey::Library(n) = &i.mesh else { panic!("test models use library parts only") };
            names.push(n.stem().to_string());
            let bounds = bake(lib, n, &BakeSettings::default())
                .map(|m| (glam::DVec3::from(m.bounds_min.map(f64::from)), glam::DVec3::from(m.bounds_max.map(f64::from))));
            PartInst { xform: i.xform, data: store.resolve(lib, n), bounds }
        })
        .collect();
    Some((build(&parts), names, parts))
}

fn same_body(g: &ConnectivityGraph, a: usize, b: usize) -> bool {
    g.cluster_of[a] == g.cluster_of[b]
}

#[test]
fn two_pins_make_beams_rigid() {
    let Some((g, _)) = load("beams_two_pins.ldr") else { return };
    assert!(same_body(&g, 0, 1));
    assert!(!same_body(&g, 0, 2) && !same_body(&g, 0, 3), "pins turn freely");
}

#[test]
fn one_pin_is_a_hinge() {
    let Some((g, _)) = load("beams_one_pin.ldr") else { return };
    assert!(!same_body(&g, 0, 1));
    assert!(g.joints.iter().all(|j| matches!(j.kind, JointKind::Revolute { friction: true, .. })));
}

#[test]
fn axle_and_gear_turn_together_in_the_frame() {
    let Some((g, n)) = load("axle_gear.ldr") else { return };
    assert_eq!((n[4].as_str(), n[5].as_str()), ("3705", "3648b"));
    assert!(same_body(&g, 4, 5), "gear locked on the axle");
    assert!(!same_body(&g, 0, 4), "axle turns in round holes");
    assert!(g.joints.iter().any(|j| (j.a, j.b) == (0, 4) && matches!(j.kind, JointKind::Revolute { .. })));
}

#[test]
fn gears_mesh_on_tilted_axes() {
    let Some((g, n)) = load("gears_tilted.ldr") else { return };
    assert_eq!(g.meshes.len(), 3, "{:?}", g.meshes);
    for (pair, teeth) in [((0, 1), 24.0 / 20.0), ((2, 3), 24.0 / 20.0), ((4, 5), 1.0)] {
        let m = g.meshes.iter().find(|m| (m.a.0, m.b.0) == pair).unwrap_or_else(|| panic!("{pair:?} {n:?}"));
        assert_eq!(m.kind, MeshKind::Bevel);
        assert!((m.ratio.abs() - teeth).abs() < 1e-9, "{pair:?}: {}", m.ratio);
    }
}

#[test]
fn an_8t_tooth_on_tooth_with_a_24t_turns_into_mesh() {
    let Some((g, _, mut parts)) = load_parts("gears_8_24.ldr") else { return };
    let m = &g.meshes[0];
    let turns = kb_connect::mesh_turns(&g, &kb_connect::world_gears(&parts), m.a, m.b);
    let near = |p: u32| {
        g.contacts.iter().filter(|c| c.male == p || c.female == p).map(|c| (c.male, c.female, c.kind, c.point, c.dir)).collect::<Vec<_>>()
    };
    assert_eq!(turns.len(), 1, "8T contacts {:?}\n24T contacts {:?}", near(7), near(5));
    // The 8T has no other mesh, so it turns, by less than half its tooth (22.5°).
    let (p, line, angle) = turns[0];
    assert_eq!(p, 7);
    assert!(angle.abs() <= 22.5f64.to_radians() + 1e-9, "{angle}");
    let about = glam::DAffine3::from_translation(line.point)
        * glam::DAffine3::from_axis_angle(line.dir, angle)
        * glam::DAffine3::from_translation(-line.point);
    parts[7].xform = about * parts[7].xform;
    let g = build(&parts);
    assert_eq!(g.meshes.len(), 1);
    assert!(g.meshes[0].phase_error.unwrap() < 0.05, "{:?}", g.meshes[0].phase_error);
    assert_eq!(g.cluster_of[7], g.cluster_of[6], "still on its axle");
}

#[test]
fn spur_pair_ratio_and_phase() {
    let Some((g, _)) = load("gears_8_24.ldr") else { return };
    assert_eq!(g.meshes.len(), 1);
    let m = &g.meshes[0];
    assert_eq!(m.kind, MeshKind::Spur);
    // Order is by part index: the 24T (part 5) drives the 8T (part 7) three times faster, in the
    // opposite sense (both gear axes point the same way).
    assert_eq!((m.a.0, m.b.0), (5, 7));
    assert!((m.ratio + 3.0).abs() < 1e-9, "{}", m.ratio);
    assert!(m.phase_error.unwrap() > 0.4, "unrotated 8T sits tooth on tooth (checked visually)");

    let Some((g, _)) = load("gears_8_24_half.ldr") else { return };
    assert!(g.meshes[0].phase_error.unwrap() < 0.05, "half-tooth turn meshes cleanly");
}

#[test]
fn studs_join_bricks_and_tiles() {
    let Some((g, _)) = load("bricks.ldr") else { return };
    assert!(same_body(&g, 0, 1), "brick on brick");
    assert!(same_body(&g, 2, 3), "tile on plate");
    assert!(!same_body(&g, 0, 2));
}

#[test]
fn a_stud_in_the_air_under_a_part_joins_nothing() {
    let Some((g, _)) = load("arch_studs.ldr") else { return };
    assert!(same_body(&g, 0, 1), "under the arch's foot");
    assert!(!same_body(&g, 0, 2), "in the air under its span, inside its box");
    assert!(!same_body(&g, 3, 4), "in the open corner of a curved brick");
    assert!(same_body(&g, 3, 5), "under the curved brick itself");
}

#[test]
fn worm_meshes_with_24t() {
    let Some((g, _)) = load("worm_24.ldr") else { return };
    assert!(same_body(&g, 0, 1), "worm locked on its axle");
    assert_eq!(g.meshes.len(), 1);
    assert_eq!(g.meshes[0].kind, MeshKind::Worm);
    assert!((g.meshes[0].ratio.abs() - 1.0 / 24.0).abs() < 1e-6);
}

#[test]
fn axle_locks_into_both_inline_joiners() {
    // Akiyuki's Zig Zag Stairs: a 6L axle bridges two smooth inline joiners (59443).
    let Some((g, names)) = load("axle_joiners.ldr") else { return };
    assert_eq!(names[..3], ["59443", "59443", "3706"]);
    let joint = |a: u32, b: u32| g.joints.iter().find(|j| (j.a, j.b) == (a.min(b), a.max(b))).map(|j| j.kind);
    assert_eq!(joint(2, 1), Some(JointKind::Rigid), "left joiner");
    assert_eq!(joint(2, 0), Some(JointKind::Rigid), "right joiner");
}

#[test]
fn a_turntable_top_turns_on_its_base() {
    // The one-piece 3680c02 is split into top (3679) and base (3680). The brick's studs lock into
    // the base only (the top's box reaches down through the base), and the top turns in it.
    let Some((g, names)) = load("turntable.ldr") else { return };
    let at = |n: &str| names.iter().position(|x| x == n).unwrap_or_else(|| panic!("{n} in {names:?}"));
    let (brick, top, base, plate) = (at("3941"), at("3679"), at("3680"), at("3022"));
    assert!(same_body(&g, brick, base) && same_body(&g, top, plate));
    assert!(!same_body(&g, brick, plate), "the turntable turns");
    let (cb, cp) = (g.cluster_of[base], g.cluster_of[plate]);
    let r = g.relations.iter().find(|r| (r.0, r.1) == (cb.min(cp), cb.max(cp))).expect("top and base are joined");
    let JointKind::Revolute { axis, .. } = r.2 else { panic!("{:?}", r.2) };
    assert!(axis.dir.y.abs() > 0.999 && axis.point.x.abs() < 1e-6 && axis.point.z.abs() < 1e-6, "about its centre: {axis:?}");
}

#[test]
fn a_hinge_brick_top_turns_on_its_base_about_the_hinge() {
    // 3830 on 3831: LDCad's hgBrA group, a round pin in a round hole at the hinge end (x = 0,
    // z = 0), upright. The brick under the base and the plate on the top go with their halves.
    let Some((g, names)) = load("hinge_brick.ldr") else { return };
    let at = |n: &str| names.iter().position(|x| x == n).unwrap_or_else(|| panic!("{n} in {names:?}"));
    let (brick, base, top, plate) = (at("3004"), at("3831"), at("3830"), at("3023"));
    assert!(same_body(&g, brick, base) && same_body(&g, top, plate));
    assert!(!same_body(&g, base, top), "the hinge turns");
    let (cb, ct) = (g.cluster_of[base], g.cluster_of[top]);
    let r = g.relations.iter().find(|r| (r.0, r.1) == (cb.min(ct), cb.max(ct))).expect("top and base are joined");
    let JointKind::Revolute { axis, slides, .. } = r.2 else { panic!("{:?}", r.2) };
    assert!(!slides, "a hinge does not slide");
    assert!(axis.dir.y.abs() > 0.999 && axis.point.x.abs() < 1e-6 && axis.point.z.abs() < 1e-6, "about the hinge: {axis:?}");
}

#[test]
fn a_chain_round_a_16t_and_a_24t_gear_is_one_loop() {
    let Some((g, n)) = load("chain_16_24.ldr") else { return };
    assert_eq!((n[0].as_str(), n[1].as_str()), ("94925", "3648b"));
    assert_eq!(g.conveyors.len(), 1);
    let c = &g.conveyors[0];
    assert!(c.closed && c.problems.is_empty(), "{:?}", c.problems);
    assert_eq!((c.family.as_str(), c.links.len()), ("technic_chain", 25));
    let mut wheels: Vec<(u32, f64)> = c.wheels.iter().map(|w| (w.part.unwrap(), w.links_per_rev)).collect();
    wheels.sort_by_key(|w| w.0);
    assert_eq!(wheels, vec![(0, 8.0), (1, 12.0)]);
    assert!(c.wheels.iter().all(|w| w.known() && !w.outside));
}

#[test]
fn a_tread_round_two_sprockets_is_one_loop() {
    let Some((g, n)) = load("tread_57520.ldr") else { return };
    assert_eq!(n[0], "57520");
    assert_eq!(g.conveyors.len(), 1);
    let c = &g.conveyors[0];
    assert!(c.closed && c.problems.is_empty(), "{:?}", c.problems);
    assert_eq!((c.family.as_str(), c.links.len()), ("tread_5w", 16));
    let mut wheels: Vec<(u32, f64)> = c.wheels.iter().map(|w| (w.part.unwrap(), w.links_per_rev)).collect();
    wheels.sort_by_key(|w| w.0);
    assert_eq!(wheels, vec![(0, 6.0), (1, 6.0)]);
}

#[test]
fn a_60_tooth_turntable_top_turns_on_its_bottom() {
    // The top's skirt turns in the bottom's ring bearing, about the open centre. The axle passed
    // through the centre touches neither.
    let Some((g, names)) = load("turntable-60.ldr") else { return };
    let at = |n: &str| names.iter().position(|x| x == n).unwrap_or_else(|| panic!("{n} in {names:?}"));
    let (bottom, top, axle) = (at("18939"), at("18938"), at("4519"));
    assert!(!same_body(&g, bottom, top), "the turntable turns");
    assert!(g.joints_of(axle as u32).next().is_none(), "the open centre holds no axle");
    let (cb, ct) = (g.cluster_of[bottom], g.cluster_of[top]);
    let r = g.relations.iter().find(|r| (r.0, r.1) == (cb.min(ct), cb.max(ct))).expect("top and bottom are joined");
    let JointKind::Revolute { axis, .. } = r.2 else { panic!("{:?}", r.2) };
    assert!(axis.dir.y.abs() > 0.999 && axis.point.x.abs() < 1e-6 && axis.point.z.abs() < 1e-6, "about its centre: {axis:?}");
}

#[test]
fn a_60_tooth_turntable_meshes_with_a_gear_and_a_worm() {
    // A 24T beside the teeth (pitch radii 75 + 30) and a worm across them (75 + 10).
    let Some((g, names)) = load("turntable-60-gears.ldr") else { return };
    let at = |n: &str| names.iter().position(|x| x == n).unwrap_or_else(|| panic!("{n} in {names:?}"));
    let (top, gear, worm) = (at("18938"), at("3648b"), at("4716"));
    let mesh = |other: usize| {
        g.meshes
            .iter()
            .find(|m| [m.a.0, m.b.0] == [top as u32, other as u32] || [m.a.0, m.b.0] == [other as u32, top as u32])
            .unwrap_or_else(|| panic!("the top meshes with {}: {:?}", names[other], g.meshes))
    };
    let m = mesh(gear);
    assert_eq!(m.kind, MeshKind::Spur);
    // The top (lower part index) drives the 24T 2.5 times faster, the other way round.
    assert!((m.ratio + 2.5).abs() < 1e-9, "{}", m.ratio);
    // A tooth tip of each points at the other until the 24T is turned half a tooth (7.5°).
    assert!(m.phase_error.unwrap() < 0.05, "the 24T sits tooth in gap: {:?}", m.phase_error);
    let m = mesh(worm);
    assert_eq!(m.kind, MeshKind::Worm);
    assert!((m.ratio.abs() - 1.0 / 60.0).abs() < 1e-6, "{}", m.ratio);
}

#[test]
fn a_24014_double_bevel_meshes_like_a_32270() {
    // The centre gear of a Catch and Spin robot turns about X and drives the two side gears at
    // right angles.
    let Some((g, names)) = load("bevel-24014.ldr") else { return };
    assert!(names.iter().all(|n| n == "24014"), "{names:?}");
    let mesh = |side: u32| {
        g.meshes
            .iter()
            .find(|m| [m.a.0, m.b.0] == [side, 2] || [m.a.0, m.b.0] == [2, side])
            .unwrap_or_else(|| panic!("the centre gear meshes with side gear {side}: {:?}", g.meshes))
    };
    for side in [0, 1] {
        let m = mesh(side);
        assert_eq!(m.kind, MeshKind::Bevel);
        assert!((m.ratio.abs() - 1.0).abs() < 1e-9, "{}", m.ratio);
    }
    assert!(!g.meshes.iter().any(|m| [m.a.0, m.b.0] == [0, 1]), "the side gears are two studs apart");
}

#[test]
fn a_28_tooth_turntable_turns_and_meshes_with_a_gear() {
    // The top (99010) turns on the base's ring (99009); a 24T beside it (pitch radii 35 + 30).
    let Some((g, names)) = load("turntable-28-gear.ldr") else { return };
    let at = |n: &str| names.iter().position(|x| x == n).unwrap_or_else(|| panic!("{n} in {names:?}"));
    let (base, top, gear) = (at("99009"), at("99010"), at("3648b"));
    let (cb, ct) = (g.cluster_of[base], g.cluster_of[top]);
    assert_ne!(cb, ct, "the top turns");
    let r = g.relations.iter().find(|r| (r.0, r.1) == (cb.min(ct), cb.max(ct))).expect("top and base are joined");
    let JointKind::Revolute { axis, .. } = r.2 else { panic!("{:?}", r.2) };
    assert!(axis.dir.y.abs() > 0.999 && axis.point.x.abs() < 1e-6 && axis.point.z.abs() < 1e-6, "about its centre: {axis:?}");
    let m = g
        .meshes
        .iter()
        .find(|m| [m.a.0, m.b.0] == [top as u32, gear as u32] || [m.a.0, m.b.0] == [gear as u32, top as u32])
        .unwrap_or_else(|| panic!("the top meshes with the 24T: {:?}", g.meshes));
    assert_eq!(m.kind, MeshKind::Spur);
    assert!((m.ratio.abs() - 28.0 / 24.0).abs() < 1e-9, "{}", m.ratio);
}

#[test]
fn a_crown_gear_meshes_straight_on_and_at_90_degrees() {
    // On parallel axes two studs apart the 24T crown works as a spur gear; the 8T turns 3× as fast.
    let Some((g, names)) = load("crown_8_parallel.ldr") else { return };
    assert_eq!(names, ["3650a", "3647"]);
    assert_eq!(g.meshes.len(), 1, "{:?}", g.meshes);
    let m = &g.meshes[0];
    assert_eq!(m.kind, MeshKind::Spur);
    assert!((m.ratio.abs() - 3.0).abs() < 1e-9 || (m.ratio.abs() - 1.0 / 3.0).abs() < 1e-9, "{}", m.ratio);
    assert!(m.phase_error.unwrap() < 0.05, "the 8T is turned half a tooth: {:?}", m.phase_error);

    // At 90°: the 8T's axle crosses the crown's, its teeth on the crown's.
    let Some((g, _)) = load("crown_8_90.ldr") else { return };
    assert_eq!(g.meshes.len(), 1, "{:?}", g.meshes);
    let m = &g.meshes[0];
    assert_eq!(m.kind, MeshKind::Bevel);
    assert!((m.ratio.abs() - 3.0).abs() < 1e-9 || (m.ratio.abs() - 1.0 / 3.0).abs() < 1e-9, "{}", m.ratio);
}

#[test]
fn a_bush_is_wedged_between_four_studs() {
    // A 3713 stood with its grooved flange on a 3709b, between the four studs round a hole: the
    // studs sit in its grooves, so driving the bush turns the plate with it.
    let Some((g, names)) = load("bush_in_plate.ldr") else { return };
    assert_eq!(names, ["3709b", "3713", "3707", "3709b", "3709b", "3709b", "3709b"]);
    assert!(same_body(&g, 0, 1) && same_body(&g, 0, 2), "the studs hold the bush fast: {:?}", g.joints);
    assert!(!same_body(&g, 2, 3) && same_body(&g, 3, 6), "the axle turns in the base");

    // The hole does not matter: on a plain plate too. Two studs (a 1 x 2 plate) do not hold it,
    // nor do four under the smooth flange.
    let Some((g, names)) = load("bush_studs.ldr") else { return };
    assert_eq!(names, ["3020", "3713", "3023", "3713", "3020", "3713"]);
    assert!(same_body(&g, 0, 1), "between four studs of a plain plate: {:?}", g.joints);
    for (plate, bush, what) in [(2, 3, "on two studs"), (4, 5, "smooth flange down")] {
        assert!(!same_body(&g, plate, bush), "{what}");
        assert!(
            !g.joints.iter().any(|j| [j.a as usize, j.b as usize] == [plate, bush] || [j.a as usize, j.b as usize] == [bush, plate]),
            "{what}: {:?}",
            g.joints
        );
    }

    // The rotor head of 852: the axle turns in the lower plate's hole, and the upper plate turns
    // with it through the bush wedged between its studs (the lower bush is only a stop).
    let Some((g, names)) = load("bush_rotor.ldr") else { return };
    assert_eq!(names, ["3708", "3709b", "3713", "3713", "3709b"]);
    assert!(same_body(&g, 0, 3) && same_body(&g, 0, 4), "axle, bush and rotor plate turn together: {:?}", g.joints);
    assert!(!same_body(&g, 0, 1), "the axle turns in the lower plate");

    // A beam has no studs on top: no connection (a bush on an axle as a spacer stays free).
    let Some((g, names)) = load("bush_on_beam.ldr") else { return };
    assert_eq!(names, ["32524", "3713"]);
    assert!(!same_body(&g, 0, 1) && g.joints.is_empty(), "{:?}", g.joints);
}

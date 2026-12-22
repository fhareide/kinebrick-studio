//! The chain helper: wrapped chains are found by conveyor detection as one closed loop with no
//! problems, and follow their wheels.

use crate::chain::{Chain, ChainWheel, LinkPin, Side, Teeth, default_sides};
use crate::helpers::{self, Helper, Kinds};
use crate::lines::{set_transform, transform};
use crate::*;
use glam::{DAffine3, DVec3};
use kb_connect::{PartInst, build};
use kb_ldraw::{Line, parse_document, write_document};
use kb_math::det::Det;
use kb_partdata::flex::{LinkR, pin_circle_radius};
use kb_partdata::{FeatureR, GearKind, ResolvedPart};
use std::sync::Arc;

fn editor(text: &str) -> Editor {
    Editor::new(EditDoc::new(vec![Arc::new(parse_document(text.as_bytes()).0)]))
}

/// A model of gears at `centres` (axis Z in the gear's frame, here along -Y as LDraw gears
/// often are: turned so their axis is world Z).
fn model(gears: &[(u32, DVec3)]) -> String {
    let mut s = String::from("0 FILE main.ldr\r\n0 Main\r\n");
    for (k, (teeth, c)) in gears.iter().enumerate() {
        s += &format!("0 !KINEBRICK ID g{k}\r\n1 7 {} {} {} 1 0 0 0 1 0 0 0 1 gear{teeth}.dat\r\n", c.x, c.y, c.z);
    }
    s + "0 NOFILE\r\n"
}

fn chain(gears: &[(u32, DVec3)], sides: &[Side]) -> Chain {
    Chain {
        family: "technic_chain".into(),
        part: "3711".into(),
        colour: 0,
        pitch: 16.0,
        rear: DVec3::ZERO,
        front: DVec3::new(0.0, 0.0, 16.0),
        link_axis: DVec3::X,
        links: None,
        swaps: Vec::new(),
        wheels: gears
            .iter()
            .zip(sides)
            .enumerate()
            .map(|(k, ((teeth, _), side))| ChainWheel {
                id: format!("g{k}").into(),
                n: teeth / 2,
                at: DVec3::ZERO,
                axis: DVec3::Z,
                side: *side,
                teeth: Some(Teeth { count: *teeth, tip_deg: 0.0, ref_dir: DVec3::X }),
            })
            .collect(),
    }
}

/// Writes the chain into a model of its gears and returns the editor.
fn wrapped(gears: &[(u32, DVec3)], sides: &[Side]) -> Editor {
    let mut ed = editor(&model(gears));
    let c = chain(gears, sides);
    ed.run("Wrap", |tx| {
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "f1", &c).map(|_| ())
    })
    .unwrap();
    ed
}

/// Connectivity's parts for the model: chain links with the family's pins, gears with a gear
/// feature.
fn parts(ed: &Editor) -> (Vec<PartInst>, usize) {
    let link = Arc::new(ResolvedPart {
        link: Some(LinkR {
            family: "technic_chain".into(),
            pitch: 16.0,
            gear_teeth_per_link: Some(2),
            rear: DVec3::ZERO,
            front: DVec3::new(0.0, 0.0, 16.0),
            axis: DVec3::X,
        }),
        ..Default::default()
    });
    let mut out = Vec::new();
    let mut links = 0;
    for e in &ed.docs()[0].files[0].lines {
        let Line::Ref { xform, file, .. } = &e.line else { continue };
        let data = if matches!(file.stem(), "3711" | "3873") {
            links += 1;
            link.clone()
        } else {
            let teeth: u32 = file.stem().trim_start_matches("gear").parse().unwrap();
            Arc::new(ResolvedPart {
                features: vec![FeatureR::Gear {
                    id: "g".into(),
                    teeth,
                    kind: GearKind::Spur,
                    center: DVec3::ZERO,
                    axis: DVec3::Z,
                    pitch_radius: 1.25 * f64::from(teeth),
                    face_width: 8.0,
                    ref_dir: DVec3::X,
                    tooth_phase_deg: 0.0,
                }],
                ..Default::default()
            })
        };
        out.push(PartInst { xform: *xform, data, bounds: None });
    }
    (out, links)
}

fn assert_runs(ed: &Editor, wheels: usize, outside: usize) {
    let (parts, links) = parts(ed);
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1, "one loop");
    let c = &g.conveyors[0];
    // A wrapped chain may be up to a link loose (never tight): detection reports that as its
    // length, nothing else.
    let other: Vec<_> = c
        .problems
        .iter()
        .filter(|p| !matches!(p, kb_connect::ConveyorProblem::Length { residual } if *residual > 0.0 && *residual < 16.0))
        .collect();
    assert!(c.closed && other.is_empty(), "{:?}", c.problems);
    assert_eq!(c.links.len(), links);
    assert_eq!(c.wheels.len(), wheels, "{:?}", c.wheels);
    assert_eq!(c.wheels.iter().filter(|w| w.outside).count(), outside);
}

#[test]
fn a_16t_and_a_24t_wrapped_run_as_one_loop() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let ed = wrapped(&gears, &[Side::In, Side::In]);
    assert_runs(&ed, 2, 0);
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    assert!(b.intact(ed.doc()));
    let c = Kinds::default().with(crate::chain::WORD, crate::chain::parse).helper(ed.doc(), &b).expect("reads back");
    assert_eq!(c.anchors(), ["g0", "g1"]);
}

#[test]
fn the_chain_is_never_tight_and_at_most_one_link_loose() {
    for d in [100.0, 104.0, 108.0, 113.0, 160.0, 171.5] {
        let gears = [(16, DVec3::ZERO), (24, DVec3::new(d, 0.0, 0.0))];
        let c = chain(&gears, &[Side::In, Side::In]);
        let poses = [DAffine3::IDENTITY, DAffine3::from_translation(gears[1].1)];
        let fit = c.layout(&poses).unwrap().fit;
        assert!(fit.slack >= -1.0 - 1e-9 && fit.slack < 16.0, "{d}: {fit:?}");
        assert!((f64::from(fit.links) * 16.0 - fit.length - fit.slack).abs() < 1e-9);
    }
}

#[test]
fn a_wheel_inside_the_hull_that_reaches_the_chain_is_a_tensioner() {
    let gears =
        [(24, DVec3::ZERO), (24, DVec3::new(200.0, 0.0, 0.0)), (16, DVec3::new(100.0, -20.0, 0.0)), (8, DVec3::new(100.0, -120.0, 0.0))];
    let r = |t: u32| pin_circle_radius(16.0, t / 2);
    let radii: Vec<f64> = gears.iter().map(|g| r(g.0)).collect();
    let centres: Vec<DVec3> = gears.iter().map(|g| g.1).collect();
    // The 16T sits inside the triangle and reaches its top run; the 8T is the corner below.
    let sides = default_sides(&centres, &radii, DVec3::Z);
    assert_eq!(sides, [Some(Side::In), Some(Side::In), Some(Side::Out), Some(Side::In)]);
    let ed = wrapped(&gears, &[Side::In, Side::In, Side::Out, Side::In]);
    assert_runs(&ed, 4, 1);
    // A wheel well inside, reaching neither run, is left out.
    let corners = [DVec3::ZERO, DVec3::new(200.0, 0.0, 0.0), DVec3::new(100.0, -150.0, 0.0), DVec3::new(100.0, -60.0, 0.0)];
    assert_eq!(default_sides(&corners, &[30.9, 30.9, 30.9, 10.0], DVec3::Z)[3], None);
}

#[test]
fn moving_a_wheel_regenerates_the_chain_and_it_still_runs() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let mut ed = wrapped(&gears, &[Side::In, Side::In]);
    let before = String::from_utf8(write_document(&ed.docs()[0])).unwrap();
    let kinds = Kinds::default().with(crate::chain::WORD, crate::chain::parse);
    let wheel = helpers::find_id(ed.doc(), 0, 0, "g1").unwrap();
    ed.run("Move", |tx| {
        let x = transform(tx.doc(), wheel)?;
        let cmd = set_transform(tx.doc(), wheel, DAffine3::from_translation(DVec3::new(40.0, 0.0, 0.0)) * x)?;
        tx.apply(cmd)?;
        let ch = tx.changes().clone();
        assert_eq!(helpers::follow_anchors(tx, &kinds, 0, &ch)?, 1);
        Ok(())
    })
    .unwrap();
    assert_runs(&ed, 2, 0);
    let (_, links) = parts(&ed);
    assert!(links >= 21, "five more links for 80 LDU more path: {links}");
    ed.undo().unwrap();
    assert_eq!(String::from_utf8(write_document(&ed.docs()[0])).unwrap(), before);
}

#[test]
fn a_wheel_and_its_links_moved_in_one_edit_lay_the_chain_out_again() {
    // As Keep this pose writes them: the wheels turned, the links somewhere along the way.
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let mut ed = wrapped(&gears, &[Side::In, Side::In]);
    let kinds = Kinds::default().with(crate::chain::WORD, crate::chain::parse);
    let wheel = helpers::find_id(ed.doc(), 0, 0, "g1").unwrap();
    let links = helpers::blocks(ed.doc(), 0, 0)[0].part_lines(ed.doc());
    ed.run("Keep this pose", |tx| {
        let x = transform(tx.doc(), wheel)?;
        let turn = DAffine3::from_translation(gears[1].1) * DAffine3::from_rotation_z(0.4) * DAffine3::from_translation(-gears[1].1);
        let cmd = set_transform(tx.doc(), wheel, turn * x)?;
        tx.apply(cmd)?;
        for &at in &links {
            let x = transform(tx.doc(), at)?;
            let cmd = set_transform(tx.doc(), at, DAffine3::from_translation(DVec3::new(-7.0, 0.0, 0.0)) * x)?;
            tx.apply(cmd)?;
        }
        let ch = tx.changes().clone();
        assert_eq!(helpers::follow_anchors(tx, &kinds, 0, &ch)?, 1, "intact when the edit began");
        Ok(())
    })
    .unwrap();
    assert_runs(&ed, 2, 0);
    assert!(helpers::blocks(ed.doc(), 0, 0)[0].intact(ed.doc()));
}

#[test]
fn wheels_that_are_not_parallel_or_not_in_one_plane_are_reported() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let c = chain(&gears, &[Side::In, Side::In]);
    let tilted = [DAffine3::IDENTITY, DAffine3::from_translation(gears[1].1) * DAffine3::from_rotation_y(0.2)];
    assert!(c.layout(&tilted).unwrap_err().contains("not parallel"));
    let off = [DAffine3::IDENTITY, DAffine3::from_translation(gears[1].1 + DVec3::new(0.0, 0.0, 20.0))];
    assert!(c.layout(&off).unwrap_err().contains("out of the chain's plane"));
}

#[test]
fn links_face_the_wheels_with_their_plus_y_side() {
    // Built models (chains and treads alike) have each link's +Y side towards the loop's inside;
    // the chain's pins run along +Z, the tread's along -Z.
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let poses = [DAffine3::IDENTITY, DAffine3::from_translation(gears[1].1)];
    for front in [DVec3::new(0.0, 0.0, 16.0), DVec3::new(0.0, 0.0, -16.0)] {
        let c = Chain { front, ..chain(&gears, &[Side::In, Side::In]) };
        let layout = c.layout(&poses).unwrap();
        let links = c.links(&layout);
        for x in &links {
            let pin = x.transform_point3(DVec3::ZERO);
            let next = x.transform_point3(front);
            assert!(pin.distance(next) > 15.0, "pins one pitch apart");
            // Towards the inside: from the pins' middle towards the line between the wheels.
            let mid = (pin + next) * 0.5;
            let inward = (DVec3::new(mid.x.clamp(0.0, 160.0), 0.0, 0.0) - mid).normalize_or_zero();
            let y = x.matrix3 * DVec3::Y;
            if inward != DVec3::ZERO {
                assert!(y.dot(inward) > 0.5, "front {front}: +Y {y} at {mid} should face {inward}");
            }
        }
    }
}

#[test]
fn the_pins_sit_between_the_teeth_and_the_other_gears_turn_to_match() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0)), (8, DVec3::new(80.0, -90.0, 0.0))];
    let c = chain(&gears, &[Side::In, Side::In, Side::In]);
    let mut poses: Vec<DAffine3> = gears.iter().map(|g| DAffine3::from_translation(g.1)).collect();
    // Gears turned anyhow on their axles.
    poses[0] *= DAffine3::from_rotation_z(0.31);
    poses[1] *= DAffine3::from_rotation_z(-0.07);
    poses[2] *= DAffine3::from_rotation_z(1.3);
    let turns = c.turns(&poses).unwrap();
    assert!(turns[0].abs() < 1e-3, "the chain is placed on the first gear: {turns:?}");
    for (k, t) in turns.iter().enumerate() {
        let half_tooth = std::f64::consts::PI / f64::from(gears[k].0);
        assert!(t.abs() <= half_tooth + 1e-9, "gear {k} turns at most half a tooth: {t}");
        poses[k] *= DAffine3::from_rotation_z(*t);
    }
    let after = c.turns(&poses).unwrap();
    assert!(after.iter().all(|t| t.abs() < 2e-3), "all meshed after turning: {after:?}");
    // Every pin round the first gear is half a tooth from a tooth tip (in a gap).
    let layout = c.layout(&poses).unwrap();
    let pitch = std::f64::consts::TAU / 16.0;
    let offs: Vec<f64> = c
        .pins(&layout)
        .iter()
        .map(|p| poses[0].inverse().transform_point3(*p))
        .filter(|l| (l.truncate().length() - pin_circle_radius(16.0, 8)).abs() < 1.0)
        .map(|l| (l.y.datan2(l.x) / pitch).rem_euclid(1.0))
        .collect();
    assert!(offs.len() >= 3, "pins round the gear: {offs:?}");
    let mean = offs.iter().sum::<f64>() / offs.len() as f64;
    assert!((mean - 0.5).abs() < 0.05, "pins half a tooth from the tips on average: {offs:?}");
    // The slack is spread over every link (as the simulation runs them), so the pins drift a
    // little round a gear: here about 1/40 of a tooth a link.
    assert!(offs.iter().all(|o| (o - 0.5).abs() < 0.15), "{offs:?}");
}

#[test]
fn the_intent_reads_back() {
    let c = chain(&[(16, DVec3::ZERO), (24, DVec3::X)], &[Side::In, Side::Out]);
    assert_eq!(Chain::parse(&c.intent()), Some(c));
}

#[test]
fn two_links_more_hang_in_a_sag_on_the_lowest_run_and_the_chain_still_runs() {
    // Two gears side by side; LDraw's +Y is down, so the run at the larger y is the lower one.
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let poses: Vec<DAffine3> = gears.iter().map(|g| DAffine3::from_translation(g.1)).collect();
    let tight = chain(&gears, &[Side::In, Side::In]);
    let fit = tight.layout(&poses).unwrap().fit;
    let loose = Chain { links: Some(fit.links + 2), ..tight.clone() };
    let layout = loose.layout(&poses).unwrap();
    assert!(layout.fit.slack > 16.0 && layout.fit.sag > 10.0, "{:?}", layout.fit);
    // Its pins are a pitch apart (the sag leaves the wheels smoothly: no kink shortens a link),
    // and the low run hangs below the gears' pin circles.
    let pins = loose.pins(&layout);
    for k in 0..pins.len() {
        let d = pins[k].distance(pins[(k + 1) % pins.len()]);
        assert!((d - 16.0).abs() < 0.3, "pins {k}: {d}");
    }
    let low = pins.iter().map(|p| p.y).fold(f64::MIN, f64::max);
    let r = pin_circle_radius(16.0, 12);
    assert!(low > r + 10.0, "the sag hangs down: lowest pin at y {low}, pin circle {r}");
    assert!(pins.iter().map(|p| p.y).fold(f64::MAX, f64::min) > -r - 1.0, "the top run stays tight");
    // Written into the model, it is still one loop with its two wheels; the simulation sags it
    // the same way.
    let mut ed = editor(&model(&gears));
    ed.run("Wrap", |tx| {
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "f1", &loose).map(|_| ())
    })
    .unwrap();
    let (parts, n) = parts(&ed);
    assert_eq!(n as u32, fit.links + 2);
    let g = build(&parts);
    assert_eq!(g.conveyors.len(), 1);
    assert_eq!(
        g.conveyors[0].wheels.len(),
        2,
        "the sag is no wheel: {:?} {:?}",
        g.conveyors[0].problems,
        g.conveyors[0].wheels.iter().map(|w| (w.part, w.pin_radius, w.wrap.to_degrees(), w.outside)).collect::<Vec<_>>()
    );
    let wheels: Vec<kb_connect::PathWheel> = g.conveyors[0].wheels.iter().map(kb_connect::PathWheel::from).collect();
    let path = kb_connect::ChainPath::new(&wheels, g.conveyors[0].normal).hang(layout.fit.slack, 16.0, DVec3::Y);
    assert!((path.sag_depth() - layout.fit.sag).abs() < 0.5, "{} vs {}", path.sag_depth(), layout.fit.sag);
}

#[test]
fn a_link_fewer_stretches_the_chain_only_as_far_as_links_stretch() {
    // 30 links of 16 round a path of 30 × 16 + 7: one fewer than fit, 1.5 % stretched, is fine;
    // a path two links longer is not.
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let poses: Vec<DAffine3> = gears.iter().map(|g| DAffine3::from_translation(g.1)).collect();
    let c = chain(&gears, &[Side::In, Side::In]);
    let fit = c.layout(&poses).unwrap().fit;
    let need = fit.length / 16.0;
    let fewer = Chain { links: Some(fit.links - 1), ..c.clone() };
    match fewer.layout(&poses) {
        Ok(l) => {
            let s = l.fit.stretch(16.0);
            assert!(s > 0.0 && s <= crate::chain::MAX_STRETCH && l.fit.sag == 0.0, "{:?}", l.fit);
        }
        Err(e) => assert!(need - f64::from(fit.links - 1) > f64::from(fit.links - 1) * crate::chain::MAX_STRETCH, "{e}"),
    }
    let far_too_few = Chain { links: Some(fit.links - 3), ..c };
    let e = far_too_few.layout(&poses).unwrap_err();
    assert!(e.contains("too few"), "{e}");
    // The count is kept in the intent.
    let kept = Chain { links: Some(40), ..chain(&gears, &[Side::In, Side::In]) };
    assert_eq!(Chain::parse(&kept.intent()).unwrap().links, Some(40));
}

fn swap_to(part: &str, rear: DVec3, front: DVec3) -> LinkPin {
    LinkPin { part: part.into(), rear, front, axis: DVec3::X }
}

#[test]
fn swapped_links_read_back_in_order() {
    let mut c = chain(&[(16, DVec3::ZERO), (24, DVec3::X)], &[Side::In, Side::Out]);
    c.swap(7, Some(swap_to("3873", DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0))));
    c.swap(2, Some(swap_to("14696", DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0))));
    assert_eq!(c.swaps.iter().map(|w| w.index).collect::<Vec<_>>(), [2, 7]);
    assert_eq!(Chain::parse(&c.intent()), Some(c));
}

#[test]
fn a_swap_to_the_chain_part_is_plain_and_a_new_chain_part_keeps_the_others() {
    let mut c = chain(&[(16, DVec3::ZERO), (24, DVec3::X)], &[Side::In, Side::Out]);
    let pins = (DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0));
    c.swap(1, Some(swap_to("3873", pins.0, pins.1)));
    c.swap(4, Some(swap_to("3249", pins.0, pins.1)));
    c.swap(5, Some(swap_to("3711", pins.0, pins.1)));
    assert_eq!(c.swaps.len(), 2, "3711 is the chain's own part");
    c.swap(4, None);
    assert_eq!(c.swaps.iter().map(|w| w.part.as_ref().unwrap().part.as_str()).collect::<Vec<_>>(), ["3873"]);
    // The whole chain becomes 3873: link 1 is now plain.
    c.swap(2, Some(swap_to("14696", pins.0, pins.1)));
    c.set_part("3873", pins.0, pins.1, DVec3::X);
    assert_eq!(c.part, "3873");
    assert_eq!(c.swaps.iter().map(|w| (w.index, w.part.as_ref().unwrap().part.as_str())).collect::<Vec<_>>(), [(2, "14696")]);
    assert_eq!(c.link_part(2).0, "14696");
    assert_eq!(c.link_part(1).0, "3873");
}

#[test]
fn swapped_links_are_generated_in_place_and_the_chain_still_runs() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let mut ed = editor(&model(&gears));
    let mut c = chain(&gears, &[Side::In, Side::In]);
    let plain = c.links(&c.layout(&[DAffine3::IDENTITY, DAffine3::from_translation(gears[1].1)]).unwrap());
    c.swap(3, Some(swap_to("3873", DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0))));
    // A link whose pins run the other way round still lands on the same two pins.
    c.swap(6, Some(swap_to("3873", DVec3::new(0.0, 0.0, 16.0), DVec3::ZERO)));
    // Past the chain's end: kept, not generated.
    c.swap(500, Some(swap_to("3873", DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0))));
    ed.run("Wrap", |tx| {
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "f1", &c).map(|_| ())
    })
    .unwrap();
    let links: Vec<(DAffine3, String)> = ed.docs()[0].files[0]
        .lines
        .iter()
        .filter_map(|e| match &e.line {
            Line::Ref { xform, file, .. } if !file.stem().starts_with("gear") => Some((*xform, file.stem().to_string())),
            _ => None,
        })
        .collect();
    assert_eq!(links.len(), plain.len());
    for (k, (x, part)) in links.iter().enumerate() {
        assert_eq!(part, if k == 3 || k == 6 { "3873" } else { "3711" }, "link {k}");
        let (_, rear, front, _) = c.link_part(k as u32);
        let pins = [x.transform_point3(rear), x.transform_point3(front)];
        let want = [plain[k].transform_point3(DVec3::ZERO), plain[k].transform_point3(DVec3::new(0.0, 0.0, 16.0))];
        assert!(pins[0].distance(want[0]) < 1e-2 && pins[1].distance(want[1]) < 1e-2, "link {k}: {pins:?} vs {want:?}");
    }
    assert_runs(&ed, 2, 0);
    // The swaps are in the file and come back with the chain.
    let b = helpers::find_block(ed.doc(), 0, "f1").unwrap();
    assert_eq!(Chain::parse(&b.intent(ed.doc())).unwrap().swaps, c.swaps);
}

#[test]
fn swapped_links_stay_swapped_when_a_wheel_moves() {
    let gears = [(16, DVec3::ZERO), (24, DVec3::new(160.0, 0.0, 0.0))];
    let mut ed = editor(&model(&gears));
    let mut c = chain(&gears, &[Side::In, Side::In]);
    c.swap(2, Some(swap_to("3873", DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0))));
    ed.run("Wrap", |tx| {
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "f1", &c).map(|_| ())
    })
    .unwrap();
    let kinds = Kinds::default().with(crate::chain::WORD, crate::chain::parse);
    let gear = helpers::find_id(ed.doc(), 0, 0, "g1").unwrap();
    ed.run("Move", |tx| {
        let x = transform(tx.doc(), gear)?;
        let cmd = set_transform(tx.doc(), gear, DAffine3::from_translation(DVec3::new(48.0, 0.0, 0.0)) * x)?;
        tx.apply(cmd)?;
        let ch = tx.changes().clone();
        helpers::follow_anchors(tx, &kinds, 0, &ch).map(|_| ())
    })
    .unwrap();
    let stems: Vec<String> = ed.docs()[0].files[0]
        .lines
        .iter()
        .filter_map(|e| match &e.line {
            Line::Ref { file, .. } if !file.stem().starts_with("gear") => Some(file.stem().to_string()),
            _ => None,
        })
        .collect();
    assert!(stems.len() > 20);
    assert_eq!(stems.iter().filter(|s| *s == "3873").count(), 1);
    assert_eq!(stems[2], "3873");
    assert_runs(&ed, 2, 0);
}

#[test]
fn a_run_of_links_goes_the_short_way_round() {
    use crate::chain::link_run;
    assert_eq!(link_run(10, 2, 5), [2, 3, 4, 5]);
    assert_eq!(link_run(10, 5, 2), [2, 3, 4, 5], "either way it is clicked");
    assert_eq!(link_run(10, 8, 1), [8, 9, 0, 1], "across the loop's seam");
    assert_eq!(link_run(10, 3, 3), [3]);
    assert_eq!(link_run(0, 3, 4), Vec::<u32>::new());
}

#[test]
fn every_nth_link_goes_once_round_from_the_link_given() {
    use crate::chain::every_nth;
    assert_eq!(every_nth(10, 2, 0), [0, 2, 4, 6, 8], "alternate links");
    assert_eq!(every_nth(10, 2, 1), [1, 3, 5, 7, 9]);
    assert_eq!(every_nth(12, 4, 6), [2, 6, 10], "from a link past the start, wrapping round");
    // 3 doesn't divide 10: the gap where the loop closes is shorter.
    assert_eq!(every_nth(10, 3, 0), [0, 3, 6, 9]);
    assert_eq!(every_nth(10, 1, 4).len(), 10);
    assert_eq!(every_nth(10, 0, 4), Vec::<u32>::new());
}

#[test]
fn a_link_takes_a_colour_of_its_own_with_or_without_a_part_of_its_own() {
    let mut c = chain(&[(16, DVec3::ZERO), (24, DVec3::X)], &[Side::In, Side::Out]);
    let pins = (DVec3::ZERO, DVec3::new(0.0, 0.0, 16.0));
    c.recolour(3, Some(4));
    c.swap(5, Some(swap_to("3249", pins.0, pins.1)));
    c.recolour(5, Some(14));
    assert_eq!((c.link_colour(3), c.link_part(3).0), (4, "3711"));
    assert_eq!((c.link_colour(5), c.link_part(5).0), (14, "3249"));
    assert_eq!(c.link_colour(4), 0);
    assert_eq!(Chain::parse(&c.intent()), Some(c.clone()), "{:?}", c.intent());
    // A colour-only link keeps its colour when the chain's part changes, and follows the part.
    c.set_part("3873", pins.0, pins.1, DVec3::X);
    assert_eq!((c.link_colour(3), c.link_part(3).0), (4, "3873"));
    // The chain's own colour, or none, makes it plain again; part 3249 stays on link 5.
    c.recolour(3, Some(0));
    c.recolour(5, None);
    assert_eq!(c.swaps.len(), 1);
    assert_eq!(c.swapped_parts(), 1);
}

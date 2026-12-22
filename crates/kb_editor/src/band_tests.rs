//! The band helper: its length round two pulleys, its shape as an embedded member, a plain model
//! becoming MPD content for it (and back on undo), and following its pulleys.

use crate::band::{Band, BandMode, BandPulley};
use crate::chain::Side;
use crate::helpers::{self, Helper, Kinds};
use crate::lines::{set_transform, transform};
use crate::*;
use glam::{DAffine3, DVec3};
use kb_ldraw::{parse_document, write_document};
use kb_math::det::Det;
use std::sync::Arc;

fn editor(text: &str) -> Editor {
    Editor::new(EditDoc::new(vec![Arc::new(parse_document(text.as_bytes()).0)]))
}

fn bytes(ed: &Editor) -> String {
    String::from_utf8(write_document(&ed.docs()[0])).unwrap()
}

/// A plain model with a 38 and a 6.75 groove pulley `d` apart along X, axes along Z.
fn model(d: f64) -> String {
    format!(
        "0 Pulleys\r\n0 !KINEBRICK ID q1\r\n1 7 0 0 0 1 0 0 0 1 0 0 0 1 pulley38.dat\r\n0 !KINEBRICK ID q2\r\n1 7 {d} 0 0 1 0 0 0 1 0 0 0 1 pulley7.dat\r\n"
    )
}

fn band() -> Band {
    let p = |id: &str, r: f64| BandPulley { id: id.into(), r, at: DVec3::ZERO, axis: DVec3::Z, side: Side::In };
    Band {
        part: "85545".into(),
        colour: 0,
        length: std::f64::consts::TAU * 32.5,
        thickness: 2.0,
        stretch: 1.5,
        file: "kb-b1.dat".into(),
        pulleys: vec![p("q1", 38.0), p("q2", 6.75)],
        mode: None,
    }
}

#[test]
fn a_band_keeps_its_mode_through_its_lines() {
    let b = Band { mode: Some(BandMode::Spring), ..band() };
    let back = Band::parse(&b.intent()).expect("it reads back");
    assert_eq!(back.mode, Some(BandMode::Spring));
    assert_eq!(Band::parse(&band().intent()).expect("it reads back").mode, None);
}

/// An open belt's length round two circles of radii `r1`, `r2` with centres `d` apart.
fn open_belt(r1: f64, r2: f64, d: f64) -> f64 {
    let (big, small) = (r1.max(r2), r1.min(r2));
    let a = ((big - small) / d).dasin();
    2.0 * (d * d - (big - small).powi(2)).sqrt() + std::f64::consts::PI * (big + small) + 2.0 * (big - small) * a
}

#[test]
fn the_band_runs_the_open_belt_length_on_its_centreline() {
    let b = band();
    let poses = [DAffine3::IDENTITY, DAffine3::from_translation(DVec3::new(150.0, 0.0, 0.0))];
    let l = b.layout(&poses).unwrap();
    let expect = open_belt(40.0, 8.75, 150.0);
    assert!((l.length - expect).abs() < 0.2, "{} vs {expect}", l.length);
    assert!(!l.twisted);
    assert!((l.stretch - expect / b.length).abs() < 1e-3);
    // The tube: every vertex one thickness from the centreline.
    let member = b.member(&l);
    let quads: Vec<&String> = member.iter().filter(|t| t.starts_with("4 ")).collect();
    assert!(quads.len() >= 12 * 8 && quads.len().is_multiple_of(8));
    assert_tube(&l, &member, 2.0);
}

#[test]
fn a_plain_model_becomes_mpd_for_its_first_band_and_undo_brings_it_back() {
    let src = model(150.0);
    let mut ed = editor(&src);
    ed.run("Add band", |tx| {
        tx.make_mpd(0, "pulleys.ldr")?;
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "b1", &band()).map(|_| ())
    })
    .unwrap();
    let out = bytes(&ed);
    assert!(out.starts_with("0 FILE pulleys.ldr\r\n0 Pulleys\r\n"), "{out}");
    assert!(out.contains("1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat"), "{out}");
    assert!(out.contains("\r\n0 FILE kb-b1.dat\r\n0 ~85545 stretched"), "{}", &out[out.len().saturating_sub(400)..]);
    // Read back from its bytes: MPD with the model and the band's member, the helper intact.
    let again = editor(&out);
    assert!(again.docs()[0].is_mpd);
    assert_eq!(again.docs()[0].files.len(), 2);
    let b = helpers::blocks(again.doc(), 0, 0).remove(0);
    assert!(b.intact(again.doc()));
    assert_eq!(Band::parse(&b.intent(again.doc())).unwrap(), band());
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src, "plain again, byte for byte");
    assert!(!ed.docs()[0].is_mpd);
}

#[test]
fn moving_a_pulley_lays_the_band_out_again_in_its_member() {
    let mut ed = editor(&model(150.0));
    ed.run("Add band", |tx| {
        tx.make_mpd(0, "pulleys.ldr")?;
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "b1", &band()).map(|_| ())
    })
    .unwrap();
    let before = bytes(&ed);
    let kinds = Kinds::default().with(crate::band::WORD, crate::band::parse);
    let pulley = helpers::find_id(ed.doc(), 0, 0, "q2").unwrap();
    ed.run("Move", |tx| {
        let x = transform(tx.doc(), pulley)?;
        let cmd = set_transform(tx.doc(), pulley, DAffine3::from_translation(DVec3::new(60.0, 0.0, 0.0)) * x)?;
        tx.apply(cmd)?;
        let ch = tx.changes().clone();
        assert_eq!(helpers::follow_anchors(tx, &kinds, 0, &ch)?, 1);
        Ok(())
    })
    .unwrap();
    let out = bytes(&ed);
    assert_eq!(out.matches("0 FILE kb-b1.dat").count(), 1, "the member is replaced");
    assert_ne!(out, before);
    // Its vertices now reach past the moved pulley's groove (x up to 210 + 6.75 + 2 + 2).
    let reach = out
        .lines()
        .filter(|t| t.starts_with("4 "))
        .flat_map(|t| t.split_whitespace().skip(2).step_by(3).map(|x| x.parse::<f64>().unwrap()).collect::<Vec<_>>())
        .fold(f64::MIN, f64::max);
    assert!((reach - (210.0 + 6.75 + 4.0)).abs() < 0.5, "{reach}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), before);
}

#[test]
fn a_band_runs_at_a_slant_between_offset_grooves_but_not_a_steep_one() {
    let b = band();
    let at = |x: f64, z: f64| DAffine3::from_translation(DVec3::new(x, 0.0, z));
    // Half a stud apart along the axles, 100 LDU apart: a gentle slant (8094's arm).
    assert!(b.layout(&[at(0.0, 0.0), at(100.0, 10.0)]).is_ok());
    // The same offset over 30 LDU is too steep.
    let e = b.layout(&[at(0.0, 0.0), at(30.0, 10.0)]).unwrap_err();
    assert!(e.contains("out of the band's plane"), "{e}");
}

/// Every vertex of the tube `member` is about `thickness` from the layout's centreline.
fn assert_tube(l: &crate::band::BandLayout, member: &[String], thickness: f64) {
    let near = |p: DVec3| {
        let n = l.points.len();
        (0..n)
            .map(|k| {
                let (a, b) = (l.points[k], l.points[(k + 1) % n]);
                let t = ((p - a).dot(b - a) / (b - a).length_squared().max(1e-12)).clamp(0.0, 1.0);
                p.distance(a + (b - a) * t)
            })
            .fold(f64::INFINITY, f64::min)
    };
    for q in member.iter().filter(|t| t.starts_with("4 ")).step_by(7).take(80) {
        let v: Vec<f64> = q.split_whitespace().skip(2).map(|x| x.parse().unwrap()).collect();
        for p in v.chunks(3) {
            let p = DVec3::new(p[0], p[1], p[2]);
            assert!((near(p) - thickness).abs() < 0.15, "vertex {p} is {} from the centreline", near(p));
        }
    }
}

/// A 38 pulley turning about Z at the origin, and a 6.75 one `d` along X and `h` up, turning
/// about Y: a quarter-turn drive.
fn quarter_turn(d: f64, h: f64) -> (Band, [DAffine3; 2]) {
    let b = band();
    let up = DAffine3::from_cols(DVec3::X, DVec3::NEG_Z, DVec3::Y, DVec3::new(d, h, 0.0));
    (b, [DAffine3::IDENTITY, up])
}

#[test]
fn a_band_twists_between_two_pulleys_square_to_each_other() {
    let (b, poses) = quarter_turn(150.0, 40.0);
    let l = b.layout(&poses).unwrap();
    assert!(l.twisted);
    // Longer than twice the distance between the grooves, shorter than that plus both grooves.
    let dist = DVec3::new(150.0, 40.0, 0.0).length();
    let round = std::f64::consts::TAU * (40.0 + 8.75);
    assert!(l.length > 2.0 * dist && l.length < 2.0 * dist + round, "{}", l.length);
    // The loop closes: no gap between its samples.
    let n = l.points.len();
    let gap = (0..n).map(|k| l.points[k].distance(l.points[(k + 1) % n])).fold(0.0, f64::max);
    assert!(gap < 4.0, "gap {gap}");
    // Each run touches both grooves: square to the radius where it meets each.
    let (ca, cb) = (DVec3::ZERO, DVec3::new(150.0, 40.0, 0.0));
    let touch = |p: DVec3, c: DVec3, n: DVec3, r: f64| ((p - c).reject_from(n).length() - r).abs() < 0.05;
    let on_a = l.points.iter().filter(|p| touch(**p, ca, DVec3::Z, 40.0)).count();
    let on_b = l.points.iter().filter(|p| touch(**p, cb, DVec3::Y, 8.75)).count();
    assert!(on_a > 10 && on_b > 3, "{on_a} on the big groove, {on_b} on the small");
    assert_tube(&l, &b.member(&l), 2.0);
}

#[test]
fn a_twisted_band_turns_both_pulleys_with_its_run() {
    let (b, poses) = quarter_turn(150.0, 40.0);
    let l = b.layout(&poses).unwrap();
    let (ca, cb) = (DVec3::ZERO, DVec3::new(150.0, 40.0, 0.0));
    // The first run leaves the big groove and meets the small one: the grooves' surfaces, each
    // turning about its axis as given, move the same way along it.
    let start = l.points[0];
    let end = (1..l.points.len()).map(|k| l.points[k]).find(|p| ((*p - cb).reject_from(DVec3::Y).length() - 8.75).abs() < 0.05).unwrap();
    let run = (end - start).normalize();
    let va = l.axes[0].cross(start - ca).dot(run);
    let vb = l.axes[1].cross(end - cb).dot(run);
    assert!(va * vb > 0.0 && va.abs() > 1.0 && vb.abs() > 1.0, "{va} {vb}");
}

#[test]
fn three_pulleys_out_of_line_are_no_twisted_band() {
    let (mut b, poses) = quarter_turn(150.0, 40.0);
    b.pulleys.push(b.pulleys[0].clone());
    let e = b.layout(&[poses[0], poses[1], DAffine3::from_translation(DVec3::new(0.0, 0.0, 200.0))]).unwrap_err();
    assert!(e.contains("two pulleys only"), "{e}");
}

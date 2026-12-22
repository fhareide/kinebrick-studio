use super::*;
use glam::{DMat4, DVec2};
use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

/// A library with a 1×1 brick-sized box, a 400 LDU floor plate and a ramp, and no part data.
fn engine() -> (tempfile::TempDir, Engine) {
    let dir = tempfile::tempdir().unwrap();
    let parts = dir.path().join("parts");
    std::fs::create_dir_all(&parts).unwrap();
    std::fs::write(
        parts.join("box.dat"),
        "0 Box\r\n0 !LDRAW_ORG Part\r\n\
         4 16 -10 0 -10 10 0 -10 10 0 10 -10 0 10\r\n\
         4 16 -10 -24 -10 10 -24 -10 10 -24 10 -10 -24 10\r\n",
    )
    .unwrap();
    std::fs::write(
        dir.path().join("LDConfig.ldr"),
        "0 !COLOUR Blue CODE 1 VALUE #0055BF EDGE #333333\r\n0 !COLOUR Red CODE 4 VALUE #C91A09 EDGE #333333\r\n",
    )
    .unwrap();
    std::fs::write(parts.join("ramp.dat"), "0 Ramp\r\n0 !LDRAW_ORG Part\r\n4 16 -200 -120 -100 200 -20 -100 200 -20 100 -200 -120 100\r\n")
        .unwrap();
    std::fs::write(
        parts.join("tray.dat"),
        "0 Tray\r\n0 !LDRAW_ORG Part\r\n\
         4 16 -200 0 -200 200 0 -200 200 0 200 -200 0 200\r\n\
         4 16 -200 0 -200 200 0 -200 200 -160 -200 -200 -160 -200\r\n\
         4 16 -200 0 200 200 0 200 200 -160 200 -200 -160 200\r\n\
         4 16 -200 0 -200 -200 0 200 -200 -160 200 -200 -160 -200\r\n\
         4 16 200 0 -200 200 0 200 200 -160 200 200 -160 -200\r\n",
    )
    .unwrap();
    // A closed 2 x 2 stud block, one brick tall (top at -24).
    std::fs::write(
        parts.join("block.dat"),
        "0 Block\r\n0 !LDRAW_ORG Part\r\n\
         4 16 -20 -24 -20 20 -24 -20 20 -24 20 -20 -24 20\r\n\
         4 16 -20 0 -20 -20 0 20 20 0 20 20 0 -20\r\n\
         4 16 -20 0 -20 20 0 -20 20 -24 -20 -20 -24 -20\r\n\
         4 16 -20 0 20 -20 -24 20 20 -24 20 20 0 20\r\n\
         4 16 -20 0 -20 -20 -24 -20 -20 -24 20 -20 0 20\r\n\
         4 16 20 0 -20 20 0 20 20 -24 20 20 -24 -20\r\n",
    )
    .unwrap();
    std::fs::write(parts.join("floor.dat"), "0 Floor\r\n0 !LDRAW_ORG Part\r\n4 16 -200 0 -200 200 0 -200 200 0 200 -200 0 200\r\n")
        .unwrap();
    let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
    let lib = Arc::new(Library::open(cfg, None).unwrap());
    let e = Engine::with(lib, Arc::new(PartDataStore::default()), Arc::new(MeshCache::new(None)));
    (dir, e)
}

fn at(x: f64, y: f64, z: f64) -> DAffine3 {
    DAffine3::from_translation(DVec3::new(x, y, z))
}

#[test]
fn a_loaded_model_has_its_parts_meshes_and_rest_poses() {
    let (_d, e) = engine();
    let w = e.from_text(None, b"0 M\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 box.dat\r\n1 1 40 0 0 1 0 0 0 1 0 0 0 1 box.dat\r\n");
    let parts = w.parts();
    assert_eq!(parts.len(), 2);
    assert_eq!(parts[0].mesh, parts[1].mesh, "same part, one mesh");
    assert_eq!(w.mesh_count(), 1);
    assert!(w.mesh(parts[0].mesh).is_some_and(|m| m.triangle_count() >= 4));
    assert_eq!(parts[1].rest.translation, DVec3::new(40.0, 0.0, 0.0));
    assert_eq!((parts[0].rgba, parts[1].rgba), ([0xC9, 0x1A, 0x09, 255], [0x00, 0x55, 0xBF, 255]));
    let s = w.snapshot();
    assert_eq!(s.parts, vec![parts[0].rest, parts[1].rest], "at rest before anything runs");
}

#[test]
fn add_move_remove_with_undo_and_redo() {
    let (_d, e) = engine();
    let mut w = e.new_world();
    assert!(w.parts().is_empty());
    let a = w.add_part("box.dat", ColorCode(4), at(0.0, 0.0, 0.0)).unwrap();
    let b = w.add_part("box.dat", ColorCode(1), at(20.0, -24.0, 0.0)).unwrap();
    assert_eq!((a, b), (0, 1));
    w.move_part(b, at(60.0, -24.0, 10.0)).unwrap();
    assert_eq!(w.parts()[1].rest.translation, DVec3::new(60.0, -24.0, 10.0));
    w.remove_part(a).unwrap();
    assert_eq!(w.parts().len(), 1);
    assert_eq!(w.parts()[0].colour, ColorCode(1));

    assert!(w.undo(), "the remove");
    assert_eq!(w.parts().len(), 2);
    assert!(w.undo(), "the move");
    assert_eq!(w.parts()[1].rest.translation, DVec3::new(20.0, -24.0, 0.0));
    assert!(w.redo());
    assert_eq!(w.parts()[1].rest.translation, DVec3::new(60.0, -24.0, 10.0));
    let text = String::from_utf8(w.text()).unwrap();
    assert!(text.contains("1 1 60 -24 10 1 0 0 0 1 0 0 0 1 box.dat"), "{text}");
    assert!(w.undo() && w.undo() && w.undo());
    assert!(!w.can_undo() && !w.undo());
    assert!(w.parts().is_empty());
}

#[test]
fn a_part_missing_from_the_library_is_not_added() {
    let (_d, e) = engine();
    let mut w = e.new_world();
    assert!(w.add_part("nosuch.dat", ColorCode(4), at(0.0, 0.0, 0.0)).is_err());
    assert!(!w.can_undo(), "no edit was made");
}

#[test]
fn steps_are_whole_and_the_rest_carries_over() {
    let (_d, e) = engine();
    let mut w = e.new_world();
    assert_eq!(w.step(1.0 / 60.0), 4);
    assert_eq!(w.step(STEP * 0.5), 0);
    assert_eq!(w.step(STEP * 0.5), 1);
    assert!((w.snapshot().time - 5.0 * STEP).abs() < 1e-12);
}

#[test]
fn a_dropped_ball_lands_on_the_floor_and_stays() {
    let (_d, e) = engine();
    let mut w = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 floor.dat\r\n");
    w.drop_ball(DVec3::new(0.0, -200.0, 0.0)).unwrap();
    w.step(2.0);
    let s = w.snapshot();
    assert_eq!(s.balls.len(), 1);
    assert_eq!(s.escaped, 0);
    let y = s.balls[0].y;
    assert!((y + s.ball_radius).abs() < 2.0, "resting on the floor (y = -radius), at {y}");

    w.reset();
    assert!(w.snapshot().balls.is_empty());
    assert_eq!(w.snapshot().time, 0.0);
}

/// How far (radians, either way) part `i` turned from its rest pose.
fn turned(w: &World, i: usize) -> f64 {
    let d = w.snapshot().parts[i] * w.parts()[i].rest.inverse();
    let a = glam::DQuat::from_mat3(&d.matrix3).to_axis_angle().1;
    a.min(std::f64::consts::TAU - a)
}

/// With the real LDraw library and part data: an 8-tooth gear driven by a 24-tooth one turns three
/// times as far.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_gear_train_turns_at_its_ratio() {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/conn/gears_8_24.ldr");
    let mut w = e.load(&path).unwrap();
    assert!(w.problems().iter().all(|p| p.severity != Severity::Blocker));
    // Parts 5 and 7: the 24- and 8-tooth gears.
    w.drive(5, 60.0).unwrap();
    w.play();
    w.step(1.0 / 12.0);
    let (big, small) = (turned(&w, 5), turned(&w, 7));
    assert!((big - std::f64::consts::FRAC_PI_6).abs() < 1e-3, "30° at 60 rpm in 1/12 s, got {}", big.to_degrees());
    assert!((small / big - 3.0).abs() < 1e-3, "8T turns 3× as far: {} vs {}", small.to_degrees(), big.to_degrees());
}

/// Balls rolling down a ramp onto a floor and into each other: a run, its replay, and (in a
/// `deterministic` build, which the workspace's tests have) the bits every platform must give.
fn ramp_run(e: &Engine) -> World {
    let mut w = e.from_text(
        None,
        b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 tray.dat\r\n\
          1 71 0 0 0 1 0 0 0 1 0 0 0 1 ramp.dat\r\n\
          1 4 60 0 0 1 0 0 0 1 0 0 0 1 box.dat\r\n1 4 60 0 40 1 0 0 0 1 0 0 0 1 box.dat\r\n",
    );
    for i in 0..6 {
        w.drop_ball(DVec3::new(-150.0 + 9.0 * f64::from(i), -220.0 - 40.0 * f64::from(i), -60.0 + 23.0 * f64::from(i))).unwrap();
    }
    w.step(1.0);
    for i in 0..6 {
        w.drop_ball(DVec3::new(-120.0, -200.0, -50.0 + 20.0 * f64::from(i))).unwrap();
    }
    w.step(2.0);
    w
}

#[test]
fn a_replay_gives_the_same_bits() {
    let (_d, e) = engine();
    let w = ramp_run(&e);
    assert_eq!(w.recording().steps, 720);
    assert_eq!(w.recording().inputs.len(), 12);
    let s = w.snapshot();
    assert_eq!((s.balls.len(), s.escaped), (12, 0));
    assert!(s.balls.iter().any(|b| b.x > -100.0), "some rolled down the ramp: {:?}", s.balls);
    let again = e.replay(w.recording()).unwrap();
    assert_eq!(again.state_hash(), w.state_hash());
    assert_eq!(again.recording(), w.recording());
    if kb_math::det::ON {
        assert_eq!(w.state_hash(), 0x2AA2_6617_8768_0942, "state hash after 3 s: {:#X}", w.state_hash());
    }
}

/// A level: a locked tray, two balls dropped at its -X end, and a shallow walled goal at its +X
/// end. The player may add one ramp.
const LEVEL: &[u8] = b"0 Level\r\n\
0 !KINEBRICK LEVEL name=\"Down the ramp\" balls=2 time=4\r\n\
0 !KINEBRICK BALLSOURCE at=-150,-140,0 count=2 rate=2 spread=20\r\n\
0 !KINEBRICK BALLSINK at=172,-15,0 size=44,30,200\r\n\
0 !KINEBRICK RULE parts=ramp.dat:1,box.dat:2\r\n\
0 !KINEBRICK LOCKED BEGIN\r\n\
1 71 0 0 0 1 0 0 0 1 0 0 0 1 tray.dat\r\n\
0 !KINEBRICK LOCKED END\r\n";

/// Where the ramp solves [`LEVEL`]: raised and shifted so its low end overhangs the goal.
const RAMP_AT: DAffine3 = DAffine3 { matrix3: glam::DMat3::IDENTITY, translation: DVec3::new(-60.0, -40.0, 0.0) };

#[test]
fn a_level_is_read_with_its_rules_and_scenery() {
    let (_d, e) = engine();
    let mut w = e.from_text(None, LEVEL);
    assert!(w.level_warnings().is_empty(), "{:?}", w.level_warnings());
    let l = w.level().unwrap();
    assert_eq!((l.name.as_str(), l.balls, l.time), ("Down the ramp", 2, 4.0));
    assert_eq!(l.rules.parts, Some(vec!["ramp.dat".to_string(), "box.dat".to_string()]));
    assert_eq!((l.limit("RAMP.DAT"), l.limit("box.dat"), l.limit("3001.dat")), (Some(1), Some(2), None));
    assert!(w.is_locked(0));
    assert_eq!(w.level_state(), Some(LevelState::Running));

    assert!(w.move_part(0, at(0.0, -10.0, 0.0)).unwrap_err().contains("part of the level"));
    assert!(w.remove_part(0).is_err());
    assert!(w.add_part("block.dat", ColorCode(4), at(0.0, 0.0, 0.0)).unwrap_err().contains("not one of this level's parts"));
    let ramp = w.add_part("ramp.dat", ColorCode(4), at(0.0, 0.0, 0.0)).unwrap();
    assert!(!w.is_locked(ramp));
    assert!(w.add_part("ramp.dat", ColorCode(4), at(0.0, -40.0, 0.0)).unwrap_err().contains("allows 1 of ramp.dat"));
    assert_eq!(w.player_counts(), vec![("ramp.dat".to_string(), 1)]);
    assert!(w.rule_breaks().is_empty());
}

/// Without the ramp the balls fall on the tray's floor, the bottom of the model: the table, so
/// they are lost.
#[test]
fn a_level_without_the_ramp_fails_when_the_balls_are_lost() {
    let (_d, e) = engine();
    let mut w = e.from_text(None, LEVEL);
    let state = w.play_level(10.0).unwrap();
    assert!(matches!(&state, LevelState::Failed(why) if why.ends_with("so 2 can no longer arrive")), "{state:?}");
    assert_eq!(w.snapshot().level, Some(state));
}

#[test]
fn a_level_fails_when_time_is_up() {
    let (_d, e) = engine();
    let text = String::from_utf8(LEVEL.to_vec()).unwrap().replace("time=4", "time=0.2");
    let mut w = e.from_text(None, text.as_bytes());
    w.add_part("ramp.dat", ColorCode(4), RAMP_AT).unwrap();
    let state = w.play_level(10.0).unwrap();
    assert_eq!(state, LevelState::Failed("Time is up: 0 of 2 balls arrived in 0.2 s".into()));
    assert!(w.snapshot().time < 1.3, "stops soon after the limit");
}

#[test]
fn a_level_with_the_ramp_is_solved_and_its_replay_agrees() {
    let (_d, e) = engine();
    let mut w = e.from_text(None, LEVEL);
    w.add_part("ramp.dat", ColorCode(4), RAMP_AT).unwrap();
    let state = w.play_level(10.0).unwrap();
    let LevelState::Solved { at } = state else { panic!("{state:?}, balls at {:?}", w.snapshot().balls) };
    assert!(at < 4.0);
    let s = w.snapshot();
    assert_eq!(s.delivered, 2);
    assert_eq!(s.balls_delivered, vec![true, true], "a level keeps delivered balls in the goal");
    // Settled in the walled goal, they are frozen: not a bit moves.
    w.step(1.0);
    let settled = w.snapshot().balls;
    assert!(settled.iter().all(|b| (150.0..194.0).contains(&b.x) && b.y < 0.0), "in the goal: {settled:?}");
    w.step(1.0);
    assert_eq!(w.snapshot().balls, settled);
    let again = e.replay(w.recording()).unwrap();
    assert_eq!(again.level_state(), Some(LevelState::Solved { at }));
    assert_eq!(again.state_hash(), w.state_hash());
}

#[test]
fn a_hand_edited_solution_that_breaks_the_rules_fails() {
    let (_d, e) = engine();
    let mut text = LEVEL.to_vec();
    text.extend_from_slice(
        b"1 4 0 0 0 1 0 0 0 1 0 0 0 1 ramp.dat\r\n1 4 0 -60 0 1 0 0 0 1 0 0 0 1 ramp.dat\r\n1 4 0 -30 0 1 0 0 0 1 0 0 0 1 block.dat\r\n",
    );
    let mut w = e.from_text(None, &text);
    assert_eq!(
        w.rule_breaks(),
        vec!["not this level's parts: block.dat".to_string(), "2 of ramp.dat added; the level allows 1".to_string()]
    );
    let state = w.play_level(10.0).unwrap();
    assert!(matches!(&state, LevelState::Failed(why) if why.starts_with("Rules broken")), "{state:?}");
}

/// With the real LDraw library: `tests/models/levels/first_slope.ldr` fails as it is and is solved
/// with the slope brick under the drop.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_first_slope_level_fails_then_is_solved() {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/levels/first_slope.ldr");
    let mut w = e.load(&path).unwrap();
    assert!(w.level_warnings().is_empty(), "{:?}", w.level_warnings());
    let state = w.play_level(10.0).unwrap();
    assert!(matches!(&state, LevelState::Failed(why) if why.starts_with("Time is up: 0 of 3")), "{state:?}");

    let mut w = e.load(&path).unwrap();
    assert!(w.add_part("3001.dat", ColorCode(4), at(0.0, -96.0, 0.0)).is_err(), "not this level's part");
    w.add_part("4515.dat", ColorCode(4), at(0.0, -96.0, 0.0)).unwrap();
    let state = w.play_level(10.0).unwrap();
    assert!(matches!(state, LevelState::Solved { .. }), "{state:?}, balls at {:?}", w.snapshot().balls);
    assert_eq!(e.replay(w.recording()).unwrap().state_hash(), w.state_hash());
}

/// The parts that solve `tests/models/levels/stairway.ldr`: three slopes stepping down from the
/// tower, the lower two raised on bricks, all turned to run down +X.
pub(crate) fn stairway_solution() -> Vec<(&'static str, DAffine3)> {
    let turn = glam::DMat3::from_cols(DVec3::Z, DVec3::Y, DVec3::NEG_X);
    let put = |x: f64, y: f64| DAffine3 { matrix3: turn, translation: DVec3::new(x, y, 0.0) };
    vec![
        ("4515.dat", put(-220.0, -96.0)),
        ("3001.dat", put(-100.0, -24.0)),
        ("3001.dat", put(-100.0, -48.0)),
        ("4515.dat", put(-100.0, -72.0)),
        ("3001.dat", put(20.0, -24.0)),
        ("4515.dat", put(20.0, -48.0)),
    ]
}

/// With the real LDraw library: `stairway.ldr` fails as it is and is solved by building a stairway
/// of slopes down to the goal.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_stairway_fails_then_is_solved_by_building() {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/levels/stairway.ldr");
    let mut w = e.load(&path).unwrap();
    assert!(w.level_warnings().is_empty(), "{:?}", w.level_warnings());
    let state = w.play_level(20.0).unwrap();
    assert!(matches!(state, LevelState::Failed(_)), "{state:?}");

    let mut w = e.load(&path).unwrap();
    for (part, at) in stairway_solution() {
        w.add_part(part, ColorCode(4), at).unwrap();
    }
    assert!(w.rule_breaks().is_empty(), "{:?}", w.rule_breaks());
    let state = w.play_level(20.0).unwrap();
    assert!(matches!(state, LevelState::Solved { .. }), "{state:?}, balls at {:?}", w.snapshot().balls);
}

#[test]
fn a_part_is_picked_and_placed_on_top_of_it() {
    let (_d, e) = engine();
    let mut w = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 floor.dat\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 box.dat\r\n");
    // Straight down onto the box (its top at -24), then beside it onto the floor.
    let hit = w.pick(DVec3::new(3.0, -500.0, 4.0), DVec3::Y).unwrap();
    assert_eq!((hit.part, hit.normal), (1, DVec3::NEG_Y));
    assert!((hit.point.y + 24.0).abs() < 1e-9);
    let on_box = w.placement("box.dat", &hit, 0).unwrap();
    assert_eq!(on_box.translation, DVec3::new(0.0, -24.0, 0.0), "on the box, on the grid");
    let floor = w.pick(DVec3::new(64.0, -500.0, -27.0), DVec3::Y).unwrap();
    assert_eq!(floor.part, 0);
    let beside = w.placement("box.dat", &floor, 1).unwrap();
    // The floor is 20 studs across, so its studs are at 10, 30, 50, 70 …; the 1-stud box goes on the
    // one nearest the hit.
    assert_eq!(beside.translation, DVec3::new(70.0, 0.0, -30.0));
    assert!(w.pick(DVec3::new(500.0, -500.0, 0.0), DVec3::Y).is_none());
    w.add_part("box.dat", ColorCode(1), on_box).unwrap();
    assert_eq!(w.player_part_count(), 3);
}

#[test]
fn a_part_goes_beside_a_side_and_on_studs_but_not_under() {
    let (_d, e) = engine();
    let w = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 floor.dat\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 block.dat\r\n");
    // From the side, along -X, half way up: the block's +X side.
    let side = w.pick(DVec3::new(500.0, -12.0, 3.0), DVec3::NEG_X).unwrap();
    assert_eq!((side.part, side.normal), (1, DVec3::X));
    // Touching that side (x 20), on the block's stud grid along it, standing on the floor.
    let beside = w.placement("box.dat", &side, 0).unwrap();
    assert_eq!(beside.translation, DVec3::new(30.0, 0.0, 10.0));
    // A hit just under the top, as on a stud's side, counts as the top.
    let stud = Hit { point: DVec3::new(5.0, -22.0, 5.0), normal: DVec3::X, ..side };
    assert_eq!(w.placement("box.dat", &stud, 0).unwrap().translation, DVec3::new(10.0, -24.0, 10.0));
    // Not under a part.
    let under = Hit { point: DVec3::new(0.0, 0.0, 0.0), normal: DVec3::Y, ..side };
    assert!(w.placement("box.dat", &under, 0).is_none());
    // Beside it touches, on it stands: neither overlaps; in it does.
    assert!(!w.overlaps("box.dat", beside));
    assert!(!w.overlaps("block.dat", DAffine3::from_translation(DVec3::new(0.0, -24.0, 0.0))));
    assert!(w.overlaps("box.dat", DAffine3::from_translation(DVec3::new(10.0, 0.0, 10.0))));
    let (pose, lo, hi) = w.part_box(1).unwrap();
    assert_eq!((pose.translation, lo, hi), (DVec3::ZERO, DVec3::new(-20.0, -24.0, -20.0), DVec3::new(20.0, 0.0, 20.0)));
}

/// A camera looking at `target` from above and to the side, 1000 x 700 pixels.
fn camera_at(target: DVec3) -> Camera {
    camera_from(target, DVec3::new(120.0, -220.0, 260.0))
}

/// A camera looking at `target` from `target + offset`, 1000 x 700 pixels.
fn camera_from(target: DVec3, offset: DVec3) -> Camera {
    let eye = target + offset;
    let size = DVec2::new(1000.0, 700.0);
    // Right-handed look-at with LDraw's up (-Y), and an OpenGL perspective (depth -1..1).
    let f = (target - eye).normalize();
    let s = f.cross(DVec3::NEG_Y).normalize();
    let u = s.cross(f);
    let view = DMat4::from_cols(
        glam::DVec4::new(s.x, u.x, -f.x, 0.0),
        glam::DVec4::new(s.y, u.y, -f.y, 0.0),
        glam::DVec4::new(s.z, u.z, -f.z, 0.0),
        glam::DVec4::new(-s.dot(eye), -u.dot(eye), f.dot(eye), 1.0),
    );
    let (near, far, k) = (1.0, 10000.0, 1.0 / (0.4f64).tan());
    let proj = DMat4::from_cols(
        glam::DVec4::new(k * size.y / size.x, 0.0, 0.0, 0.0),
        glam::DVec4::new(0.0, k, 0.0, 0.0),
        glam::DVec4::new(0.0, 0.0, (far + near) / (near - far), -1.0),
        glam::DVec4::new(0.0, 0.0, 2.0 * far * near / (near - far), 0.0),
    );
    Camera { view_proj: proj * view, size, eye }
}

/// The middle and axis (model space) of the first connector of part `part` of kind `female`.
fn port_of(w: &World, part: usize, female: bool) -> (DVec3, DVec3) {
    let e = &w.engine;
    let inst = &w.model.loaded.scene.instances[part];
    let MeshKey::Library(name) = &inst.mesh else { panic!("not a library part") };
    let data = e.store.resolve(&e.lib, name);
    let p = kb_editor::snap::ports(&data, None)
        .into_iter()
        .find(|p| {
            matches!(p.kind, kb_editor::snap::PortKind::Female { .. }) == female
                && !matches!(p.kind, kb_editor::snap::PortKind::Stud | kb_editor::snap::PortKind::AntiStud)
        })
        .expect("a connector");
    let len = match &p.kind {
        kb_editor::snap::PortKind::Male { sections } | kb_editor::snap::PortKind::Female { sections, .. } => {
            sections.iter().map(|s| s.length).sum::<f64>()
        }
        _ => 0.0,
    };
    (inst.xform.transform_point3(p.origin + p.axis * len * 0.5), inst.xform.transform_vector3(p.axis).normalize())
}

/// Part `part`'s female connector furthest along +X (a beam's end hole): its middle and axis,
/// model space.
fn end_hole(w: &World, part: usize) -> (DVec3, DVec3) {
    let e = &w.engine;
    let inst = &w.model.loaded.scene.instances[part];
    let MeshKey::Library(name) = &inst.mesh else { panic!("not a library part") };
    let data = e.store.resolve(&e.lib, name);
    kb_editor::snap::ports(&data, None)
        .into_iter()
        .filter_map(|p| match &p.kind {
            kb_editor::snap::PortKind::Female { sections, .. } => {
                let len = sections.iter().map(|s| s.length).sum::<f64>();
                Some((inst.xform.transform_point3(p.origin + p.axis * len * 0.5), inst.xform.transform_vector3(p.axis).normalize()))
            }
            _ => None,
        })
        .max_by(|a, b| a.0.x.total_cmp(&b.0.x))
        .expect("a hole")
}

/// Distance from point `p` to the line through `o` along `axis`.
fn off_line(p: DVec3, o: DVec3, axis: DVec3) -> f64 {
    let d = p - o;
    (d - axis * d.dot(axis)).length()
}

/// With the real LDraw library and part data: connection snapping, as a game uses it.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_parts_snap_into_holes_onto_axles_and_studs() {
    let e = Engine::open(None).unwrap();
    // A Technic beam (7 holes) standing on a baseplate.
    let mut w = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 3811.dat\r\n1 4 0 -40 0 1 0 0 0 1 0 0 0 1 32524.dat\r\n");
    // Its end hole (LDCad takes the connector nearest along the pointer's ray: aimed where two
    // holes cross, either may come).
    let (hole, axis) = end_hole(&w, 1);
    let cam = camera_at(hole);
    let cursor = kb_editor::snap::View::screen(&cam, hole).unwrap();
    for part in ["3706.dat", "2780.dat"] {
        let at = w.snap_placement(part, 0, &cam, cursor, 0, 0).unwrap();
        assert!(at.snapped, "{part} snaps into the hole");
        // Its own connector now runs along the hole's axis, through the hole.
        w.add_part(part, ColorCode(0), at.xform).unwrap();
        let (mid, own) = port_of(&w, w.parts().len() - 1, false);
        assert!(own.cross(axis).length() < 1e-6, "{part} along the hole: {own:?} vs {axis:?}");
        assert!(off_line(mid, hole, axis) < 0.5, "{part} through the hole: {mid:?}");
        assert!(w.undo());
    }

    // A gear onto an axle.
    let mut w = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 3811.dat\r\n1 0 0 -60 0 1 0 0 0 1 0 0 0 1 3706.dat\r\n");
    let (mid, axis) = port_of(&w, 1, false);
    let cam = camera_at(mid);
    let px = kb_editor::snap::View::screen(&cam, mid).unwrap();
    let at = w.snap_placement("3648b.dat", 0, &cam, px, 0, 0).unwrap();
    assert!(at.snapped, "the gear goes on the axle");
    assert!(off_line(at.xform.translation, mid, axis) < 0.5, "centred on it: {:?}", at.xform.translation);
    // Other places along the axle to choose from, and a roll turns the gear about the axle.
    assert!(at.choices > 1, "{} choices", at.choices);
    let next = w.snap_placement("3648b.dat", 0, &cam, px, 0, 1).unwrap();
    assert!(next.snapped && next.xform != at.xform, "Tab gives another connection");
    let rolled = w.snap_placement("3648b.dat", 0, &cam, px, 1, 0).unwrap();
    assert!(off_line(rolled.xform.translation, mid, axis) < 0.5, "still on the axle");
    assert_ne!(rolled.xform.matrix3, at.xform.matrix3, "turned about it");

    // A brick onto the baseplate's studs (the grid would do it too; snapping must agree).
    let w2 = e.from_text(None, b"0 M\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 3811.dat\r\n");
    let mut w2 = w2;
    let target = DVec3::new(33.0, -4.0, -47.0);
    let cam = camera_at(target);
    let at = w2.snap_placement("3001.dat", 0, &cam, kb_editor::snap::View::screen(&cam, target).unwrap(), 0, 0).unwrap();
    let t = at.xform.translation;
    assert_eq!(t.y, -24.0, "on the baseplate: {t:?}");
    assert!(t.x.rem_euclid(20.0).abs() < 1e-6 && t.z.rem_euclid(20.0).abs() < 1e-6, "studs over studs: {t:?}");
}

/// With the real LDraw library: `tests/models/levels/paddle.ldr` fails as it is; built as a player
/// builds it, by snapping (an axle into the motor, a liftarm onto the axle as a paddle), the
/// motor sweeps the balls out of the trough into the goal.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_paddle_is_solved_by_snapping_a_paddle_onto_the_motor() {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/levels/paddle.ldr");
    let mut w = e.load(&path).unwrap();
    assert!(w.level_warnings().is_empty(), "{:?}", w.level_warnings());
    assert!(matches!(w.play_level(20.0).unwrap(), LevelState::Failed(_)));

    let mut w = e.load(&path).unwrap();
    // Seen from the trough's side, down the motor's output axis (LDCad snapping takes the
    // connector nearest along the pointer's ray: from high up, the one above the output is).
    let snap = |w: &mut World, part: &str, at: DVec3| {
        let cam = camera_from(at, DVec3::new(0.0, -2.0, -300.0));
        let p = w.snap_placement(part, 0, &cam, kb_editor::snap::View::screen(&cam, at).unwrap(), 0, 0).unwrap();
        assert!(p.snapped, "{part} connects at {at:?}");
        w.add_part(part, ColorCode(0), p.xform).unwrap();
    };
    // The motor's output is at (0, -102, 40), facing -Z; the trough's middle is at z = 0.
    snap(&mut w, "3705.dat", DVec3::new(0.0, -102.0, 20.0));
    snap(&mut w, "6632.dat", DVec3::new(0.0, -102.0, 0.0));
    assert!(w.rule_breaks().is_empty(), "{:?}", w.rule_breaks());
    assert_eq!(w.free_dof(), 1, "the paddle turns with the motor");
    let state = w.play_level(20.0).unwrap();
    assert!(matches!(state, LevelState::Solved { .. }), "{state:?}, balls at {:?}", w.snapshot().balls);
}

/// With the real LDraw library: `tests/models/levels/gear_up.ldr` fails as it is; built by snapping
/// (an axle through the wall's hole with a paddle and a 24-tooth gear on it, an axle in the motor
/// with an 8-tooth gear), the motor turns the paddle at a third of its speed and it sweeps the balls
/// into the goal.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_gear_up_is_solved_by_gearing_the_motor_down() {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../tests/models/levels/gear_up.ldr");
    let mut w = e.load(&path).unwrap();
    assert!(w.level_warnings().is_empty(), "{:?}", w.level_warnings());
    assert!(matches!(w.play_level(20.0).unwrap(), LevelState::Failed(_)));

    let mut w = e.load(&path).unwrap();
    // Seen from the trough's side (-Z), as a player building there would: from +Z the motor hides
    // its own output.
    let snap = |w: &mut World, part: &str, at: DVec3| {
        let cam = camera_from(at, DVec3::new(120.0, -220.0, -260.0));
        let p = w.snap_placement(part, 0, &cam, kb_editor::snap::View::screen(&cam, at).unwrap(), 0, 0).unwrap();
        assert!(p.snapped, "{part} connects at {at:?}");
        w.add_part(part, ColorCode(0), p.xform).unwrap();
        p.xform.translation
    };
    // The wall's hole at x 40 and the motor's output at x 80, both 110 up; the trough's middle at z 0.
    snap(&mut w, "3705.dat", DVec3::new(40.0, -110.0, 20.0));
    snap(&mut w, "6632.dat", DVec3::new(40.0, -110.0, 0.0));
    let big = snap(&mut w, "3648b.dat", DVec3::new(40.0, -110.0, 50.0));
    snap(&mut w, "4519.dat", DVec3::new(80.0, -110.0, 60.0));
    let small = snap(&mut w, "3647.dat", DVec3::new(80.0, -110.0, 50.0));
    assert!((big.z - small.z).abs() < 12.0, "the gears side by side: {big:?} {small:?}");
    assert!(w.rule_breaks().is_empty(), "{:?}", w.rule_breaks());
    assert_eq!(w.free_dof(), 1, "the paddle turns with the motor, through the gears");
    let state = w.play_level(20.0).unwrap();
    assert!(matches!(state, LevelState::Solved { .. }), "{state:?}, balls at {:?}", w.snapshot().balls);
}

/// An example model of `data/examples`, loaded with the real library.
fn example(name: &str) -> World {
    let e = Engine::open(None).unwrap();
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples").join(name);
    let mut w = e.load(&path).unwrap();
    assert!(w.problems().iter().all(|p| p.severity != Severity::Blocker), "{:?}", w.problems());
    w
}

/// Gravity (plan `mechanism-coverage.md`, phase 1): a 7L beam let go level on a plain pin swings
/// down, past hanging, and comes to rest hanging.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_pendulum_swings_and_comes_to_rest_hanging() {
    let mut w = example("Pendulum.ldr");
    w.play();
    let mut most = 0.0f64;
    // From level it first hangs straight down a quarter swing on (about 0.11 s for this beam,
    // as MuJoCo has it; its weight counted twice, through the pin and the beam, made it 0.075 s).
    let mut down = None;
    for i in 1..=240 {
        w.step(1.0 / 240.0);
        let a = turned(&w, 2);
        most = most.max(a);
        if down.is_none() && a.to_degrees() >= 90.0 {
            down = Some(f64::from(i) / 240.0);
        }
    }
    let down = down.unwrap_or(f64::INFINITY);
    assert!(down > 0.09 && down < 0.14, "hangs straight down first at {down:.3} s");
    assert!(most.to_degrees() > 110.0, "swung past hanging straight down: {:.1}°", most.to_degrees());
    w.step(5.0);
    let rest = turned(&w, 2).to_degrees();
    assert!((rest - 90.0).abs() < 8.0, "rests hanging: {rest:.1}°");
}

/// A seesaw with a weight on one end tips that way and rests on the beam below.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_seesaw_tips_and_rests_on_the_beam_below() {
    let mut w = example("Seesaw.ldr");
    w.play();
    w.step(2.0);
    let tipped = turned(&w, 2).to_degrees();
    assert!(tipped > 30.0 && tipped < 75.0, "tipped onto the beam: {tipped:.1}°");
    w.step(1.0);
    assert!((turned(&w, 2).to_degrees() - tipped).abs() < 0.5, "and rests there");
}

/// Where a model on a floor has its frame: the middle of the frame's parts, and which way the
/// frame's X heads, level with the floor (degrees).
fn frame_at(w: &World) -> (DVec3, f64) {
    let m = w.model.mech.as_deref().unwrap();
    let pose = m.poses[m.ground as usize];
    let x = pose.matrix3 * DVec3::X;
    (pose.transform_point3(m.bodies[m.ground as usize].center), x.z.atan2(x.x).to_degrees())
}

/// Vehicles on a floor (plan `sim-engine.md`, SE9): the cart has no fixed frame. It stands on
/// its four tyres, its driven rear axle rolls it along at the tyres' rim speed, and its front
/// axle, swung by the timeline, steers it into a curve and back.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_stands_on_the_floor_drives_and_steers() {
    let mut w = example("wip/Cart on the floor.ldr");
    assert!(w.problems().iter().all(|p| p.title != "Stays on its stand"), "{:?}", w.problems());
    {
        let floor = w.model.mech.as_deref().unwrap().floor.as_ref().expect("it stands on the floor");
        assert_eq!((floor.root.len(), floor.wheels.len()), (6, 4), "a free frame on four wheels");
        assert!(floor.wheels.iter().all(|x| (x.radius - 30.0).abs() < 0.5), "the tyres: {:?}", floor.wheels);
        assert!((floor.y - 50.0).abs() < 0.5, "the floor under them: {}", floor.y);
    }
    // The line is read, written back, and gone once the model is taken off the floor.
    {
        let c = w.model.conn.as_ref().unwrap();
        let refs = kb_sim::overrides::PartRefs { scene: &w.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let mut ov = c.overrides.clone();
        assert!(ov.floor, "FLOOR is read");
        let lines = |ov: &kb_connect::Overrides| kb_sim::overrides::connection_lines(&refs, &c.inst_of, ov).0;
        assert_eq!(lines(&ov).iter().filter(|l| l.as_str() == "FLOOR").count(), 1, "{:?}", lines(&ov));
        ov.floor = false;
        assert!(!lines(&ov).iter().any(|l| l.starts_with("FLOOR")), "{:?}", lines(&ov));
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (start, _) = frame_at(&w);
    let (mut sunk, mut most) = (0.0_f64, 0.0_f64);
    let mut after = |w: &mut World, s: f64| {
        for _ in 0..(s * 20.0).round() as usize {
            w.step(0.05);
            let (at, heading) = frame_at(w);
            sunk = sunk.max((at.y - start.y).abs());
            most = most.max(heading.abs());
        }
        frame_at(w)
    };
    // 40 rpm on tyres of radius 30: 125.7 LDU/s.
    let (at, _) = after(&mut w, 1.0);
    let run = at.distance(start);
    assert!(run > 115.0 && run < 127.0, "rolls at the tyres' rim speed: {run:.1} LDU in the first second");
    // The front axle swings 18° one way, then 36° back the other way: a curve, and a longer one.
    let (_, heading) = after(&mut w, 4.5);
    assert!(heading.abs() > 25.0, "steered: heading {heading:.1}° after 5.5 s");
    // With the axle back in the middle it runs straight again.
    let (a, ha) = after(&mut w, 5.5);
    let (b, hb) = after(&mut w, 1.0);
    assert!((ha - hb).abs() < 0.5, "straight again: {ha:.1}° then {hb:.1}°");
    assert!(a.distance(b) > 115.0, "still rolling: {:.1}", a.distance(b));
    assert!(a.distance(start) > 1000.0, "it went somewhere: {:.0} LDU", a.distance(start));
    drop(after);
    assert!(sunk < 0.2, "on the floor all the way: {sunk:.3} LDU up or down");
    assert!(most < 60.0, "never spun round: {most:.1}°");
}

/// A vehicle on track: the cart has no steering and stands on an oval of train track. Its guides
/// over the front and back wheels keep to the track's centre line, so rolling along it takes it
/// round the bends; a path drawn on the floor (`PATH`) holds it the same way.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_keeps_to_the_track_round_the_bends() {
    let mut w = example("wip/Cart on a track.ldr");
    {
        let m = w.model.mech.as_deref().unwrap();
        let floor = m.floor.as_ref().expect("it stands on the floor");
        assert_eq!(floor.wheels.len(), 4, "the cart's tyres, not the track: {:?}", floor.wheels);
        let path = floor.path.as_ref().expect("it is on the track");
        let line = &path.lines[path.guides[0].line];
        assert!(line.closed, "the oval closes");
        // Two straights each way (640 LDU) and a circle of radius 800.
        let want = 2.0 * 640.0 + std::f64::consts::TAU * 800.0;
        assert!((line.length() - want).abs() < 5.0, "the oval's length: {:.0}", line.length());
        assert_eq!(path.guides.len(), 2, "one on each axle");
        assert!(path.guides.iter().all(|g| g.wheels.len() == 2 && !g.square), "two wheels each, both on the frame");
        let c = w.model.conn.as_ref().unwrap();
        assert_eq!(c.graph.floor.as_ref().unwrap().track_parts.len(), 20, "the track's pieces");
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let path = w.model.mech.as_deref().unwrap().floor.as_ref().unwrap().path.clone().unwrap();
    let line = path.lines[path.guides[0].line].clone();
    let (start, h0) = frame_at(&w);
    let (mut off, mut guide_off, mut sunk, mut turned, mut last) = (0.0_f64, 0.0_f64, 0.0_f64, 0.0_f64, h0);
    // 60 rpm on tyres of radius 30: 188.5 LDU/s, round the 6250 LDU oval in about 33 s: a lap
    // and a bit.
    for _ in 0..(40.0 / 0.05) as usize {
        w.step(0.05);
        let (at, heading) = frame_at(&w);
        off = off.max(line.nearest(at).unwrap().distance);
        for (_, near) in w.model.mech.as_deref().unwrap().path_guides() {
            guide_off = guide_off.max(near.distance);
        }
        sunk = sunk.max((at.y - start.y).abs());
        let mut d = heading - last;
        d -= 360.0 * (d / 360.0).round();
        turned += d;
        last = heading;
    }
    let (end, _) = frame_at(&w);
    assert!(guide_off < 3.0, "the guides on the track all the way: {guide_off:.2} LDU off its centre line at most");
    // The frame's middle is between them: on a bend of radius 800 with guides 240 apart, on the
    // chord, 9 LDU inside the line.
    assert!(off < 12.5, "the frame over the track: {off:.1} LDU off at most");
    assert!(turned.abs() > 400.0, "a whole lap and round the next bend: turned {turned:.0}°");
    assert!(sunk < 0.5, "on the floor all the way: {sunk:.2} LDU up or down");
    let _ = end;
}

/// A path drawn on the floor (`PATH`) holds the cart as track does: read, written back, and
/// followed round its bends with no track in the model.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_keeps_to_a_drawn_path() {
    let text = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Cart on a track.ldr")).unwrap();
    let no_track: Vec<&str> = text.lines().filter(|l| !l.contains("53400.dat") && !l.contains("53401.dat")).collect();
    let path_line = "0 !KINEBRICK PATH points=-400,0;0,0;400,0;1100,-800;400,-1600;0,-1600;-400,-1600;-1100,-800 closed";
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("drawn.ldr");
    std::fs::write(
        &file,
        no_track
            .join(
                "
",
            )
            .replace(
                "0 !KINEBRICK FLOOR",
                &format!(
                    "0 !KINEBRICK FLOOR
{path_line}"
                ),
            ),
    )
    .unwrap();
    let mut w = Engine::open(None).unwrap().load(&file).unwrap();
    {
        let c = w.model.conn.as_ref().unwrap();
        assert_eq!(c.overrides.path.len(), 8, "PATH is read");
        assert!(c.overrides.path_closed);
        let refs = kb_sim::overrides::PartRefs { scene: &w.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let lines = kb_sim::overrides::connection_lines(&refs, &c.inst_of, &c.overrides).0;
        assert!(lines.iter().any(|l| format!("0 !KINEBRICK {l}") == path_line), "written back: {lines:?}");
        let floor = w.model.mech.as_deref().unwrap().floor.as_ref().unwrap();
        assert!(floor.path.as_ref().is_some_and(|p| p.lines.iter().any(|l| l.closed) && p.guides.len() == 2), "on the drawn path");
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (_, h0) = frame_at(&w);
    let (mut guide_off, mut turned, mut last) = (0.0_f64, 0.0_f64, h0);
    for _ in 0..(20.0 / 0.05) as usize {
        w.step(0.05);
        // (Built a little off the curve through its points, it is pulled onto it first.)
        let settled = w.model.mech.as_deref().unwrap().t > 1.5;
        for (_, near) in w.model.mech.as_deref().unwrap().path_guides() {
            guide_off = guide_off.max(if settled { near.distance } else { 0.0 });
        }
        let (_, heading) = frame_at(&w);
        let mut d = heading - last;
        d -= 360.0 * (d / 360.0).round();
        turned += d;
        last = heading;
    }
    assert!(guide_off < 3.0, "the guides on the path: {guide_off:.2} LDU off at most");
    assert!(turned.abs() > 120.0, "round its first bend: turned {turned:.0}°");
}

/// A track cam: the beam hanging behind the cart's frame and the sloped beam beside the track
/// (`CAM ... track`). Measured along the oval, it tips the beam up as the cart passes the ramp,
/// and the beam's weight swings it back down; the cart never stalls on it.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_passing_a_ramp_tips_its_hanging_beam_and_it_swings_back() {
    let mut w = example("wip/Cart past a ramp.ldr");
    let (ci, kf) = {
        let c = w.model.conn.as_ref().unwrap();
        assert_eq!(c.overrides.track_cams.len(), 1, "the CAM line is a track cam");
        let refs = kb_sim::overrides::PartRefs { scene: &w.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let lines = kb_sim::overrides::connection_lines(&refs, &c.inst_of, &c.overrides).0;
        assert!(lines.iter().any(|l| l == "CAM a=r1 b=a1 track"), "written back: {lines:?}");
        let m = w.model.mech.as_deref().unwrap();
        let ci = m.cams.iter().position(|c| c.travel.is_some()).expect("the track cam is measured");
        let cam = &m.cams[ci];
        // The ramp lifts the beam's foot about half a radian by its top end.
        let (lo, hi) = cam.reach().unwrap();
        assert!(lo.min(-hi) < -0.4, "the ramp tips the beam: {lo:.2}..{hi:.2}");
        (ci, m.bodies[cam.follower as usize].coord.unwrap())
    };
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (start, _) = frame_at(&w);
    let (mut gone, mut last, mut slowest, mut into) = (0.0_f64, start, f64::INFINITY, 0.0_f64);
    // Each pass: tipped well up, then hanging again before the next.
    let (mut tips, mut up) = (0, false);
    // 60 rpm on tyres of radius 30: about 190 LDU/s, round the 6250 LDU oval in 33 s, so past the
    // ramp twice.
    for i in 0..(40.0 / 0.05) as usize {
        w.step(0.05);
        let m = w.model.mech.as_deref().unwrap();
        let q = m.q[kf];
        let (at, _) = frame_at(&w);
        gone += at.distance(last);
        if i > 20 {
            slowest = slowest.min(at.distance(last) / 0.05);
        }
        last = at;
        let cam = &m.cams[ci];
        if let Some((s, _, _)) = m.travel_now(ci)
            && let Some((f, _)) = cam.at(s)
        {
            into = into.max(-cam.side * (q - f));
        }
        if !up && q.abs() > 0.4 {
            (tips, up) = (tips + 1, true);
        } else if up && q.abs() < 0.05 {
            up = false;
        }
    }
    let q_end = w.model.mech.as_deref().unwrap().q[kf];
    assert_eq!(tips, 2, "tipped up and back down on each pass");
    assert!(into < 0.02, "never into the ramp: {into:.3} rad");
    assert!(slowest > 50.0, "the cart never stalls: {slowest:.0} LDU/s at its slowest");
    assert!(gone > 6500.0, "a lap and more: {gone:.0} LDU");
    assert!(q_end.abs() < 0.05, "hanging again: {q_end:.3} rad");
}

/// A wheel set on a part that turns freely, as on a train's bogie: the cart from "Cart on the
/// floor" with its front axle left to swing, put on the oval of track. Each axle is guided from
/// the start; the front one is held square across the track and swings itself round the bends,
/// and the cart laps the oval with every axle on the line.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_with_a_swinging_axle_laps_the_track() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip");
    let cart = std::fs::read_to_string(dir.join("Cart on the floor.ldr")).unwrap();
    let track = std::fs::read_to_string(dir.join("Cart on a track.ldr")).unwrap();
    let mut lines: Vec<&str> = cart.lines().filter(|l| !l.contains("TRACK part=s1")).collect();
    lines.extend(track.lines().filter(|l| l.contains("53400.dat") || l.contains("53401.dat")));
    let tmp = tempfile::tempdir().unwrap();
    let file = tmp.path().join("bogie.ldr");
    std::fs::write(&file, lines.join("\r\n")).unwrap();
    let mut w = Engine::open(None).unwrap().load(&file).unwrap();
    {
        let m = w.model.mech.as_deref().unwrap();
        let path = m.floor.as_ref().unwrap().path.as_ref().expect("on the track");
        assert_eq!(path.guides.len(), 2, "one on each axle: {:?}", path.guides);
        let squares: Vec<bool> = path.guides.iter().map(|g| g.square).collect();
        assert_eq!(squares.iter().filter(|&&s| s).count(), 1, "the swinging axle held square, the frame's not: {squares:?}");
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (_, h0) = frame_at(&w);
    let (mut guide_off, mut turned, mut last) = (0.0_f64, 0.0_f64, h0);
    // 40 rpm on tyres of radius 30: 126 LDU/s, round the 6250 LDU oval in about 50 s.
    for _ in 0..(60.0 / 0.05) as usize {
        w.step(0.05);
        for (_, near) in w.model.mech.as_deref().unwrap().path_guides() {
            guide_off = guide_off.max(near.distance);
        }
        let (_, heading) = frame_at(&w);
        let mut d = heading - last;
        d -= 360.0 * (d / 360.0).round();
        turned += d;
        last = heading;
    }
    assert!(guide_off < 3.0, "each axle on the track all the way: {guide_off:.2} LDU off at most");
    assert!(turned.abs() > 360.0, "a whole lap: turned {turned:.0}°");
}

/// A train on track: flanged train wheels on Technic axles in two bogies, each turning on a
/// turntable under the frame, the front one driven by its motor through three gears. Each axle
/// is guided (the gears beside the wheels are not), neither bogie is held square (each has two
/// axles), and the train runs whole laps with every axle on the track.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_train_laps_the_track_on_its_motor() {
    let mut w = example("wip/Train on a track.ldr");
    {
        let m = w.model.mech.as_deref().unwrap();
        let floor = m.floor.as_ref().expect("it stands on the floor");
        let path = floor.path.as_ref().expect("on the track");
        assert_eq!(path.guides.len(), 4, "one guide on each axle: {:?}", path.guides);
        assert!(path.guides.iter().all(|g| g.wheels.len() == 2 && !g.square), "two wheels each, the bogies not held square");
        assert!(m.vehicles.is_empty() && m.frames.is_empty(), "the train is one vehicle");
    }
    let start = frame_at(&w).0;
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (_, h0) = frame_at(&w);
    let (mut guide_off, mut turned, mut last) = (0.0_f64, 0.0_f64, h0);
    for _ in 0..(30.0 / 0.05) as usize {
        w.step(0.05);
        for (_, near) in w.model.mech.as_deref().unwrap().path_guides() {
            guide_off = guide_off.max(near.distance);
        }
        let (_, heading) = frame_at(&w);
        let mut d = heading - last;
        d -= 360.0 * (d / 360.0).round();
        turned += d;
        last = heading;
    }
    let end = frame_at(&w).0;
    assert!(guide_off < 3.0, "every axle on the track all the way: {guide_off:.2} LDU off at most");
    assert!(turned.abs() > 720.0, "two whole laps on its motor: turned {turned:.0}°");
    assert!((end.y - start.y).abs() < 1.0, "on its wheels all the way: {:.2} LDU up or down", end.y - start.y);
}

/// A second cart, a copy of the first turned round on the far side of the oval, is a vehicle of
/// its own: not left standing still on its frame, it rolls along the track by its own driven
/// axle as the model's cart does.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_two_carts_both_roll_along_the_track() {
    let text = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Cart on a track.ldr")).unwrap();
    let mut lines: Vec<String> = text.lines().map(str::to_string).collect();
    // The copy: each cart part turned half round about the vertical and moved to z = -1600.
    for l in text.lines().filter(|l| l.starts_with("1 ") && !l.contains("53400.dat") && !l.contains("53401.dat")) {
        let t: Vec<&str> = l.split_whitespace().collect();
        let v: Vec<f64> = t[2..14].iter().map(|x| x.parse().unwrap()).collect();
        let (x, y, z) = (-v[0], v[1], -v[2] - 1600.0);
        let rows: Vec<f64> = (0..9).map(|i| if i / 3 == 1 { v[3 + i] } else { -v[3 + i] }).collect();
        let nums: Vec<String> = [x, y, z].iter().chain(&rows).map(|n| format!("{}", n + 0.0)).collect();
        lines.push(format!("1 {} {} {}", t[1], nums.join(" "), t[14]));
    }
    lines.push("0 !KINEBRICK ID d2 of=32073.dat at=120,20,-1600".into());
    lines.push("0 !KINEBRICK TRACK part=d2 keys=0:60".into());
    // (Its ID line goes right before its axle.)
    let axle = lines.iter().rposition(|l| l.starts_with("1 ") && l.ends_with("32073.dat") && l.contains(" 120 20 -1600 ")).unwrap();
    let id = lines.remove(lines.len() - 2);
    lines.insert(axle, id);
    let tmp = tempfile::tempdir().unwrap();
    let file = tmp.path().join("two carts.ldr");
    std::fs::write(&file, lines.join("\r\n")).unwrap();
    let mut w = Engine::open(None).unwrap().load(&file).unwrap();
    let frames = {
        let m = w.model.mech.as_deref().unwrap();
        assert!(m.floor.is_some(), "the model's cart on the floor");
        assert_eq!(m.vehicles.len(), 1, "the copy a vehicle of its own");
        assert!(m.frames.is_empty(), "not standing still on its frame: {:?}", m.frames);
        assert_eq!(m.path_guides().len(), 4, "both carts' axles on the track");
        [m.ground, *m.vehicles[0].chain.last().unwrap()]
    };
    let at = |w: &World| {
        let m = w.model.mech.as_deref().unwrap();
        frames.map(|b| m.poses[b as usize].transform_point3(m.bodies[b as usize].center))
    };
    let start = at(&w);
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let mut guide_off = 0.0_f64;
    for _ in 0..(20.0 / 0.05) as usize {
        w.step(0.05);
        for (_, near) in w.model.mech.as_deref().unwrap().path_guides() {
            guide_off = guide_off.max(near.distance);
        }
    }
    let end = at(&w);
    for i in 0..2 {
        assert!(end[i].distance(start[i]) > 1000.0, "cart {i} rolled along: {:.0} LDU", end[i].distance(start[i]));
    }
    assert!(guide_off < 3.0, "every axle on the track: {guide_off:.2} LDU off at most");
}

/// Wheels only: the cart with a beam hanging down to the floor from its frame is reported and
/// stays on its stand, its frame fixed.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cart_with_a_skid_stays_on_its_stand() {
    let text =
        std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Cart on the floor.ldr")).unwrap();
    // A beam of 5 on a pin in the chassis beam's middle hole, hanging down past the floor (to
    // y = 89; the floor is at 50).
    let skid = "1 4 0 40 -40 -1 0 0 0 0 1 0 1 0 32316.dat\n1 71 0 0 -30 0 0 -1 0 1 0 1 0 0 3673.dat\n0 !KINEBRICK FLOOR";
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("skid.ldr");
    std::fs::write(&path, text.replace("0 !KINEBRICK FLOOR", skid)).unwrap();
    let mut w = Engine::open(None).unwrap().load(&path).unwrap();
    let said: Vec<String> = w.problems().into_iter().filter(|p| p.title == "Stays on its stand").map(|p| p.detail).collect();
    assert_eq!(said.len(), 1, "{:?}", w.problems());
    assert!(said[0].contains("32316.dat"), "names the beam: {}", said[0]);
    assert!(w.model.mech.as_deref().unwrap().floor.is_none());
    let (start, _) = frame_at(&w);
    w.play();
    w.step(2.0);
    assert_eq!(frame_at(&w).0, start, "the frame stays where it is built");
}

/// Suspension on a floor (plan `sim-engine.md`, SE9's open point): each axle of the car is on an
/// arm that a shock absorber holds down. It rises onto its springs (they are built a little
/// short), sways and settles where they carry its weight, drives off and stops, rocking each
/// time, and its pins stay still in their holes while it stands.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_sprung_car_stands_on_its_springs_and_drives() {
    use kb_mech::dynamics::LDU_M;
    let mut w = example("wip/Sprung car on the floor.ldr");
    assert!(w.problems().iter().all(|p| p.severity != Severity::Blocker && p.title != "Stays on its stand"), "{:?}", w.problems());
    {
        let m = w.model.mech.as_deref().unwrap();
        let floor = m.floor.as_ref().expect("it stands on the floor");
        assert_eq!((floor.root.len(), floor.wheels.len(), m.springs.len()), (6, 4, 2), "a free frame, four wheels, two shocks");
        assert!(m.springs.iter().all(|s| (s.rest - 110.0).abs() < 1e-6 && s.min == 90.0), "{:?}", m.springs);
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (start, _) = frame_at(&w);
    let lengths = |w: &World| {
        let m = w.model.mech.as_deref().unwrap();
        [m.spring_length(0), m.spring_length(1)]
    };
    // What happened over `s` seconds: the lowest and highest the frame got (LDU up from where
    // it was built), and the shortest and longest the shocks got.
    let over = |w: &mut World, s: f64| {
        let (mut up, mut len) = ((f64::MAX, f64::MIN), (f64::MAX, f64::MIN));
        for _ in 0..(s * 240.0).round() as usize {
            w.step(1.0 / 240.0);
            let rise = start.y - frame_at(w).0.y;
            up = (up.0.min(rise), up.1.max(rise));
            for l in lengths(w) {
                len = (len.0.min(l), len.1.max(l));
            }
        }
        (up, len)
    };
    // Built 2.3 LDU short of their rest length, the shocks push the car up: it overshoots, sways
    // and settles within half a second.
    assert!(lengths(&w).iter().all(|l| (l - 107.703).abs() < 0.01), "built short: {:?}", lengths(&w));
    let (up, len) = over(&mut w, 0.5);
    assert!(up.1 > 3.4 && up.1 < 5.0, "overshoots: {up:?}");
    assert!(len.1 < 110.0 + 1e-6 && len.0 > 107.7, "within the stroke: {len:?}");
    let (up, _) = over(&mut w, 0.4);
    assert!(up.1 - up.0 < 0.01, "settled: {up:?}");
    let rest = start.y - frame_at(&w).0.y;
    assert!((3.3..4.0).contains(&rest), "standing {rest:.3} LDU higher than built");
    // Each spring carries its end of the car: about the arm's pivot, the floor's push on the
    // axle, the weight of the arm with its axle and wheels, and the shock's push balance.
    {
        let m = w.model.mech.as_deref().unwrap();
        let p = m.spring_physics.as_ref().expect("it has weight");
        let at = |b: u32| m.poses[b as usize].transform_point3(p.masses[b as usize].com);
        let g = p.gravity.length();
        let total: f64 = p.masses.iter().map(|x| x.mass_kg).sum();
        let com_x = (0..m.bodies.len() as u32).map(|b| p.masses[b as usize].mass_kg * at(b).x).sum::<f64>() / total;
        let floor = m.floor.as_ref().unwrap();
        let mut axles: Vec<u32> = floor.wheels.iter().map(|x| x.body).collect();
        axles.dedup();
        assert_eq!(axles.len(), 2);
        let axle_x = |b: u32| m.poses[b as usize].transform_point3(floor.wheels.iter().find(|x| x.body == b).unwrap().centre).x;
        for (i, &axle) in axles.iter().enumerate() {
            let other = axles[1 - i];
            // The floor's push on this axle (N), from the whole car's balance.
            let push = total * g * (com_x - axle_x(other)) / (axle_x(axle) - axle_x(other));
            let arm = m.bodies[axle as usize].parent.unwrap();
            let pin = m.bodies[arm as usize].parent.unwrap();
            let pivot = m.poses[pin as usize].transform_point3(m.bodies[arm as usize].axis.unwrap().point);
            // The arm and all it carries.
            let rides = |mut b: u32| loop {
                if b == arm {
                    return true;
                }
                match m.bodies[b as usize].parent {
                    Some(up) => b = up,
                    None => return false,
                }
            };
            let weight: f64 =
                (0..m.bodies.len() as u32).filter(|&b| rides(b)).map(|b| p.masses[b as usize].mass_kg * g * (at(b).x - pivot.x)).sum();
            // The shock on this arm (the one with an end on the arm's pin, 40 LDU from the pivot;
            // the spring itself is between the shock's cylinder and rod): that end, and its push
            // along its line.
            let ends = |s: &kb_mech::Spring| [m.poses[s.a as usize].transform_point3(s.pa), m.poses[s.b as usize].transform_point3(s.pb)];
            let (si, s) =
                m.springs.iter().enumerate().find(|(_, s)| ends(s).iter().any(|e| e.distance(pivot) < 60.0)).expect("a shock on the arm");
            let [ea, eb] = ends(s);
            let (on, off) = if eb.distance(pivot) < ea.distance(pivot) { (eb, ea) } else { (ea, eb) };
            let force = (on - off).normalize() * (p.stiffness * (s.rest - m.spring_length(si)) * LDU_M);
            // Moments about the pivot's axis (N·LDU; +Y is down, so the floor pushes along −Y).
            let moment = |r: DVec3, f: DVec3| r.x * f.y - r.y * f.x;
            let floor_m = (axle_x(axle) - pivot.x) * -push;
            let shock_m = moment(on - pivot, force);
            let sum = floor_m + weight + shock_m;
            assert!(
                sum.abs() < 0.06 * floor_m.abs(),
                "axle {i}: the floor's push {push:.3} N ({floor_m:.2}), the arm's weight ({weight:.2}) and the shock's {:.3} N ({shock_m:.2}) balance: {sum:.3}",
                force.length()
            );
        }
        // Pins and the shocks' ends stay still in their holes (all but the root, the two axles
        // and nothing else moves, and nothing at all while it stands).
        assert!(m.qd.iter().all(|v| v.abs() < 2e-4), "standing still: {:?}", m.qd);
    }
    let q0 = w.model.mech.as_deref().unwrap().q.clone();
    over(&mut w, 0.1);
    // 40 rpm on tyres of radius 30 from 1 s to 3 s: it sways as it starts, then runs level.
    let (up, _) = over(&mut w, 0.5);
    assert!(up.1 - up.0 > 0.5, "rocks as it drives off: {up:?}");
    let a = frame_at(&w).0;
    let (up, len) = over(&mut w, 1.5);
    let run = frame_at(&w).0.distance(a);
    assert!((run - 188.5).abs() < 2.0, "rolls at the tyres' rim speed: {run:.1} LDU in 1.5 s");
    assert!(up.1 - up.0 < 0.02 && len.1 - len.0 < 0.2, "level on the way: {up:?}, shocks {len:?}");
    // Stopped at 3 s: it rocks, and stands as before.
    let (up, _) = over(&mut w, 0.6);
    assert!(up.1 - up.0 > 0.5, "rocks as it stops: {up:?}");
    over(&mut w, 0.3);
    assert!((start.y - frame_at(&w).0.y - rest).abs() < 0.01, "standing as before");
    // No pin turned in its hole on the way: every turning joint but the root's and the axles'
    // is where it was, but for the arms' and shocks' own sway.
    let m = w.model.mech.as_deref().unwrap();
    let floor = m.floor.as_ref().unwrap();
    for (k, (&now, &was)) in m.q.iter().zip(&q0).enumerate() {
        let body = m.coord_body[k];
        if floor.root.contains(&k) || floor.wheels.iter().any(|x| x.body == body) || m.bodies[body as usize].axis.is_none() {
            continue;
        }
        assert!((now - was).abs() < 0.01, "coordinate {k} (body {body}) turned {:.4} rad", now - was);
    }
}

/// Where resting group `g` is: its root's centre, how far it is turned about the upright and how
/// far it tips (degrees).
fn rests_at(w: &World, g: usize) -> (DVec3, f64, f64) {
    let m = w.model.mech.as_deref().unwrap();
    let root = m.rest.groups[g].root;
    let pose = m.poses[root as usize];
    let (x, up) = (pose.matrix3 * DVec3::X, pose.matrix3 * DVec3::Y);
    (
        pose.transform_point3(m.bodies[root as usize].center),
        x.z.atan2(x.x).to_degrees(),
        up.dot(DVec3::Y).clamp(-1.0, 1.0).acos().to_degrees(),
    )
}

/// Resting groups (plan `sim-engine.md`, SE10): the plate is joined to nothing and set to rest.
/// It comes down the 4 LDU onto the four tyres, the driven axle carries it along at the tyres'
/// rim speed and back, and the free axle rolls under it.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_plate_rests_on_its_rollers_and_is_carried_along() {
    let mut w = example("wip/Plate on rollers.ldr");
    assert!(w.problems().iter().all(|p| !p.title.starts_with("Loose") && !p.title.starts_with("Left what")), "{:?}", w.problems());
    {
        let m = w.model.mech.as_deref().unwrap();
        assert_eq!((m.rest.groups.len(), m.rest.groups[0].coords.len()), (1, 6), "one group on a free root joint");
        assert_eq!(m.rest.pairs.len(), 4, "the four tyres under the plate");
        assert!(m.rest.pairs.iter().all(|p| p.disc.tyre && (p.disc.radius - 30.0).abs() < 0.5), "{:?}", m.rest.pairs);
    }
    // The line is read, written back, and gone once the group no longer rests.
    {
        let c = w.model.conn.as_ref().unwrap();
        let refs = kb_sim::overrides::PartRefs { scene: &w.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let mut ov = c.overrides.clone();
        assert_eq!(ov.rest.len(), 1, "REST is read");
        let lines = |ov: &kb_connect::Overrides| kb_sim::overrides::connection_lines(&refs, &c.inst_of, ov).0;
        assert_eq!(lines(&ov).iter().filter(|l| l.as_str() == "REST r1").count(), 1, "{:?}", lines(&ov));
        ov.rest.clear();
        assert!(!lines(&ov).iter().any(|l| l.starts_with("REST")), "{:?}", lines(&ov));
    }
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (start, ..) = rests_at(&w, 0);
    let (mut tipped, mut aside) = (0.0_f64, 0.0_f64);
    let mut after = |w: &mut World, s: f64| {
        for _ in 0..(s * 20.0).round() as usize {
            w.step(0.05);
            let (at, _, tip) = rests_at(w, 0);
            tipped = tipped.max(tip);
            aside = aside.max((at.z - start.z).abs());
        }
        rests_at(w, 0).0 - start
    };
    // 6 rpm on tyres of radius 30: 18.8 LDU/s, for 2 s.
    let d = after(&mut w, 2.0);
    assert!((d.y - 4.0).abs() < 0.05, "down onto the tyres: {d}");
    assert!((35.0..38.5).contains(&d.x), "carried along at the rim speed: {d}");
    {
        let m = w.model.mech.as_deref().unwrap();
        assert!((m.q[0] - m.q[1]).abs() < 0.05 * m.q[0].abs(), "the free axle rolls under it: {} and {}", m.q[0], m.q[1]);
    }
    // Back the other way for 4 s, and forward again for 2: where it started.
    let d = after(&mut w, 4.0);
    assert!((-38.5..-35.0).contains(&d.x), "and back: {d}");
    let d = after(&mut w, 2.0);
    assert!(d.x.abs() < 1.5 && (d.y - 4.0).abs() < 0.05, "where it started: {d}");
    drop(after);
    assert!(tipped < 0.2 && aside < 0.2, "level and straight all the way: tipped {tipped:.3}°, {aside:.3} LDU aside");
    assert!(!w.model.mech.as_deref().unwrap().rest.groups[0].stopped);
}

/// Without the line the plate is a loose group: it stays where it is built, and the Problems
/// pane says it could rest. Carried off its rollers, a resting plate is stopped and reported.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_plate_not_set_to_rest_stays_and_one_carried_off_is_stopped() {
    let text = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Plate on rollers.ldr")).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let load = |name: &str, text: String| {
        let path = dir.path().join(name);
        std::fs::write(&path, text).unwrap();
        Engine::open(None).unwrap().load(&path).unwrap()
    };
    // Not set to rest.
    let mut w = load("loose.ldr", text.replace("0 !KINEBRICK REST r1\n", "").replace("0 !KINEBRICK REST r1\r\n", ""));
    let said: Vec<String> = w.problems().into_iter().filter(|p| p.title.starts_with("Loose")).map(|p| p.detail).collect();
    assert_eq!(said.len(), 1, "{:?}", w.problems());
    assert!(said[0].contains("Rest on what is under it"), "says it could rest: {}", said[0]);
    let m = w.model.mech.as_deref().unwrap();
    assert!(m.rest.groups.is_empty());
    let plate = (0..m.bodies.len()).find(|&b| m.bodies[b].parent.is_none() && b as u32 != m.ground).unwrap();
    w.play();
    w.step(2.0);
    assert_eq!(w.model.mech.as_deref().unwrap().poses[plate], glam::DAffine3::IDENTITY, "it stays where it is built");
    // Set to rest, and driven off: 40 rpm the other way, past the driven axle.
    let mut w = load("off.ldr", text.replace("keys=0:6,2:-6,6:6", "keys=0:-40"));
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    for _ in 0..200 {
        w.step(0.05);
    }
    let g = &w.model.mech.as_deref().unwrap().rest.groups[0];
    assert!(g.stopped, "it left its rollers: at {:?}", rests_at(&w, 0));
    let before = rests_at(&w, 0).0;
    w.step(1.0);
    assert!(rests_at(&w, 0).0.distance(before) < 1e-6, "and stays where it got to");
    assert!(w.problems().iter().any(|p| p.title.starts_with("Left what it rests on")), "{:?}", w.problems());
}

/// The turntable of releases issue 10 (the reporter's model, not in the repository: set
/// `KB_TURNTABLE` to its file): a cage of eight dishes between two gear rings, nothing joining
/// the three. With the lower ring the frame and the cage and the upper ring set to rest, the
/// ring lies on the dishes and the dishes on the lower ring, and the upper ring turned by hand
/// takes the cage round at half its speed.
#[test]
#[ignore = "needs the LDraw library, part data and the issue's model on this machine"]
fn real_library_turntable_cage_rolls_at_half_the_rings_speed() {
    let Some(path) = std::env::var_os("KB_TURNTABLE") else { return };
    // Part ids for a quarter of the lower ring, a piece of the cage and a quarter of the upper
    // ring (placing lines 1, 11 and 57), and the three settings.
    let (mut out, mut n, mut tail) = (Vec::new(), 0, Vec::new());
    for line in std::fs::read_to_string(path).unwrap().lines() {
        let words: Vec<&str> = line.split_whitespace().collect();
        if words.first() == Some(&"1") {
            n += 1;
            if let Some(what) = [(1, "GROUND"), (11, "REST"), (57, "REST")].iter().find(|x| x.0 == n).map(|x| x.1) {
                out.push(format!("0 !KINEBRICK ID t{n} of={} at={},{},{}", words[14], words[2], words[3], words[4]));
                tail.push(format!("0 !KINEBRICK {what} t{n}"));
            }
        }
        out.push(line.to_string());
    }
    out.extend(tail);
    let dir = tempfile::tempdir().unwrap();
    let file = dir.path().join("turntable.ldr");
    std::fs::write(&file, out.join("\r\n")).unwrap();
    let mut w = Engine::open(None).unwrap().load(&file).unwrap();
    assert!(w.problems().iter().all(|p| !p.title.starts_with("Loose") && !p.title.starts_with("A Kinebrick line")), "{:?}", w.problems());
    let ring = {
        let m = w.model.mech.as_mut().unwrap();
        assert_eq!(m.rest.groups.len(), 2, "the cage and the upper ring rest");
        // The upper ring's turn about the upright.
        let b = m.rest.groups[1].chain[3];
        m.set_driver(b, 1.0);
        1
    };
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let (c0, r0) = (rests_at(&w, 0).0, rests_at(&w, ring).0);
    let (mut tipped, mut moved) = (0.0_f64, 0.0_f64);
    for _ in 0..40 {
        w.step(0.05);
        for g in 0..2 {
            tipped = tipped.max(rests_at(&w, g).2);
        }
        moved = moved.max((rests_at(&w, 0).0 - c0).length()).max((rests_at(&w, ring).0 - r0).length());
    }
    let (cage, top) = (rests_at(&w, 0).1, rests_at(&w, ring).1);
    assert!((top.abs() - 114.6).abs() < 1.0, "the ring turns 2 rad in 2 s: {top:.1}°");
    assert!((cage / top - 0.5).abs() < 0.01, "the cage at half the ring's speed: {cage:.2}° for {top:.2}°");
    assert!(tipped < 0.1 && moved < 3.0, "level and in place: tipped {tipped:.3}°, moved {moved:.2} LDU");
    assert!(w.model.mech.as_deref().unwrap().rest.groups.iter().all(|g| !g.stopped));
}

/// The Ratchet example: the pawl hangs on a pin onto the gear. Its track turns the axle the way
/// the pawl catches, and the gear stops; turned the other way the gear lifts the pawl tooth by
/// tooth and turns on, and the pin the pawl hangs on stays still in its hole (it used to spin
/// up, taking a share of every swing of the pawl).
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_ratchet_turns_one_way_and_holds_the_other() {
    let (gear, pin) = (1, 5);
    let mut w = example("Ratchet.ldr");
    w.play();
    w.step(1.0);
    let caught = turned(&w, gear);
    w.step(2.0);
    let held = (turned(&w, gear) - caught).abs().to_degrees();
    assert!(held < 1.0, "the pawl holds it: {held:.2}°");
    // Held, it is stuck: the Play notice names what holds it.
    let m = w.model();
    let mech = m.mech.as_ref().unwrap();
    let stuck = m.stuck.stuck(mech);
    assert_eq!(stuck.len(), 1, "the driven axle is stuck: {stuck:?}");
    assert!(!stuck[0].holds.is_empty(), "held by the pawl on the gear");

    let text = std::fs::read_to_string(Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/Ratchet.ldr")).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("free way.ldr");
    std::fs::write(&path, text.replace("keys=0:30", "keys=0:-30").replace("use=knobs", "use=timeline")).unwrap();
    let mut w = Engine::open(None).unwrap().load(&path).unwrap();
    w.play();
    let mut gone = 0.0;
    for _ in 0..12 {
        let before = turned(&w, gear);
        w.step(0.25);
        let d = (turned(&w, gear) - before).rem_euclid(std::f64::consts::TAU);
        gone += d.min(std::f64::consts::TAU - d);
    }
    assert!(gone.to_degrees() > 300.0, "the free way it turns on: {:.0}°", gone.to_degrees());
    let spun = turned(&w, pin).to_degrees().abs();
    assert!(spun < 2.0, "the pin stays in its hole: {spun:.1}°");
    let m = w.model();
    assert!(m.stuck.stuck(m.mech.as_ref().unwrap()).is_empty(), "turning freely, nothing is stuck");
}

/// The springs and ratio couplings a loaded example's bands made: (band springs, belt couplings).
fn bands(w: &World) -> (usize, usize) {
    let m = w.model();
    let springs = m.mech.as_ref().map_or(0, |m| m.springs.iter().filter(|s| s.slack).count());
    let belts = m.conn.as_ref().map_or(0, |c| c.graph.meshes.iter().filter(|g| g.kind == kb_connect::MeshKind::Ratio).count());
    (springs, belts)
}

/// Rubber bands as springs (plan `mechanism-coverage.md`, phase 5): a band round bushes on the
/// frame and on an arm, kept where it pulled the arm over: resting against the axle at the
/// frame's end (gravity and contacts on), nothing moves, the bushes standing still in their
/// holes. Driven into that axle the arm stops (a pose kept leaning on a part still stops on it);
/// driven back it turns freely.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_band_lever_rests_against_its_axle_and_stops_on_it() {
    let mut w = example("wip/Band lever.ldr");
    assert_eq!(bands(&w), (1, 0), "a spring, not a belt");
    w.play();
    w.step(2.0);
    for part in [2, 4, 6] {
        assert!(turned(&w, part).to_degrees() < 0.5, "part {part} at rest: {:.2}°", turned(&w, part).to_degrees());
    }
    for (rpm, free) in [(5.0, false), (-5.0, true)] {
        let mut w = example("wip/Band lever.ldr");
        w.drive(2, rpm).unwrap();
        w.play();
        w.step(1.0);
        let turn = turned(&w, 2).to_degrees();
        assert_eq!(turn > 20.0, free, "driven at {rpm} rpm it turned {turn:.1}°");
    }
}

/// A catapult arm built pulled back is flung to its stop at upright, and the band holds it there.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_band_catapult_flings_its_arm_to_the_stop() {
    let mut w = example("wip/Band catapult.ldr");
    assert_eq!(bands(&w), (1, 0));
    w.play();
    w.step(0.2);
    let flung = turned(&w, 2).to_degrees();
    assert!((flung - 40.0).abs() < 1.0, "at its stop: {flung:.1}°");
    w.step(1.0);
    assert!((turned(&w, 2).to_degrees() - flung).abs() < 0.5, "held there");
}

/// A belt and a spring band in one model: the belt turns both bushes at the groove ratio (two
/// couplings), the spring band pulls the tensioner arm to its stop.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_band_tensioner_has_a_belt_and_a_spring() {
    let mut w = example("wip/Band tensioner.ldr");
    assert_eq!(bands(&w), (1, 2), "one spring band, one belt round three pulleys");
    w.play();
    w.step(0.25);
    let (wheel, bush) = (turned(&w, 2).to_degrees(), turned(&w, 4).to_degrees());
    assert!((wheel - 30.0).abs() < 2.0, "the wheel turns as its track says: {wheel:.1}°");
    assert!((bush / wheel - 29.531 / 8.781).abs() < 0.1, "the bush at the groove ratio: {bush:.1}° to {wheel:.1}°");
    assert!((turned(&w, 6).to_degrees() - 20.0).abs() < 1.0, "the arm at its stop: {:.1}°", turned(&w, 6).to_degrees());
}

/// Gears pressed into mesh (`kb_mech::press`): the gear on the tensioner arm is modelled 12 LDU
/// clear of the gear on the frame. The band swings the arm in until the teeth meet (19.5°, short
/// of its 20° stop), and then the track's gear on the arm turns the frame gear at 1:1.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_gear_tensioner_band_presses_the_gears_into_mesh() {
    // Parts: 3 the arm, 9 the frame gear, 11 the gear on the arm.
    let mut w = example("wip/Gear tensioner.ldr");
    assert_eq!(w.model().mech.as_ref().map(|m| m.presses.len()), Some(1));
    w.play();
    w.step(0.5);
    let arm = turned(&w, 3).to_degrees();
    assert!((arm - 19.47).abs() < 0.3, "the arm stops where the teeth meet: {arm:.2}°");
    assert!(w.model().mech.as_ref().is_some_and(|m| m.press_engaged(0)));
    let (frame0, gear0) = (turned(&w, 9), turned(&w, 11));
    w.step(0.125);
    let (frame, gear) = ((turned(&w, 9) - frame0).to_degrees(), (turned(&w, 11) - gear0).to_degrees());
    assert!(gear > 10.0 && (frame - gear).abs() < 0.5, "the frame gear turns with the arm's: {frame:.1}° to {gear:.1}°");
}

/// How far part `i` has moved from where it is built (model axes: +Y is down).
fn moved(w: &World, i: usize) -> glam::DVec3 {
    w.snapshot().parts[i].translation - w.parts()[i].rest.translation
}

/// String `ri`'s slack in a loaded example (LDU; 0 taut).
fn slack(w: &World, ri: usize) -> f64 {
    w.model().mech.as_ref().map_or(f64::NAN, |m| m.rope_slack(ri))
}

/// Strings (plan `mechanism-coverage.md`, phase 6): a drum winds a string over a pulley and lifts
/// the hook hanging on it, 10 rpm on a 27.5 LDU drum: 57.6 LDU in two seconds; then lowers it.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_winch_lifts_its_hook_and_lowers_it() {
    let mut w = example("wip/Winch.ldr");
    assert_eq!(w.model().mech.as_ref().map(|m| m.ropes.len()), Some(1));
    w.play();
    w.step(2.0);
    let up = -moved(&w, 5).y;
    assert!((up - 57.6).abs() < 1.5, "lifted: {up:.1}");
    assert!(slack(&w, 0) < 0.1, "taut: {}", slack(&w, 0));
    w.step(3.2);
    assert!(moved(&w, 5).y.abs() < 1.5, "lowered back: {:.1}", moved(&w, 5).y);
}

/// The hook comes to rest on the beam below and the string goes slack; wound in again, it lifts.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_slack_rope_rests_its_hook_on_the_beam_then_lifts_it() {
    let mut w = example("wip/Slack rope.ldr");
    w.play();
    w.step(3.2);
    let rest = moved(&w, 5).y;
    assert!(rest > 30.0 && rest < 50.0, "on the beam: {rest:.1}");
    assert!(slack(&w, 0) > 30.0, "the string slack: {:.1}", slack(&w, 0));
    w.step(4.2);
    assert!(slack(&w, 0) < 0.1, "taut again: {:.1}", slack(&w, 0));
    assert!(moved(&w, 5).y < 0.0, "lifted off the beam: {:.1}", moved(&w, 5).y);
}

/// On a pulley block (two strands) the hook rises half as fast as the Winch's: 28.8 in 2 s.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_pulley_block_lifts_at_half_speed() {
    let mut w = example("wip/Pulley block.ldr");
    w.play();
    w.step(2.0);
    let up = -moved(&w, 6).y;
    assert!((up - 28.8).abs() < 1.0, "lifted: {up:.1}");
}

/// A drum winds a string pulling a lever over against a rubber band, and pays it back out: the
/// band pulls the lever back, the string taut all the while.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_string_lever_is_pulled_over_and_let_back() {
    let mut w = example("wip/String lever.ldr");
    assert_eq!(bands(&w).0, 1, "the band is a spring");
    w.play();
    w.step(1.6);
    let over = turned(&w, 4).to_degrees();
    assert!(over > 10.0 && over < 20.0, "pulled over: {over:.1}°");
    assert!(slack(&w, 0) < 0.1, "taut: {}", slack(&w, 0));
    w.step(3.2);
    assert!(turned(&w, 4).to_degrees() < 1.0, "let back: {:.1}°", turned(&w, 4).to_degrees());
    assert!(slack(&w, 0) < 0.1, "taut: {}", slack(&w, 0));
}

/// The Limits pane's rows: the catapult's LIMIT line on its arm, and the winch's three found
/// ones (the hook at its pulley, the drum fully unwound, the string's length).
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_limits_view_lists_set_and_found_limits() {
    let w = example("wip/Band catapult.ldr");
    let (m, c) = (w.model().mech.as_ref().unwrap(), w.model().conn.as_ref().unwrap());
    let rows = kb_sim::limits_view::rows(m, c);
    assert_eq!(rows.len(), 1);
    let r = &rows[0];
    assert!(r.turn && r.editable && r.set == Some(0), "{r:?}");
    assert_eq!((r.lo, r.hi), (-40.0, 5.0));
    let w = example("wip/Winch.ldr");
    let (m, c) = (w.model().mech.as_ref().unwrap(), w.model().conn.as_ref().unwrap());
    let rows = kb_sim::limits_view::rows(m, c);
    assert_eq!(rows.len(), 3, "{rows:?}");
    // (A drum's turns and a hook's drop narrow by a LIMIT line; the string's length is the string.)
    assert!(rows.iter().all(|r| r.set.is_none() && r.editable != r.string), "found ones only, none set: {rows:?}");
    assert_eq!(rows.iter().filter(|r| r.string).count(), 1);
    assert_eq!(rows.iter().filter(|r| r.turn).count(), 1, "the drum");
    assert!(rows.iter().all(|r| r.shape.is_some() || r.string), "each drawn but the string");
}

/// The first air node called `what` in a loaded example: its pressure above the open air (bar).
fn air(w: &World, what: &str) -> f64 {
    let net = w.model().mech.as_ref().and_then(|m| m.air.as_ref());
    net.and_then(|n| n.nodes.iter().find(|n| n.what == what)).map_or(f64::NAN, |n| n.pressure - 1.0)
}

/// Pneumatics (plan `mechanism-coverage.md`, phase 7): a crank works a hand pump into a tank, its
/// pressure climbing stroke by stroke and never past the pump's most (2 bar).
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_pump_fills_its_tank_stroke_by_stroke() {
    let mut w = example("wip/Pump and tank.ldr");
    assert_eq!(w.model().conn.as_ref().map(|c| c.air.tubes.len()), Some(2));
    w.play();
    w.step(4.0);
    let first = air(&w, "tank");
    assert!(first > 0.1 && first < 0.2, "a few strokes in: {first:.3}");
    w.step(8.0);
    let later = air(&w, "tank");
    assert!(later > first + 0.2 && later <= 2.0, "climbing: {later:.3}");
}

/// A pump run as a motor: its track works the crank it is on back and
/// forth, whichever sign its speed has, and the tank fills as with the crank's own rocking track.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_pump_run_as_a_motor_fills_its_tank_either_way() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Pump and tank.ldr");
    let text = std::fs::read_to_string(&path).unwrap();
    let e = Engine::open(None).unwrap();
    for speed in ["60", "-60"] {
        let track = text.lines().find(|l| l.contains("TRACK part=d1")).unwrap();
        let text = text.replace(track, &format!("0 !KINEBRICK TRACK pump=s1.0 keys=0:{speed}"));
        let mut w = e.from_text(Some(&path), text.as_bytes());
        let tl = &w.model().timeline;
        assert!(matches!(tl.tracks.as_slice(), [t] if matches!(t.target, kb_sim::timeline::Target::Pump { .. })), "{:?}", tl.tracks);
        w.play();
        w.step(8.0);
        let p = air(&w, "tank");
        assert!(p > 0.2 && p <= 2.0, "{speed} strokes a minute: the tank fills: {p:.3}");
    }
}

/// A free-standing pump (its base on a pin, its knob on none) run as a motor: its knob goes in and
/// out on its own and fills the tank.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_free_standing_pump_run_as_a_motor_strokes_its_knob() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples/wip/Pump and tank.ldr");
    let text = std::fs::read_to_string(&path).unwrap();
    // The knob's pin taken out, the pump fitted on its base's pin alone.
    let lines: Vec<String> = text
        .lines()
        .filter(|l| !l.contains("ID p1") && !l.contains("3749.dat") && !l.contains("SPRING end=p1"))
        .map(|l| match l {
            l if l.contains("TRACK part=d1") => "0 !KINEBRICK TRACK pump=s1.0 keys=0:60".to_string(),
            l if l.contains("SPRING end=p2") => format!("{l} along=0,-0.125,-0.992"),
            l => l.to_string(),
        })
        .collect();
    let mut w = Engine::open(None).unwrap().from_text(Some(&path), lines.join("\n").as_bytes());
    let mech = w.model().mech.as_ref().unwrap();
    let Some(kb_sim::timeline::Target::Pump { pump, body, .. }) = w.model().timeline.tracks.first().map(|t| t.target) else {
        panic!("{:?}", w.model().timeline.tracks)
    };
    let spring = mech.air.as_ref().unwrap().pumps[pump].spring;
    assert_eq!(body, mech.springs[spring].b, "it drives its own knob");
    w.play();
    let (mut lo, mut hi) = (f64::MAX, f64::MIN);
    for _ in 0..80 {
        w.step(0.05);
        let len = w.model().mech.as_ref().unwrap().spring_length(spring);
        (lo, hi) = (lo.min(len), hi.max(len));
    }
    assert!(lo < 150.0 && hi > 185.0, "in and out over most of its stroke (140 to 200): {lo:.1} to {hi:.1}");
    let p = air(&w, "tank");
    assert!(p > 0.2, "the tank fills: {p:.3}");
}

/// A valve split into its box and lever: the timeline throws the lever and the cylinder lifts the
/// arm, then pulls it back down; the tank's air goes into it.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_valve_works_a_cylinder_both_ways() {
    let mut w = example("wip/Valve works a cylinder.ldr");
    let net = w.model().mech.as_ref().and_then(|m| m.air.clone()).unwrap();
    assert!(matches!(net.valves[0].setting, kb_mech::air::Setting::Lever { .. }), "the lever works it");
    // Every tube end sits on a part (the cylinder's and pump's on their fitted pieces), so the
    // tubes bend to follow them.
    let tubes = &w.model().conn.as_ref().unwrap().air.tubes;
    assert_eq!(tubes.len(), 4);
    assert!(tubes.iter().all(|t| t.ends.iter().all(|e| e.0.is_some())), "{tubes:?}");
    w.play();
    w.step(9.9);
    let full = air(&w, "tank");
    assert!(turned(&w, 13).to_degrees() < 1.0, "the arm down while the valve is closed");
    w.step(1.6);
    let up = turned(&w, 13).to_degrees();
    assert!(up > 60.0, "lifted: {up:.1}°");
    assert!(air(&w, "tank") < full, "the tank's air went into the cylinder");
    w.step(4.4);
    let down = turned(&w, 13).to_degrees();
    assert!(down < 5.0, "pulled back down: {down:.1}°");
}

/// A small cylinder pushing an arm against a shock absorber's spring: the arm moves out as the
/// pressure climbs and stops part way when the air is at the pump's most, the spring then needing
/// more than pressure × area.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_cylinder_stalls_on_a_load_heavier_than_pressure_times_area() {
    let mut w = example("wip/Cylinder stalls.ldr");
    w.play();
    w.step(20.0);
    let part_way = turned(&w, 11).to_degrees();
    assert!(part_way > 3.0, "moving out as the air climbs: {part_way:.1}°");
    w.step(50.0);
    // Each stroke gives less as the air nears the pump's most: it creeps up to it.
    let p = air(&w, "cylinder (out)");
    assert!(p > 1.9 && p < 2.05, "about at the pump's most: {p:.3}");
    let stalled = turned(&w, 11).to_degrees();
    assert!(stalled > 15.0 && stalled < 28.0, "stalled part way: {stalled:.1}°");
    w.step(10.0);
    assert!((turned(&w, 11).to_degrees() - stalled).abs() < 0.5, "and barely moves on");
}

/// A motor works the pump: with ideal motors it turns until the pump is at its most (2 bar);
/// with *Real motors* the pump has no most, and the pressure climbs until the motor stalls.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_motor_compressor_climbs_until_the_motor_stalls() {
    let mut w = example("wip/Motor compressor.ldr");
    w.play();
    w.step(10.0);
    let p = air(&w, "tank");
    // The pump's most depends a little on the air in the tubes too (2.01 with this model's).
    assert!((p - 2.0).abs() < 0.02, "ideal motors: up to the pump's most: {p:.3}");
    // Real motors (no masses: the motor's rotor, losses and the springs).
    let w = example("wip/Motor compressor.ldr");
    let model = w.model();
    let (mut mech, conn) = (model.mech.as_deref().cloned().unwrap(), model.conn.as_ref().unwrap());
    mech.run_motors();
    let parts: Vec<u32> = mech.motors.iter().map(|m| m.part).collect();
    let (lines, ids) = kb_sim::overrides::power(&model.loaded.scene, conn, &parts);
    let (mut real, _) = kb_sim::real_motors::RealMotors::new(&mech, &conn.graph, (&lines, &ids), Vec::new()).unwrap();
    let tank = |m: &kb_mech::Mechanism| m.air.as_ref().unwrap().nodes.iter().find(|n| n.what == "tank").unwrap().pressure - 1.0;
    let mut at = Vec::new();
    for s in 0..6 {
        for _ in 0..240 {
            real.step(&mut mech, &[], 1.0 / 240.0);
        }
        at.push((tank(&mech), real.motor(0).unwrap().stalled));
        assert!(s == 0 || at[s].0 >= at[s - 1].0 - 1e-6, "climbing: {at:?}");
    }
    let (p, stalled) = at[5];
    assert!(stalled, "the motor stalled: {at:?}");
    assert!(p > 0.5 && p < 1.5, "against the air: {p:.3}");
}

/// A ratchet whose pawl (a liftarm with a bush for its tooth) falls onto the wheel while nothing
/// holds the wheel: the bush sinks into a gap and pushes the wheel round. Driven after that, the
/// wheel turns the free way and the pawl holds it the other (a contact measured the wrong way
/// round as the bush sank in used to hold it both ways).
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_ratchet_let_fall_on_a_free_wheel_still_turns_one_way() {
    const MODEL: &str = "0 Ratchet with a bush for its tooth
0 !KINEBRICK ID p1
1 4 0 0 0 0 0 1 1 0 0 0 1 0 32278.dat
1 0 0 0 10 0 0 -1 0 1 0 1 0 0 4519.dat
1 71 0 0 20 1 0 0 0 1 0 0 0 1 3648b.dat
1 0 40 0 10 0 0 -1 0 1 0 1 0 0 4519.dat
0 !KINEBRICK ID p3
1 72 40 0 20 1 0 0 0 1 0 0 0 1 3647.dat
0 !KINEBRICK ID p2
1 4 0 -60 0 0 0 1 1 0 0 0 1 0 32278.dat
1 19 -40 -60 10 0 0 -1 0 1 0 1 0 0 3749.dat
0 !KINEBRICK ID p4
1 0 -20 -60 20 0 0 1 0 1 0 -1 0 0 42135.dat
1 0 -10 -60 20 1 0 0 0 1 0 0 0 1 3704.dat
1 71 0 -60 20 0 0 1 0 1 0 -1 0 0 3713.dat
0 !KINEBRICK GROUND p1
0 !KINEBRICK GROUND p2
0 !KINEBRICK GRAVITY on
0 !KINEBRICK CONTACTS on
0 !KINEBRICK TEETH on
0 !KINEBRICK WEIGHT part=p4 always
";
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("ratchet.ldr");
    std::fs::write(&path, MODEL).unwrap();
    let (wheel, small) = (2, 4);
    for (rpm, free) in [(30.0, true), (-30.0, false)] {
        let mut w = Engine::open(None).unwrap().load(&path).unwrap();
        w.play();
        w.step(3.0);
        let settled = turned(&w, wheel);
        w.drive(small, rpm).unwrap();
        w.step(2.0);
        let turn = (turned(&w, wheel) - settled).abs().to_degrees();
        assert_eq!(turn > 30.0, free, "driven at {rpm} rpm the wheel turned {turn:.1}°");
    }
}

/// The Seesaw example with one of the two pins of its weight taken out and the weight hung down:
/// the beam tips onto the beam below and rests there, and the weight goes on swinging on its one
/// pin until it hangs. Only the beam is set to weigh always: the weight hangs from it, so it
/// weighs too. (The beam used to sink a hair into the beam below unseen; the contact
/// measured there faced along the holes, nothing could meet it, and everything stopped as it
/// was. Once that held, the weight's pin kept the speed the contact took from the beam and
/// turned on for good.)
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_part_hanging_from_a_beam_at_rest_on_another_still_swings() {
    const MODEL: &str = "0 Seesaw with its weight on one pin
0 !KINEBRICK ID p1
1 4 0 0 0 0 0 1 1 0 0 0 1 0 32278.dat
1 71 0 0 10 0 0 -1 0 1 0 1 0 0 3673.dat
0 !KINEBRICK ID p3
1 1 0 0 20 0 0 1 1 0 0 0 1 0 32524.dat
1 71 60 0 30 0 0 -1 0 1 0 1 0 0 3673.dat
1 14 50 17.32 40 0.866 0 0.5 0.5 0 -0.866 0 1 0 32523.dat
0 !KINEBRICK ID p2
1 4 0 70 20 0 0 1 1 0 0 0 1 0 32278.dat
0 !KINEBRICK GROUND p1
0 !KINEBRICK GROUND p2
0 !KINEBRICK GRAVITY on
0 !KINEBRICK WEIGHT part=p3 always
0 !KINEBRICK CONTACTS on
";
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("seesaw.ldr");
    std::fs::write(&path, MODEL).unwrap();
    let mut w = Engine::open(None).unwrap().load(&path).unwrap();
    let (beam, pin, weight) = (2, 3, 4);
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    w.step(10.0);
    let tipped = turned(&w, beam).to_degrees();
    assert!((55.0..65.0).contains(&tipped), "the beam rests on the beam below: tipped {tipped:.1}°");
    // The weight's middle hole is 20 LDU from its pin: straight below it (y is down), give or
    // take what the pin's rubbing holds.
    let parts = w.snapshot().parts;
    let below = parts[weight].translation.y - parts[pin].translation.y;
    assert!(below > 19.5, "the weight hangs: its middle is {below:.2} LDU below its pin");
    // (The pin may turn in the beam while the weight swings; at rest it is still.)
    let pin_at = turned(&w, pin);
    w.step(2.0);
    let spun = (turned(&w, pin) - pin_at).abs().to_degrees();
    assert!(spun < 0.5, "the pin is at rest: it turned {spun:.2}° in two seconds");
    let m = w.model.mech.as_deref().unwrap();
    assert!(m.islands.iter().all(|i| i.state != kb_mech::IslandState::AtLimit), "nothing is stopped at a limit");
}

/// Ball joints (plan `sim-engine.md`, SE7): a steering link with a socket on each of two tow
/// balls. One arm is swung 24° by the timeline; the link takes the other arm as far, and stays
/// on both balls.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_steering_link_takes_the_other_arm_with_it() {
    let mut w = example("wip/Steering link.ldr");
    {
        let m = w.model.mech.as_deref().unwrap();
        assert_eq!(m.ball_joints.len(), 1, "the link hangs on one ball");
        assert_eq!(m.closures.iter().filter(|c| c.kind == kb_mech::ClosureKind::Ball).count(), 1, "and closes a loop on the other");
    }
    w.input(Input::Play).unwrap();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    for _ in 0..480 {
        w.model.step(1.0 / 240.0);
    }
    let m = w.model.mech.as_deref().unwrap();
    // 2 rpm for 2 s: 0.419 rad. Both arms turned that far (arms of one length, a link as long
    // as their pivots are apart).
    let swung = 2.0 * std::f64::consts::TAU / 60.0 * 2.0;
    let arms = m.q.iter().filter(|q| (q.abs() - swung).abs() < 0.01).count();
    assert!(arms >= 2, "both arms at {swung:.3} rad: {:?}", m.q);
    for (ci, c) in m.closures.iter().enumerate() {
        if c.kind == kb_mech::ClosureKind::Ball {
            assert!(m.closure_gap(ci) < 1e-3, "the socket is {} LDU off its ball", m.closure_gap(ci));
        }
    }
    assert!(w.problems().iter().all(|p| p.severity != Severity::Blocker), "{:?}", w.problems());
}

/// Playing takes fixed steps whatever the frame time (plan `sim-engine.md`, SE2b): two seconds
/// played in frames of 1/30 s, of 1/144 s and in single steps end at the same coordinates, bit
/// for bit.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_playing_is_the_same_at_any_frame_rate() {
    let run = |frames: usize, dt: f64| {
        let mut w = example("Crank and rocker.ldr");
        w.input(Input::Play).unwrap();
        // (No frame budget: a slow test machine must not drop steps.)
        w.model.step_budget = std::time::Duration::from_secs(3600);
        for _ in 0..frames {
            w.model.step(dt);
        }
        let m = w.model.mech.as_deref().unwrap();
        (m.t, m.q.clone())
    };
    let (t, q) = run(480, 1.0 / 240.0);
    assert!((t - 2.0).abs() < 1e-9, "480 steps are 2 s: {t}");
    assert!(q.iter().any(|v| v.abs() > 0.1), "the crank turned: {q:?}");
    assert_eq!(run(60, 1.0 / 30.0), (t, q.clone()), "at 30 frames a second");
    assert_eq!(run(288, 1.0 / 144.0), (t, q), "at 144 frames a second");
}

/// `KB_EXAMPLE_TRACE=<dir>`: plays every example for eight seconds and writes its coordinates
/// every quarter second to `<dir>/<name>.txt`, with the contact stops held then. Two builds'
/// traces say whether a change to the solver left the examples as they were (plan
/// `sim-engine.md`, SE8). Without the variable it does nothing. `KB_EXAMPLE_ONLY=<name>` plays
/// the examples with that in their name, `KB_EXAMPLE_DIR=<dir>` the models of another folder,
/// `KB_EXAMPLE_EXT=<ext>` files of that kind as well as `.ldr`,
/// `KB_EXAMPLE_STEP=<s>` and `KB_EXAMPLE_QUARTERS=<n>` set the time between lines and their
/// number, and `KB_EXAMPLE_STOPS=1` adds the island states, speeds and each stop to every line.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_examples_trace() {
    let Some(out) = std::env::var_os("KB_EXAMPLE_TRACE").map(std::path::PathBuf::from) else { return };
    std::fs::create_dir_all(&out).unwrap();
    // KB_EXAMPLE_DIR: other models than the examples.
    let root = std::env::var_os("KB_EXAMPLE_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data/examples"));
    let mut files: Vec<std::path::PathBuf> = Vec::new();
    let mut dirs = vec![root.clone()];
    while let Some(d) = dirs.pop() {
        for e in std::fs::read_dir(&d).unwrap().flatten() {
            let p = e.path();
            if p.is_dir() {
                dirs.push(p);
            } else if p.extension().is_some_and(|x| x == "ldr" || std::env::var("KB_EXAMPLE_EXT").is_ok_and(|e| x == e.as_str())) {
                files.push(p);
            }
        }
    }
    files.sort();
    let only = std::env::var("KB_EXAMPLE_ONLY").ok();
    let e = Engine::open(None).unwrap();
    for f in files {
        let name = f.file_stem().unwrap().to_string_lossy().into_owned();
        if only.as_ref().is_some_and(|o| !name.contains(o.as_str())) {
            continue;
        }
        let Ok(mut w) = e.load(&f) else { continue };
        // KB_EXAMPLE_TIMES: where each example's time goes.
        let times = std::env::var_os("KB_EXAMPLE_TIMES").is_some();
        if times {
            kb_mech::timing::enable();
        }
        // KB_EXAMPLE_BODIES: the body tree, the wheels on the floor and the problems, to stdout.
        if std::env::var_os("KB_EXAMPLE_BODIES").is_some()
            && let Some(m) = w.model.mech.as_deref()
        {
            let parts = w.parts();
            println!("{name}: ground {} floor {:?} skids {:?}", m.ground, m.floor.as_ref().map(|f| (f.y, f.root.len())), m.floor_skids);
            for c in &m.couplings {
                println!(
                    "  coupling {} -> {} ratio {:.4} carrier {:?} exact {} worm {}",
                    c.a, c.b, c.ratio, c.carrier, c.carrier_exact, c.worm
                );
            }
            for c in &m.closures {
                println!("  closure {} ~ {} {:?} at {:?}", c.a, c.b, c.kind, c.line.point.round());
            }
            println!("  still pins {:?}", m.still_pins);
            for (ii, isl) in m.islands.iter().enumerate() {
                if !isl.closures.is_empty() {
                    let bodies: Vec<u32> = isl.coords.iter().map(|&k| m.coord_body[k]).collect();
                    println!(
                        "  island {ii} {:?} free {} driven {} bodies {bodies:?} couplings {:?} closures {:?} racks {} cams {} shifts {} screws {}",
                        isl.state,
                        isl.free_dof,
                        isl.driven,
                        isl.couplings,
                        isl.closures,
                        isl.racks.len(),
                        isl.cams.len(),
                        isl.shifts.len(),
                        isl.screws.len()
                    );
                    // KB_EXAMPLE_ROWS: the island's gear and loop rows (coordinate:coefficient).
                    if std::env::var_os("KB_EXAMPLE_ROWS").is_some() && isl.coords.len() <= 12 {
                        println!("    coords {:?}", isl.coords);
                        let show = |what: &str, row: &[(usize, f64)]| {
                            let s: Vec<String> = row.iter().map(|(k, v)| format!("{k}:{v:.6}")).collect();
                            println!("    row {what} {}", s.join(" "));
                        };
                        for &ci in &isl.couplings {
                            show("coupling", &m.coupling_coefs(ci));
                        }
                        for &ci in &isl.closures {
                            for r in m.closure_coefs(ci) {
                                show("closure", &r);
                            }
                        }
                    }
                }
            }
            for (b, body) in m.bodies.iter().enumerate() {
                let names: Vec<String> =
                    body.parts.iter().map(|&p| format!("{p}:{}", parts.get(p as usize).map_or("(piece)", |x| x.name.as_str()))).collect();
                println!(
                    "  body {b} parent {:?} coord {:?} axis {:?} slide {:?}: {}",
                    body.parent,
                    body.coord,
                    body.axis.map(|l| format!(
                        "({:.1} {:.1} {:.1}) dir ({:.3} {:.3} {:.3})",
                        l.point.x, l.point.y, l.point.z, l.dir.x, l.dir.y, l.dir.z
                    )),
                    body.slide,
                    names.join(" ")
                );
            }
            for wh in m.floor.iter().flat_map(|f| &f.wheels) {
                println!(
                    "  wheel body {} part {} r {:.2} hw {:.2} at {:.1} axis {:.2}",
                    wh.body, wh.part, wh.radius, wh.half_width, wh.centre, wh.axis
                );
            }
            // How far down each part reaches (+Y is down).
            if let Some(c) = w.model.conn.as_ref() {
                let low: Vec<String> = c
                    .parts
                    .iter()
                    .enumerate()
                    .filter_map(|(p, x)| {
                        let (lo, hi) = x.bounds?;
                        let y = (0..8)
                            .map(|i| {
                                x.xform
                                    .transform_point3(DVec3::new([lo.x, hi.x][i & 1], [lo.y, hi.y][(i >> 1) & 1], [lo.z, hi.z][i >> 2]))
                                    .y
                            })
                            .fold(f64::NEG_INFINITY, f64::max);
                        Some(format!("{p}:{y:.1}"))
                    })
                    .collect();
                println!("  lowest {}", low.join(" "));
            }
            for g in &m.rest.groups {
                println!("  rests: root {} part {} coords {:?}", g.root, g.part, g.coords);
            }
            for p in &m.rest.pairs {
                let at: Vec<String> = m
                    .rest_points(p)
                    .iter()
                    .map(|(x, n, gap)| format!("({:.1} {:.1} {:.1}) n ({:.0} {:.0} {:.0}) gap {gap:.3}", x.x, x.y, x.z, n.x, n.y, n.z))
                    .collect();
                println!(
                    "  pair disc body {} part {} r {:.1} hw {:.1} on body {} part {}: {}",
                    p.disc.body,
                    p.disc.part,
                    p.disc.radius,
                    p.disc.half_width,
                    p.body,
                    p.part,
                    at.join("; ")
                );
            }
            for p in w.problems() {
                println!("  problem {:?} {}: {}", p.severity, p.title, p.detail);
            }
        }
        // KB_EXAMPLE_TURN: the last resting group is turned about the upright at this speed (rad/s).
        if let Some(speed) = std::env::var("KB_EXAMPLE_TURN").ok().and_then(|v| v.parse::<f64>().ok())
            && let Some(m) = w.model.mech.as_mut()
            && let Some(b) = m.rest.groups.last().map(|g| g.chain[3])
        {
            m.set_driver(b, speed);
        }
        w.play();
        w.model.step_budget = std::time::Duration::from_secs(3600);
        let mut text = String::new();
        for _ in 0..std::env::var("KB_EXAMPLE_QUARTERS").ok().and_then(|v| v.parse().ok()).unwrap_or(32) {
            w.step(std::env::var("KB_EXAMPLE_STEP").ok().and_then(|v| v.parse().ok()).unwrap_or(0.25));
            let Some(m) = w.model.mech.as_deref() else { break };
            // KB_EXAMPLE_STOPS: the contact stops held, too.
            if std::env::var_os("KB_EXAMPLE_STOPS").is_some() {
                let states: Vec<String> = m.islands.iter().map(|i| format!("{:?}", i.state)).collect();
                let qd: Vec<String> = m.qd.iter().map(|v| format!("{v:.3}")).collect();
                text.push_str(&format!(
                    "    islands {} of {:?} qd {}
",
                    states.join(" "),
                    m.island_of,
                    qd.join(" ")
                ));
                for p in &m.rest.pairs {
                    for (x, n, gap) in m.rest_points(p) {
                        text.push_str(&format!(
                            "    rest disc {} on part {} at ({:.2} {:.2} {:.2}) n ({:.2} {:.2} {:.2}) gap {gap:.4}
",
                            p.disc.part, p.part, x.x, x.y, x.z, n.x, n.y, n.z
                        ));
                    }
                }
                for s in &m.stops {
                    let n = m.poses[s.b as usize].matrix3 * s.normal;
                    let x = m.poses[s.a as usize].transform_point3(s.point);
                    text.push_str(&format!(
                        "    stop bodies {} {} parts {:?} at ({:.1} {:.1} {:.1}) normal ({:.2} {:.2} {:.2}) gap {:.3} push {:.2} bounce {:.2}
",
                        s.a, s.b, s.parts, x.x, x.y, x.z, n.x, n.y, n.z, s.gap, s.push, s.bounce
                    ));
                }
            }
            let q: Vec<String> = m.q.iter().map(|v| format!("{v:.6}")).collect();
            text.push_str(&format!("{:.2} stops {} | {}\n", m.t, m.stops.len(), q.join(" ")));
            // Resting groups: where each is, how it is turned about the upright, and how far it tips.
            for g in &m.rest.groups {
                let pose = m.poses[g.root as usize];
                let (at, x, up) =
                    (pose.transform_point3(m.bodies[g.root as usize].center), pose.matrix3 * DVec3::X, pose.matrix3 * DVec3::Y);
                text.push_str(&format!(
                    "    rests {} at ({:.2} {:.2} {:.2}) turned {:.2}° tipped {:.2}°{}\n",
                    g.root,
                    at.x,
                    at.y,
                    at.z,
                    x.z.atan2(x.x).to_degrees(),
                    up.dot(DVec3::Y).clamp(-1.0, 1.0).acos().to_degrees(),
                    if g.stopped { " stopped" } else { "" }
                ));
            }
            // A model on a floor: where its frame is, and which way it heads.
            if m.floor.is_some() {
                let pose = m.poses[m.ground as usize];
                let (at, x) = (pose.transform_point3(m.bodies[m.ground as usize].center), pose.matrix3 * DVec3::X);
                text.push_str(&format!("    frame at ({:.1} {:.1} {:.1}) heading {:.1}°\n", at.x, at.y, at.z, x.z.atan2(x.x).to_degrees()));
            }
        }
        // KB_EXAMPLE_HULLS: which parts are measured by their hull, to stdout.
        if std::env::var_os("KB_EXAMPLE_HULLS").is_some()
            && let Some(c) = w.model.mech.as_deref().and_then(|m| m.collider.as_ref())
        {
            let parts = w.parts();
            let mut seen: std::collections::BTreeMap<String, bool> = std::collections::BTreeMap::new();
            for (i, &p) in c.item_part.iter().enumerate() {
                if let Some(part) = parts.get(p as usize) {
                    seen.insert(part.name.clone(), c.world.has_hull(i as u32));
                }
            }
            for (name, hull) in seen {
                println!("HULL {} {name}", if hull { "yes" } else { "no " });
            }
        }
        if times {
            let t = kb_mech::timing::take();
            let line: Vec<String> = kb_mech::timing::Stage::ALL
                .iter()
                .map(|&(st, n)| format!("{n} {:.0} ms/{}", t.stage(st).own_ms, t.stage(st).calls))
                .collect();
            println!("{name}: {}", line.join(", "));
        }
        let counts = w.model.mech.as_deref().map_or((0, 0, 0), |m| (m.steps_refused, m.steps_shortened, m.stops_ahead));
        text.push_str(&format!(
            "refused {} shortened {} ahead {}
",
            counts.0, counts.1, counts.2
        ));
        std::fs::write(out.join(format!("{name}.txt")), text).unwrap();
    }
}

/// Plays `w` on the worker for `seconds` of the clock, as the window does frame by frame.
fn play_on_worker(w: &mut World, seconds: f64) {
    w.model.worker = true;
    let start = std::time::Instant::now();
    while start.elapsed().as_secs_f64() < seconds {
        w.model.step(1.0 / 60.0);
        std::thread::sleep(std::time::Duration::from_millis(4));
    }
}

/// SE2c: playing on the worker ends bit for bit as the same number of single steps on this thread.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_play_on_the_worker_is_the_same_as_single_steps() {
    for name in ["Crank and rocker.ldr", "wip/Winch.ldr", "wip/Band catapult.ldr", "wip/Pulley block.ldr"] {
        let mut w = example(name);
        w.input(Input::Play).unwrap();
        play_on_worker(&mut w, 1.2);
        // Paused: the mechanism is the worker's, as it left it.
        w.model.playing = false;
        w.model.step(0.0);
        assert_eq!(w.model.run_starts, 1, "{name}: nothing here started it again");
        let m = w.model.mech.as_ref().unwrap();
        let steps = (m.t / kb_sim::model::STEP).round() as usize;
        assert!(steps > 150, "{name} played: {steps} steps");

        let mut s = example(name);
        s.input(Input::Play).unwrap();
        s.model.step_budget = std::time::Duration::from_secs(3600);
        for _ in 0..steps {
            s.model.step(kb_sim::model::STEP);
        }
        let n = s.model.mech.as_ref().unwrap();
        assert_eq!((m.t, &m.q, &m.poses), (n.t, &n.q, &n.poses), "{name} after {steps} steps");
    }
}

/// SE2c: a change made to the mechanism while it plays on the worker is kept (the worker goes
/// on from it), and reading it, even through a `&mut`, leaves the worker running.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_a_change_made_while_playing_on_the_worker_is_kept() {
    let mut w = example("Crank and rocker.ldr");
    w.input(Input::Play).unwrap();
    play_on_worker(&mut w, 0.4);
    let (t1, crank, at1) = {
        let m = w.model.mech.as_mut().unwrap();
        let crank = m.bodies[m.drivers[0].body as usize].coord.unwrap();
        (m.t, crank, m.q[crank])
    };
    assert!(t1 > 0.2 && at1.abs() > 0.1, "it played: t {t1}, crank at {at1}");
    play_on_worker(&mut w, 0.1);
    assert_eq!(w.model.run_starts, 1, "reading through a `&mut` did not start it again");

    // *Drive anyway* turned on here: the worker goes on from the mechanism with it on.
    w.model.mech.as_mut().unwrap().force = true;
    play_on_worker(&mut w, 0.3);
    assert_eq!(w.model.run_starts, 2, "the change started it again");
    let (t2, at2) = (w.model.mech.as_ref().unwrap().t, w.model.mech.as_ref().unwrap().q[crank]);
    assert!(w.model.mech.as_ref().unwrap().force, "the change is still there");
    assert!(t2 > t1 + 0.3, "it went on playing: {t2} after {t1}");

    // The Play tab's knob turned to backward: the timeline goes to the worker as it runs.
    assert!(!w.model.timeline.tracks.is_empty(), "the motor has a track");
    for track in &mut w.model.timeline.tracks {
        track.rate = -1.0;
    }
    play_on_worker(&mut w, 0.4);
    w.model.playing = false;
    w.model.step(0.0);
    let m = w.model.mech.as_ref().unwrap();
    assert_eq!(w.model.run_starts, 2, "a timeline change does not start it again");
    assert!(m.force && m.t > t2 + 0.3, "it went on playing: {} after {t2}", m.t);
    assert!((m.q[crank] - at2) * at2 < 0.0, "the crank turns back: {} from {at2}", m.q[crank]);
}

/// Build's overlap check: a beam laid through another is found, the smaller part first; pins in
/// their holes and the parts of a clean model are not.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_overlaps_find_a_beam_through_another_and_nothing_in_a_clean_model() {
    let e = Engine::open(None).unwrap();
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("crossed.ldr");
    // A 7L beam, and a 3L beam across its middle at the same height.
    let text = ["0 Crossed", "1 4 0 0 0 1 0 0 0 1 0 0 0 1 32524.dat", "1 1 0 0 0 0 0 1 0 1 0 -1 0 0 32523.dat", ""];
    std::fs::write(&path, text.join("\n")).unwrap();
    let mut w = e.load(&path).unwrap();
    let found = w.model.overlaps_now().unwrap();
    assert_eq!(found.len(), 1, "{found:?}");
    let conn = w.model.conn.as_ref().unwrap();
    let name = |p: u32| format!("{:?}", w.model.loaded.scene.instances[conn.inst_of[p as usize] as usize].mesh);
    assert!(name(found[0].a).contains("32523"), "the 3L beam is the smaller: {}", name(found[0].a));
    assert!(found[0].depth > 5.0, "{found:?}");
    // A pin into a hole of the 7L (its holes run along Y): in sideways it is unseated, shallow as
    // it is. Along the hole, seated, nothing.
    let pin = |at: &str, turn: &str| {
        let text =
            ["0 Pin".to_string(), "1 4 0 0 0 1 0 0 0 1 0 0 0 1 32524.dat".into(), format!("1 14 {at} {turn} 2780.dat"), String::new()];
        std::fs::write(&path, text.join("\n")).unwrap();
        let mut w = e.load(&path).unwrap();
        w.model.overlaps_now().unwrap().to_vec()
    };
    let (across, along) = ("1 0 0 0 1 0 0 0 1", "0 -1 0 1 0 0 0 0 1");
    let sideways = pin("0 0 -40", across);
    assert!(matches!(sideways[..], [o] if o.unseated && o.a == 1 && o.depth < 3.0), "{sideways:?}");
    assert_eq!(pin("0 -10 -40", along), Vec::new());
    // Joined, but its collar in the middle of the hole: pushed in only part way.
    let half = pin("0 0 -40", along);
    assert!(matches!(half[..], [o] if o.collar && o.unseated && o.a == 1), "{half:?}");
    for clean in ["Crank and rocker.ldr", "Pendulum.ldr", "Two cranks from one motor.ldr", "Seesaw.ldr"] {
        let mut w = example(clean);
        assert_eq!(*w.model.overlaps_now().unwrap(), Vec::new(), "{clean}");
    }
}

/// A chain cam: the wide tread link in the chain and the cross block on the slider it meets
/// (`CAM ... chain`). The slider has a cross block either side of the link. Measured round the
/// chain's loop, the link shoves the slider along its two axles by the one, the slider stays
/// where the link leaves it while the chain runs on, and with the chain run backwards the link
/// takes it back by the other.
#[test]
#[ignore = "needs the LDraw library and part data on this machine"]
fn real_library_chain_link_shoves_a_slider_there_and_back_and_it_stays_between() {
    let mut w = example("wip/Chain pushes a slider.ldr");
    let ks = {
        let c = w.model.conn.as_ref().unwrap();
        assert_eq!(c.overrides.chain_cams.len(), 1, "the CAM line is a chain cam");
        let refs = kb_sim::overrides::PartRefs { scene: &w.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        let lines = kb_sim::overrides::connection_lines(&refs, &c.inst_of, &c.overrides).0;
        assert!(lines.iter().any(|l| l == "CAM a=t1 b=s1 chain"), "written back: {lines:?}");
        let m = w.model.mech.as_deref().unwrap();
        let faces: Vec<_> = m.cams.iter().filter(|c| c.chain.is_some()).collect();
        assert_eq!(faces.len(), 4, "the link's two faces are measured against each cross block");
        assert!(faces.iter().all(|c| c.follower == faces[0].follower));
        m.bodies[faces[0].follower as usize].coord.expect("the slider slides freely")
    };
    w.play();
    w.model.step_budget = std::time::Duration::from_secs(3600);
    let q = |w: &World| w.model.mech.as_deref().unwrap().q[ks];
    let run = |w: &mut World, seconds: f64| {
        let mut moved = 0.0_f64;
        let mut last = q(w);
        for _ in 0..(seconds / 0.01).round() as usize {
            w.step(0.01);
            moved += (q(w) - last).abs();
            last = q(w);
        }
        moved
    };
    // The timeline turns the small gear one way for 4 s: the link takes the slider along the top
    // of the chain and goes down round the small gear, some 2 s in.
    run(&mut w, 2.5);
    let there = q(&w);
    assert!(there.abs() > 60.0, "shoved along its axles: {there:.1} LDU");
    // The link gone round the gear, the slider stays where it was left.
    let drift = run(&mut w, 1.4);
    assert!(drift < 0.5, "left where the link pushed it: moved {drift:.2} LDU more");
    // Then the other way for 4 s: the link comes back up between the cross blocks and takes the
    // slider back by the other one.
    run(&mut w, 4.0);
    let back = q(&w);
    assert!((there - back).abs() > 60.0 && back.abs() < 30.0, "shoved back the other way: {there:.1} then {back:.1}");
    // And again, as the timeline loops: the same two places.
    run(&mut w, 4.0);
    assert!((q(&w) - there).abs() < 2.0, "the same place each time: {:.1} then {:.1}", there, q(&w));
    run(&mut w, 4.0);
    assert!((q(&w) - back).abs() < 2.0, "and back to the same place: {:.1} then {:.1}", back, q(&w));
}

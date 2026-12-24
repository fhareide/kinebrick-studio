use super::*;

const BALL_R: f64 = 17.74; // 43702, LDU
const IDENTITY: [[f64; 3]; 3] = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];

/// An axis-aligned box's surface as triangles, model LDU (LDraw: −Y is up).
fn cuboid(lo: [f64; 3], hi: [f64; 3]) -> BodyMesh {
    let c =
        |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
    let vertices = (0..8).map(c).collect();
    // Both windings, so the test does not depend on the face direction.
    let quads = [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]];
    let mut indices = Vec::new();
    for q in quads {
        indices.push([q[0], q[1], q[2]]);
        indices.push([q[0], q[2], q[3]]);
        indices.push([q[0], q[2], q[1]]);
        indices.push([q[0], q[3], q[2]]);
    }
    BodyMesh { vertices, indices }
}

fn merge(meshes: &[BodyMesh]) -> BodyMesh {
    let mut out = BodyMesh::default();
    for m in meshes {
        let base = out.vertices.len() as u32;
        out.vertices.extend(&m.vertices);
        out.indices.extend(m.indices.iter().map(|t| t.map(|i| i + base)));
    }
    out
}

fn height_ldu(w: &BallWorld) -> f64 {
    -w.ball_positions().next().unwrap()[1]
}

#[test]
fn axes_and_poses_map_to_the_world() {
    // LDraw −Y is up: a point 100 LDU up is 4 cm up.
    assert_eq!(to_world([0.0, -100.0, 0.0]), [0.0, 0.04, -0.0]);
    let back = to_model(to_world([12.0, -34.0, 56.0]));
    assert!((back[0] - 12.0).abs() < 1e-9 && (back[1] + 34.0).abs() < 1e-9 && (back[2] - 56.0).abs() < 1e-9);
    // A mechanism body lifted 50 LDU (−Y) moves up 2 cm in the world.
    let p = pose_to_world(IDENTITY, [0.0, -50.0, 0.0]);
    assert!((p.translation.y - 0.02).abs() < 1e-12);
    // A quarter turn about the model's Y axis is a quarter turn about the world's Y axis, the
    // other way round (Y flips).
    let r = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
    let q = pose_to_world(r, [0.0; 3]);
    let x = q.rotation * Vector::X;
    let model_x = [r[0][0], r[1][0], r[2][0]];
    let expect = [model_x[0], -model_x[1], -model_x[2]];
    assert!((x.x - expect[0]).abs() < 1e-12 && (x.y - expect[1]).abs() < 1e-12 && (x.z - expect[2]).abs() < 1e-12, "{x:?}");
}

#[test]
fn a_ball_dropped_on_a_plate_bounces_back_to_about_e_squared() {
    // S08 test: from 10 cm onto a plate; restitution 0.4 → bounce height 0.16 × 10 cm (±10%).
    let plate = cuboid([-200.0, 0.0, -200.0], [200.0, 8.0, 200.0]);
    let mut w = BallWorld::new(&[plate], 0, BALL_R, 1.5);
    let drop = 0.10 / LDU; // ball bottom 10 cm above the plate top
    w.drop_ball([0.0, -(drop + BALL_R), 0.0]);
    let mut lowest = f64::MAX;
    let mut rebound = f64::MIN;
    let mut falling_again = false;
    for _ in 0..(1.0 / DT) as usize {
        w.step(&[]);
        let h = height_ldu(&w) - BALL_R;
        if !falling_again {
            lowest = lowest.min(h);
            if h > lowest + 1.0 {
                rebound = rebound.max(h);
            }
            if rebound > f64::MIN && h < rebound - 1.0 {
                falling_again = true;
            }
        }
    }
    let ratio = rebound / drop;
    assert!((ratio - 0.16).abs() < 0.016, "bounced to {ratio:.3} of the drop height");
}

#[test]
fn a_ball_dropped_inside_a_part_comes_in_on_top_of_it() {
    // A plate 8 LDU thick, its top at y = -8; the drop point is in it, as a click on a basket
    // floor or wall puts it.
    let plate = || cuboid([-200.0, -8.0, -200.0], [200.0, 0.0, 200.0]);
    let mut w = BallWorld::new(&[plate()], 0, BALL_R, 1.5);
    w.drop_ball([0.0, -4.0, 0.0]);
    for _ in 0..(1.0 / DT) as usize {
        w.step(&[]);
    }
    let h = height_ldu(&w);
    assert!((h - (8.0 + BALL_R)).abs() < 3.0, "the ball rests on the plate: {h:.1} LDU");
    // Clear of every part, a drop point stays where it is.
    let mut w = BallWorld::new(&[plate()], 0, BALL_R, 1.5);
    w.drop_ball([0.0, -100.0, 0.0]);
    assert!((height_ldu(&w) - 100.0).abs() < 1e-9);
}

#[test]
fn a_kick_nothing_could_give_a_ball_is_taken_back() {
    // A ball lying on the floor beside a slow paddle (0.04 m/s). A pinch makes the solver push it
    // out at whatever speed undoes the overlap: here a 2.5 m/s kick upwards, enough to fly 800 LDU.
    let frame = cuboid([-600.0, 0.0, -600.0], [600.0, 8.0, 600.0]);
    let paddle = cuboid([-60.0, -80.0, -100.0], [-17.0, -2.0, 100.0]);
    let mut w = BallWorld::new(&[frame, paddle], 0, BALL_R, 1.5);
    w.drop_ball([0.0, -BALL_R - 0.2, 0.0]);
    let mut x = 0.0;
    let mut paddle_step = |w: &mut BallWorld| {
        x += 100.0 * DT;
        w.step(&[(IDENTITY, [0.0; 3]), (IDENTITY, [x, 0.0, 0.0])])
    };
    for _ in 0..60 {
        paddle_step(&mut w);
    }
    let h = w.balls[0].handle;
    w.world.bodies[h].set_linvel(Vector::new(0.0, 2.5, 0.0), true);
    let mut top = 0.0f64;
    for _ in 0..480 {
        paddle_step(&mut w);
        top = top.max(height_ldu(&w) - BALL_R);
    }
    assert!(top < 40.0, "the ball flew {top:.0} LDU up");
    // A ball falling free still speeds up as it should.
    let mut w = BallWorld::new(&[cuboid([-600.0, 0.0, -600.0], [600.0, 8.0, 600.0])], 0, BALL_R, 1.5);
    w.drop_ball([0.0, -2000.0, 0.0]);
    for _ in 0..48 {
        w.step(&[]);
    }
    let v = w.ball_speed(&w.balls[0]);
    assert!((v - 9.81 * 0.2).abs() < 0.05, "after 0.2 s falling: {v:.2} m/s");
}

#[test]
fn a_rising_platform_lifts_a_ball() {
    // Body 0 is the frame (a floor far below), body 1 a platform that rises 200 LDU.
    let floor = cuboid([-400.0, 400.0, -400.0], [400.0, 408.0, 400.0]);
    let platform = cuboid([-60.0, 0.0, -60.0], [60.0, 8.0, 60.0]);
    let mut w = BallWorld::new(&[floor, platform], 0, BALL_R, 1.5);
    w.drop_ball([0.0, -BALL_R - 1.0, 0.0]);
    let steps = (2.0 / DT) as usize;
    for k in 0..steps {
        let lift = 200.0 * (k as f64 / steps as f64);
        w.step(&[([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], [0.0; 3]), (IDENTITY, [0.0, -lift, 0.0])]);
    }
    let h = height_ldu(&w);
    assert!((h - (200.0 + BALL_R)).abs() < 6.0, "the ball rides the platform up: {h:.1} LDU");
}

/// Pours `n` balls from 50 cm into an open box `half` LDU across each way with walls `wall` LDU
/// tall, one every `every` steps, then lets them settle for 2 s. Asserts none escape or leave it.
fn pour_into_bin(n: usize, half: f64, wall: f64, every: usize) {
    let floor = cuboid([-half, 0.0, -half], [half, 8.0, half]);
    let (h, o) = (half, half + 8.0);
    let walls = [
        cuboid([-o, -wall, -o], [-h, 0.0, o]),
        cuboid([h, -wall, -o], [o, 0.0, o]),
        cuboid([-h, -wall, -o], [h, 0.0, -h]),
        cuboid([-h, -wall, h], [h, 0.0, o]),
    ];
    let mut parts = vec![floor];
    parts.extend(walls);
    let mut w = BallWorld::new(&[merge(&parts)], 0, BALL_R, 1.5);
    // Drop points on a grid inside the walls, so each new ball starts clear of the last few.
    let spread = half - BALL_R - 4.0;
    let mut escaped = 0;
    let mut dropped = 0;
    let steps = n * every + (2.0 / DT) as usize;
    for k in 0..steps {
        if k % every == 0 && dropped < n {
            let i = dropped as f64;
            let x = ((i * 0.618_034).fract() * 2.0 - 1.0) * spread;
            let z = ((i * 0.381_966 + 0.5).fract() * 2.0 - 1.0) * spread;
            w.drop_ball([x, -1250.0, z]);
            dropped += 1;
        }
        escaped += w.step(&[]).escaped.len();
    }
    assert_eq!(escaped, 0, "balls escaped");
    assert_eq!(w.balls.len(), n);
    for p in w.ball_positions() {
        assert!(p[0].abs() < half && p[2].abs() < half && p[1] < 0.0 && p[1] > -wall, "a ball outside the bin: {p:?}");
    }
}

/// A standard bin (10 × 10 studs outside, 8 × 8 opening, walls `wall` LDU) centred on `(cx, cz)`,
/// standing on y = 0, with a floor `floor` LDU thick (none if 0).
fn standard_bin(cx: f64, cz: f64, wall: f64, floor: f64) -> BodyMesh {
    let (i, o) = (80.0, 100.0);
    let mut parts = vec![
        cuboid([cx - o, -wall, cz - o], [cx - i, 0.0, cz + o]),
        cuboid([cx + i, -wall, cz - o], [cx + o, 0.0, cz + o]),
        cuboid([cx - i, -wall, cz - o], [cx + i, 0.0, cz - i]),
        cuboid([cx - i, -wall, cz + i], [cx + i, 0.0, cz + o]),
    ];
    if floor > 0.0 {
        parts.push(cuboid([cx - i, -floor, cz - i], [cx + i, 0.0, cz + i]));
    }
    merge(&parts)
}

#[test]
fn bins_are_found_and_the_left_one_is_the_input() {
    let std = GbcStandard::default();
    // A module's input on the left with a raised floor, the next module's (no floor) on the right.
    let model = merge(&[standard_bin(0.0, 0.0, 240.0, 120.0), standard_bin(600.0, 0.0, 240.0, 0.0)]);
    let bins = find_bins(&model, &std);
    assert_eq!(bins.len(), 2, "{bins:?}");
    for b in &bins {
        assert!((b.hi[0] - b.lo[0] - 160.0).abs() <= 20.0 && (b.hi[1] - b.lo[1] - 160.0).abs() <= 20.0, "{b:?}");
        assert!((b.rim_y + 240.0).abs() < 1.0, "{b:?}");
    }
    let (input, sink) = input_and_sink(&bins, &std).unwrap();
    assert!(bins[input].center()[0].abs() < 20.0);
    assert!((bins[input].floor_y + 120.0).abs() < 2.0, "{:?}", bins[input]);
    let sink = sink.expect("the right bin is the sink");
    assert!((bins[sink].center()[0] - 600.0).abs() < 20.0);
    assert!(bins[sink].open_floor > 0.9);
}

#[test]
fn along_z_the_bin_with_a_floor_is_the_input() {
    let std = GbcStandard::default();
    let model = merge(&[standard_bin(0.0, -400.0, 240.0, 0.0), standard_bin(0.0, 300.0, 240.0, 100.0)]);
    let bins = find_bins(&model, &std);
    let (input, sink) = input_and_sink(&bins, &std).unwrap();
    assert!((bins[input].center()[1] - 300.0).abs() < 20.0, "{:?}", bins[input]);
    assert!((bins[sink.unwrap()].center()[1] + 400.0).abs() < 20.0);
}

#[test]
fn a_lone_bin_gets_a_sink_placed_to_the_right() {
    let std = GbcStandard::default();
    let model = standard_bin(0.0, 0.0, 240.0, 60.0);
    let bins = find_bins(&model, &std);
    let s = standard_setup(&bins, &std, 100.0, 0.0, BALL_R).unwrap();
    assert_eq!(s.sources.len(), 1);
    assert!(s.sources[0].at[1] < -240.0, "drops from above the rim: {:?}", s.sources[0]);
    assert!(s.sinks[0].lo[0] >= 100.0 && s.sinks[0].hi[0] <= 300.0);
}

#[test]
fn a_click_in_a_bin_pours_there_and_the_other_bin_is_the_sink() {
    let std = GbcStandard::default();
    // Picking the right-hand bin reverses the standard's choice (the user knows best).
    let model = merge(&[standard_bin(0.0, 0.0, 240.0, 120.0), standard_bin(600.0, 0.0, 240.0, 0.0)]);
    let bins = find_bins(&model, &std);
    let map = HeightMap::new(&model);
    // Looking straight down onto the right bin's floor (the table, y = 0).
    let at = map.raycast([600.0, -1000.0, 10.0], [0.0, 1.0, 0.0], 0.0).unwrap();
    assert!((at[1] - 0.0).abs() < 1.0, "{at:?}");
    let s = setup_at(&bins, at, &std, 700.0, 0.0, BALL_R);
    assert!((s.sources[0].at[0] - 600.0).abs() < 20.0);
    assert!(s.sinks[0].center()[0].abs() < 20.0, "the left bin is now the sink: {:?}", s.sinks[0]);
    // A ray onto a wall top stops at the rim.
    let rim = map.raycast([-90.0, -1000.0, 0.0], [0.0, 1.0, 0.0], 0.0).unwrap();
    assert!((rim[1] + 240.0).abs() < 1.0, "{rim:?}");
    // Outside any bin and out of line with them: balls drop at the spot; the sink is placed right
    // of the model.
    let s = setup_at(&bins, [300.0, 0.0, 400.0], &std, 700.0, 0.0, BALL_R);
    assert!((s.sources[0].at[0] - 300.0).abs() < 1e-9 && s.sinks[0].lo[0] >= 700.0, "{s:?}");
    // In line with the bins, a found bin is the sink.
    let s = setup_at(&bins, [300.0, 0.0, 0.0], &std, 700.0, 0.0, BALL_R);
    assert!(s.sinks[0].lo[0] < 700.0);
}

#[test]
fn a_feeder_drops_balls_that_reach_the_sink_and_loop() {
    // A floor with a source over it, and a sink box around the floor: every ball lands in it.
    let floor = cuboid([-200.0, 0.0, -200.0], [200.0, 8.0, 200.0]);
    let mut w = BallWorld::new(&[floor], 0, BALL_R, 1.5);
    let setup = BallSetup {
        sources: vec![Source { at: [0.0, -300.0, 0.0], spread: 60.0, rate: 4.0, count: Some(5), batch: None }],
        sinks: vec![Zone { lo: [-200.0, -60.0, -200.0], hi: [200.0, 0.0, 200.0] }],
        ..Default::default()
    };
    let mut f = Feeder::new(setup, true);
    for _ in 0..(10.0 / DT) as usize {
        let r = w.step(&[]);
        f.after_step(&mut w, &r);
    }
    // 5 balls in circulation at 4 a second: well over 5 delivered in 10 s.
    assert!(f.meters.delivered_total() > 20, "{:?}", f.meters.delivered_total());
    assert!(f.meters.escaped.is_empty() && f.meters.jammed.is_empty());
    assert!(w.balls.len() <= 5);
}

#[test]
fn a_batch_drops_at_once_without_overlap_and_balls_on_the_table_spill() {
    let floor = cuboid([-60.0, 0.0, -60.0], [60.0, 8.0, 60.0]);
    let mut w = BallWorld::new(&[floor], 0, BALL_R, 1.5);
    w.add_table(400.0);
    let setup = BallSetup {
        sources: vec![Source { at: [0.0, -300.0, 0.0], spread: 60.0, rate: 1.0, count: Some(30), batch: Some(30) }],
        ..Default::default()
    };
    let mut f = Feeder::new(setup, false);
    let r = w.step(&[]);
    f.after_step(&mut w, &r);
    assert_eq!(f.meters.spawned, 30);
    let p: Vec<_> = w.ball_positions().collect();
    for (i, a) in p.iter().enumerate() {
        for b in &p[i + 1..] {
            let d = ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt();
            assert!(d >= 2.0 * BALL_R, "overlap: {a:?} {b:?}");
        }
    }
    // The pile spreads off the small plate onto the table, where it counts as spilled.
    for _ in 0..(6.0 / DT) as usize {
        let r = w.step(&[]);
        f.after_step(&mut w, &r);
    }
    assert!(!f.meters.escaped.is_empty());
    assert!(f.meters.escaped.iter().all(|(_, p)| p[1] > 300.0), "spilled on the table");
    assert_eq!(f.meters.escaped.len() + w.balls.len(), 30);
}

#[test]
fn the_sidecar_matches_by_path_ending() {
    let mut s = Sidecar::default();
    s.setups.insert("Akiyuki/Zig Zag Stairs/ZigZagStairs_fix1.ldr".into(), BallSetup::default());
    let hit = s.find(std::path::Path::new(r"G:\Lego\Akiyuki\Zig Zag Stairs\zigzagstairs_fix1.ldr"));
    assert_eq!(hit.map(|h| h.origin), Some(SetupOrigin::Sidecar));
    assert!(s.find(std::path::Path::new("G:/x/Other Zig Zag Stairs/ZigZagStairs_fix1.ldr")).is_none());
    // The format reads back.
    let text = ron::ser::to_string(&s).unwrap();
    assert_eq!(ron::from_str::<Sidecar>(&text).unwrap(), s);
}

#[test]
fn balls_poured_into_a_bin_stay_in_it() {
    // S08 test, smaller: 60 balls.
    pour_into_bin(60, 100.0, 240.0, 6);
}

#[test]
#[ignore = "slow in debug; run with `cargo test --release -p kb_physics -- --ignored`"]
fn a_thousand_balls_poured_into_a_bin_stay_in_it() {
    // S08 test: 1000 balls from 50 cm into a 20 × 20 stud bin; none tunnel through.
    pour_into_bin(1000, 200.0, 720.0, 3);
}

#[test]
fn a_ball_resting_on_a_mechanism_body_weighs_on_it() {
    // A plate that is a moving body of the mechanism (not the frame), standing still, with a ball
    // resting on it 50 LDU from its middle: the plate feels the ball's weight there (S08 §3 step 3).
    let frame = cuboid([-400.0, 100.0, -400.0], [-390.0, 110.0, -390.0]);
    let plate = cuboid([-200.0, 0.0, -200.0], [200.0, 8.0, 200.0]);
    let mut w = BallWorld::new(&[frame, plate], 0, BALL_R, 1.5);
    w.drop_ball([50.0, -BALL_R - 0.5, 0.0]);
    let still = [(IDENTITY, [0.0; 3]); 2];
    for _ in 0..240 {
        w.step(&still);
    }
    let r = w.step(&still);
    assert!(!r.loads.is_empty());
    assert!(r.loads.iter().all(|l| l.body == 1));
    let total = r.loads.iter().fold([0.0; 3], |a, l| [a[0] + l.force[0], a[1] + l.force[1], a[2] + l.force[2]]);
    // 1.5 g × 9.81 m/s² down (model +Y), ±10%.
    let weight = 0.0015 * 9.81;
    assert!((total[1] / weight - 1.0).abs() < 0.1 && total[0].abs() < 0.1 * weight && total[2].abs() < 0.1 * weight, "{total:?}");
    // At the ball, on the plate's top (model y = 0).
    let x = r.loads.iter().map(|l| l.point[0] * l.force[1]).sum::<f64>() / total[1];
    assert!((x - 50.0).abs() < 2.0, "{x} LDU");
    assert!(r.loads.iter().all(|l| l.point[1].abs() < 1.0), "{:?}", r.loads);
}

#[test]
fn a_solid_block_has_the_mass_and_inertia_of_a_box() {
    // 2 × 1 × 1 studs of ABS (40 × 20 × 20 LDU = 16 × 8 × 8 mm), off the origin.
    let m = cuboid([100.0, 0.0, 0.0], [140.0, 20.0, 20.0]);
    // `cuboid` doubles every face (both windings, two triangles each): keep the first winding.
    let one = BodyMesh {
        vertices: m.vertices.clone(),
        indices: m.indices.iter().enumerate().filter(|(i, _)| i % 4 < 2).map(|(_, t)| *t).collect(),
    };
    let (mass, com, i) = mass_properties(&one).unwrap();
    let (x, y, z) = (0.016, 0.008, 0.008);
    let expect = ABS_DENSITY * x * y * z;
    assert!((mass / expect - 1.0).abs() < 1e-9, "{mass} kg vs {expect}");
    assert!((com[0] - 120.0).abs() < 1e-9 && (com[1] - 10.0).abs() < 1e-9 && (com[2] - 10.0).abs() < 1e-9, "{com:?}");
    let ixx = mass * (y * y + z * z) / 12.0;
    let iyy = mass * (x * x + z * z) / 12.0;
    assert!((i[0][0] / ixx - 1.0).abs() < 1e-6 && (i[1][1] / iyy - 1.0).abs() < 1e-6 && i[0][1].abs() < 1e-15, "{i:?}");
}

/// How high (fraction of the drop) a ball dropped 10 cm onto a plate bounces, with `physics`.
fn rebound(physics: BallPhysics) -> f64 {
    let plate = cuboid([-200.0, 0.0, -200.0], [200.0, 8.0, 200.0]);
    let mut w = BallWorld::with_physics(&[plate], 0, BALL_R, 1.5, physics);
    let drop = 0.10 / LDU;
    w.drop_ball([0.0, -(drop + BALL_R), 0.0]);
    let (mut lowest, mut top, mut again) = (f64::MAX, f64::MIN, false);
    for _ in 0..(1.0 / DT) as usize {
        w.step(&[]);
        let h = height_ldu(&w) - BALL_R;
        if !again {
            lowest = lowest.min(h);
            if h > lowest + 1.0 {
                top = top.max(h);
            }
            again = top > f64::MIN && h < top - 1.0;
        }
    }
    top.max(0.0) / drop
}

#[test]
fn the_ball_settings_change_the_bounce() {
    let d = rebound(BallPhysics::default());
    let bouncy = rebound(BallPhysics { restitution: 0.8, ..Default::default() });
    let dead = rebound(BallPhysics { restitution: 0.0, ..Default::default() });
    assert!(bouncy > d + 0.2, "restitution 0.8 bounces higher: {bouncy:.2} against {d:.2}");
    assert!(dead < 0.05, "restitution 0 hardly bounces: {dead:.2}");
    // More sub-steps keep the same physics: the bounce stays about e².
    let fine = rebound(BallPhysics { sub_steps: 4, solver_iterations: 8, ..Default::default() });
    assert!((fine - 0.16).abs() < 0.03, "with 4 sub-steps it bounces to {fine:.3}");
}

#[test]
fn sub_steps_keep_the_clock_and_ride_a_platform() {
    let floor = cuboid([-400.0, 400.0, -400.0], [400.0, 408.0, 400.0]);
    let platform = cuboid([-60.0, 0.0, -60.0], [60.0, 8.0, 60.0]);
    let mut w = BallWorld::with_physics(&[floor, platform], 0, BALL_R, 1.5, BallPhysics { sub_steps: 3, ..Default::default() });
    w.drop_ball([0.0, -BALL_R - 1.0, 0.0]);
    let steps = (2.0 / DT) as usize;
    for k in 0..steps {
        let lift = 200.0 * (k as f64 / steps as f64);
        w.step(&[(IDENTITY, [0.0; 3]), (IDENTITY, [0.0, -lift, 0.0])]);
    }
    assert!((w.time - 2.0).abs() < 1e-9, "three sub-steps a step still make 2 s: {}", w.time);
    let h = height_ldu(&w);
    assert!((h - (200.0 + BALL_R)).abs() < 6.0, "the ball rides the platform up: {h:.1} LDU");
}

#[test]
fn the_speed_limit_and_drag_hold_a_ball_back() {
    let floor = || cuboid([-600.0, 0.0, -600.0], [600.0, 8.0, 600.0]);
    let fall = |physics: BallPhysics| {
        let mut w = BallWorld::with_physics(&[floor()], 0, BALL_R, 1.5, physics);
        w.drop_ball([0.0, -4000.0, 0.0]);
        // A quarter of a second falling.
        for _ in 0..60 {
            w.step(&[]);
        }
        w.ball_speed(&w.balls[0])
    };
    let free = fall(BallPhysics::default());
    assert!((free - 9.81 * 0.25).abs() < 0.05, "{free}");
    assert!(fall(BallPhysics { max_speed: 1.0, ..Default::default() }) <= 1.0 + 1e-9);
    assert!(fall(BallPhysics { damping: 2.0, ..Default::default() }) < free - 0.3);
}

#[test]
fn ball_settings_out_of_range_are_brought_in() {
    let p = BallPhysics { sub_steps: 0, solver_iterations: 99, friction: f64::NAN, max_speed: -1.0, ..Default::default() }.clamped();
    assert_eq!((p.sub_steps, p.solver_iterations), (1, 16));
    assert_eq!(p.friction, BallPhysics::default().friction);
    assert_eq!(p.max_speed, 0.5);
    assert!(BallPhysics::default().changed().is_empty());
    assert_eq!(BallPhysics { friction: 0.5, ..Default::default() }.changed(), ["friction 0.5"]);
}

/// Five balls poured onto a plate whose sink is the plate's top, the run kept going `secs`.
fn kept_run(physics: BallPhysics, secs: f64) -> (BallWorld, Feeder) {
    let floor = cuboid([-200.0, 0.0, -200.0], [200.0, 8.0, 200.0]);
    let mut w = BallWorld::with_physics(&[floor], 0, BALL_R, 1.5, physics);
    let setup = BallSetup {
        sources: vec![Source { at: [0.0, -300.0, 0.0], spread: 60.0, rate: 4.0, count: Some(5), batch: None }],
        sinks: vec![Zone { lo: [-200.0, -60.0, -200.0], hi: [200.0, 0.0, 200.0] }],
        ..Default::default()
    };
    let mut f = Feeder::new(setup, false);
    for _ in 0..(secs / DT) as usize {
        let r = w.step(&[]);
        f.after_step(&mut w, &r);
    }
    (w, f)
}

#[test]
fn a_sink_that_keeps_its_balls_fills_up_and_freezes_them() {
    // As before: the sink takes the balls out.
    let (w, f) = kept_run(BallPhysics::default(), 5.0);
    assert_eq!((f.meters.delivered_total(), w.balls.len()), (5, 0));
    // Kept: they stay in it, delivered once each, and stay moving without freezing.
    let keep = BallPhysics { keep_in_sink: true, ..Default::default() };
    let (w, f) = kept_run(keep, 5.0);
    assert_eq!((f.meters.delivered_total(), w.balls.len(), f.kept()), (5, 5, (5, 0, 0)));
    assert!(w.balls.iter().all(|b| w.world.bodies[b.handle].is_dynamic()));
    // Frozen once at rest: fixed bodies, where they came to rest.
    let (w, f) = kept_run(BallPhysics { freeze_at_rest: true, ..keep }, 5.0);
    assert_eq!(f.kept(), (5, 0, 5));
    assert!(w.balls.iter().all(|b| f.is_frozen(b.handle) && w.world.bodies[b.handle].is_fixed()));
    assert!(w.ball_positions().all(|p| p[1] < 0.0 && p[1] > -2.0 * BALL_R - 1.0), "on the plate");
    assert!(f.meters.escaped.is_empty());
}

#[test]
fn balls_that_spill_onto_the_floor_can_stay_there() {
    let run = |physics: BallPhysics| {
        let floor = cuboid([-60.0, 0.0, -60.0], [60.0, 8.0, 60.0]);
        let mut w = BallWorld::with_physics(&[floor], 0, BALL_R, 1.5, physics);
        w.add_table(400.0);
        let setup = BallSetup {
            sources: vec![Source { at: [0.0, -300.0, 0.0], spread: 60.0, rate: 1.0, count: Some(30), batch: Some(30) }],
            ..Default::default()
        };
        let mut f = Feeder::new(setup, false);
        for _ in 0..(8.0 / DT) as usize {
            let r = w.step(&[]);
            f.after_step(&mut w, &r);
        }
        (w, f)
    };
    let (w, f) = run(BallPhysics { keep_on_floor: true, freeze_at_rest: true, ..Default::default() });
    let spilled = f.meters.escaped.len();
    assert!(spilled > 0, "some spill");
    // Every ball is still there: those on the floor counted as escaped once, and frozen.
    assert_eq!(w.balls.len(), 30);
    let (_, floor, frozen) = f.kept();
    assert_eq!(floor, spilled);
    assert_eq!(frozen, spilled, "all at rest by now");
    let on_floor: Vec<_> = w.balls.iter().zip(w.ball_positions()).filter(|(b, _)| f.is_on_floor(b.handle)).map(|(_, p)| p).collect();
    assert!(on_floor.iter().all(|p| (p[1] - (400.0 - BALL_R)).abs() < 2.0), "resting on the table: {on_floor:?}");
}

/// A 10° ramp down towards +X, with walls `gap` LDU apart along it when given.
fn ramp(gap: Option<f64>) -> BodyMesh {
    let y = |x: f64| x * 10f64.to_radians().tan();
    let (a, b) = (-300.0, 300.0);
    let vertices = vec![[a, y(a), -100.0], [b, y(b), -100.0], [b, y(b), 100.0], [a, y(a), 100.0]];
    let mut parts = vec![BodyMesh { vertices, indices: vec![[0, 1, 2], [0, 2, 3], [0, 2, 1], [0, 3, 2]] }];
    if let Some(h) = gap.map(|g| g / 2.0) {
        parts.push(cuboid([a, -150.0, -h - 8.0], [b, 60.0, -h]));
        parts.push(cuboid([a, -150.0, h], [b, 60.0, h + 8.0]));
    }
    merge(&parts)
}

/// Of 40 balls dropped on the ramp one at a time, how many do not roll off its low end.
fn lost_on_ramp(gap: Option<f64>, contact_margin_mm: f64) -> usize {
    let slope = 10f64.to_radians().tan();
    let mesh = ramp(gap);
    (0..40)
        .filter(|i| {
            let (x, z) = (-250.0 + f64::from(i % 10) * 7.3, (f64::from(i / 10) - 1.5) * 1.2);
            let physics = BallPhysics { contact_margin_mm, ..Default::default() };
            let mut w = BallWorld::with_physics(std::slice::from_ref(&mesh), 0, BALL_R, 1.5, physics);
            w.drop_ball([x, x * slope - 40.0 - f64::from(*i) * 1.5, z]);
            for _ in 0..(3.0 / DT) as usize {
                w.step(&[]);
                match w.ball_positions().next() {
                    Some(p) if p[0] > 290.0 => return false,
                    Some(p) if p[1] < p[0] * slope => {}
                    _ => return true,
                }
            }
            true
        })
        .count()
}

#[test]
fn a_ball_touching_a_wall_still_lands_on_the_ramp() {
    // Issue #28: contacts kept too long let a ball at a wall fall through the ramp or hang.
    for margin in [1.0, 2.0, 40.0] {
        assert_eq!(lost_on_ramp(None, margin), 0, "no walls, margin {margin} mm");
        assert_eq!(lost_on_ramp(Some(40.0), margin), 0, "walls with room to spare, margin {margin} mm");
        assert_eq!(lost_on_ramp(Some(37.0), margin), 0, "walls close on both sides, margin {margin} mm");
    }
}

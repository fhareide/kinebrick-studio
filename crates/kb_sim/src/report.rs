//! `--report out.json`: one model run headless without a GPU, written as one JSON record for the
//! kinematic test pass (`cargo xtask test-pass`, plan in `docs/plans/test-pass.md`).
//!
//! Load and flatten, connectivity (mesh bounds baked on the CPU), mechanism with the model's
//! `!KINEBRICK` overrides, run the motors (or, with none driving anything, the largest free gear train
//! at 30 rpm), simulate, then record what turns, binds, jams or floats.

use crate::conn_view::ConnView;
use crate::{RunArgs, cache_dir, load_store, loader, overrides, placement, problems};
use kb_ldraw::Library;
use kb_mech::{IslandState, Mechanism};
use kb_mesh::MeshCache;
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::Path;
use std::time::Instant;

/// Floating groups up to this size are loose parts (see `cargo xtask floating`).
const LOOSE_MAX: usize = 10;
/// Simulation rate (Hz), as everywhere else.
const RATE: f64 = 240.0;
/// Speed of the automatic driver when no motor drives anything (rpm).
const AUTO_RPM: f64 = 30.0;

#[derive(Debug, Serialize)]
pub struct Record {
    /// With `--overlaps`: the parts that cut into each other where they are built, deepest first
    /// (an unseated pin first however shallow), as `live_check` lists them.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub overlaps: Option<Vec<serde_json::Value>>,
    pub file: String,
    /// `model.ldr` for a Studio archive.
    pub inner: Option<String>,
    pub parts: usize,
    pub unique_parts: usize,
    /// References that could not be resolved, and the most common names.
    pub missing: usize,
    pub missing_names: Vec<String>,
    /// Part instances with connector data (percent).
    pub coverage: f64,
    pub bodies: usize,
    pub coords: usize,
    pub gear_trains: usize,
    /// Wheels driving each other by friction (rim to rim).
    pub friction_drives: usize,
    pub linkage_loops: usize,
    pub motors_found: usize,
    pub motors_driven: usize,
    /// `motors`, `auto` (a gear train driven at 30 rpm, no motor drove anything) or `none`.
    pub drive: String,
    pub sim_time: f64,
    /// Islands after simulating.
    pub turning: usize,
    pub turning_linkages: usize,
    pub jammed: usize,
    pub binding: usize,
    /// Gear trains their linkage holds rigid from the start and that nothing drives: not
    /// problems, and not counted as binding (like a locked train nothing drives).
    pub held_trains: usize,
    pub at_limit: usize,
    /// Contact stops in force after simulating: moving parts held against parts they touch.
    pub contact_stops: usize,
    /// Loops that stayed open within their joints' play while simulating (strained), and the
    /// furthest any stayed open (LDU).
    pub strained_loops: usize,
    pub max_strain: f64,
    pub locked_trains: usize,
    /// Swing gears (one-way drives and reversers), and those left clear of every target after
    /// simulating: a motor ran the way that drives nothing.
    pub swing_gears: usize,
    pub swings_clear: usize,
    /// Gear pairs modelled apart that mesh when pressed together, and those in mesh after
    /// simulating.
    pub press_meshes: usize,
    pub pressed: usize,
    /// Joints between bodies that came apart while simulating (a solver failure).
    pub joints_apart: usize,
    pub worst_apart: f64,
    pub problems: Vec<ProblemRecord>,
    pub loose_groups: usize,
    pub loose_parts: usize,
    /// Loose parts by part (stem → instances), for the pass's data to-do list.
    pub loose_by_part: BTreeMap<String, usize>,
    pub separate_assemblies: usize,
    pub separate_parts: usize,
    pub near_misses: usize,
    pub snap_proposals: usize,
    /// Near misses connected for the simulation (the placement check's safe proposals).
    pub auto_connected: usize,
    /// What the simulation runs on ([`crate::inferred`]): how many of each kind and source, a
    /// fingerprint of the whole table, and the table.
    pub inferred_counts: std::collections::BTreeMap<String, usize>,
    pub inferred_hash: String,
    pub inferred: Vec<crate::inferred::Item>,
    pub override_warnings: Vec<String>,
    /// `--torque`: the static torque readout, a line per source, mesh, shaft and friction joint.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub torque: Vec<String>,
    /// `--dynamics`: the motors after the run with *Real motors*.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub dynamics: Option<DynamicsRecord>,
    pub ms: Times,
    /// The mechanism's coordinates after the run (rad, LDU): what a change that must not alter
    /// behaviour is compared on (plan `sim-engine.md`, D6). The test pass keeps them out of its JSON.
    pub q: Vec<f64>,
    /// Where each graph part ended: its origin, and a point off it (10, 20, 30 in its own frame),
    /// so a change that renumbers the coordinates can still be compared (the pins that stay still
    /// since 2026-11-11). Kept out of the test pass's JSON like `q`.
    pub at: Vec<[f64; 3]>,
    pub at_off: Vec<[f64; 3]>,
    /// The graph parts of pins that stay with what they sit in ([`kb_mech::Mechanism::still_pins`]).
    pub still_pins: Vec<u32>,
}

#[derive(Debug, Serialize)]
pub struct DynamicsRecord {
    pub unit: String,
    pub motors: Vec<MotorRecord>,
    /// Motors standing still while powered.
    pub stalled: usize,
    pub warnings: Vec<String>,
    pub lines: Vec<String>,
}

#[derive(Debug, Serialize)]
pub struct MotorRecord {
    pub part: String,
    pub model: String,
    #[serde(flatten)]
    pub telemetry: crate::real_motors::MotorTelemetry,
}

#[derive(Debug, Serialize)]
pub struct ProblemRecord {
    pub blocker: bool,
    pub title: String,
    pub detail: String,
    /// The parts to highlight, with their world positions.
    pub culprits: Vec<String>,
}

#[derive(Debug, Default, Serialize)]
pub struct Times {
    pub load: f64,
    pub connectivity: f64,
    pub mechanism: f64,
    pub simulate: f64,
    pub checks: f64,
    pub total: f64,
    /// Copying the mechanism once, after the run: what a scrub snapshot or a probe costs.
    pub snapshot: f64,
    /// The steps simulated, and where their time went (plan `sim-engine.md`, SE1).
    pub steps: StepTimes,
}

/// The run's steps: how long each took, and the time by stage of the step and by island size.
#[derive(Debug, Default, Serialize)]
pub struct StepTimes {
    pub count: usize,
    /// One step (ms): the mean, the 95th percentile and the slowest.
    pub mean: f64,
    pub p95: f64,
    pub max: f64,
    /// Per stage ([`kb_mech::timing::Stage`]), over the whole run. A stage's own time leaves out
    /// the stages inside it, so the own times add up to the run; its whole time includes them.
    pub stages: Vec<StageRecord>,
    /// Island velocity solves by island size.
    pub islands: Vec<IslandsRecord>,
    /// The largest island solved (coordinates).
    pub largest_island: usize,
}

#[derive(Debug, Serialize)]
pub struct StageRecord {
    pub stage: &'static str,
    pub calls: u64,
    pub own_ms: f64,
    pub whole_ms: f64,
}

#[derive(Debug, Serialize)]
pub struct IslandsRecord {
    /// Islands of up to this many coordinates (`None`: larger than the last).
    pub up_to: Option<usize>,
    pub solves: u64,
    pub ms: f64,
}

impl StepTimes {
    /// From each step's time (ms) and the stages measured over them.
    fn new(mut each: Vec<f64>, t: &kb_mech::timing::Timings) -> Self {
        use kb_mech::timing::{SIZES, Stage};
        let count = each.len();
        each.sort_by(f64::total_cmp);
        let stages = Stage::ALL
            .iter()
            .map(|&(s, stage)| (stage, t.stage(s)))
            .filter(|(_, st)| st.calls > 0)
            .map(|(stage, st)| StageRecord { stage, calls: st.calls, own_ms: st.own_ms, whole_ms: st.whole_ms })
            .collect();
        let islands = t
            .islands
            .iter()
            .enumerate()
            .filter(|(_, e)| e.0 > 0)
            .map(|(i, &(solves, ms))| IslandsRecord { up_to: SIZES.get(i).copied(), solves, ms })
            .collect();
        Self {
            count,
            mean: each.iter().sum::<f64>() / count.max(1) as f64,
            p95: each.get((count * 95 / 100).min(count.saturating_sub(1))).copied().unwrap_or(0.0),
            max: each.last().copied().unwrap_or(0.0),
            stages,
            islands,
            largest_island: t.largest_island,
        }
    }
}

/// Joints between bodies that no longer hold after stepping: (distance apart, body a, body b).
pub fn joints_apart(mech: &Mechanism, conn: &ConnView) -> Vec<(f64, u32, u32, kb_connect::JointKind)> {
    let mut out = Vec::new();
    for &(a, b, kind) in &conn.graph.relations {
        let (line, along_ok) = match kind {
            kb_connect::JointKind::Revolute { axis, slides, .. } => (axis, slides),
            kb_connect::JointKind::Prismatic { axis } => (axis, true),
            kb_connect::JointKind::Rigid => continue,
        };
        let mut worst: f64 = 0.0;
        for p in [line.point, line.point + line.dir * 20.0] {
            let mut d = mech.poses[a as usize].transform_point3(p) - mech.poses[b as usize].transform_point3(p);
            if along_ok {
                d = d.reject_from(mech.poses[a as usize].matrix3 * line.dir);
            }
            worst = worst.max(d.length());
        }
        if worst > 0.5 {
            out.push((worst, a, b, kind));
        }
    }
    out
}

/// The parts of each group attached to nothing that reaches the frame (mechanism trees other
/// than the ground's).
pub fn floating_groups(mech: &Mechanism) -> Vec<Vec<u32>> {
    let root = |mut b: usize| {
        while let Some(p) = mech.bodies[b].parent {
            b = p as usize;
        }
        b
    };
    // Chain links (and what is attached to them) are free roots the chain moves: not loose.
    let mut on_chain = vec![false; mech.bodies.len()];
    for d in &mech.chains {
        for b in d.bodies() {
            on_chain[b as usize] = true;
        }
    }
    let mut groups: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
    for b in 0..mech.bodies.len() {
        let r = root(b);
        // A separate assembly on a frame of its own (`Mechanism::frames`) is grounded: not loose.
        if r != mech.ground as usize && !mech.bodies[r].grounded && !on_chain[r] {
            groups.entry(r).or_default().extend(&mech.bodies[b].parts);
        }
    }
    groups.into_values().collect()
}

/// The parts that cut into each other where they are built, found as the open window finds them
/// (its collision world from the Low meshes). `names`: each graph part's file and title.
fn overlaps(lib: &Library, cache: &MeshCache, loaded: loader::LoadedScene, conn: ConnView, names: &[String]) -> Vec<serde_json::Value> {
    let mut model = crate::model::Model::new(loaded);
    let done = std::sync::Mutex::new(Vec::new());
    let keys = model.loaded.keys.clone();
    loader::bake_all(lib, cache, &model.loaded.scene, &keys, kb_mesh::Lod::Low, &std::sync::atomic::AtomicBool::new(false), &|k, m| {
        done.lock().expect("poisoned").push((k, m))
    });
    for (k, m) in done.into_inner().expect("poisoned") {
        model.on_mesh(k, kb_mesh::Lod::Low, &m);
    }
    model.conn = Some(conn);
    let mut found: Vec<crate::interference::Overlap> = model.overlaps_now().map(|o| o.as_ref().clone()).unwrap_or_default();
    found.sort_by(|x, y| y.unseated.cmp(&x.unseated).then(y.depth.total_cmp(&x.depth)));
    let name = |p: u32| names.get(p as usize).cloned().unwrap_or_default();
    found
        .iter()
        .map(|o| {
            serde_json::json!({
                "part": o.a, "part_name": name(o.a), "into": o.b, "into_name": name(o.b),
                "depth_ldu": (o.depth * 10.0).round() / 10.0, "unseated": o.unseated, "collar_in_hole": o.collar,
            })
        })
        .collect()
}

/// Runs `args.model` and writes its record to `out` (with none, `--torque` alone: prints the
/// torque readout).
pub fn run(lib: &Library, args: &RunArgs, out: Option<&Path>) -> Result<(), String> {
    let path = args.model.clone().ok_or("--report needs a model")?;
    let t0 = Instant::now();
    let mut ms = Times::default();
    let store = load_store();
    let cache = MeshCache::new(Some(&cache_dir()));
    let loaded = loader::load_scene(lib, &store, &path)?;
    ms.load = t0.elapsed().as_secs_f64() * 1e3;
    let t = Instant::now();
    let conn = loader::build_connectivity(lib, &cache, &store, &loaded.scene);
    ms.connectivity = t.elapsed().as_secs_f64() * 1e3;

    let t = Instant::now();
    let mut mech = Mechanism::build(&conn.graph, &conn.parts, None);
    let mut override_warnings = conn.override_warnings.clone();
    override_warnings.extend(overrides::apply(&loaded.scene, &conn, &mut mech));
    // KB_PLAY=<LDU>: every loop joint's play, in place of the table's (0: none, as before SE6).
    if let Some(v) = std::env::var("KB_PLAY").ok().and_then(|v| v.parse::<f64>().ok()) {
        mech.set_play(|_| v);
    }
    let (contact_pairs, contact_warnings) = overrides::contacts(&loaded.scene, &conn);
    override_warnings.extend(contact_warnings);
    // Cams: parts a turning part runs into, measured from their collision shapes.
    let cam_t = Instant::now();
    let refs = overrides::PartRefs { scene: &loaded.scene, part_of: &conn.part_of, parts: &conn.parts };
    let driven = crate::timeline::read(&loaded.scene, &refs, &conn.graph.cluster_of, &mech).0.part_bodies();
    let cams = crate::cams::find_cached(lib, &cache, &loaded, &conn, &mech, &driven);
    if std::env::var_os("KB_CAM_REPORT").is_some() {
        println!("cams: {} found in {:.0} ms", cams.len(), cam_t.elapsed().as_secs_f64() * 1e3);
    }
    if std::env::var_os("KB_CAM_REPORT").is_some() {
        let names = placement::part_names(&loaded.scene, &conn, lib);
        for c in &cams {
            let (lo, hi) = c.reach().unwrap_or((0.0, 0.0));
            let gaps = c.profile.iter().filter(|v| v.is_nan()).count();
            let (verb, places) = if c.chain.is_some() { ("shoves", "places round its chain") } else { ("lifts", "degrees") };
            println!(
                "cam: {} (body {}) {verb} {} (body {}) between {lo:.4} and {hi:.4} (side {}, {gaps} {places} with nothing under it)",
                names[c.parts.0 as usize], c.cam, names[c.parts.1 as usize], c.follower, c.side
            );
            if std::env::var("KB_CAM_REPORT").is_ok_and(|v| v == "profile") {
                println!("profile: {}", c.profile.iter().map(|v| format!("{v:.3}")).collect::<Vec<_>>().join(" "));
            }
        }
    }
    if !cams.is_empty() {
        mech.set_cams(cams);
    }
    let gear_trains = mech.islands.iter().filter(|i| !i.couplings.is_empty()).count();
    let (bodies, coords, linkage_loops) = (mech.bodies.len(), mech.coord_count(), mech.closures.len());
    ms.mechanism = t.elapsed().as_secs_f64() * 1e3;

    // KB_MASS_REPORT=parts: each library part's estimated mass, once.
    if std::env::var("KB_MASS_REPORT").is_ok_and(|v| v == "parts") {
        let masses = crate::real_motors::part_masses(lib, &cache, &loaded.scene, &conn);
        let names = placement::part_names(&loaded.scene, &conn, lib);
        let mut seen = std::collections::BTreeMap::new();
        for (p, m) in masses.iter().enumerate() {
            seen.entry(names[p].clone()).or_insert(m.map(|m| m.0));
        }
        for (n, m) in seen {
            println!("mass {:>8} {n}", m.map_or("-".into(), |m| format!("{:.2} g", m * 1e3)));
        }
    }
    // Drive: the motors, or else the largest gear train that can turn.
    let t = Instant::now();
    let mut real: Option<(crate::real_motors::RealMotors, Vec<String>)> = None;
    // KB_DRIVE=<body>: that body is driven, whatever motors the model has (to try a drive).
    let forced = std::env::var("KB_DRIVE").ok().and_then(|v| v.parse::<u32>().ok());
    let motors_driven = if forced.is_some() { 0 } else { mech.run_motors() };
    let drive = if motors_driven > 0 {
        "motors"
    } else {
        match forced.or_else(|| mech.test_drive_body()) {
            Some(b) if mech.set_driver(b, AUTO_RPM * std::f64::consts::TAU / 60.0) => "auto",
            _ => "none",
        }
    };
    // KB_REVERSE: the drive turns the other way.
    if std::env::var_os("KB_REVERSE").is_some() {
        mech.reverse_drivers();
    }
    // Parts the model names in `CONTACT` lines stop each other, when something moves; `COLLIDE`
    // parts that slide get their travel either way (`KB_LIMIT_REPORT` lists it).
    // With real physics (parts with weight), every part stops against what it runs into.
    let live = mech.spring_physics.as_ref().is_some_and(|p| p.gravity != glam::DVec3::ZERO);
    if live && std::env::var_os("KB_NO_CONTACTS").is_none() {
        let collider = crate::interference::contact_collider_all(lib, &cache, &loaded, &conn, &contact_pairs);
        crate::slide_along::set_travel(&mut mech, &collider.world, &collider.item_part, &conn.overrides.collide);
        mech.set_collider(Some(collider));
    } else if !contact_pairs.is_empty() && (drive != "none" || !conn.overrides.collide.is_empty()) {
        let collider = crate::interference::contact_collider(lib, &cache, &loaded, &conn, &contact_pairs);
        crate::slide_along::set_travel(&mut mech, &collider.world, &collider.item_part, &conn.overrides.collide);
        mech.set_collider(Some(collider));
    }
    // KB_DRAG_TRACE=<part>,<rad/s>,<s>[,bounce]: as drive mode in Build, drags that part's body at
    // that speed for that long (with `bounce`, turning back at each end), lets go, and traces the
    // springs as they settle.
    if let Ok(spec) = std::env::var("KB_DRAG_TRACE") {
        let names = placement::part_names(&loaded.scene, &conn, lib);
        let w: Vec<&str> = spec.split(',').collect();
        let part = names.iter().position(|n| n.starts_with(w[0])).ok_or("no such part")? as u32;
        let (speed, secs): (f64, f64) = (w[1].parse().unwrap_or(1.0), w[2].parse().unwrap_or(1.0));
        mech.drivers.clear();
        mech.rebuild_islands();
        let b = conn.graph.cluster_of[part as usize];
        let cam = kb_math::camera::OrbitCamera { target: glam::Vec3::ZERO, yaw: 0.0, pitch: 0.0, distance: 400.0, ..Default::default() };
        let proj = crate::drag::Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0);
        let centre = mech.poses[b as usize].transform_point3(conn.parts[part as usize].xform.translation);
        let mut d = crate::drag::DriveDrag::grab(&mut mech, b, centre, 20.0, &proj, glam::DVec2::new(400.0, 400.0)).ok_or("can't grab")?;
        let len = |m: &Mechanism| {
            (0..m.springs.len())
                .map(|si| m.spring_length(si))
                .map(|l| format!("{l:.2}"))
                .chain((0..m.screws.len()).map(|si| format!("out {:.2}{}", m.screw_out(si), if m.screw_slip[si] { " slip" } else { "" })))
                .collect::<Vec<_>>()
                .join(" ")
        };
        let dt = 1.0 / 60.0;
        // KB_DRAG_POINTER=<yaw>,<pitch>: the pointer goes round the grabbed part on screen
        // instead (as the hand does), seen from that camera, at <rad/s> round it.
        if let Ok(v) = std::env::var("KB_DRAG_POINTER") {
            d.release(&mut mech);
            let a: Vec<f32> = v.split(',').filter_map(|t| t.parse().ok()).collect();
            let c = mech.poses[b as usize].transform_point3(conn.parts[part as usize].xform.translation);
            let cam = kb_math::camera::OrbitCamera {
                target: c.as_vec3(),
                yaw: a.first().copied().unwrap_or(0.5),
                pitch: a.get(1).copied().unwrap_or(0.5),
                distance: 300.0,
                ..Default::default()
            };
            let proj = crate::drag::Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0);
            let centre = proj.screen(c).unwrap_or(glam::DVec2::splat(400.0));
            let at = |k: f64| centre + glam::DVec2::new(k.cos(), k.sin()) * 40.0;
            mech.drivers.clear();
            mech.rebuild_islands();
            let mut d = crate::drag::DriveDrag::grab(&mut mech, b, c, 10.0, &proj, at(0.0)).ok_or("can't grab")?;
            println!("grabbed at {:?}, part centre {:?}", at(0.0), centre);
            for i in 1..=(secs / dt) as usize {
                let v = d.drag(&mut mech, &proj, at(speed * dt * i as f64), dt, crate::drag::Pace::default());
                if i % 6 == 0 {
                    let x = mech.poses[b as usize] * conn.parts[part as usize].xform;
                    println!(
                        "ptr t {:.2} speed {v:.3} len {} part at {:.2?} its z along {:.3?}",
                        mech.t,
                        len(&mech),
                        x.translation,
                        x.matrix3.z_axis
                    );
                }
            }
            return Ok(());
        }
        let bounce = w.get(3) == Some(&"bounce");
        let mut way = 1.0;
        for i in 0..(secs / dt) as usize {
            if bounce && d.blocked() == Some(way) {
                way = -way;
            }
            d.turn(&mut mech, way * speed * dt, dt);
            if i % 6 == 0 {
                let st: Vec<String> = mech.islands.iter().map(|i| format!("{:?}", i.state)).collect();
                println!("drag t {:.2} len {} q {:.3?} {}", mech.t, len(&mech), mech.q, st.join(","));
            }
        }
        d.release(&mut mech);
        mech.drivers.clear();
        mech.rebuild_islands();
        for i in 0..240 {
            mech.step(1.0 / 240.0);
            if i % 12 == 0 {
                let st: Vec<String> = mech.islands.iter().map(|i| format!("{:?}", i.state)).collect();
                println!("free t {:.2} len {} q {:.3?} {}", mech.t, len(&mech), mech.q, st.join(","));
            }
        }
    }
    // With gravity, parts move with nothing driving them.
    if drive != "none" || live {
        if args.dynamics && drive == "motors" {
            real = Some(real_motors(lib, &cache, &loaded, &conn, &mech, args)?);
        }
        let trace = std::env::var_os("KB_SPRING_TRACE").is_some();
        // KB_AIR_TRACE: the air's pressures (bar, gauge) every second, and each motor's speed.
        let air_trace = std::env::var_os("KB_AIR_TRACE").is_some();
        let placed = if trace {
            overrides::shocks(&overrides::PartRefs { scene: &loaded.scene, part_of: &conn.part_of, parts: &conn.parts })
        } else {
            Vec::new()
        };
        let mut each: Vec<f64> = Vec::new();
        kb_mech::timing::enable();
        for n in 0..(args.sim_time * RATE).round() as usize {
            let step_t = Instant::now();
            match &mut real {
                Some((r, _)) => r.step(&mut mech, &[], 1.0 / RATE),
                None => mech.step(1.0 / RATE),
            }
            each.push(step_t.elapsed().as_secs_f64() * 1e3);
            if n + 1 == (args.sim_time * RATE).round() as usize {
                kb_mech::timing::disable();
                ms.steps = StepTimes::new(std::mem::take(&mut each), &kb_mech::timing::take());
            }
            if air_trace
                && (n + 1) % RATE as usize == 0
                && let Some(net) = &mech.air
            {
                let air: Vec<String> =
                    net.nodes.iter().filter(|n| n.key.is_empty()).map(|n| format!("{} {:.3}", n.what, n.pressure - 1.0)).collect();
                let motors: Vec<String> = real
                    .as_ref()
                    .map(|(r, _)| {
                        (0..mech.motors.len())
                            .filter_map(|i| r.motor(i))
                            .map(|t| format!("{:+.0} rpm{}", t.rpm, if t.stalled { " stalled" } else { "" }))
                            .collect()
                    })
                    .unwrap_or_default();
                println!("air t {:.0}: {} | {}", mech.t, air.join(", "), motors.join(", "));
            }
            if trace && n % 4 == 0 {
                let lens: Vec<String> = mech
                    .springs
                    .iter()
                    .map(|s| {
                        let (a, b) = (mech.poses[s.a as usize].transform_point3(s.pa), mech.poses[s.b as usize].transform_point3(s.pb));
                        format!("len {:.2} a ({:.1},{:.1}) b ({:.1},{:.1})", a.distance(b), a.x, a.y, b.x, b.y)
                    })
                    .collect();
                let q: Vec<String> = mech.q.iter().map(|v| format!("{v:.3}")).collect();
                let mut st: Vec<String> = mech.islands.iter().map(|i| format!("{:?}{:?}", i.state, i.at_limit)).collect();
                for ci in 0..mech.cams.len() {
                    let isl = |b: u32| {
                        mech.bodies[b as usize].coord.map(|k| (k, mech.island_of[k], mech.islands[mech.island_of[k]].state, mech.q[k]))
                    };
                    st.insert(
                        0,
                        format!(
                            "cam{ci} {:?} cam {:?} follower {:?}",
                            mech.cam_at(ci),
                            isl(mech.cams[ci].cam),
                            isl(mech.cams[ci].follower)
                        ),
                    );
                }
                println!("t {:.3} {} q [{}] {}", mech.t, lens.join(" | "), q.join(" "), st.join(","));
                for s in placed.iter().filter(|s| s.pins.len() == 2) {
                    let world = |p: u32| mech.poses[conn.graph.cluster_of[p as usize] as usize] * conn.parts[p as usize].xform;
                    let pa = world(s.pins[0]).transform_point3(s.shock.ends[0].at);
                    let pb = world(s.pins[1]).transform_point3(s.shock.ends[1].at);
                    let ca = mech.poses[conn.graph.cluster_of[s.cylinder as usize] as usize].transform_point3(s.fit.a);
                    let cb = mech.poses[conn.graph.cluster_of[s.rod as usize] as usize].transform_point3(s.fit.b);
                    println!(
                        "   pins a ({:.1},{:.1}) b ({:.1},{:.1}) | cyl ({:.1},{:.1}) rod ({:.1},{:.1}) | bodies pin {} {} cyl {} rod {}",
                        pa.x,
                        pa.y,
                        pb.x,
                        pb.y,
                        ca.x,
                        ca.y,
                        cb.x,
                        cb.y,
                        conn.graph.cluster_of[s.pins[0] as usize],
                        conn.graph.cluster_of[s.pins[1] as usize],
                        conn.graph.cluster_of[s.cylinder as usize],
                        conn.graph.cluster_of[s.rod as usize]
                    );
                }
            }
        }
    }
    ms.simulate = t.elapsed().as_secs_f64() * 1e3;
    // KB_ISLAND_SIZES: what each moving island is made of, largest first.
    if std::env::var_os("KB_ISLAND_SIZES").is_some() {
        let mut moving: Vec<&kb_mech::IslandReport> = mech.islands.iter().filter(|i| i.state == IslandState::Moving).collect();
        moving.sort_by_key(|i| std::cmp::Reverse(i.coords.len()));
        for i in moving.iter().take(12) {
            println!(
                "island: {} coords, {} gear meshes, {} loops, {} racks, {} cams, {} swings, {} limits, {} stops, free {}, driven {}",
                i.coords.len(),
                i.couplings.len(),
                i.closures.len(),
                i.racks.len(),
                i.cams.len(),
                i.swings.len(),
                i.limits.len(),
                i.stops.len(),
                i.free_dof,
                i.driven
            );
        }
        println!("{} islands, {} moving", mech.islands.len(), moving.len());
    }
    let t = Instant::now();
    for _ in 0..10 {
        std::hint::black_box(mech.clone());
    }
    ms.snapshot = t.elapsed().as_secs_f64() * 1e2;
    // KB_FRICTION_REPORT: the wheels found driving each other by friction.
    if std::env::var_os("KB_FRICTION_REPORT").is_some() {
        let names = placement::part_names(&loaded.scene, &conn, lib);
        for m in conn.graph.meshes.iter().filter(|m| m.kind == kb_connect::MeshKind::Friction) {
            println!("friction: {} #{} and {} #{} ({:.3})", names[m.a.0 as usize], m.a.0, names[m.b.0 as usize], m.b.0, m.ratio);
        }
    }
    // KB_OVERLAP_REPORT: parts that overlap where they are built without a joint between them
    // (a model built with parts through each other), with how deep.
    if std::env::var_os("KB_OVERLAP_REPORT").is_some() {
        let ix = crate::interference::contact_collider_all(lib, &cache, &loaded, &conn, &[]);
        let names = placement::part_names(&loaded.scene, &conn, lib);
        let bodies = (0..ix.world.len() as u32).map(|i| ix.world.body(i) as usize + 1).max().unwrap_or(0);
        let rest = vec![glam::DAffine3::IDENTITY; bodies];
        let joined = |a: u32, b: u32| conn.graph.joints.iter().any(|j| (j.a, j.b) == (a, b) || (j.a, j.b) == (b, a));
        if std::env::var("KB_OVERLAP_REPORT").is_ok_and(|v| v == "boxes") {
            for i in 0..ix.world.len() as u32 {
                let (lo, hi) = ix.world.rest_box(i);
                let p = ix.item_part[i as usize];
                println!(
                    "box #{p} {}: x {:.0}..{:.0} y {:.0}..{:.0} z {:.0}..{:.0}",
                    names[p as usize], lo.x, hi.x, lo.y, hi.y, lo.z, hi.z
                );
            }
        }
        for (i, j) in ix.world.overlapping_at_rest() {
            let (a, b) = (ix.item_part[i as usize], ix.item_part[j as usize]);
            if joined(a, b) {
                continue;
            }
            let depth = ix.world.touch(i, j, &rest, 0.0).map_or(0.0, |t| -t.dist);
            println!("overlap: {} #{a} and {} #{b}, {depth:.1} LDU deep", names[a as usize], names[b as usize]);
        }
    }
    // KB_WEIGHT_REPORT: the bodies that move by their weight (live contacts count for them), at
    // the start: islands and why.
    if std::env::var_os("KB_WEIGHT_REPORT").is_some() {
        let w: Vec<u32> = (0..mech.bodies.len() as u32).filter(|&b| mech.weighted_body(b)).collect();
        println!("weighted bodies: {} of {}", w.len(), mech.bodies.len());
        for &b in w.iter().take(12) {
            let k = mech.bodies[b as usize].coord;
            println!("  b{b} coord {k:?} island {:?}", k.map(|k| (mech.island_of[k], mech.islands[mech.island_of[k]].driven)));
        }
    }
    // KB_POSE_REPORT: where each body ended up (its turn about each model axis, in degrees).
    if std::env::var_os("KB_POSE_REPORT").is_some() {
        for (b, p) in mech.poses.iter().enumerate() {
            let (x, y, z) = glam::DQuat::from_mat3(&p.matrix3).to_euler(glam::EulerRot::XYZ);
            println!(
                "pose b{b}: turned ({:.1}, {:.1}, {:.1})°, moved {:.1?}",
                x.to_degrees(),
                y.to_degrees(),
                z.to_degrees(),
                p.translation
            );
        }
    }

    let t = Instant::now();
    let count = |s: IslandState| mech.islands.iter().filter(|i| i.state == s).count();
    let driven = problems::driven_islands(&mech);
    let held = mech.islands.iter().zip(&driven).filter(|(i, d)| i.state == IslandState::Bound && i.free_dof == 0 && !**d).count();
    let apart = joints_apart(&mech, &conn);
    let names = placement::part_names(&loaded.scene, &conn, lib);
    let problems = problems::find(&mech, &conn, &|p| names[p as usize].clone())
        .into_iter()
        .map(|p| {
            let culprits = p
                .culprits
                .iter()
                .map(|&c| {
                    let t = conn.parts[c as usize].xform.translation;
                    format!("{} at ({:.1}, {:.1}, {:.1})", names[c as usize], t.x, t.y, t.z)
                })
                .collect();
            ProblemRecord { blocker: p.severity == problems::Severity::Blocker, title: p.title, detail: p.detail, culprits }
        })
        .collect();
    // KB_LOOP_REPORT: every island with loops that is not moving, and how far open its joints are.
    if std::env::var_os("KB_LOOP_REPORT").is_some() {
        for d in &mech.drivers {
            // The driven body and the bodies it stands on, each with its first parts.
            let mut chain = Vec::new();
            let mut at = Some(d.body);
            while let Some(b) = at {
                let body = &mech.bodies[b as usize];
                let parts: Vec<&str> =
                    body.parts.iter().take(3).map(|&p| names[p as usize].split(' ').next().unwrap_or_default()).collect();
                chain.push(format!("#{b}[{}]{}", parts.join(","), if body.slide_coord.is_some() { " slides" } else { "" }));
                at = body.parent;
            }
            println!("  driven: {} at {:.2} rad/s", chain.join(" on "), d.speed);
        }
        for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| !i.closures.is_empty() && i.state != IslandState::Moving) {
            let open: Vec<String> = isl
                .closures
                .iter()
                .map(|&ci| {
                    let c = &mech.closures[ci];
                    let first = |b: u32| {
                        mech.bodies[b as usize].parts.first().map_or("", |&p| names[p as usize].split(' ').next().unwrap_or_default())
                    };
                    format!(
                        "{ci} b{}[{}]–b{}[{}] at ({:.0},{:.0},{:.0}):{:.3}/{:.2} (max {:.3})",
                        c.a,
                        first(c.a),
                        c.b,
                        first(c.b),
                        c.line.point.x,
                        c.line.point.y,
                        c.line.point.z,
                        mech.closure_gap(ci),
                        mech.closures[ci].play,
                        mech.strain.get(ci).copied().unwrap_or(0.0)
                    )
                })
                .collect();
            println!(
                "  island {ii} {:?}: residual {:.2e}, past play {:.3}, driven {}, open {open:?}",
                isl.state, isl.velocity_residual, isl.loop_error, isl.driven
            );
            for &li in &isl.at_limit {
                let l = &mech.limits[li];
                println!("      at limit {li}: {:?} value {:.4} in {:.3}..{:.3}", l.on, mech.limit_value(li), l.lo, l.hi);
            }
        }
    }
    if std::env::var_os("KB_STOP_REPORT").is_some() {
        stop_report(&mech, &names);
    }
    if std::env::var_os("KB_LIMIT_REPORT").is_some() {
        // Each limit, with what sets its two ends.
        for (li, l) in mech.limits.iter().enumerate() {
            let first = mech.bodies[l.body as usize].parts.first().map(|&p| names[p as usize].as_str()).unwrap_or_default();
            println!(
                "limit {li} b{} {first} on {:?}: {:.1} ({:?}) .. {:.1} ({:?}), now {:.1}",
                l.body,
                l.on,
                l.lo,
                l.source.0,
                l.hi,
                l.source.1,
                mech.limit_value(li)
            );
        }
        for isl in mech.islands.iter().filter(|i| !i.at_limit.is_empty()) {
            println!("at limit: {:?}", isl.at_limit);
        }
    }
    let groups = floating_groups(&mech);
    let (loose, separate): (Vec<&Vec<u32>>, Vec<&Vec<u32>>) = groups.iter().partition(|g| g.len() <= LOOSE_MAX);
    let mut loose_by_part: BTreeMap<String, usize> = BTreeMap::new();
    for &p in loose.iter().flat_map(|g| g.iter()) {
        let stem = names[p as usize].split_whitespace().next().unwrap_or_default().to_string();
        *loose_by_part.entry(stem).or_default() += 1;
    }
    let torque = if args.torque { torque_lines(&mech, &conn, &names, drive == "motors") } else { Vec::new() };
    let dynamics = real.map(|(r, warnings)| {
        let lines = r.lines(&mech, &|p| names[p as usize].clone());
        for l in warnings.iter().chain(&lines) {
            println!("{l}");
        }
        let motors: Vec<MotorRecord> = mech
            .motors
            .iter()
            .enumerate()
            .filter_map(|(i, m)| Some(MotorRecord { part: names[m.part as usize].clone(), model: m.model.clone(), telemetry: r.motor(i)? }))
            .collect();
        let unit = r.electrics.supplies.first().map(|s| s.unit.id.to_string()).unwrap_or_default();
        DynamicsRecord { unit, stalled: motors.iter().filter(|m| m.telemetry.stalled).count(), motors, warnings, lines }
    });
    for l in &torque {
        println!("{l}");
    }
    let snap = placement::check(&loaded.scene, &conn, &|p| names[p as usize].clone());
    let inferred = crate::inferred::items(&mech, &conn, &loaded.scene, &|p| names[p as usize].clone());
    let mut missing_count: BTreeMap<&str, usize> = BTreeMap::new();
    for m in &loaded.scene.missing {
        *missing_count.entry(m.as_str()).or_default() += 1;
    }
    let mut missing_names: Vec<(&str, usize)> = missing_count.into_iter().collect();
    missing_names.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.cmp(b.0)));
    ms.checks = t.elapsed().as_secs_f64() * 1e3;
    ms.total = t0.elapsed().as_secs_f64() * 1e3;

    let names = placement::part_names(&loaded.scene, &conn, lib);
    let record = Record {
        overlaps: None,
        file: path.display().to_string(),
        inner: kb_ldraw::is_studio(&path).then(|| "model.ldr".to_string()),
        parts: loaded.scene.instances.len(),
        unique_parts: loaded.keys.len(),
        missing: loaded.scene.missing.len(),
        missing_names: missing_names.iter().take(10).map(|(n, _)| (*n).to_string()).collect(),
        coverage: 100.0 * conn.coverage.0 as f64 / conn.coverage.1.max(1) as f64,
        bodies,
        coords,
        gear_trains,
        friction_drives: conn.graph.meshes.iter().filter(|m| m.kind == kb_connect::MeshKind::Friction).count(),
        linkage_loops,
        motors_found: mech.motors.len(),
        motors_driven,
        drive: drive.into(),
        sim_time: args.sim_time,
        turning: count(IslandState::Moving),
        turning_linkages: mech.islands.iter().filter(|i| i.state == IslandState::Moving && !i.closures.is_empty()).count(),
        jammed: count(IslandState::Jammed),
        binding: count(IslandState::Bound) - held,
        held_trains: held,
        at_limit: count(IslandState::AtLimit),
        contact_stops: mech.stops.len(),
        strained_loops: mech.strained().len(),
        max_strain: mech.strained().iter().map(|&(_, s)| s).fold(0.0, f64::max),
        locked_trains: mech.islands.iter().filter(|i| !i.couplings.is_empty() && i.state == IslandState::Locked).count(),
        swing_gears: mech.swings.len(),
        swings_clear: mech.swings.iter().filter(|s| matches!(s.state, kb_mech::SwingState::Clear(_))).count(),
        press_meshes: mech.presses.len(),
        pressed: (0..mech.presses.len()).filter(|&pi| mech.press_engaged(pi)).count(),
        joints_apart: apart.len(),
        worst_apart: apart.iter().map(|a| a.0).fold(0.0, f64::max),
        problems,
        loose_groups: loose.len(),
        loose_parts: loose.iter().map(|g| g.len()).sum(),
        loose_by_part,
        separate_assemblies: separate.len(),
        separate_parts: separate.iter().map(|g| g.len()).sum(),
        near_misses: snap.misses,
        snap_proposals: snap.proposals.len(),
        auto_connected: conn.auto_connected.iter().filter(|p| !p.stop).map(|p| p.count).sum(),
        inferred_counts: crate::inferred::counts(&inferred),
        inferred_hash: crate::inferred::fingerprint(&inferred),
        inferred,
        override_warnings,
        torque,
        dynamics,
        ms,
        q: mech.q.clone(),
        at: (0..conn.parts.len())
            .map(|p| (mech.poses[conn.graph.cluster_of[p] as usize] * conn.parts[p].xform).translation.to_array())
            .collect(),
        at_off: (0..conn.parts.len())
            .map(|p| {
                (mech.poses[conn.graph.cluster_of[p] as usize] * conn.parts[p].xform)
                    .transform_point3(glam::DVec3::new(10.0, 20.0, 30.0))
                    .to_array()
            })
            .collect(),
        still_pins: mech.still_pins.iter().flat_map(|&b| mech.bodies[b as usize].parts.iter().copied()).collect(),
    };
    let Some(out) = out else { return Ok(()) };
    let mut record = record;
    if args.overlaps {
        record.overlaps = Some(overlaps(lib, &cache, loaded, conn, &names));
    }
    let json = serde_json::to_string_pretty(&record).map_err(|e| e.to_string())?;
    std::fs::write(out, json).map_err(|e| format!("{}: {e}", out.display()))?;
    Ok(())
}

/// *Real motors* for the report's run: masses from the Low LOD meshes, the model's `POWER` lines
/// (or `--power`).
fn real_motors(
    lib: &Library,
    cache: &MeshCache,
    loaded: &loader::LoadedScene,
    conn: &ConnView,
    mech: &Mechanism,
    args: &RunArgs,
) -> Result<(crate::real_motors::RealMotors, Vec<String>), String> {
    let part_masses = crate::real_motors::part_masses(lib, cache, &loaded.scene, conn);
    // KB_NO_MASS: no masses (losses, springs and motor rotors only), to tell gravity apart.
    let masses = if std::env::var_os("KB_NO_MASS").is_some() { Vec::new() } else { crate::real_motors::masses(&part_masses, mech) };
    if std::env::var_os("KB_MASS_REPORT").is_some() {
        // The heaviest moving bodies, with their first parts.
        let names = placement::part_names(&loaded.scene, conn, lib);
        let mut order: Vec<usize> = (0..masses.len()).filter(|&b| mech.bodies[b].coord.is_some()).collect();
        order.sort_by(|&a, &b| masses[b].mass_kg.total_cmp(&masses[a].mass_kg));
        let total: f64 = order.iter().map(|&b| masses[b].mass_kg).sum();
        println!("moving mass {:.1} g in {} bodies", total * 1e3, order.len());
        for &b in order.iter().take(12) {
            let first: Vec<&str> = mech.bodies[b].parts.iter().take(3).map(|&p| names[p as usize].as_str()).collect();
            println!("  b{b}: {:.2} g, {} parts [{}]", masses[b].mass_kg * 1e3, mech.bodies[b].parts.len(), first.join(", "));
        }
    }
    let parts: Vec<u32> = mech.motors.iter().map(|m| m.part).collect();
    let (mut lines, ids) = overrides::power(&loaded.scene, conn, &parts);
    if let Some(unit) = &args.power {
        lines.retain(|l| l.part.is_some());
        lines.push(kb_electric::PowerLine { part: None, unit: unit.clone(), supply: 0, output: None });
    }
    crate::real_motors::RealMotors::new(mech, &conn.graph, (&lines, &ids), masses)
}

/// `KB_STOP_REPORT`: the contact stops in force, the pairs passing, and every moving body's world
/// speed (rpm), with the joints a touching body hangs on.
fn stop_report(mech: &Mechanism, names: &[String]) {
    println!("{} contact stops", mech.stops.len());
    for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| !i.stops.is_empty()) {
        println!(
            "  island {ii} {:?}: stops {:?}, holding {:?} (residual {:.2e}, loop error {:.3}, {} coords)",
            isl.state,
            isl.stops,
            isl.at_stop,
            isl.velocity_residual,
            isl.loop_error,
            isl.coords.len()
        );
    }
    for (si, s) in mech.stops.iter().enumerate() {
        let (x, n) = mech.stop_frame(si);
        println!(
            "  stop {si}: b{} {} against b{} {} at ({:.1}, {:.1}, {:.1}), normal ({:.2}, {:.2}, {:.2})",
            s.a, names[s.parts.0 as usize], s.b, names[s.parts.1 as usize], x.x, x.y, x.z, n.x, n.y, n.z
        );
    }
    let rpm = |w: glam::DVec3| w.length() * 60.0 / std::f64::consts::TAU;
    for b in 0..mech.bodies.len() as u32 {
        let w = mech.angular_velocity(b);
        let touching = mech.stops.iter().any(|s| s.a == b || s.b == b);
        if rpm(w) > 1e-3 || touching {
            let first = mech.bodies[b as usize].parts.first().map(|&p| names[p as usize].as_str()).unwrap_or_default();
            println!(
                "  b{b} {first} ({} parts): {:.2} rpm in the world{}",
                mech.bodies[b as usize].parts.len(),
                rpm(w),
                if touching { ", touching" } else { "" }
            );
        }
        if touching {
            // How it hangs from its root: each joint's speed relative to its parent.
            let mut x = b;
            while let Some(p) = mech.bodies[x as usize].parent {
                let first = |y: u32| mech.bodies[y as usize].parts.first().map(|&q| names[q as usize].as_str()).unwrap_or_default();
                let speed = mech.relative_speed(x).map_or_else(|| "rigid".into(), |s| format!("{:.3} rad/s", s));
                println!("      b{x} on b{p} {}: {speed}", first(p));
                x = p;
            }
        }
    }
}

/// The torque data (`data/torque.ron`, `data/motors.ron`), read once.
fn torque_data() -> &'static Result<(kb_partdata::torque::TorqueTable, kb_partdata::motors::MotorCatalogue), String> {
    static DATA: std::sync::OnceLock<Result<(kb_partdata::torque::TorqueTable, kb_partdata::motors::MotorCatalogue), String>> =
        std::sync::OnceLock::new();
    DATA.get_or_init(|| {
        let dir = crate::conn_view::find_data_dir().ok_or_else(|| "no data folder".to_string())?;
        Ok((kb_partdata::torque::TorqueTable::load(&dir)?, kb_partdata::motors::MotorCatalogue::load(&dir)?))
    })
}

/// The static torque report (`docs/plans/static-torque.md`) of a driven mechanism, and notes on
/// what was left out. Sources are the running motors (stall and 9 V loaded torque from
/// `data/motors.ron`); with `motors` false, every driver at 1 N·cm, which reads as pure ratios.
/// `stem` gives a part's LDraw stem.
pub fn torque_report(
    mech: &Mechanism,
    conn: &ConnView,
    stem: &dyn Fn(u32) -> String,
    motors: bool,
) -> (Option<kb_mech::torque::TorqueReport>, Vec<String>) {
    torque_report_with(mech, conn, stem, motors, None)
}

/// [`torque_report`], with *Real motors*' actual torque per motor (N·cm) as the working torque.
pub fn torque_report_with(
    mech: &Mechanism,
    conn: &ConnView,
    stem: &dyn Fn(u32) -> String,
    motors: bool,
    actual: Option<&[f64]>,
) -> (Option<kb_mech::torque::TorqueReport>, Vec<String>) {
    use kb_mech::torque::{TorqueSource, analyse};
    let (table, cat) = match torque_data() {
        Ok(d) => d,
        Err(e) => return (None, vec![format!("torque: {e}")]),
    };
    let mut out = Vec::new();
    let mut sources = Vec::new();
    if motors {
        for (i, m) in mech.motors.iter().enumerate() {
            if !mech.drivers.iter().any(|d| d.body == m.output) {
                continue;
            }
            let Some(entry) = cat.get(&m.model) else {
                out.push(format!("torque: motor {} is not in the catalogue", m.model));
                continue;
            };
            let Some(stall) = entry.stall else {
                out.push(format!("torque: {} has no stall torque", entry.id));
                continue;
            };
            let working = entry.loaded.iter().min_by(|a, b| (a.volts - 9.0).abs().total_cmp(&(b.volts - 9.0).abs()));
            let label = match working {
                Some(w) => format!("{} (stall at {} V, working: lifting at {} V)", entry.name, stall.volts, w.volts),
                None => format!("{} (stall at {} V, no load point: working = stall)", entry.name, stall.volts),
            };
            let working = working.map_or(stall.torque_ncm, |w| w.torque_ncm);
            let (working, label) = match actual.and_then(|a| a.get(i)) {
                Some(&t) => (t.abs(), format!("{} (stall at {} V, working: as running)", entry.name, stall.volts)),
                None => (working, label),
            };
            sources.push(TorqueSource { body: m.output, stall_ncm: stall.torque_ncm, working_ncm: working, label });
        }
    } else {
        for d in &mech.drivers {
            sources.push(TorqueSource {
                body: d.body,
                stall_ncm: 1.0,
                working_ncm: 1.0,
                label: "no motor: 1 N·cm test driver (ratios)".into(),
            });
        }
    }
    (Some(analyse(mech, &conn.graph, &conn.parts, table, &sources, stem)), out)
}

/// The static torque readout as lines: [`torque_report`], a line per source, mesh, shaft and
/// friction joint.
pub fn torque_lines(mech: &Mechanism, conn: &ConnView, names: &[String], motors: bool) -> Vec<String> {
    let stem = |p: u32| names[p as usize].split_whitespace().next().unwrap_or_default().to_string();
    let (report, mut out) = torque_report(mech, conn, &stem, motors);
    let Some(report) = report else { return out };
    // A body by the gears on it (or its first part).
    let label = |b: u32| {
        let parts = &mech.bodies[b as usize].parts;
        let gears: Vec<String> = parts
            .iter()
            .filter(|&&p| {
                conn.parts[p as usize]
                    .data
                    .features
                    .iter()
                    .any(|f| matches!(f, kb_partdata::FeatureR::Gear { .. } | kb_partdata::FeatureR::Worm { .. }))
            })
            .map(|&p| stem(p))
            .collect();
        let shown = if gears.is_empty() { parts.first().map(|&p| stem(p)).into_iter().collect() } else { gears };
        format!("b{b}[{}]", shown.join("+"))
    };
    out.extend(report.lines(&label));
    out
}

#[cfg(test)]
mod tests {
    /// Pins and axles pushed home, a little short or a little far, are neither near misses nor
    /// cut into anything; a pin's collar well inside a hole is found.
    /// `cargo test -p kb_sim --release pins_pushed_home -- --ignored`.
    #[test]
    #[ignore = "needs the LDraw library"]
    fn pins_pushed_home_cut_into_nothing() {
        let lib = crate::paths::open_library(None).unwrap();
        let dir = tempfile::tempdir().unwrap();
        let check = |text: String| {
            let (path, out) = (dir.path().join("model.ldr"), dir.path().join("out.json"));
            std::fs::write(&path, text).unwrap();
            super::run(&lib, &crate::RunArgs { model: Some(path), overlaps: true, ..Default::default() }, Some(&out)).unwrap();
            let r: serde_json::Value = serde_json::from_slice(&std::fs::read(&out).unwrap()).unwrap();
            assert_eq!(r["missing"], 0);
            (r["near_misses"].as_u64().unwrap(), r["overlaps"].as_array().unwrap().len())
        };
        // 3/4 pins through a beam into a half-thick one, `d` LDU along.
        let pins = |d: f64| {
            format!(
                "0 pins\n1 7 -10 0 0 0 1 0 -1 0 0 0 0 1 32316.dat\n1 1 {d} 0 0 1 0 0 0 1 0 0 0 1 32002.dat\n\
                 1 1 {d} 0 20 1 0 0 0 1 0 0 0 1 32002.dat\n1 4 5 0 10 0 1 0 -1 0 0 0 0 1 32449.dat\n"
            )
        };
        // A hub with an axle joiner on each of its three axles.
        let hub = |d: f64| {
            let arms = [0.0_f64, 120.0, 240.0].map(|a| {
                let (s, c) = a.to_radians().sin_cos();
                format!("1 1 {} 0 {} {c} 0 {s} 0 1 0 {} 0 {c} 59443.dat\n", s * (30.0 + d), c * (30.0 + d), -s)
            });
            format!("0 hub\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 57585.dat\n{}", arms.concat())
        };
        for d in [-1.0, 0.0, 1.0, 2.0] {
            assert_eq!(check(pins(d)), (0, 0), "pins {d}");
            assert_eq!(check(hub(d)), (0, 0), "hub {d}");
        }
        assert_eq!(check(pins(4.0)).1, 2, "their collars are in the half beam");
    }
}

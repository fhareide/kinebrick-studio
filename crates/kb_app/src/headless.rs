//! `--screenshot`: load a model, render one frame offscreen and save it as PNG (no window).

use crate::loader::{BAKE_ORDER, bake_all, build_connectivity, load_scene};
use crate::view::ModelView;
use crate::{Args, cache_dir};
use kb_ldraw::Library;
use kb_mesh::MeshCache;
use kb_render::{OrbitCamera, Renderer, Viewport, wgpu};
use std::path::Path;
use std::sync::Mutex;
use std::sync::atomic::AtomicBool;
use std::time::Instant;

/// KB_Q_REPORT=<seconds> (0.5 when it isn't a number): how many 240 Hz steps apart to print each
/// joint coordinate that has moved more than 5° (or LDU) from where it started, with the body it
/// moves.
fn q_report_every() -> Option<usize> {
    let v = std::env::var("KB_Q_REPORT").ok()?;
    let secs: f64 = v.trim().parse().unwrap_or(0.5);
    Some(((secs * 240.0).round() as usize).max(1))
}

/// Steps `secs` at 240 Hz. With `KB_SWING_REPORT`, prints each swing gear's state changes and,
/// at the end, its state, arm angle and target speed.
fn step_logged(mech: &mut kb_mech::Mechanism, secs: f64) {
    let log = std::env::var_os("KB_SWING_REPORT").is_some();
    let mut last: Vec<kb_mech::SwingState> = mech.swings.iter().map(|s| s.state).collect();
    let racks = std::env::var_os("KB_RACK_REPORT").is_some();
    let q_every = q_report_every();
    let q0 = mech.q.clone();
    for i in 0..(secs * 240.0).round() as usize {
        mech.step(1.0 / 240.0);
        if q_every.is_some_and(|n| (i + 1) % n == 0) {
            let moved: Vec<String> = (0..mech.q.len())
                .filter(|&c| (mech.q[c] - q0[c]).abs().to_degrees() > 5.0)
                .map(|c| format!("q{c}(b{})={:+.0}", mech.coord_body[c], (mech.q[c] - q0[c]).to_degrees()))
                .collect();
            println!("t {:.1} s: {}", mech.t, moved.join(" "));
        }
        // Each gear on a rack: how far along the teeth, and its speed against the speed it would
        // roll at (pitch point speed along the rack / pitch radius).
        for ri in (0..mech.racks.len()).filter(|_| racks && i % 24 == 0) {
            let r = mech.racks[ri];
            let (_, s, on) = mech.rack_contact(ri);
            let w = (mech.angular_velocity(r.gear) - mech.angular_velocity(r.rack)).dot(mech.poses[r.gear as usize].matrix3 * r.axis);
            let c = mech.poses[r.gear as usize].transform_point3(r.center);
            let v = mech.point_velocity(r.gear, c) - mech.point_velocity(r.rack, c);
            let along = v.dot(mech.poses[r.rack as usize].matrix3 * r.line.dir);
            let o = mech.poses[r.rack as usize].transform_point3(r.line.point);
            let gap = (c - o).dot(mech.poses[r.rack as usize].matrix3 * r.normal) - r.radius;
            println!(
                "t {:.2} s: rack {ri} at {s:.2} LDU{}, {gap:+.3} LDU from mesh, gear {w:+.4} rad/s, centre {along:+.3} LDU/s (rolls at {:+.4})",
                mech.t,
                if on { "" } else { " (off)" },
                along / r.radius
            );
        }
        for (si, s) in mech.swings.iter().enumerate().filter(|_| log) {
            if s.state != last[si] {
                println!("t {:.4} s: swing {si} {:?} at {:+.2}°", mech.t, s.state, mech.swing_angle(si).to_degrees());
                last[si] = s.state;
            }
        }
    }
    for (si, s) in mech.swings.iter().enumerate().filter(|_| log) {
        let rpm = |b: u32| mech.angular_velocity(b).dot(s.pivot.dir) * 60.0 / std::f64::consts::TAU;
        let line = match s.state {
            kb_mech::SwingState::Engaged(d) => s.targets[usize::from(d > 0)]
                .as_ref()
                .map(|t| format!(", {:.2}° from the line to the target, target {:+.2} rpm", t.line_angle.to_degrees(), rpm(t.body))),
            _ => None,
        };
        let targets: Vec<String> = s.targets.iter().flatten().map(|t| format!("#{} {:+.2} rpm", t.body, rpm(t.body))).collect();
        // How far the arm and planet have moved along the pivot (they should not).
        let along = |b: u32| {
            let c = mech.bodies[b as usize].center;
            (mech.poses[b as usize].transform_point3(c) - c).dot(s.pivot.dir)
        };
        let slides: Vec<String> = [s.sun, s.arm, s.planet]
            .iter()
            .filter_map(|&b| mech.bodies[b as usize].slide_coord.map(|k| format!("#{b} slide q {:+.3}", mech.q[k])))
            .collect();
        println!("    along the pivot: arm {:+.3} LDU, planet {:+.3} LDU; slides {slides:?}", along(s.arm), along(s.planet));
        println!(
            "after {:.2} s: swing {si} {:?}, arm at {:+.2}° from the model{}; sun {:+.2} rpm, arm {:+.2} rpm (about the pivot, in the world); targets {}",
            mech.t,
            s.state,
            mech.swing_angle(si).to_degrees(),
            line.unwrap_or_default(),
            rpm(s.sun),
            rpm(s.arm),
            targets.join(", ")
        );
    }
}

/// A GPU to draw with, no window.
fn gpu() -> Result<(wgpu::Device, wgpu::Queue), String> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor::new_without_display_handle_from_env());
    let adapter =
        pollster::block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            ..Default::default()
        }))
        .map_err(|e| format!("no GPU adapter: {e}"))?;
    pollster::block_on(adapter.request_device(&wgpu::DeviceDescriptor::default())).map_err(|e| e.to_string())
}

/// `args.model` with its meshes at every detail, without its connections.
fn open_view(
    lib: &std::sync::Arc<Library>,
    args: &Args,
    renderer: &mut Renderer,
    store: &kb_partdata::PartDataStore,
    cache: &std::sync::Arc<MeshCache>,
) -> Result<ModelView, String> {
    let model = args.model.as_deref().ok_or("needs a model file")?;
    let t0 = Instant::now();
    let loaded = load_scene(lib, store, model)?;
    let mut view = ModelView::new(loaded, renderer, lib, t0);
    view.model.flex = store.flex().cloned().map(std::sync::Arc::new);
    let cancel = AtomicBool::new(false);
    for lod in BAKE_ORDER {
        let t = Instant::now();
        let done = Mutex::new(Vec::new());
        bake_all(lib, cache, &view.model.loaded.scene, &view.model.loaded.keys.clone(), lod, &cancel, &|k, m| {
            done.lock().expect("poisoned").push((k, m))
        });
        for (k, m) in done.into_inner().expect("poisoned") {
            view.on_mesh(renderer, k, lod, &m);
        }
        view.model.lod_times.push((lod, t.elapsed().as_secs_f64() * 1e3));
    }
    Ok(view)
}

/// `--drive`, before a ball run: what turns, without a step. True when it was given (else the
/// timeline moves the model).
fn set_drive(view: &mut ModelView, args: &Args) -> bool {
    let Some(drive) = args.drive.as_deref() else { return false };
    let named = drive.parse::<usize>().ok().and_then(|i| view.model.body_of_instance(i));
    if let Some(mech) = &mut view.model.mech {
        match if drive == "auto" { mech.test_drive_body() } else { named } {
            Some(b) => {
                mech.set_driver(b, args.rpm * std::f64::consts::TAU / 60.0);
            }
            None => {
                mech.run_motors();
            }
        }
    }
    true
}

/// `--screenshot --play-balls`: puts the model and its balls where they are once a run has gone on
/// for `--sim-time`.
fn place_balls(
    view: &mut ModelView,
    renderer: &mut Renderer,
    lib: &std::sync::Arc<Library>,
    args: &Args,
    cache: &MeshCache,
    store: &kb_partdata::PartDataStore,
) -> Result<(), String> {
    let b = args.ball_args(true);
    view.model.ball_physics = b.physics;
    // (`--drive` has already run the model for `--sim-time`: the balls' run is their own.)
    if let Some(mech) = &mut view.model.mech {
        mech.reset();
    }
    let timeline = (!set_drive(view, args)).then(|| view.model.timeline.clone());
    view.model.ensure_piece_meshes(lib);
    let mut job = crate::export::ExportJob::from_model(&view.model, 0.0, 30.0);
    job.follow_flex(&view.model);
    let mut list = view.renderer_instances();
    let clip = view.ball_clip(renderer, lib, cache, store).ok_or("the model cannot run balls: it has no mechanism")?;
    let recording =
        crate::ball_run::Recording { looped: b.looped, feed: b.feed, count: b.count, timeline, lead: b.lead, frames: 1, fps: 30.0 };
    let prep = crate::ball_run::Prepared::start(clip.input.clone()).recv().map_err(|e| e.to_string())??;
    let Some(setup) = prep.saved.clone().or_else(|| prep.det.setup.clone()) else {
        println!("balls: no input was found in the model, so there are none");
        return Ok(());
    };
    crate::ball_run::record(prep, setup, recording, &AtomicBool::new(false), |m| {
        let posed = job.posed_at(&m.poses, lib);
        for (i, model) in list.iter_mut().zip(&posed.models) {
            i.model = *model;
        }
        for (i, mesh) in posed.shapes {
            if let Some(mesh) = mesh {
                list[i].slot = renderer.create_slot();
                renderer.set_dynamic(list[i].slot, &mesh);
            }
        }
        println!("balls: {} after {:.1} s", m.balls.len(), b.lead);
        list.extend(clip.instances(&m));
        true
    });
    renderer.set_instances(&list);
    Ok(())
}

/// `--render … --fast`: the Render window's Fast engine without the window.
pub fn render_fast(
    lib: &std::sync::Arc<Library>,
    args: &Args,
    mut prefs: crate::render::RenderPrefs,
    ffmpeg: Option<std::path::PathBuf>,
    out: &Path,
) -> Result<(), String> {
    use crate::render::{Engine, Motion, RenderJob};
    prefs.engine = Engine::Fast;
    let (device, queue) = gpu()?;
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut renderer = Renderer::new(&device, &queue, format);
    let store = crate::load_store();
    let cache = std::sync::Arc::new(MeshCache::new(Some(&cache_dir())));
    let mut view = open_view(lib, args, &mut renderer, &store, &cache)?;
    view.model.conn = Some(build_connectivity(lib, &cache, &store, &view.model.loaded.scene));
    view.model.build_mechanism();
    let balls = args.render_balls(&prefs);
    let driven = set_drive(&mut view, args);
    if driven
        && balls.is_none()
        && let Some(mech) = &mut view.model.mech
    {
        for _ in 0..(args.sim_time * 240.0).round() as usize {
            mech.step(1.0 / 240.0);
        }
    }

    let mut cam = OrbitCamera::default();
    let (c, r) = view.model.bounds();
    cam.frame(c, r);
    cam.distance *= args.zoom;
    cam.yaw = args.yaw.unwrap_or(cam.yaw);
    cam.pitch = args.pitch.unwrap_or(cam.pitch);
    if let Some((yaw, pitch)) = prefs.camera.yaw_pitch() {
        (cam.yaw, cam.pitch) = (yaw, pitch);
    }
    let moving = prefs.animated() && prefs.motion != Motion::Still;
    let by_timeline = moving && prefs.motion == Motion::Timeline;
    if by_timeline {
        prefs.seconds = view.model.timeline.length;
    }
    let mut job = crate::export::ExportJob::from_model(&view.model, if moving { prefs.seconds } else { 0.0 }, f64::from(prefs.fps));
    if by_timeline {
        job.play_timeline(&view.model.timeline);
    }
    view.model.ensure_piece_meshes(lib);
    job.follow_flex(&view.model);
    let base = view.renderer_instances();
    let balls = balls.and_then(|b| {
        view.model.ball_physics = b.physics;
        let timeline = (by_timeline || !(moving || driven)).then(|| view.model.timeline.clone());
        let frames = if prefs.animated() { prefs.frames() as usize } else { 1 };
        let fps = f64::from(prefs.fps);
        let recording = crate::ball_run::Recording { looped: b.looped, feed: b.feed, count: b.count, timeline, lead: b.lead, frames, fps };
        view.ball_clip(&mut renderer, lib, &cache, &store).map(|clip| (clip, recording))
    });
    if balls.is_none() && args.play_balls.is_some() {
        return Err("the model cannot run balls: it has no mechanism".into());
    }
    let world = crate::settings::Settings::load().world;
    renderer.set_world(crate::rendered::world(&world));
    renderer.set_finishes(crate::rendered::finishes(lib));
    println!("render: {:?} {}x{}, fast, {} passes", prefs.output, prefs.width, prefs.height, prefs.passes);
    let job = RenderJob::start_fast(job, &prefs, cam, base, ffmpeg, balls, lib.clone(), out.to_path_buf());
    crate::render::see_through(job, out, |j| {
        let drawing = j.fast.take();
        match drawing {
            Some(mut draw) => {
                let before = draw.drawn();
                if draw.step(&mut renderer, &device, &queue, format) {
                    // Nothing to draw yet: the next picture is being worked out.
                    if draw.drawn() == before {
                        std::thread::sleep(std::time::Duration::from_millis(2));
                    }
                    j.fast = Some(draw);
                }
            }
            None => std::thread::sleep(std::time::Duration::from_millis(20)),
        }
    })
}

pub fn screenshot(lib: &std::sync::Arc<Library>, args: &Args, out: &Path) -> Result<(), String> {
    let (device, queue) = gpu()?;
    let format = wgpu::TextureFormat::Rgba8Unorm;
    let mut renderer = Renderer::new(&device, &queue, format);
    let t0 = Instant::now();
    let store = std::sync::Arc::new(crate::load_store());
    let cache = std::sync::Arc::new(MeshCache::new(Some(&cache_dir())));
    let mut view = open_view(lib, args, &mut renderer, &store, &cache)?;
    if let Some(script) = &args.edit_script {
        crate::edit_script::run_in_view(&mut view, &mut renderer, lib, &cache, &store, script)?;
    }
    let tc = Instant::now();
    view.model.conn = Some(build_connectivity(lib, &cache, &store, &view.model.loaded.scene));
    view.model.conn_ms = tc.elapsed().as_secs_f64() * 1e3;
    view.model.build_mechanism();
    for w in &view.model.override_warnings {
        println!("override: {w}");
    }
    // KB_BODY_LINKS: the links between bodies, as the Connections list shows them.
    if std::env::var_os("KB_BODY_LINKS").is_some()
        && let Some(conn) = &view.model.conn
    {
        let mech = view.model.mech.as_deref();
        let bodies = crate::body_links::Bodies::new(conn, mech);
        let names = crate::body_links::names(conn, &bodies);
        let label = |p: u32| crate::short_label(lib, crate::m_scene_name(&view, p));
        let list = crate::body_links::body_links(conn, &bodies);
        println!("body links: {} between bodies, {} part links", list.len(), crate::links::model_links(conn, mech).len());
        for bl in &list {
            let parts: Vec<String> = bl.links.iter().map(|(f, l)| format!("{f}-{}", l.partners[0])).collect();
            println!(
                "  {} <-> {}: {} [{}]{}",
                crate::body_links::body_name(&bodies, &names, bl.a, &label),
                crate::body_links::body_name(&bodies, &names, bl.b, &label),
                crate::body_links::kinds(conn, &bodies, bl, &label),
                parts.join(", "),
                if bl.edited() { " (edited)" } else { "" }
            );
        }
    }
    // KB_JOINT_REPORT: every edited joint, removed pair and edited mesh, and the overrides read.
    if std::env::var_os("KB_JOINT_REPORT").is_some()
        && let Some(conn) = &view.model.conn
    {
        let ov = &conn.overrides;
        println!(
            "overrides: {} joints, {} meshes, {} ratios, {} ground",
            ov.joints.len(),
            ov.meshes.len(),
            ov.ratios.len(),
            ov.ground.len()
        );
        for j in conn.graph.joints.iter().filter(|j| matches!(j.source, kb_connect::JointSource::Forced { .. })) {
            println!("  joint {}-{}: {:?} (was {:?})", j.a, j.b, j.kind, j.source);
        }
        for (a, b, was) in &conn.graph.removed {
            println!("  joint {a}-{b}: not connected (was {was:?})");
        }
        for m in conn.graph.meshes.iter().filter(|m| m.forced) {
            println!("  mesh {:?}-{:?}: {:?} ratio {:+.4}", m.a, m.b, m.kind, m.ratio);
        }
    }
    // --apply-suggested: every suggested fix applied at once (as Apply all suggested does), with
    // the loose parts and problems before and after.
    if args.apply_suggested {
        let label = |v: &ModelView, p: u32| crate::short_label(lib, crate::m_scene_name(v, p));
        let summary = |v: &mut ModelView| -> (usize, usize, usize) {
            let names: Vec<String> = (0..v.model.conn.as_ref().map_or(0, |c| c.parts.len()) as u32).map(|p| label(v, p)).collect();
            v.refresh_problems(&|p| names[p as usize].clone());
            let loose = v.model.mech.as_deref().map_or(0, |m| crate::report::floating_groups(m).iter().map(Vec::len).sum());
            (v.model.problems.len(), loose, v.model.problems.iter().map(|p| p.fixes.len()).sum())
        };
        let (problems, loose, fixes) = summary(&mut view);
        println!("before: {problems} problems, {loose} loose parts, {fixes} suggested fixes");
        for p in view.model.problems.iter().filter(|p| !p.fixes.is_empty()).take(12) {
            println!("  {}: {}", p.title, if p.fixes.len() == 1 { p.fixes[0].label.clone() } else { format!("{} fixes", p.fixes.len()) });
            if std::env::var_os("KB_FIX_LIST").is_some() {
                for f in &p.fixes {
                    let inst = view.model.conn.as_ref().and_then(|c| c.inst_of.get(f.a as usize).copied());
                    println!("    {} (instance {inst:?})", f.label);
                }
            }
        }
        let ov = view
            .model
            .problems
            .iter()
            .flat_map(|p| &p.fixes)
            .fold(view.model.connections(), |ov, f| crate::connect_to::with_proposal(&ov, f.a, f.b, f.change));
        view.set_connections(&mut renderer, lib, &cache, &store, &ov)?;
        // An edit that changes nothing (no fixes) starts no rebuild.
        while view.model.conn_busy() && !view.poll_conn() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        for w in view.model.conn.as_ref().map(|c| c.override_warnings.clone()).unwrap_or_default() {
            println!("  override: {w}");
        }
        // A new slide has its cams looked for (Model::poll_conn): wait for the search.
        let t0 = std::time::Instant::now();
        while view.model.cams_to_save.is_none() && view.model.finding_cams_all() && t0.elapsed().as_secs() < 120 {
            view.model.ensure_cams();
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        if let Some(found) = &view.model.cams_to_save {
            println!("cams found after the slides: {}", found.len());
        }
        let (problems, loose, fixes) = summary(&mut view);
        println!("after: {problems} problems, {loose} loose parts, {fixes} suggested fixes");
        for p in view.model.problems.iter().filter(|p| !p.title.starts_with("Loose")) {
            println!("  left: {}", p.title);
        }
    }
    // KB_CONVERT_FLEX_AXLES=1: Convert flexible axles, waiting for the connections after; with
    // KB_CONVERT_SAVE=<file>, the converted model is written there.
    if std::env::var_os("KB_CONVERT_FLEX_AXLES").is_some() {
        match crate::flex_axle_convert::convert(&mut view, &mut renderer, lib, &cache, &store) {
            Some(Ok(note)) => println!("convert: {note}"),
            Some(Err(e)) => println!("convert failed: {e}"),
            None => println!("convert: no LDCad flexible axles"),
        }
        while view.model.conn_busy() && !view.poll_conn() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        if let Some(out) = std::env::var_os("KB_CONVERT_SAVE") {
            let ed = &view.model.editor;
            let docs = ed.edited().iter().map(|&d| (d, &*ed.docs()[d as usize]));
            let written = kb_mesh::edit::write_docs(&view.model.loaded.scene, docs, std::path::Path::new(&out), false)?;
            println!("saved {}", written.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", "));
        }
    }
    // KB_CONVERT_PNEUMATICS=1: Convert pneumatics (after --apply-suggested, if given), then the
    // problems left that are not loose parts.
    if std::env::var_os("KB_CONVERT_PNEUMATICS").is_some() {
        match crate::pneumatic_convert::convert(&mut view, &mut renderer, lib, &cache, &store) {
            Ok(note) => println!("convert: {note}"),
            Err(e) => println!("convert failed: {e}"),
        }
        while view.model.conn_busy() && !view.poll_conn() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let names: Vec<String> = (0..view.model.conn.as_ref().map_or(0, |c| c.parts.len()) as u32)
            .map(|p| crate::short_label(lib, crate::m_scene_name(&view, p)))
            .collect();
        view.refresh_problems(&|p| names[p as usize].clone());
        println!("after convert: {} problems", view.model.problems.len());
        if let Some(mech) = &view.model.mech {
            for g in crate::report::floating_groups(mech) {
                let mut n: Vec<&str> = g.iter().map(|&p| names[p as usize].as_str()).collect();
                n.sort_unstable();
                n.dedup();
                println!("  floating {}: {}", g.len(), n.join(", "));
            }
        }
        for p in view.model.problems.iter().filter(|p| !p.title.starts_with("Loose")) {
            println!("  {}: {}", p.title, p.detail);
        }
    }
    // KB_PROPOSE=a,b (ids or instance numbers; `mesh0`: the parts of the first gear mesh;
    // `turn0`: those of the first turning joint): what Connect to… would propose between them.
    if let Some(spec) = std::env::var_os("KB_PROPOSE")
        && let Some(conn) = &view.model.conn
    {
        let spec = spec.to_string_lossy().to_string();
        let ids = crate::overrides::ids(&view.model.loaded.scene);
        let part = |s: &str| -> Option<u32> {
            let inst = s.parse::<usize>().ok().or_else(|| {
                let origin = ids.get(s)?;
                view.model.loaded.scene.instances.iter().position(|i| i.origin == *origin)
            })?;
            conn.part_of.get(inst).copied().flatten()
        };
        let pair = if spec == "mesh0" {
            conn.graph.meshes.first().map(|m| (m.a.0, m.b.0))
        } else if spec == "turn0" {
            conn.graph.joints.iter().find(|j| matches!(j.kind, kb_connect::JointKind::Revolute { .. })).map(|j| {
                println!("joint {}-{} was inferred as {:?}", j.a, j.b, j.kind);
                (j.a, j.b)
            })
        } else {
            spec.split_once(',').and_then(|(a, b)| Some((part(a)?, part(b)?)))
        };
        match pair.and_then(|(p, q)| Some((p, q, crate::connect_to::propose(conn, p, q)?))) {
            Some((p, q, (prop, basis, why))) => println!("propose {p}-{q}: {prop:?} ({basis:?}): {why}"),
            None => println!("propose {spec}: no such parts"),
        }
    }
    // --write-connections out.ldr: the overrides written back by the editor's writer (ids added
    // where needed) into a copy, which is read again: the lines must come back the same.
    if let Some(copy) = &args.write_connections {
        let mut ov = view.model.connections();
        // KB_JOIN_ALL: with every join the placement check offers too (as Join all does).
        if std::env::var_os("KB_JOIN_ALL").is_some()
            && let Some(conn) = &view.model.conn
        {
            let names = crate::placement::part_names(&view.model.loaded.scene, conn, lib);
            let c = crate::placement::check(&view.model.loaded.scene, conn, &|g| names[g as usize].clone());
            println!("joining {} near misses", c.joins.len());
            ov = c.joins.iter().fold(ov, |o, j| crate::connect_to::with_proposal(&o, j.fix.a, j.fix.b, j.fix.change));
        }
        let lines_of = |c: &crate::conn_view::ConnView, scene: &kb_mesh::Scene| {
            let refs = crate::overrides::PartRefs { scene, part_of: &c.part_of, parts: &c.parts };
            crate::overrides::connection_lines(&refs, &c.inst_of, &c.overrides).0
        };
        view.set_connections(&mut renderer, lib, &cache, &store, &ov)?;
        while view.model.conn_busy() && !view.poll_conn() {
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        let before = lines_of(view.model.conn.as_ref().ok_or("no connectivity")?, &view.model.loaded.scene);
        for f in view.model.save_edits(copy, false, lib.update().as_deref())? {
            println!("wrote {}", f.display());
        }
        let again = load_scene(lib, &store, copy)?;
        let conn = build_connectivity(lib, &cache, &store, &again.scene);
        let after = lines_of(&conn, &again.scene);
        for l in &after {
            println!("  0 !KINEBRICK {l}");
        }
        println!(
            "round trip: {} lines, {}; {} warnings",
            after.len(),
            if before == after { "the same" } else { "DIFFERENT" },
            conn.override_warnings.len()
        );
    }
    let explicit_body = args.drive.as_deref().and_then(|s| s.parse::<usize>().ok()).and_then(|i| view.model.body_of_instance(i));
    // A drive ran: its steps left the islands' states (a zero step would clear a bind).
    let mut drove = false;
    // `--drive play`: plays the model for `--sim-time` as the app does (the timeline's motors,
    // gravity, contacts, cams once found), in 240 Hz steps.
    if args.drive.as_deref() == Some("play") {
        view.model.playing = true;
        let steps = (args.sim_time * 240.0).round() as usize;
        // KB_TRACE=<csv>: each body's turn about Z (degrees) every 1/40 s, to compare with MuJoCo.
        let mut trace = std::env::var_os("KB_TRACE").map(|p| (std::path::PathBuf::from(p), String::new()));
        // KB_MOTOR_TRACE: each motor's output turn (degrees), speed (rpm) and island state every 0.1 s.
        let motor_trace = std::env::var_os("KB_MOTOR_TRACE").is_some();
        let q_every = q_report_every();
        let q_log = q_every.is_some();
        let mut q0: Option<Vec<f64>> = None;
        // KB_STEP_TIMING: the steps' wall time and each stage's own time, as the play worker logs it.
        let step_timing = std::env::var_os("KB_STEP_TIMING").is_some().then(std::time::Instant::now);
        for i in 0..steps {
            if step_timing.is_some() && i == 1 {
                kb_mech::timing::enable();
            }
            view.model.step(1.0 / 240.0);
            if q_log && let Some(m) = &view.model.mech {
                let q0 = q0.get_or_insert_with(|| m.q.clone());
                if q_every.is_some_and(|n| (i + 1) % n == 0) {
                    let moved: Vec<String> = (0..m.q.len().min(q0.len()))
                        .filter(|&c| (m.q[c] - q0[c]).abs().to_degrees() > 5.0)
                        .map(|c| format!("q{c}(b{})={:+.0}", m.coord_body[c], (m.q[c] - q0[c]).to_degrees()))
                        .collect();
                    println!("t {:.1} s: {}", m.t, moved.join(" "));
                }
            }
            if motor_trace
                && (i + 1) % 24 == 0
                && let Some(m) = &view.model.mech
            {
                let cols: Vec<String> = m
                    .motors
                    .iter()
                    .map(|mo| {
                        let b = mo.output as usize;
                        let st = m.island_of.get(b).and_then(|&k| m.islands.get(k)).map_or("-".to_string(), |s| format!("{:?}", s.state));
                        match m.bodies[b].coord {
                            Some(c) => format!("{:9.1}° {:7.1} rpm {st}", m.q[c].to_degrees(), m.qd[c] * 60.0 / std::f64::consts::TAU),
                            None => format!("no coord {st}"),
                        }
                    })
                    .collect();
                let lims: Vec<String> = (0..m.limits.len()).map(|li| format!("{:.2}", m.limit_value(li))).collect();
                println!("motors {:.2} s: {} | limits {}", (i + 1) as f64 / 240.0, cols.join(" | "), lims.join(" "));
            }
            if let Some((_, text)) = &mut trace
                && (i + 1) % 6 == 0
                && let Some(m) = &view.model.mech
            {
                let angles: Vec<String> =
                    m.poses.iter().map(|p| format!("{:.3}", p.matrix3.x_axis.y.atan2(p.matrix3.x_axis.x).to_degrees())).collect();
                let _ = std::fmt::Write::write_fmt(text, format_args!("{:.4},{}\n", (i + 1) as f64 / 240.0, angles.join(",")));
            }
            // The cams arrive from their worker: wait for them before the first step.
            if i == 0 {
                while view.model.cams_job.is_some() {
                    std::thread::sleep(std::time::Duration::from_millis(10));
                    view.model.ensure_cams();
                }
            }
        }
        if let Some(at) = step_timing {
            kb_mech::timing::disable();
            let t = kb_mech::timing::take();
            let stages: Vec<String> = kb_mech::timing::Stage::ALL
                .iter()
                .map(|&(s, name)| (name, t.stage(s)))
                .filter(|(_, st)| st.own_ms >= 1.0)
                .map(|(name, st)| format!("{name} {:.0} ms/{}", st.own_ms, st.calls))
                .collect();
            println!(
                "step timing: {steps} steps in {:.0} ms; {} · largest island {}",
                at.elapsed().as_secs_f64() * 1e3,
                stages.join(", "),
                t.largest_island
            );
        }
        // KB_Q_REPORT also lists what holds a driven part back (the app's "held back" banner).
        if q_log && let (Some(m), Some(conn)) = (&view.model.mech, &view.model.conn) {
            // Each part by its file and where it is built (its line's origin), to find it by.
            let pname = |part: u32| {
                let inst = &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize];
                let o = inst.xform.translation;
                let at = format!("({:.0},{:.0},{:.0})", o.x, o.y, o.z);
                match &inst.mesh {
                    kb_mesh::MeshKey::Library(n) => format!("{}#{part}{at}", n.stem()),
                    _ => format!("#{part}{at}"),
                }
            };
            for s in view.model.stuck.stuck(m) {
                let holds: Vec<String> = s.holds.iter().take(6).map(|&(a, b)| format!("{} on {}", pname(a), pname(b))).collect();
                println!("held back: body {} by {}", s.body, holds.join("; "));
            }
        }
        view.model.playing = false;
        drove = true;
        if motor_trace && let Some(m) = &view.model.mech {
            for (li, l) in m.limits.iter().enumerate() {
                let v = m.limit_value(li);
                let at = if (v - l.lo).abs() < 1e-3 {
                    " AT LO"
                } else if (v - l.hi).abs() < 1e-3 {
                    " AT HI"
                } else {
                    ""
                };
                let parts: Vec<String> = view.model.conn.as_ref().map_or(Vec::new(), |c| {
                    c.graph
                        .cluster_of
                        .iter()
                        .enumerate()
                        .filter(|&(_, &b)| b == l.body)
                        .map(|(p, _)| match &view.model.loaded.scene.instances[c.inst_of[p] as usize].mesh {
                            kb_mesh::MeshKey::Library(n) => format!("{}#{}", n.stem(), c.inst_of[p]),
                            _ => format!("doc#{}", c.inst_of[p]),
                        })
                        .collect()
                });
                println!(
                    "limit {li}: {:?} body {} [{:.3}, {:.3}] now {v:.3}{at} {:?} {}",
                    l.on,
                    l.body,
                    l.lo,
                    l.hi,
                    l.source,
                    parts.join(" ")
                );
                let b = &m.bodies[l.body as usize];
                println!(
                    "   parent {:?} coord {:?} slide_coord {:?} axis {:?} slide {:?}",
                    b.parent,
                    b.coord,
                    b.slide_coord,
                    b.axis.map(|a| (a.point, a.dir)),
                    b.slide
                );
                for (ci, c) in m.couplings.iter().enumerate().filter(|(_, c)| c.a == l.body || c.b == l.body) {
                    println!("   coupling {ci}: {} -> {} ratio {:.3} worm {} carrier {:?}", c.a, c.b, c.ratio, c.worm, c.carrier);
                }
                if let kb_mech::LimitOn::Closure(ci) = l.on {
                    let c = &m.closures[ci];
                    println!("   closure {ci}: {:?} a {} b {} line {:?}", c.kind, c.a, c.b, (c.line.point, c.line.dir));
                }
            }
        }
        if let Some((path, text)) = trace {
            std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
        }
        // KB_MJCF=<dir>: the mechanism as a MuJoCo model beside it (KB_MJCF_CELL: shape grid, LDU).
        if let Some(dir) = std::env::var_os("KB_MJCF") {
            let cell = std::env::var("KB_MJCF_CELL").ok().and_then(|c| c.parse().ok()).unwrap_or(3.0);
            println!("{}", kb_sim::mjcf::export(&view.model, std::path::Path::new(&dir), cell, args.sim_time)?);
        }
        // KB_TUBE_REPORT: how deep each hose or tube runs into parts, as laid out and kept out.
        if std::env::var_os("KB_TUBE_REPORT").is_some() {
            if view.model.flex.is_none() {
                view.model.flex = store.flex().cloned().map(std::sync::Arc::new);
            }
            if view.model.check_now().is_none() {
                println!("tubes: no collision world");
            }
            for mut c in kb_sim::flex_follow::find_curves(&view.model) {
                if let Some((before, after)) = c.depth_in_parts(&view.model) {
                    println!("tube member {}: {before:.1} LDU into parts as laid out, {after:.1} kept out", c.member);
                }
            }
        }
        // The air at the end: each thing holding it, its pressure above the open air.
        if let Some(net) = view.model.mech.as_deref().and_then(|m| m.air.as_ref()) {
            let parts: Vec<String> = net.nodes.iter().map(|n| format!("{} {:.3}", n.what, n.pressure - 1.0)).collect();
            println!("air after {} s (bar): {}", args.sim_time, parts.join(", "));
        }
        // KB_POSE_REPORT: where each body ended up (its turn about each model axis, in degrees).
        if std::env::var_os("KB_POSE_REPORT").is_some()
            && let Some(m) = &view.model.mech
        {
            for (b, p) in m.poses.iter().enumerate() {
                let (x, y, z) = glam::DQuat::from_mat3(&p.matrix3).to_euler(glam::EulerRot::XYZ);
                println!("pose b{b}: turned ({:.1}, {:.1}, {:.1})°", x.to_degrees(), y.to_degrees(), z.to_degrees());
            }
        }
    }
    // KB_SLIDING_REPORT: each sliding mesh, its gears, overlap and state.
    if std::env::var_os("KB_SLIDING_REPORT").is_some()
        && let (Some(mech), Some(conn)) = (&view.model.mech, &view.model.conn)
    {
        let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
            kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
            _ => "doc".into(),
        };
        println!("sliding meshes: {}", mech.sliding.len());
        for (si, s) in mech.sliding.iter().enumerate() {
            let (overlap, near) = mech.sliding_overlap(si);
            println!(
                "  {si}: {}#{} ({}T, body {}) - {}#{} ({}T, body {}): overlap {overlap:.1}{} {} ratio {:+.3} slides {:?}",
                pname(s.a.0),
                s.a.0,
                s.gear_a.teeth,
                s.coupling.a,
                pname(s.b.0),
                s.b.0,
                s.gear_b.teeth,
                s.coupling.b,
                if near { "" } else { " (apart)" },
                if s.engaged { "engaged" } else { "free" },
                s.coupling.ratio,
                s.slides
            );
        }
    }
    if let Some(mech) = &mut view.model.mech {
        let trains: Vec<_> = mech.islands.iter().filter(|i| !i.couplings.is_empty()).collect();
        let locked = trains.iter().filter(|i| i.state == kb_mech::IslandState::Locked).count();
        let bound = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Bound).count();
        println!(
            "mechanism: {} bodies, {} moving, {} gear trains ({locked} locked), {bound} binding linkages, {} linkage loops",
            mech.bodies.len(),
            mech.coord_count(),
            trains.len(),
            mech.closures.len()
        );
        // KB_LOOP_REPORT: each binding linkage's loop joints, by the parts at each end, and how far
        // each stays open past its play (LDU).
        if std::env::var_os("KB_LOOP_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let first = |b: u32| {
                mech.bodies[b as usize].parts.first().map_or_else(String::new, |&p| {
                    let inst = conn.inst_of[p as usize] as usize;
                    let i = &view.model.loaded.scene.instances[inst];
                    let stem = match &i.mesh {
                        kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                        _ => "doc".into(),
                    };
                    format!("{stem} at {:?}", conn.line_of[p as usize])
                })
            };
            for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| i.state == kb_mech::IslandState::Bound) {
                println!("bound island {ii}: past play {:.3}", isl.loop_error);
                for &ci in &isl.closures {
                    let c = &mech.closures[ci];
                    let p = c.line.point;
                    println!(
                        "  loop joint {ci}: b{} [{}] – b{} [{}] at ({:.0}, {:.0}, {:.0}): open {:.3}, play {:.2}, strain {:.3}",
                        c.a,
                        first(c.a),
                        c.b,
                        first(c.b),
                        p.x,
                        p.y,
                        p.z,
                        mech.closure_gap(ci),
                        c.play,
                        mech.strain.get(ci).copied().unwrap_or(0.0)
                    );
                }
            }
            // Each driven group's state, and the limits it stops at, by each body's first part.
            for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| i.driven) {
                println!("driven island {ii} {:?}, conflict {:?}, {} at limits", isl.state, isl.conflict, isl.at_limit.len());
                for &li in &isl.at_limit {
                    let l = &mech.limits[li];
                    println!(
                        "  limit {li}: b{} [{}] {:?} value {:.3} in {:.3}..{:.3}",
                        l.body,
                        first(l.body),
                        l.on,
                        mech.limit_value(li),
                        l.lo,
                        l.hi
                    );
                }
            }
        }
        if std::env::var_os("KB_MECH_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let name = |part: u32| {
                let inst = conn.inst_of[part as usize] as usize;
                match &view.model.loaded.scene.instances[inst].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => "doc".into(),
                }
            };
            for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| i.state == kb_mech::IslandState::Locked).take(8) {
                println!("locked island {ii}: {} coords, conflict {:?}", isl.coords.len(), isl.conflict);
                for &ci in &isl.couplings {
                    let c = &mech.couplings[ci];
                    let m = &conn.graph.meshes[c.mesh];
                    let side = |b: u32| if mech.bodies[b as usize].coord.is_none() { "FIXED" } else { "moves" };
                    println!(
                        "  mesh {:?} {}({}) -> {}({}) ratio {:+.3} carrier {:?} [{} / {}]",
                        m.kind,
                        name(m.a.0),
                        c.a,
                        name(m.b.0),
                        c.b,
                        c.ratio,
                        c.carrier,
                        side(c.a),
                        side(c.b)
                    );
                    for (part, body) in [(m.a.0, c.a), (m.b.0, c.b)] {
                        if mech.bodies[body as usize].coord.is_none() {
                            // Breadth-first along rigid joints, 3 steps from the gear.
                            let mut frontier = vec![part];
                            let mut seen = vec![part];
                            for depth in 0..3 {
                                let mut next = Vec::new();
                                for &p in &frontier {
                                    for j in conn.graph.joints_of(p).filter(|j| j.kind == kb_connect::JointKind::Rigid) {
                                        let o = if j.a == p { j.b } else { j.a };
                                        if seen.contains(&o) {
                                            continue;
                                        }
                                        seen.push(o);
                                        next.push(o);
                                        let ct = &conn.graph.contacts[j.contacts[0] as usize];
                                        println!(
                                            "     depth {depth}: {} #{p} rigid with {} #{o} via {:?} (male {})",
                                            name(p),
                                            name(o),
                                            ct.kind,
                                            name(ct.male)
                                        );
                                    }
                                }
                                frontier = next;
                            }
                        }
                    }
                }
            }
        }
        if std::env::var_os("KB_SWING_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            let body = |b: u32| {
                let names: Vec<String> = mech.bodies[b as usize].parts.iter().take(4).map(|&p| format!("{}#{p}", pname(p))).collect();
                format!("#{b}[{}]", names.join(","))
            };
            for (ci, c) in mech.couplings.iter().enumerate().filter(|(_, c)| !c.carrier_exact) {
                let chain = |mut b: u32| {
                    let mut v = vec![format!("{b}{}", if mech.bodies[b as usize].assumed { "(assumed)" } else { "" })];
                    while let Some(p) = mech.bodies[b as usize].parent {
                        v.push(p.to_string());
                        b = p;
                    }
                    v.join(">")
                };
                let m = &conn.graph.meshes[c.mesh];
                println!(
                    "inexact carrier: coupling {ci} {:?} {}#{} - {}#{} carrier {:?} | a {} axis {:?} | b {} axis {:?} | gear axes {:?} {:?}",
                    m.kind,
                    pname(m.a.0),
                    m.a.0,
                    pname(m.b.0),
                    m.b.0,
                    c.carrier,
                    chain(c.a),
                    mech.bodies[c.a as usize].axis.map(|l| (l.point, l.dir)),
                    chain(c.b),
                    mech.bodies[c.b as usize].axis.map(|l| (l.point, l.dir)),
                    (c.a_line.point, c.a_line.dir),
                    (c.b_line.point, c.b_line.dir)
                );
            }
            println!("swing gears: {}", mech.swings.len());
            for (si, s) in mech.swings.iter().enumerate() {
                let p = s.pivot;
                println!(
                    "swing {si}: arm {} partners {:?} sun {} planet {} base #{} pivot ({:.1},{:.1},{:.1})/({:.2},{:.2},{:.2})",
                    body(s.arm),
                    s.partners,
                    body(s.sun),
                    body(s.planet),
                    s.base,
                    p.point.x,
                    p.point.y,
                    p.point.z,
                    p.dir.x,
                    p.dir.y,
                    p.dir.z
                );
                for (i, d) in [(0, -1i8), (1, 1)] {
                    match (&s.targets[i], s.clear[i]) {
                        (Some(t), _) => println!(
                            "  {}: drives {}#{} {} at {:+.2}° from the model ({:.2}° from the line to it), {:+.2} LDU off mesh as modelled, ratio {:+.3}{} (sun coordinate {:+})",
                            if d < 0 { "−" } else { "+" },
                            pname(t.gear.0),
                            t.gear.0,
                            body(t.body),
                            t.angle.to_degrees(),
                            t.line_angle.to_degrees(),
                            t.off_mesh,
                            t.coupling.ratio,
                            if t.mesh.is_some() { ", mesh handed over" } else { "" },
                            s.sun_sign(mech, d)
                        ),
                        (None, Some(a)) => println!("  {}: clear at {:+.2}°", if d < 0 { "−" } else { "+" }, a.to_degrees()),
                        (None, None) => {}
                    }
                }
            }
        }
        if let Some(spec) = &args.shift {
            for pair in spec.split(',') {
                let Some((ri, side)) = pair.split_once(':') else { continue };
                let want = match side.trim() {
                    "n" => kb_mech::ShiftState::Neutral,
                    s => kb_mech::ShiftState::Engaged(s.parse::<usize>().unwrap_or(0).min(1)),
                };
                match ri.trim().parse::<usize>().ok().filter(|&ri| ri < mech.shifts.len()) {
                    Some(ri) => {
                        let ok = mech.shift_to(ri, want);
                        println!("shift ring {ri} to {want:?}: {}", if ok { "done" } else { "did not get there" });
                    }
                    None => println!("shift: no driving ring {ri}"),
                }
            }
            mech.t = 0.0;
        }
        if args.drive.as_deref() == Some("motors") {
            let n = mech.run_motors();
            if args.reverse {
                mech.reverse_drivers();
            }
            if args.drive_anyway {
                mech.force = true;
                mech.rebuild_islands();
            }
            println!(
                "motors: {} found, {n} driven{}: {:?}",
                mech.motors.len(),
                if args.reverse { " backwards" } else { "" },
                mech.motors.iter().map(|m| (&m.model, m.output)).collect::<Vec<_>>()
            );
            // KB_OFF_DEAD_POINT: as the binding banner's "Move off the dead point".
            if std::env::var_os("KB_OFF_DEAD_POINT").is_some() {
                println!("off dead point: {:?}", mech.off_dead_point().map(|(b, dq)| (b, dq.to_degrees())));
            }
            step_logged(mech, args.sim_time);
            if std::env::var_os("KB_MESH_REPORT").is_some()
                && let Some(conn) = &view.model.conn
            {
                // Every gear coupling after stepping: its gears, bodies, island, state and speeds.
                let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => "doc".into(),
                };
                for (mi, m) in conn.graph.meshes.iter().enumerate() {
                    let body = |p: u32| conn.graph.cluster_of[p as usize];
                    println!(
                        "mesh {mi}: {:?} {}#{} (body {}) - {}#{} (body {}) ratio {:+.3}",
                        m.kind,
                        pname(m.a.0),
                        m.a.0,
                        body(m.a.0),
                        pname(m.b.0),
                        m.b.0,
                        body(m.b.0),
                        m.ratio
                    );
                }
                for c in &mech.closures {
                    let first = |b: u32| {
                        mech.bodies[b as usize].parts.iter().take(3).map(|&p| format!("{}#{p}", pname(p))).collect::<Vec<_>>().join(" ")
                    };
                    println!(
                        "closure {:?}: body {} [{}] - body {} [{}] at ({:.0},{:.0},{:.0})",
                        c.kind,
                        c.a,
                        first(c.a),
                        c.b,
                        first(c.b),
                        c.line.point.x,
                        c.line.point.y,
                        c.line.point.z
                    );
                }
                if let Some(b) = std::env::var("KB_BODY_REPORT").ok().and_then(|v| v.parse::<usize>().ok()) {
                    let mut x = Some(b as u32);
                    while let Some(y) = x {
                        let body = &mech.bodies[y as usize];
                        let names: Vec<String> = body.parts.iter().take(16).map(|&p| format!("{}#{p}", pname(p))).collect();
                        println!("body {y}: axis {:?} slide {:?} [{}]", body.axis.map(|a| (a.point, a.dir)), body.slide, names.join(" "));
                        x = body.parent;
                    }
                }
                if let Ok(stems) = std::env::var("KB_MESH_REPORT") {
                    for p in (0..conn.inst_of.len() as u32).filter(|&p| stems.split(',').any(|s| s == pname(p))) {
                        let b = conn.graph.cluster_of[p as usize];
                        let body = &mech.bodies[b as usize];
                        let names: Vec<String> = body.parts.iter().take(10).map(|&q| format!("{}#{q}", pname(q))).collect();
                        println!(
                            "part {}#{p}: body {b} parent {:?} coord {:?} {:.3} rad/s [{}]",
                            pname(p),
                            body.parent,
                            body.coord,
                            mech.angular_velocity(b).length(),
                            names.join(" ")
                        );
                    }
                }
                for (ci, c) in mech.couplings.iter().enumerate() {
                    let m = &conn.graph.meshes[c.mesh];
                    let island = mech.islands.iter().position(|i| i.couplings.contains(&ci));
                    let w = |b: u32| mech.angular_velocity(b).length();
                    println!(
                        "coupling {ci}: {:?} {}#{} (body {}, {:.3} rad/s) - {}#{} (body {}, {:.3} rad/s) ratio {:+.3} carrier {:?} island {island:?} {:?}",
                        m.kind,
                        pname(m.a.0),
                        m.a.0,
                        c.a,
                        w(c.a),
                        pname(m.b.0),
                        m.b.0,
                        c.b,
                        w(c.b),
                        c.ratio,
                        c.carrier,
                        island.map(|i| mech.islands[i].state)
                    );
                }
            }
            if std::env::var_os("KB_JOINT_CHECK").is_some()
                && let Some(conn) = &view.model.conn
            {
                // Every joint between bodies must still hold after stepping (loose parts float).
                let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => "doc".into(),
                };
                let apart = crate::report::joints_apart(mech, conn);
                for &(worst, a, b, kind) in apart.iter().take(20) {
                    let pa = mech.bodies[a as usize].parts.first().map_or(String::new(), |&p| format!("{}#{p}", pname(p)));
                    let pb = mech.bodies[b as usize].parts.first().map_or(String::new(), |&p| format!("{}#{p}", pname(p)));
                    println!("joint apart {worst:.2} LDU: body {a} [{pa}] - body {b} [{pb}] {kind:?}");
                }
                println!("joint check: {} joints apart", apart.len());
            }
            if std::env::var_os("KB_CONFLICT_REPORT").is_some()
                && let Some(conn) = &view.model.conn
            {
                let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => "doc".into(),
                };
                for ii in 0..mech.islands.len() {
                    let c = mech.conflicting_constraints(ii);
                    if c.is_empty() {
                        continue;
                    }
                    println!("conflict in island {ii}: {} constraints", c.len());
                    for o in c {
                        match o {
                            kb_mech::Origin::Coupling(ci) => {
                                let m = &conn.graph.meshes[mech.couplings[ci].mesh];
                                println!(
                                    "  gear mesh {}#{} - {}#{} ratio {:+.3} (bodies {} {})",
                                    pname(m.a.0),
                                    m.a.0,
                                    pname(m.b.0),
                                    m.b.0,
                                    m.ratio,
                                    mech.couplings[ci].a,
                                    mech.couplings[ci].b
                                );
                            }
                            kb_mech::Origin::Closure(ci) => {
                                let kb_mech::Closure { a, b, line: l, kind, .. } = mech.closures[ci];
                                let pa: Vec<String> = mech.bodies[a as usize].parts.iter().take(3).map(|&p| pname(p)).collect();
                                let pb: Vec<String> = mech.bodies[b as usize].parts.iter().take(3).map(|&p| pname(p)).collect();
                                println!(
                                    "  loop {kind:?} body {a}{pa:?} - body {b}{pb:?} at ({:.0},{:.0},{:.0}) dir ({:.2},{:.2},{:.2})",
                                    l.point.x, l.point.y, l.point.z, l.dir.x, l.dir.y, l.dir.z
                                );
                            }
                            kb_mech::Origin::Rack(ri) => {
                                let r = &conn.graph.racks[mech.racks[ri].mesh];
                                println!("  rack {}#{} on {}#{}", pname(r.gear.0), r.gear.0, pname(r.racks[0].0), r.racks[0].0);
                            }
                            kb_mech::Origin::Driver(b) => println!("  driver on body {b}"),
                            kb_mech::Origin::Swing(si) => {
                                let s = &mech.swings[si];
                                println!("  swing gear {si}: arm body {} planet body {} {:?}", s.arm, s.planet, s.state);
                            }
                            kb_mech::Origin::Sliding(si) => {
                                let s = &mech.sliding[si];
                                println!("  sliding mesh {si}: {}#{} - {}#{}", pname(s.a.0), s.a.0, pname(s.b.0), s.b.0);
                            }
                            kb_mech::Origin::Shift(ri) => {
                                let r = &mech.shifts[ri];
                                println!("  driving ring {}#{} {:?} on axle body {}", pname(r.part), r.part, r.state, r.axle);
                            }
                        }
                    }
                }
            }

            let moving = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Moving).count();
            let jammed = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Jammed).count();
            let bound = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Bound).count();
            let at_limit = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::AtLimit).count();
            let linkages = mech.islands.iter().filter(|i| i.state == kb_mech::IslandState::Moving && !i.closures.is_empty()).count();
            println!(
                "after {} s: {moving} islands turning ({linkages} with linkage loops), {jammed} jammed, {bound} binding, {at_limit} at a limit ({} limits)",
                args.sim_time,
                mech.limits.len()
            );
        }
        if std::env::var_os("KB_MECH_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            // Motors: where their outputs are and what is near them.
            for (pi, p) in conn.parts.iter().enumerate() {
                for f in &p.data.features {
                    let kb_partdata::FeatureR::Motor { model, outputs, .. } = f else { continue };
                    for o in outputs {
                        let w = p.xform.transform_point3(*o);
                        println!(
                            "motor {model} part #{pi} output at ({:.1}, {:.1}, {:.1}), joints: {}",
                            w.x,
                            w.y,
                            w.z,
                            conn.graph.joints_of(pi as u32).count()
                        );
                        let m3 = p.xform.matrix3;
                        println!("   motor axes: x {:?} y {:?} z {:?}", m3.x_axis, m3.y_axis, m3.z_axis);
                        for (qi, q) in conn.parts.iter().enumerate() {
                            let d = q.xform.translation.distance(p.xform.translation);
                            if d < 60.0 && qi != pi {
                                let inst = conn.inst_of[qi] as usize;
                                let name = match &view.model.loaded.scene.instances[inst].mesh {
                                    kb_mesh::MeshKey::Library(n) => n.to_string(),
                                    _ => "doc".into(),
                                };
                                let t = q.xform.translation;
                                println!(
                                    "   part {name} #{qi} at ({:.0}, {:.0}, {:.0}) d={d:.0} body {}",
                                    t.x, t.y, t.z, conn.graph.cluster_of[qi]
                                );
                            }
                        }
                        for (qi, q) in conn.parts.iter().enumerate() {
                            if qi == pi {
                                continue;
                            }
                            for c in &q.data.conns {
                                let a = q.xform.transform_point3(c.origin);
                                let d = (q.xform.matrix3 * c.axis).normalize();
                                let t = (w - a).dot(d);
                                let off = (w - a).reject_from(d).length();
                                if off < 3.0 && t > -25.0 && t < c.length() + 25.0 {
                                    let inst = conn.inst_of[qi] as usize;
                                    let name = match &view.model.loaded.scene.instances[inst].mesh {
                                        kb_mesh::MeshKey::Library(n) => n.to_string(),
                                        _ => "doc".into(),
                                    };
                                    println!(
                                        "   near: {name} #{qi} conn {} {:?} t={t:.1} off={off:.2} len={:.1}",
                                        c.id,
                                        c.gender(),
                                        c.length()
                                    );
                                }
                            }
                        }
                    }
                }
            }
        }
        if std::env::var_os("KB_ISLAND_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            for (ii, isl) in mech.islands.iter().enumerate().filter(|(_, i)| !i.closures.is_empty() || !i.couplings.is_empty()) {
                let bodies: Vec<String> = isl
                    .coords
                    .iter()
                    .map(|&k| {
                        let b = mech.coord_body[k];
                        let names: Vec<String> = mech.bodies[b as usize].parts.iter().take(4).map(|&p| pname(p)).collect();
                        format!("#{b}[{}]", names.join(","))
                    })
                    .collect();
                println!(
                    "island {ii}: {:?} dof {} driven {} vres {:.2e} loop err {:.3} | {} coords, {} meshes, {} loops | {}",
                    isl.state,
                    isl.free_dof,
                    isl.driven,
                    isl.velocity_residual,
                    isl.loop_error,
                    isl.coords.len(),
                    isl.couplings.len(),
                    isl.closures.len(),
                    bodies.join(" ")
                );
            }
        }
        if std::env::var_os("KB_GEAR_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let pname = |part: usize| match &view.model.loaded.scene.instances[conn.inst_of[part] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            let gears: Vec<(usize, glam::DVec3, glam::DVec3, f64, u32, kb_partdata::GearKind)> = conn
                .parts
                .iter()
                .enumerate()
                .flat_map(|(pi, p)| {
                    p.data.features.iter().filter_map(move |f| match f {
                        kb_partdata::FeatureR::Gear { center, axis, pitch_radius, teeth, kind, .. } => Some((
                            pi,
                            p.xform.transform_point3(*center),
                            (p.xform.matrix3 * *axis).normalize(),
                            *pitch_radius,
                            *teeth,
                            *kind,
                        )),
                        _ => None,
                    })
                })
                .collect();
            for i in 0..gears.len() {
                for k in i + 1..gears.len() {
                    let (a, b) = (&gears[i], &gears[k]);
                    let d = a.1.distance(b.1);
                    if d > a.3 + b.3 + 12.0 || conn.graph.cluster_of[a.0] == conn.graph.cluster_of[b.0] {
                        continue;
                    }
                    let dot = a.2.dot(b.2);
                    // closest distance between axis lines
                    let n = a.2.cross(b.2);
                    let axis_gap =
                        if n.length() > 1e-6 { (b.1 - a.1).dot(n.normalize()).abs() } else { (b.1 - a.1).reject_from(a.2).length() };
                    let meshed = conn
                        .graph
                        .meshes
                        .iter()
                        .any(|m| (m.a.0 as usize, m.b.0 as usize) == (a.0, b.0) || (m.a.0 as usize, m.b.0 as usize) == (b.0, a.0));
                    println!(
                        "pair {}#{} {:?}{}T r{:.1} c({:.1},{:.1},{:.1}) ax({:.2},{:.2},{:.2}) <-> {}#{} {:?}{}T r{:.1} c({:.1},{:.1},{:.1}) ax({:.2},{:.2},{:.2}) | dot {:.3} centre dist {:.1} axis gap {:.2} meshed {}",
                        pname(a.0),
                        a.0,
                        a.5,
                        a.4,
                        a.3,
                        a.1.x,
                        a.1.y,
                        a.1.z,
                        a.2.x,
                        a.2.y,
                        a.2.z,
                        pname(b.0),
                        b.0,
                        b.5,
                        b.4,
                        b.3,
                        b.1.x,
                        b.1.y,
                        b.1.z,
                        b.2.x,
                        b.2.y,
                        b.2.z,
                        dot,
                        d,
                        axis_gap,
                        meshed
                    );
                }
            }
        }
        if let Some(spec) = std::env::var_os("KB_LINE_REPORT")
            && let Some(conn) = &view.model.conn
        {
            // "axis,a,b": parts on the line parallel to `axis` (x|y|z) through the other two coords.
            let spec = spec.to_string_lossy().to_string();
            let (axis, rest) = spec.split_once(',').unwrap_or(("x", &spec));
            let v: Vec<f64> = rest.split(',').filter_map(|x| x.parse().ok()).collect();
            let (ia, ib, along) = match axis {
                "y" => (0, 2, 1),
                "z" => (0, 1, 2),
                _ => (1, 2, 0),
            };
            let mut rows: Vec<(f64, String)> = Vec::new();
            for (pi, p) in conn.parts.iter().enumerate() {
                let t = p.xform.translation;
                if (t[ia] - v[0]).abs() < 3.0 && (t[ib] - v[1]).abs() < 3.0 {
                    let name = match &view.model.loaded.scene.instances[conn.inst_of[pi] as usize].mesh {
                        kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                        _ => "doc".into(),
                    };
                    let body = conn.graph.cluster_of[pi];
                    let joints: Vec<String> = conn
                        .graph
                        .joints_of(pi as u32)
                        .map(|j| {
                            let o = if j.a == pi as u32 { j.b } else { j.a };
                            let on = match &view.model.loaded.scene.instances[conn.inst_of[o as usize] as usize].mesh {
                                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                                _ => "doc".into(),
                            };
                            let k = match j.kind {
                                kb_connect::JointKind::Rigid => "R",
                                _ => "rev",
                            };
                            format!("{k}:{on}#{o}")
                        })
                        .collect();
                    let island = mech.bodies[body as usize].coord.map(|k| mech.island_of[k]);
                    rows.push((
                        t[along],
                        format!("{axis}={:7.1} {name}#{pi} body {body} island {:?} | {}", t[along], island, joints.join(" ")),
                    ));
                }
            }
            rows.sort_by(|a, b| a.0.total_cmp(&b.0));
            for (_, r) in rows {
                println!("line {r}");
            }
        }
        if let Some(spec) = std::env::var_os("KB_PART_REPORT")
            && let Some(conn) = &view.model.conn
        {
            // Joints of the given graph parts, and the composition of their bodies.
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            // Part indices, or `@name` for every instance of a part.
            let wanted: Vec<u32> = spec
                .to_string_lossy()
                .split(',')
                .flat_map(|x| match x.strip_prefix('@') {
                    Some(name) => (0..conn.parts.len() as u32).filter(|&p| pname(p) == name).collect(),
                    None => x.parse::<u32>().ok().into_iter().collect::<Vec<_>>(),
                })
                .collect();
            for part in wanted {
                let body = conn.graph.cluster_of[part as usize];
                let t = conn.parts[part as usize].xform.translation;
                let members: Vec<String> = mech.bodies[body as usize].parts.iter().map(|&p| format!("{}#{p}", pname(p))).collect();
                println!(
                    "part {}#{part} (instance {}) at ({:.0},{:.0},{:.0}) body {body} parent {:?} axis {:?}",
                    pname(part),
                    conn.inst_of[part as usize],
                    t.x,
                    t.y,
                    t.z,
                    mech.bodies[body as usize].parent,
                    mech.bodies[body as usize].axis.map(|a| (a.point, a.dir))
                );
                println!("   body members: {}", members.join(" "));
                let x = &conn.parts[part as usize].xform;
                println!("   xform {:?} {:?} {:?} t {:?}", x.matrix3.x_axis, x.matrix3.y_axis, x.matrix3.z_axis, x.translation);
                for c in &conn.parts[part as usize].data.conns {
                    let (o, d) = (x.transform_point3(c.origin), (x.matrix3 * c.axis).normalize());
                    println!(
                        "   conn {} at ({:.2},{:.2},{:.2}) dir ({:.2},{:.2},{:.2}) len {:.1}{}",
                        c.id,
                        o.x,
                        o.y,
                        o.z,
                        d.x,
                        d.y,
                        d.z,
                        c.length(),
                        c.group.as_ref().map_or(String::new(), |g| format!(" group {g}"))
                    );
                }
                for c in conn.graph.contacts.iter().filter(|c| c.male == part || c.female == part) {
                    println!(
                        "   contact {}#{} in {}#{}: {:?} overlap {:.2} at ({:.3},{:.3},{:.3}) male {:?} female {:?}",
                        pname(c.male),
                        c.male,
                        pname(c.female),
                        c.female,
                        c.kind,
                        c.overlap,
                        c.point.x,
                        c.point.y,
                        c.point.z,
                        c.male_range,
                        c.female_range
                    );
                }
                for j in conn.graph.joints_of(part) {
                    let o = if j.a == part { j.b } else { j.a };
                    let ot = conn.parts[o as usize].xform.translation;
                    let k = match j.kind {
                        kb_connect::JointKind::Rigid => "rigid".to_string(),
                        kb_connect::JointKind::Prismatic { axis } => format!(
                            "slide at ({:.0},{:.0},{:.0}) dir ({:.2},{:.2},{:.2})",
                            axis.point.x, axis.point.y, axis.point.z, axis.dir.x, axis.dir.y, axis.dir.z
                        ),
                        kb_connect::JointKind::Revolute { axis, .. } => format!(
                            "rev at ({:.0},{:.0},{:.0}) dir ({:.2},{:.2},{:.2})",
                            axis.point.x, axis.point.y, axis.point.z, axis.dir.x, axis.dir.y, axis.dir.z
                        ),
                    };
                    println!(
                        "   {k} with {}#{o} at ({:.0},{:.0},{:.0}) body {}",
                        pname(o),
                        ot.x,
                        ot.y,
                        ot.z,
                        conn.graph.cluster_of[o as usize]
                    );
                }
            }
        }
        if let Some(spec) = std::env::var_os("KB_SWEEP_REPORT")
            && let Some(d) = mech.drivers.first().copied()
        {
            // Range of the given bodies' joint coordinates over one driver turn (degrees or LDU).
            let bodies: Vec<usize> = spec.to_string_lossy().split(',').filter_map(|x| x.parse().ok()).collect();
            let mut m = mech.clone();
            m.reset();
            let dt = std::f64::consts::TAU / 360.0 / d.speed.abs().max(1e-9);
            let coords: Vec<Option<usize>> = bodies.iter().map(|&b| m.bodies[b].coord).collect();
            let q0: Vec<f64> = coords.iter().map(|k| k.map_or(0.0, |k| m.q[k])).collect();
            let mut range = vec![(f64::MAX, f64::MIN, 0usize, 0usize); bodies.len()];
            let turns: usize = std::env::var("KB_SWEEP_TURNS").ok().and_then(|t| t.parse().ok()).unwrap_or(1);
            for step in 1..=360 * turns {
                m.step(dt);
                for (i, k) in coords.iter().enumerate() {
                    let Some(k) = *k else { continue };
                    let v = m.q[k] - q0[i];
                    let r = &mut range[i];
                    if v < r.0 {
                        (r.0, r.2) = (v, step);
                    }
                    if v > r.1 {
                        (r.1, r.3) = (v, step);
                    }
                }
            }
            for (i, &b) in bodies.iter().enumerate() {
                let (lo, hi, at_lo, at_hi) = range[i];
                let s = if m.bodies[b].slide.is_some() { 1.0 } else { 180.0 / std::f64::consts::PI };
                println!("sweep body {b}: {:.1} at {at_lo}° .. {:.1} at {at_hi}° from rest", lo * s, hi * s);
            }
        }
        if let Some(spec) = std::env::var_os("KB_BODY_REPORT")
            && let Some(conn) = &view.model.conn
        {
            // Bodies: their parts, tree joint, relations and loop joints.
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            let line = |l: &kb_connect::Line3| {
                format!("({:.0},{:.0},{:.0})/({:.2},{:.2},{:.2})", l.point.x, l.point.y, l.point.z, l.dir.x, l.dir.y, l.dir.z)
            };
            for b in spec.to_string_lossy().split(',').filter_map(|x| x.parse::<u32>().ok()) {
                let body = &mech.bodies[b as usize];
                let parts: Vec<String> = body
                    .parts
                    .iter()
                    .take(8)
                    .map(|&p| {
                        let t = conn.parts[p as usize].xform.translation;
                        format!("{}#{p}({:.0},{:.0},{:.0})", pname(p), t.x, t.y, t.z)
                    })
                    .collect();
                println!(
                    "body {b}: parent {:?} coord {:?} axis {:?} slide {:?} | {}",
                    body.parent,
                    body.coord,
                    body.axis.map(|a| line(&a)),
                    body.slide,
                    parts.join(" ")
                );
                for (x, y, k) in conn.graph.relations.iter().filter(|r| r.0 == b || r.1 == b) {
                    println!("   relation {x}-{y}: {k:?}");
                }
                for (ci, c) in mech.closures.iter().enumerate().filter(|(_, c)| c.a == b || c.b == b) {
                    println!("   loop {ci} {}-{} {:?} at {}", c.a, c.b, c.kind, line(&c.line));
                    for row in mech.closure_coefs(ci) {
                        let r: Vec<(u32, f64)> = row.iter().map(|&(k, v)| (mech.coord_body[k], (v * 1e4).round() / 1e4)).collect();
                        println!("      row {r:?}");
                    }
                }
            }
        }
        if std::env::var_os("KB_FLOAT_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            // Bodies attached to nothing: they stay where they are while the model moves.
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            for (b, body) in mech.bodies.iter().enumerate() {
                if body.parent.is_none() && b as u32 != mech.ground {
                    let parts: Vec<String> = body
                        .parts
                        .iter()
                        .take(6)
                        .map(|&p| {
                            let t = conn.parts[p as usize].xform.translation;
                            format!("{}#{p}({:.0},{:.0},{:.0})", pname(p), t.x, t.y, t.z)
                        })
                        .collect();
                    println!("floating body {b} ({} parts): {}", body.parts.len(), parts.join(" "));
                }
            }
        }
        if let Some(spec) = std::env::var_os("KB_ORIGIN_REPORT")
            && let Some(conn) = &view.model.conn
        {
            // File lines (doc, file, line) of every part in the bodies of the given parts.
            for part in spec.to_string_lossy().split(',').filter_map(|x| x.parse::<u32>().ok()) {
                let body = conn.graph.cluster_of[part as usize];
                let mut lines: Vec<(u32, u32, u32)> = mech.bodies[body as usize]
                    .parts
                    .iter()
                    .map(|&p| view.model.loaded.scene.instances[conn.inst_of[p as usize] as usize].origin)
                    .collect();
                lines.sort_unstable();
                lines.dedup();
                println!("origins of body {body} (part {part}): {lines:?}");
            }
        }
        if std::env::var_os("KB_IMPLIED_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            for (x, y, lines) in &conn.graph.implied {
                let (tx, ty) = (conn.parts[*x as usize].xform.translation, conn.parts[*y as usize].xform.translation);
                let ls: Vec<String> = lines
                    .iter()
                    .map(|l| format!("({:.0},{:.0},{:.0})/({:.1},{:.1},{:.1})", l.point.x, l.point.y, l.point.z, l.dir.x, l.dir.y, l.dir.z))
                    .collect();
                println!(
                    "implied {}#{x} ({:.0},{:.0},{:.0}) = {}#{y} ({:.0},{:.0},{:.0}) via {}",
                    pname(*x),
                    tx.x,
                    tx.y,
                    tx.z,
                    pname(*y),
                    ty.x,
                    ty.y,
                    ty.z,
                    ls.join(" ")
                );
            }
        }
        if let Some(spec) = std::env::var_os("KB_COUPLING_REPORT") {
            let bodies: Vec<u32> = spec.to_string_lossy().split(',').filter_map(|x| x.parse().ok()).collect();
            for (ci, c) in mech.couplings.iter().enumerate() {
                if bodies.contains(&c.a) || bodies.contains(&c.b) {
                    let chain = |mut b: u32| {
                        let mut v = vec![b];
                        while let Some(p) = mech.bodies[b as usize].parent {
                            v.push(p);
                            b = p;
                        }
                        v
                    };
                    println!(
                        "coupling {ci}: mesh {:?} {:?} a {} b {} ratio {:+.3} carrier {:?} | a chain {:?} b chain {:?} | coefs {:?}",
                        view.model.conn.as_ref().map(|cv| (cv.graph.meshes[c.mesh].a, cv.graph.meshes[c.mesh].b)),
                        view.model.conn.as_ref().map(|cv| cv.graph.meshes[c.mesh].kind),
                        c.a,
                        c.b,
                        c.ratio,
                        c.carrier,
                        chain(c.a),
                        chain(c.b),
                        mech.coupling_coefs(ci)
                            .iter()
                            .map(|&(k, v)| (mech.coord_body[k], (v * 1000.0).round() / 1000.0))
                            .collect::<Vec<_>>()
                    );
                }
            }
        }
        let target = match args.drive.as_deref() {
            Some("motors") => None,
            Some("auto") => mech.test_drive_body(),
            Some(_) => explicit_body,
            None => None,
        };
        if let Some(b) = target {
            let ok = mech.set_driver(b, args.rpm * std::f64::consts::TAU / 60.0);
            step_logged(mech, args.sim_time);
            drove = true;
            let isl = &mech.islands[mech.island_of[mech.bodies[b as usize].coord.unwrap_or(0)]];
            println!(
                "driving body #{b} ({ok}) at {} rpm for {} s: train {:?}, {} meshes",
                args.rpm,
                args.sim_time,
                isl.state,
                isl.couplings.len()
            );
            for &k in &isl.coords {
                println!("  body #{} {:+.2} rpm", mech.coord_body[k], mech.qd[k] * 60.0 / std::f64::consts::TAU);
            }
        }
        // KB_CHAIN_REPORT: each chain drive turned by its own wheel; the gaps at its joints at rest
        // and as it runs, and the links of its conveyor it does not move.
        if std::env::var_os("KB_CHAIN_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            // Each joint of each chain: link k's pin at rest on `pins[k]` and link k + 1's, now.
            let show = |mech: &kb_mech::Mechanism, when: &str| {
                for d in &mech.chains {
                    let c = &conn.graph.conveyors[d.conveyor];
                    let n = c.links.len();
                    let pin_at = |p: u32, at: glam::DVec3| {
                        let part = &conn.parts[p as usize];
                        let l = part.data.link.as_ref()?;
                        let local = [l.rear, l.front].into_iter().min_by(|a, b| {
                            part.xform.transform_point3(*a).distance(at).total_cmp(&part.xform.transform_point3(*b).distance(at))
                        })?;
                        let body = conn.graph.cluster_of[p as usize];
                        Some((mech.poses[body as usize] * part.xform).transform_point3(local))
                    };
                    let gaps: Vec<(usize, f64)> = (0..n)
                        .filter_map(|k| {
                            let (a, b) = (c.links[k], c.links[(k + 1) % n]);
                            Some((k, pin_at(a, c.pins[k])?.distance(pin_at(b, c.pins[k])?)))
                        })
                        .collect();
                    let open: Vec<String> = gaps.iter().filter(|g| g.1 > 0.5).map(|(k, g)| format!("{k}:{g:.2}")).collect();
                    println!(
                        "chain {} {when} (wheel #{}, s {:+.1}): {} joints, open > 0.5 LDU: {open:?}",
                        d.conveyor,
                        d.wheel,
                        d.s,
                        gaps.len()
                    );
                }
            };
            show(mech, "at rest");
            let stem = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                k => format!("{k:?}"),
            };
            for d in &mech.chains {
                let driven: Vec<u32> = d.bodies().collect();
                let links = &conn.graph.conveyors[d.conveyor].links;
                for (k, &p) in links.iter().enumerate() {
                    let b = conn.graph.cluster_of[p as usize];
                    let shared = links.iter().filter(|&&q| conn.graph.cluster_of[q as usize] == b).count();
                    if driven.contains(&b) && shared == 1 {
                        continue;
                    }
                    print!("  link {k}, {shared} links in its body: ");
                    let body = &mech.bodies[b as usize];
                    let parent = body
                        .parent
                        .map(|q| (q, mech.bodies[q as usize].parts.iter().map(|&x| format!("{x} {}", stem(x))).collect::<Vec<_>>()));
                    println!(
                        "  chain {} link part {p} ({}, inst {}): body #{b} [{}], parent {parent:?}",
                        d.conveyor,
                        stem(p),
                        conn.inst_of[p as usize],
                        body.parts.iter().map(|&x| format!("{x} {}", stem(x))).collect::<Vec<_>>().join(", ")
                    );
                }
            }
            let wheels: Vec<u32> = mech.chains.iter().map(|d| d.wheel).collect();
            for w in wheels {
                let mut m = mech.clone();
                m.drivers.clear();
                if !m.set_driver(w, std::f64::consts::TAU / 4.0) {
                    println!("chain wheel #{w}: cannot be driven");
                    continue;
                }
                for _ in 0..8 {
                    for _ in 0..120 {
                        m.step(1.0 / 240.0);
                    }
                    show(&m, &format!("t {:.1} s", m.t));
                }
            }
        }
        // KB_SHIFT_REPORT: each driving ring, its lever, offset and state, and how fast its axle
        // and clutch gears turn.
        if std::env::var_os("KB_SHIFT_REPORT").is_some()
            && let Some(conn) = &view.model.conn
        {
            let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "doc".into(),
            };
            for ri in 0..mech.shifts.len() {
                let r = &mech.shifts[ri];
                let rpm = |b: u32| mech.angular_velocity(b).dot(mech.poses[r.axle as usize].matrix3 * r.dir) * 60.0 / std::f64::consts::TAU;
                println!(
                    "driving ring {ri}: {}#{} {:?} at {:+.2} LDU, lever {:?}, axle body {} {:+.2} rpm",
                    pname(r.part),
                    r.part,
                    r.state,
                    mech.shift_offset(ri),
                    mech.shift_lever(ri),
                    r.axle,
                    rpm(r.axle)
                );
                for (k, s) in r.sides.iter().enumerate() {
                    if let Some(s) = s {
                        println!(
                            "  side {k}: {}#{} body {} gap {:.2} engage {} depth {}: {:+.2} rpm",
                            pname(s.part),
                            s.part,
                            s.gear,
                            s.gap,
                            s.engage,
                            s.depth,
                            rpm(s.gear)
                        );
                    }
                }
            }
        }
    }
    if (args.placement_check || args.snap_all.is_some())
        && let Some(conn) = &view.model.conn
    {
        let t = Instant::now();
        let names = crate::placement::part_names(&view.model.loaded.scene, conn, lib);
        let c = crate::placement::check(&view.model.loaded.scene, conn, &|g| names[g as usize].clone());
        println!(
            "placement check: {} near misses, {} proposals ({} with caution), {} unresolved, {} skipped by NOSNAP ({:.0} ms)",
            c.misses,
            c.proposals.len(),
            c.proposals.iter().filter(|p| p.caution).count(),
            c.unresolved,
            c.skipped,
            t.elapsed().as_secs_f64() * 1e3
        );
        for (i, p) in c.proposals.iter().enumerate().take(80) {
            let lines = crate::placement::edit_lines(&view.model.loaded.scene, &p.edits);
            println!("  {i}: {}{}", p.title, if p.caution { "  [caution]" } else { "" });
            println!("     {} [{}]", p.detail, lines.join(", "));
            for m in &p.misses {
                println!("     - {m}");
            }
            for w in &p.warnings {
                println!("     ! {w}");
            }
        }
        for j in &c.joins {
            println!("  join: {} [{}]", j.title, j.fix.label);
        }
        if std::env::var_os("KB_SNAP_REPORT").is_some() {
            let pc = kb_connect::placement_check(&conn.parts, &conn.graph);
            for &i in &pc.unresolved {
                let m = &pc.misses[i];
                println!(
                    "  unresolved: {}#{} in {}#{} offset ({:.2},{:.2},{:.2}) at ({:.0},{:.0},{:.0})",
                    names[m.male as usize],
                    m.male,
                    names[m.female as usize],
                    m.female,
                    m.offset.x,
                    m.offset.y,
                    m.offset.z,
                    m.point.x,
                    m.point.y,
                    m.point.z
                );
            }
            for p in &pc.proposals {
                for &i in &p.fixes {
                    let m = &pc.misses[i];
                    println!(
                        "  bodies {:?} miss: {}#{} in {}#{} offset ({:.2},{:.2},{:.2}) at ({:.0},{:.0},{:.0})",
                        p.clusters,
                        names[m.male as usize],
                        m.male,
                        names[m.female as usize],
                        m.female,
                        m.offset.x,
                        m.offset.y,
                        m.offset.z,
                        m.point.x,
                        m.point.y,
                        m.point.z
                    );
                }
            }
        }
        if let Some(out) = &args.snap_all {
            let mut pending = kb_mesh::edit::PendingEdits::default();
            let accepted: Vec<&crate::placement::Proposal> = c.proposals.iter().filter(|p| !p.caution).collect();
            pending.add(&crate::placement::accepted_edits(&view.model.loaded.scene, &accepted));
            let written = pending.save(&view.model.loaded.scene, out, false)?;
            println!(
                "snap all: accepted {} proposals, {} lines rewritten -> {}",
                accepted.len(),
                pending.lines.len(),
                written.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", ")
            );
        }
    }
    if args.interference {
        // Build the world (with one check at the current pose), then the mechanism's cycle (the
        // motors if nothing else is driven) in 1° driver steps, from rest.
        let t = Instant::now();
        let _ = view.model.check_now();
        println!("interference world: {} proxies built in {:.0} ms", view.model.interference_parts(), t.elapsed().as_secs_f64() * 1e3);
        let t = Instant::now();
        let sweep = view.model.sweep_now(360);
        let sweep_ms = t.elapsed().as_secs_f64() * 1e3;
        let t = Instant::now();
        let live = view.model.check_now().map_or(0, |h| h.len());
        let check_ms = t.elapsed().as_secs_f64() * 1e3;
        let parts = view.model.interference_parts();
        match (sweep, &view.model.conn) {
            (Some(sweep), Some(conn)) => {
                let pname = |part: u32| match &view.model.loaded.scene.instances[conn.inst_of[part as usize] as usize].mesh {
                    kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                    _ => "doc".into(),
                };
                let cover = if sweep.cycle { "full cycle" } else { "cycle not closed" };
                let hits = sweep.hits;
                println!(
                    "interference: {} colliding pairs in a {}-turn sweep ({cover}, {sweep_ms:.0} ms, {parts} proxies); one check at the end pose: {live} hits in {check_ms:.1} ms",
                    hits.len(),
                    sweep.turns
                );
                let clean = hits.iter().filter(|h| !h.close_at_rest).count();
                println!("  {clean} between parts apart in the model, {} between parts that already touch", hits.len() - clean);
                for h in hits.iter().take(30) {
                    let at = h.angle_deg.map_or_else(|| format!("t={:.2} s", h.t), |a| format!("{a:.0}°"));
                    let touch = if h.close_at_rest { " (already touching)" } else { "" };
                    println!("  {}#{} hits {}#{} at {at}{touch}", pname(h.a), h.a, pname(h.b), h.b);
                }
            }
            _ => println!("interference: no mechanism or meshes"),
        }
    }
    view.model.playing = !drove;
    view.sim_step(&mut renderer, 0.0);
    view.model.playing = false;
    if view.model.posed() {
        // Hoses, tubes, strings and bands bent for the pose, as Simulate draws them (hoses kept
        // out of the parts: the collision world built now, not on a worker).
        let _ = view.model.check_now();
        crate::curve_sim::follow(&mut view, &mut renderer, lib);
        crate::flex_spin_sim::follow(&mut view, &mut renderer);
    }
    let names: Vec<String> = view
        .model
        .conn
        .as_ref()
        .map(|c| {
            c.inst_of
                .iter()
                .map(|&i| match &view.model.loaded.scene.instances[i as usize].mesh {
                    kb_mesh::MeshKey::Library(n) => {
                        let d = lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default();
                        format!("{} ({})", n.stem(), d.split_whitespace().collect::<Vec<_>>().join(" "))
                    }
                    kb_mesh::MeshKey::Doc { doc, file } => {
                        let scene = &view.model.loaded.scene;
                        scene
                            .doc_file(*doc, *file)
                            .and_then(|(_, f)| f.name.as_ref())
                            .map_or_else(|| "embedded part".into(), |n| n.to_string())
                    }
                })
                .collect()
        })
        .unwrap_or_default();
    view.refresh_problems(&|p| names[p as usize].clone());
    for (i, p) in view.model.problems.iter().enumerate() {
        println!("problem {i} [{:?}] {}: {} ({} red, {} context)", p.severity, p.title, p.detail, p.culprits.len(), p.context.len());
    }
    view.focus = args.focus;
    if let Some(f) = args.focus {
        view.show_hit_pose(&mut renderer, f); // a collision problem: pose the mechanism at the hit
    }
    view.isolation = match args.isolate.as_deref() {
        Some("moving") => crate::view::Isolation::MovingOnly,
        Some("ghost") => crate::view::Isolation::MovingGhost,
        _ => crate::view::Isolation::All,
    };
    view.apply_view(&mut renderer);
    view.apply_overlays(
        &mut renderer,
        if view.model.posed() {
            crate::conn_view::OverlayOptions { clusters: args.overlay.clusters, settings: args.overlay.settings, ..Default::default() }
        } else {
            args.overlay
        },
    );
    if args.overlay.motion {
        let t = Instant::now();
        view.model.measure_motion_now();
        if let (Some(r), Some(mech)) = (&view.model.motion, &view.model.mech) {
            let spans: Vec<f64> =
                mech.bodies.iter().filter_map(|b| b.coord.filter(|_| b.parent.is_some())).map(|k| r.hi[k] - r.lo[k]).collect();
            let full = spans.iter().filter(|&&s| s >= std::f64::consts::TAU - 0.05).count();
            let swinging = spans.iter().filter(|&&s| s > 0.05).count() - full;
            println!(
                "range of motion: {swinging} coordinates swing or slide, {full} turn all the way round, {} driver turns ({}) in {:.0} ms",
                r.cover.turns,
                if r.cover.cycle { "full cycle" } else { "cycle not closed" },
                t.elapsed().as_secs_f64() * 1e3
            );
        }
        view.apply_motion(&mut renderer, true);
        for l in view.motion_labels.iter().take(60) {
            println!("  {} at ({:.0},{:.0},{:.0})", l.text, l.at.x, l.at.y, l.at.z);
        }
    }
    if let (Some(c), Ok(list)) = (&view.model.conn, std::env::var("KB_PART_NAMES")) {
        for p in list.split(',').filter_map(|v| v.parse::<usize>().ok()) {
            let inst = &view.model.loaded.scene.instances[c.inst_of[p] as usize];
            println!("part {p}: {:?} at {:.1?} body {}", inst.mesh, inst.xform.translation.to_array(), c.graph.cluster_of[p]);
        }
    }
    if let Some(c) = &view.model.conn {
        let s = c.graph.stats;
        for &(i, x) in &c.fitted {
            let old = view.model.loaded.scene.instances[i as usize].xform;
            println!(
                "fitted instance {i} ({:?}): moved {:.2} LDU",
                view.model.loaded.scene.instances[i as usize].mesh,
                (x.translation - old.translation).length()
            );
        }
        println!(
            "connectivity: {} contacts, {} joints, {} bodies, {} gear meshes, {} gears on racks in {:.0} ms",
            s.contacts,
            s.joints,
            s.clusters,
            s.meshes,
            c.graph.racks.len(),
            view.model.conn_ms
        );
    }
    if args.play_balls.is_some() {
        place_balls(&mut view, &mut renderer, lib, args, &cache, &store)?;
    }
    let load_ms = t0.elapsed().as_secs_f64() * 1e3;

    let (w, h) = args.size;
    let mut cam = OrbitCamera::default();
    let (c, r) = view.model.bounds();
    cam.frame(c, r);
    cam.distance *= args.zoom;
    if let Some((c, r)) = args.focus.and_then(|f| view.model.focus_bounds(f)) {
        cam.frame(c, r);
    }
    if let Some(t) = args.target {
        cam.target = glam::Vec3::from(t);
    }
    if let Some(d) = args.distance {
        cam.distance = d;
    }
    if let Some(y) = args.yaw {
        cam.yaw = y;
    }
    if let Some(p) = args.pitch {
        cam.pitch = p;
    }
    let tex = device.create_texture(&wgpu::TextureDescriptor {
        label: Some("screenshot"),
        size: wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        mip_level_count: 1,
        sample_count: 1,
        dimension: wgpu::TextureDimension::D2,
        format,
        usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
        view_formats: &[],
    });
    let row = (w * 4).div_ceil(256) * 256;
    let buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("screenshot readback"),
        size: u64::from(row * h),
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    if let Some(spec) = args.rendered {
        return rendered_shot(lib, args, &mut renderer, &device, &queue, &tex, (w, h), cam, out, spec);
    }
    let mut enc = device.create_command_encoder(&Default::default());
    renderer.render(&mut enc, &tex.create_view(&Default::default()), (w, h), Viewport { x: 0.0, y: 0.0, w: w as f32, h: h as f32 }, &cam);
    enc.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo { texture: &tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
        wgpu::TexelCopyBufferInfo {
            buffer: &buf,
            layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
        },
        wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
    );
    queue.submit([enc.finish()]);
    save_png(&device, &buf, row, (w, h), false, out)?;

    let s = renderer.stats();
    let missing = &view.model.loaded.scene.missing;
    if !missing.is_empty() {
        println!("missing (first 8): {:?}", &missing[..missing.len().min(8)]);
    }
    let b = &view.model.loaded.bundled;
    if *b != kb_ldraw::Bundled::default() {
        println!(
            "bundled: {} files loaded, from the library {:?}, kept as they differ {:?}, left out {:?}",
            b.loaded.len(),
            b.from_library,
            b.differ,
            b.left_out
        );
    }
    println!("parse + flatten: {:.0} ms; lod per instance H/N/L: {:?}", view.model.loaded.parse_ms, s.per_lod);
    println!(
        "{}: {} parts, {} unique meshes, {} missing; loaded + baked in {load_ms:.0} ms ({:?}); visible {}, draws {}, tris {}",
        out.display(),
        view.model.loaded.scene.instances.len(),
        view.unique_meshes(),
        view.model.loaded.scene.missing.len(),
        view.model.lod_times,
        s.visible,
        s.draw_calls,
        s.triangles
    );
    Ok(())
}

/// `--rendered PASSES[,FRAMES]`: the Rendered look. With frames, a turntable of numbered PNGs. Prints how long frames take.
#[allow(clippy::too_many_arguments)]
fn rendered_shot(
    lib: &Library,
    args: &Args,
    renderer: &mut Renderer,
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    tex: &wgpu::Texture,
    (w, h): (u32, u32),
    mut cam: OrbitCamera,
    out: &Path,
    (passes, frames): (u32, u32),
) -> Result<(), String> {
    renderer.set_world(crate::rendered::world_or_file(args.world.as_deref().unwrap_or(crate::rendered::WORLDS[0].0))?);
    renderer.set_finishes(crate::rendered::finishes(lib));
    if let Some(key) = args.key {
        renderer.look_options.key = key;
    }
    if let Some(sky) = args.sky {
        renderer.look_options.env_strength = sky;
    }
    let stem = out.with_extension("");
    let view = tex.create_view(&Default::default());
    let row = (w * 4).div_ceil(256) * 256;
    let start_yaw = cam.yaw;
    let mut gpu_ms = Vec::new();
    for frame in 0..frames.min(args.frames_max.unwrap_or(frames)) {
        cam.yaw = start_yaw + std::f32::consts::TAU * frame as f32 / frames as f32;
        let t0 = Instant::now();
        renderer.render_still(&view, (w, h), &cam, passes, !args.view_lod);
        device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).map_err(|e| e.to_string())?;
        gpu_ms.push(t0.elapsed().as_secs_f64() * 1e3);
        let buf = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("rendered readback"),
            size: u64::from(row * h),
            usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let mut enc = device.create_command_encoder(&Default::default());
        enc.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo { texture: tex, mip_level: 0, origin: wgpu::Origin3d::ZERO, aspect: wgpu::TextureAspect::All },
            wgpu::TexelCopyBufferInfo {
                buffer: &buf,
                layout: wgpu::TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(row), rows_per_image: Some(h) },
            },
            wgpu::Extent3d { width: w, height: h, depth_or_array_layers: 1 },
        );
        queue.submit([enc.finish()]);
        let name = if frames > 1 { std::path::PathBuf::from(format!("{}_{frame:04}.png", stem.display())) } else { out.to_path_buf() };
        save_png(device, &buf, row, (w, h), false, &name)?;
    }
    // The first frame carries pipeline and world map set-up.
    let settled = &gpu_ms[usize::from(gpu_ms.len() > 1)..];
    let (mean, worst) = (settled.iter().sum::<f64>() / settled.len() as f64, settled.iter().copied().fold(0.0, f64::max));
    println!(
        "rendered: {w}x{h}, {passes} passes, {} instances: first {:.0} ms, then {mean:.1} ms mean, {worst:.1} ms worst ({:.1} frames/s)",
        renderer.instance_count(),
        gpu_ms[0],
        1000.0 / mean
    );
    Ok(())
}

/// Waits for `buf` (rows of `row` bytes) to map and writes it as an RGBA PNG.
pub fn save_png(device: &wgpu::Device, buf: &wgpu::Buffer, row: u32, (w, h): (u32, u32), bgra: bool, out: &Path) -> Result<(), String> {
    buf.map_async(wgpu::MapMode::Read, .., |_| {});
    device.poll(wgpu::PollType::Wait { submission_index: None, timeout: None }).map_err(|e| e.to_string())?;
    let data = buf.get_mapped_range(..).map_err(|e| e.to_string())?;
    let mut pixels = Vec::with_capacity((w * h * 4) as usize);
    for y in 0..h {
        let start = (y * row) as usize;
        pixels.extend_from_slice(&data[start..start + (w * 4) as usize]);
    }
    if bgra {
        for px in pixels.as_chunks_mut::<4>().0 {
            px.swap(0, 2);
        }
    }
    let file = std::fs::File::create(out).map_err(|e| e.to_string())?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w, h);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().and_then(|mut wr| wr.write_image_data(&pixels)).map_err(|e| e.to_string())
}

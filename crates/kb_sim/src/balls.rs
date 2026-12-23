//! Balls in the app (P7a, S08): builds the `kb_physics` world from the loaded model and feeds it
//! the mechanism's poses each step; finds the ball setup (the model's `!KINEBRICK` lines, the sidecar,
//! or bin detection by the GBC standard).

use crate::conn_view::ConnView;
use kb_ldraw::{Library, Line, Meta, PartName};
use kb_mech::Mechanism;
use kb_mesh::{BakeSettings, Lod, MeshCache, MeshKey, Scene};
use kb_partdata::PartDataStore;
use kb_physics::{BallSetup, BallWorld, Bin, BodyMesh, Feeder, GbcStandard, HeightMap, SetupOrigin, Sidecar, SinkBin, Source, Zone};
use std::path::{Path, PathBuf};

/// The ball part used when the part data names none (Minifig Basketball, the common GBC ball).
pub const BALL_PART: &str = "43702.dat";
/// Its mass without part data (S08 §2: 1.5 g, to verify by weighing).
pub const BALL_MASS_G: f64 = 1.5;

/// How the balls of a run look, in turn: the part drawn, and its colour (Minifig Basketball with
/// Black Spokes in orange, Minifig Soccer Ball with Black Pentagons in white).
pub const BALL_LOOKS: [(&str, u32); 2] = [("43702p01.dat", 25), ("72824p01.dat", 15)];

/// A ball part's mesh moved and scaled to a sphere of radius `r` (LDU) around `c`.
pub fn fit_ball(mesh: &kb_mesh::PartMesh, c: glam::DVec3, r: f64) -> kb_mesh::PartMesh {
    let (lo, hi) = (glam::Vec3::from(mesh.bounds_min), glam::Vec3::from(mesh.bounds_max));
    let (from, half) = ((lo + hi) * 0.5, (hi - lo).max_element() * 0.5);
    let scale = if half > 0.0 { r as f32 / half } else { 1.0 };
    let to = c.as_vec3();
    let at = |p: [f32; 3]| ((glam::Vec3::from(p) - from) * scale + to).to_array();
    let mut m = mesh.clone();
    for v in m.vertices.iter_mut().chain(m.edges.iter_mut()) {
        v.pos = at(v.pos);
    }
    for v in &mut m.cond_edges {
        (v.pos, v.other, v.ctrl_a, v.ctrl_b) = (at(v.pos), at(v.other), at(v.ctrl_a), at(v.ctrl_b));
    }
    let r = r as f32;
    m.bounds_min = (to - glam::Vec3::splat(r)).to_array();
    m.bounds_max = (to + glam::Vec3::splat(r)).to_array();
    m.sphere = (to.to_array(), r);
    m
}

/// The ball part to drop and its mass (g): the basketball if it has data, else the first ball
/// part in the data.
pub fn ball_part(store: &PartDataStore) -> (PartName, f64) {
    let balls = store.balls();
    balls
        .iter()
        .find(|(n, _)| n.as_str().eq_ignore_ascii_case(BALL_PART))
        .or(balls.first())
        .map_or((PartName::new(BALL_PART), BALL_MASS_G), |(n, b)| (n.clone(), b.mass_g))
}

/// Each mechanism body's Low LOD triangles in model space (LDU), at rest.
pub fn body_meshes(lib: &Library, cache: &MeshCache, scene: &Scene, conn: &ConnView, mech: &Mechanism) -> Vec<BodyMesh> {
    let settings = BakeSettings { lod: Lod::Low, ..Default::default() };
    let mut out = vec![BodyMesh::default(); mech.bodies.len()];
    for (b, body) in mech.bodies.iter().enumerate() {
        let m = &mut out[b];
        for &p in &body.parts {
            let inst = &scene.instances[conn.inst_of[p as usize] as usize];
            let MeshKey::Library(name) = &inst.mesh else { continue };
            let Some(mesh) = cache.get(lib, name, &settings) else { continue };
            let base = m.vertices.len() as u32;
            m.vertices
                .extend(mesh.vertices.iter().map(|v| inst.xform.transform_point3(glam::DVec3::from(v.pos.map(f64::from))).to_array()));
            m.indices.extend(mesh.indices.as_chunks::<3>().0.iter().map(|t| t.map(|i| base + i)));
        }
    }
    out
}

/// A ball part's radius (LDU), from its mesh bounds.
pub fn ball_radius(lib: &Library, cache: &MeshCache, part: &PartName) -> f64 {
    cache
        .get(lib, part, &BakeSettings::default())
        .map_or(17.74, |m| f64::from(m.bounds_max[0] - m.bounds_min[0]).max(f64::from(m.bounds_max[1] - m.bounds_min[1])) * 0.5)
}

/// The world for a loaded model, with the model's ball part.
pub fn world(lib: &Library, cache: &MeshCache, store: &PartDataStore, meshes: &[BodyMesh], mech: &Mechanism) -> BallWorld {
    let (part, mass) = ball_part(store);
    BallWorld::new(meshes, mech.ground as usize, ball_radius(lib, cache, &part), mass)
}

/// Three numbers separated by commas (`at=0,-24,40`).
fn three(s: &str) -> Option<[f64; 3]> {
    let v: Vec<f64> = s.split(',').map(|x| x.trim().parse().ok()).collect::<Option<_>>()?;
    v.try_into().ok()
}

/// `key=value` arguments of a `!KINEBRICK` command.
fn args(words: &[&str]) -> std::collections::HashMap<String, String> {
    words.iter().filter_map(|w| w.split_once('=')).map(|(k, v)| (k.to_ascii_lowercase(), v.trim_matches('"').to_string())).collect()
}

/// The setup in the model's own lines (the main file of the opened document):
/// `0 !KINEBRICK BALLSOURCE at=X,Y,Z [batch=N] [every=S] [count=N] [spread=LDU]` (`batch` balls at
/// once, default 1, every `S` seconds, default 1; `rate=` balls a second, the older spelling, is
/// still read) and
/// `0 !KINEBRICK BALLSINK at=X,Y,Z size=W,H,D [fit=off] [bin=standard|FILE]`, model LDU (`x= y=
/// z=`, the first spelling, still read). `bin=` shows the sink as a bin (it comes last: a file's
/// name may have spaces). Returns the setup (if it has any line) and a message for each line that could not be read.
pub fn model_setup(scene: &Scene) -> (Option<BallSetup>, Vec<String>) {
    let mut setup = BallSetup { origin: SetupOrigin::Model, ..Default::default() };
    let mut warnings = Vec::new();
    let Some(file) = scene.docs.first().and_then(|d| d.main()) else { return (None, warnings) };
    for e in &file.lines {
        let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
        let (head, bin) = match text.split_once(" bin=") {
            Some((head, bin)) => (head, Some(bin.trim().trim_matches('"'))),
            None => (&text[..], None),
        };
        let words: Vec<&str> = head.split_whitespace().collect();
        let cmd = words.first().map(|w| w.to_ascii_uppercase());
        if !matches!(cmd.as_deref(), Some("BALLSOURCE" | "BALLSINK")) {
            continue;
        }
        let a = args(&words[1..]);
        let num = |k: &str| a.get(k).and_then(|v| v.parse::<f64>().ok());
        let Some(at) = a.get("at").and_then(|s| three(s)).or_else(|| Some([num("x")?, num("y")?, num("z")?])) else {
            warnings.push(format!("needs at=X,Y,Z: `{text}`"));
            continue;
        };
        if cmd.as_deref() == Some("BALLSOURCE") {
            let batch = num("batch").map(|c| c as usize);
            let rate = match num("every").filter(|&e| e > 0.0) {
                Some(every) => batch.unwrap_or(1).max(1) as f64 / every,
                None => num("rate").unwrap_or(1.0),
            };
            setup.sources.push(Source { at, spread: num("spread").unwrap_or(0.0), rate, count: num("count").map(|c| c as usize), batch });
        } else {
            match a.get("size").and_then(|s| three(s)) {
                Some(size) => {
                    setup.sinks.push(Zone::around(at, size));
                    if let Some(b) = bin.filter(|b| !b.is_empty()) {
                        let file = (!b.eq_ignore_ascii_case("standard")).then(|| b.to_string());
                        setup.bin = Some(SinkBin { file, fit: a.get("fit").is_none_or(|f| f != "off") });
                    }
                }
                None => warnings.push(format!("BALLSINK needs size=W,H,D: `{text}`")),
            }
        }
    }
    let any = !setup.sources.is_empty() || !setup.sinks.is_empty();
    (any.then_some(setup), warnings)
}

/// The model lines for `setup` (what [`model_setup`] reads, without `0 !KINEBRICK`): a choice made
/// in the builder for a model that has its own lines goes into them, as those come first.
pub fn setup_lines(setup: &BallSetup) -> Vec<String> {
    let n = |x: f64| {
        let r = (x * 100.0).round() / 100.0 + 0.0;
        if r.fract() == 0.0 { format!("{r:.0}") } else { format!("{r}") }
    };
    let xyz = |v: [f64; 3]| format!("{},{},{}", n(v[0]), n(v[1]), n(v[2]));
    let mut lines = Vec::new();
    for s in &setup.sources {
        let mut l = format!("BALLSOURCE at={}", xyz(s.at));
        if let Some(b) = s.batch {
            l.push_str(&format!(" batch={b}"));
        }
        let every = crate::ball_run::Feed::of(s).every;
        if (every - 1.0).abs() > 1e-9 {
            l.push_str(&format!(" every={}", n(every)));
        }
        if let Some(c) = s.count {
            l.push_str(&format!(" count={c}"));
        }
        if s.spread != 0.0 {
            l.push_str(&format!(" spread={}", n(s.spread)));
        }
        lines.push(l);
    }
    for (i, z) in setup.sinks.iter().enumerate() {
        let at = [0, 1, 2].map(|k| (z.lo[k] + z.hi[k]) * 0.5);
        let size = [0, 1, 2].map(|k| z.hi[k] - z.lo[k]);
        let mut l = format!("BALLSINK at={} size={}", xyz(at), xyz(size));
        if let Some(b) = setup.bin.as_ref().filter(|_| i == 0) {
            if !b.fit {
                l.push_str(" fit=off");
            }
            l.push_str(&format!(" bin={}", b.file.as_deref().unwrap_or("standard")));
        }
        lines.push(l);
    }
    lines
}

/// `bench/ball-setups.ron` in the source checkout, else `ball-setups.ron` in the settings folder
/// (or `KB_BALL_SETUPS`).
pub fn sidecar_path() -> Option<PathBuf> {
    if let Some(p) = std::env::var_os("KB_BALL_SETUPS") {
        return Some(p.into());
    }
    let user = crate::conn_view::user_data_dir()?;
    Some(if crate::conn_view::find_data_dir().as_ref() == Some(&user) {
        user.join("../bench/ball-setups.ron")
    } else {
        user.with_file_name("ball-setups.ron")
    })
}

/// The sidecar key for a model: its last three path components (`Author/Module/file.ldr`), which
/// stay the same when the folder above them moves.
pub fn sidecar_key(model: &Path) -> String {
    let parts: Vec<String> = model.components().rev().take(3).map(|c| c.as_os_str().to_string_lossy().into_owned()).collect();
    parts.into_iter().rev().collect::<Vec<_>>().join("/")
}

/// Saves `setup` for `model` in the sidecar (replacing any entry it had). Returns the file.
pub fn save_to_sidecar(model: &Path, setup: &BallSetup) -> Result<PathBuf, String> {
    let path = sidecar_path().ok_or("no data folder, so no ball-setups.ron")?;
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    }
    let mut side = Sidecar::load(&path)?;
    let key = sidecar_key(model);
    // Drop other keys that already match this model, so the new one is the one used.
    side.setups.retain(|k, _| Sidecar { setups: [(k.clone(), BallSetup::default())].into() }.find(model).is_none());
    side.setups.insert(key, BallSetup { origin: SetupOrigin::Sidecar, ..setup.clone() });
    let pretty = ron::ser::PrettyConfig::new().depth_limit(4);
    let body = ron::ser::to_string_pretty(&side, pretty).map_err(|e| e.to_string())?;
    let header = "// Ball setups for models that must not be edited (plan p7a-balls, decision B): written by the\n\
                  // app when you choose where to pour, or by hand. A key matches a model whose path ends with it.\n\
                  // A model's own `0 !KINEBRICK BALLSOURCE` / `BALLSINK` lines come first.\n";
    std::fs::write(&path, format!("{header}{body}\n")).map_err(|e| format!("{}: {e}", path.display()))?;
    Ok(path)
}

/// The GBC standard from `data/gbc_standard.ron` (built-in values if missing or unreadable).
pub fn standard() -> GbcStandard {
    crate::conn_view::find_data_dir().and_then(|d| GbcStandard::load(&d).ok()).unwrap_or_default()
}

/// What bin detection found.
#[derive(Debug, Clone)]
pub struct Detection {
    pub map: HeightMap,
    pub bins: Vec<Bin>,
    pub setup: Option<BallSetup>,
}

/// Which bodies move within 2 s of running the motors (a copy of the mechanism is run).
pub fn moving_bodies(mech: &Mechanism) -> Vec<bool> {
    let mut probe = mech.clone();
    let mut moved = vec![false; mech.bodies.len()];
    for k in 0..480 {
        probe.step(1.0 / 240.0);
        if k % 24 == 0 {
            for (m, p) in moved.iter_mut().zip(&probe.poses) {
                *m |= !p.abs_diff_eq(glam::DAffine3::IDENTITY, 1e-6);
            }
        }
    }
    moved
}

/// Bin detection by the GBC standard on everything that stays put (the frame, and parts not
/// joined to it, which stay where they are until P6).
pub fn detect(meshes: &[BodyMesh], moving: &[bool], std: &GbcStandard, ball_radius: f64) -> Detection {
    let mut frame = BodyMesh::default();
    for (m, _) in meshes.iter().zip(moving).filter(|(_, mv)| !**mv) {
        let base = frame.vertices.len() as u32;
        frame.vertices.extend(&m.vertices);
        frame.indices.extend(m.indices.iter().map(|t| t.map(|i| i + base)));
    }
    let map = HeightMap::new(&frame);
    let mut movers = BodyMesh::default();
    for (m, _) in meshes.iter().zip(moving).filter(|(_, mv)| **mv) {
        let base = movers.vertices.len() as u32;
        movers.vertices.extend(&m.vertices);
        movers.indices.extend(m.indices.iter().map(|t| t.map(|i| i + base)));
    }
    let busy = map.covered_by(&movers);
    let (mut hi_x, mut bottom) = (f64::MIN, f64::MIN);
    for p in meshes.iter().flat_map(|m| &m.vertices) {
        hi_x = hi_x.max(p[0]);
        bottom = bottom.max(p[1]);
    }
    let bins = kb_physics::bins::find_bins_in(&map, std, bottom, Some(&busy));
    let setup = kb_physics::standard_setup(&bins, std, hi_x, bottom, ball_radius);
    Detection { map, bins, setup }
}

/// The setup to run: the model's lines, else the sidecar's entry, else the detected one.
pub fn choose_setup(model: Option<BallSetup>, sidecar: Option<BallSetup>, detected: Option<BallSetup>) -> Option<BallSetup> {
    model.or(sidecar).or(detected)
}

/// Writes the height map as a PNG seen from above (front, −Z, at the bottom; left, −X, on the
/// left): grey by height, the bins outlined (the input green, other bins yellow), the sink blue,
/// the source red.
pub fn write_bin_map(d: &Detection, setup: Option<&BallSetup>, out: &Path) -> Result<(), String> {
    const PX: usize = 3;
    let m = &d.map;
    let (w, h) = (m.nx * PX, m.nz * PX);
    if w == 0 || h == 0 {
        return Err("the frame is empty".into());
    }
    let (lo, hi) = m.top.iter().filter(|t| !t.is_nan()).fold((f64::MAX, f64::MIN), |(a, b), &t| (a.min(t), b.max(t)));
    let mut px = vec![0u8; w * h * 4];
    for iz in 0..m.nz {
        for ix in 0..m.nx {
            let t = m.at(ix, iz);
            let g = if t.is_nan() { 0 } else { (40.0 + 215.0 * (t - lo) / (hi - lo).max(1.0)) as u8 };
            for dy in 0..PX {
                for dx in 0..PX {
                    let (x, y) = (ix * PX + dx, (m.nz - 1 - iz) * PX + dy);
                    px[(x + y * w) * 4..][..4].copy_from_slice(&[g, g, g, 255]);
                }
            }
        }
    }
    let to_px = |x: f64, z: f64| {
        let fx = (x - m.x0) / kb_physics::bins::CELL * PX as f64;
        let fz = (m.nz as f64 - (z - m.z0) / kb_physics::bins::CELL) * PX as f64;
        (fx.round() as i64, fz.round() as i64)
    };
    let mut set = |x: i64, y: i64, c: [u8; 3]| {
        if x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h {
            px[(x as usize + y as usize * w) * 4..][..4].copy_from_slice(&[c[0], c[1], c[2], 255]);
        }
    };
    let mut rect = |lo: [f64; 2], hi: [f64; 2], c: [u8; 3]| {
        let (x0, y1) = to_px(lo[0], lo[1]);
        let (x1, y0) = to_px(hi[0], hi[1]);
        for t in 0..2 {
            for x in x0..=x1 {
                set(x, y0 + t, c);
                set(x, y1 - t, c);
            }
            for y in y0..=y1 {
                set(x0 + t, y, c);
                set(x1 - t, y, c);
            }
        }
    };
    for b in &d.bins {
        rect(b.lo, b.hi, [230, 200, 40]);
    }
    if let Some(s) = setup {
        for z in &s.bins {
            rect([z.lo[0], z.lo[2]], [z.hi[0], z.hi[2]], [40, 210, 60]);
        }
        for z in &s.sinks {
            rect([z.lo[0], z.lo[2]], [z.hi[0], z.hi[2]], [60, 120, 255]);
        }
        for src in &s.sources {
            let r = src.spread.max(10.0);
            rect([src.at[0] - r, src.at[2] - r], [src.at[0] + r, src.at[2] + r], [230, 40, 40]);
        }
    }
    // The heights as numbers too (a row per Z, front first), for a closer look.
    let mut csv = format!("# x0 {} z0 {} cell {}\n", m.x0, m.z0, kb_physics::bins::CELL);
    for iz in 0..m.nz {
        let row: Vec<String> =
            (0..m.nx).map(|ix| m.at(ix, iz)).map(|t| if t.is_nan() { String::new() } else { format!("{t:.0}") }).collect();
        csv.push_str(&row.join(","));
        csv.push('\n');
    }
    std::fs::write(out.with_extension("csv"), csv).map_err(|e| e.to_string())?;
    let file = std::fs::File::create(out).map_err(|e| format!("{}: {e}", out.display()))?;
    let mut enc = png::Encoder::new(std::io::BufWriter::new(file), w as u32, h as u32);
    enc.set_color(png::ColorType::Rgba);
    enc.set_depth(png::BitDepth::Eight);
    enc.write_header().and_then(|mut wr| wr.write_image_data(&px)).map_err(|e| e.to_string())
}

fn fmt_zone(z: &Zone) -> String {
    format!("({:.0}, {:.0}, {:.0}) to ({:.0}, {:.0}, {:.0})", z.lo[0], z.lo[1], z.lo[2], z.hi[0], z.hi[1], z.hi[2])
}

fn print_setup(s: &BallSetup) {
    println!("setup ({:?}):", s.origin);
    for src in &s.sources {
        let batch = src.batch.map_or(String::new(), |b| format!(", batches of {b}"));
        let count = src.count.map_or(String::new(), |c| format!(", {c} balls"));
        println!(
            "  source at ({:.0}, {:.0}, {:.0}), spread {:.0}, {} ball/s{batch}{count}",
            src.at[0], src.at[1], src.at[2], src.spread, src.rate
        );
    }
    for z in &s.sinks {
        println!("  sink {}", fmt_zone(z));
    }
    for z in &s.bins {
        println!("  input bin {}", fmt_zone(z));
    }
}

/// `--ball-test` modes:
/// - `list`: moving bodies and the point above each one's top;
/// - `bins`: bin detection and the setup it gives (`KB_BIN_MAP=<png>` draws it);
/// - `run[:batch][:loop]`: runs the model's setup (its lines, the sidecar, or detection) with the
///   meters; `batch` drops the standard's batch at once, `loop` recycles delivered balls;
/// - `x,y,z;x,y,z`: drops balls there and prints where they go.
pub fn ball_test(lib: &Library, args: &crate::RunArgs, spec: &str) -> Result<(), String> {
    let path = args.model.clone().ok_or("--ball-test needs a model")?;
    let store = crate::load_store();
    let cache = MeshCache::new(Some(&crate::cache_dir()));
    let loaded = crate::loader::load_scene(lib, &store, &path)?;
    let conn = crate::loader::build_connectivity(lib, &cache, &store, &loaded.scene);
    let mut mech = Mechanism::build(&conn.graph, &conn.parts, None);
    let _ = crate::overrides::apply(&loaded.scene, &conn, &mut mech);
    let driven = mech.run_motors();
    let t = std::time::Instant::now();
    let meshes = body_meshes(lib, &cache, &loaded.scene, &conn, &mech);
    let mut world = world(lib, &cache, &store, &meshes, &mech);
    println!("world: {} bodies, built in {:.0} ms; {driven} motors driven", mech.bodies.len(), t.elapsed().as_secs_f64() * 1e3);
    let all = meshes.iter().flat_map(|m| &m.vertices);
    let lo = all.clone().fold([f64::MAX; 3], |a, p| [a[0].min(p[0]), a[1].min(p[1]), a[2].min(p[2])]);
    let hi = all.fold([f64::MIN; 3], |a, p| [a[0].max(p[0]), a[1].max(p[1]), a[2].max(p[2])]);
    println!("model box: ({:.0}, {:.0}, {:.0}) to ({:.0}, {:.0}, {:.0})", lo[0], lo[1], lo[2], hi[0], hi[1], hi[2]);
    let words: Vec<&str> = spec.split(':').collect();
    match words[0] {
        "list" => list_moving(&mech, &meshes),
        "bins" | "run" => {
            let std = standard();
            let t = std::time::Instant::now();
            let det = detect(&meshes, &moving_bodies(&mech), &std, world.ball_radius_ldu());
            println!("bin detection: {} bins in {:.0} ms", det.bins.len(), t.elapsed().as_secs_f64() * 1e3);
            for (i, b) in det.bins.iter().enumerate() {
                let c = b.center();
                println!(
                    "  bin {i}: opening {:.0} x {:.0} LDU at ({:.0}, {:.0}), floor y {:.0}, walls {:.0} LDU ({:.1} bricks) above it",
                    b.hi[0] - b.lo[0],
                    b.hi[1] - b.lo[1],
                    c[0],
                    c[1],
                    b.floor_y,
                    b.depth(),
                    b.depth() / 24.0
                );
            }
            let (from_model, warnings) = model_setup(&loaded.scene);
            for w in warnings {
                println!("  !KINEBRICK: {w}");
            }
            let sidecar = match sidecar_path() {
                Some(p) => Sidecar::load(&p)?.find(&path),
                None => None,
            };
            let mut setup = choose_setup(from_model, sidecar, det.setup.clone());
            if let Some(png) = std::env::var_os("KB_BIN_MAP") {
                write_bin_map(&det, setup.as_ref(), Path::new(&png))?;
                println!("bin map: {}", PathBuf::from(png).display());
            }
            let Some(setup) = setup.as_mut() else {
                println!("no input found and no setup in the model or the sidecar");
                return Ok(());
            };
            let (batch, looped) = (words.contains(&"batch"), words.contains(&"loop"));
            for src in &mut setup.sources {
                if batch && src.batch.is_none() {
                    src.batch = Some(std.batch_max);
                }
                if looped && src.count.is_none() {
                    src.count = Some(std.batch_max);
                }
            }
            print_setup(setup);
            if words[0] == "run" {
                world.add_table(hi[1]);
                run_setup(&mut mech, &mut world, setup.clone(), looped, args.sim_time);
            }
        }
        _ => drop_points(&mut mech, &mut world, spec, args.sim_time)?,
    }
    Ok(())
}

/// Bodies that move once the motors run, largest first, with the point 2 ball radii above the
/// middle of their top.
fn list_moving(mech: &Mechanism, meshes: &[BodyMesh]) {
    let mut probe = mech.clone();
    for _ in 0..240 {
        probe.step(1.0 / 240.0);
    }
    let mut rows: Vec<(usize, usize, [f64; 3])> = Vec::new();
    for (b, m) in meshes.iter().enumerate() {
        if probe.poses[b] == glam::DAffine3::IDENTITY || m.vertices.is_empty() {
            continue;
        }
        let lo = m.vertices.iter().fold([f64::MAX; 3], |a, p| [a[0].min(p[0]), a[1].min(p[1]), a[2].min(p[2])]);
        let hi = m.vertices.iter().fold([f64::MIN; 3], |a, p| [a[0].max(p[0]), a[1].max(p[1]), a[2].max(p[2])]);
        rows.push((b, mech.bodies[b].parts.len(), [(lo[0] + hi[0]) * 0.5, lo[1] - 40.0, (lo[2] + hi[2]) * 0.5]));
    }
    rows.sort_by_key(|r| std::cmp::Reverse(r.1));
    for (b, n, p) in rows.iter().take(30) {
        println!("body {b:>4}: {n:>3} parts, above its top: {:.0},{:.0},{:.0}", p[0], p[1], p[2]);
    }
}

/// Runs a setup for `seconds` (default 60) and prints the meters every 5 s and at the end.
fn run_setup(mech: &mut Mechanism, world: &mut BallWorld, setup: BallSetup, looped: bool, seconds: f64) {
    let seconds = if seconds > 0.0 { seconds } else { 60.0 };
    let steps = (seconds * 240.0).round() as usize;
    let mut feeder = Feeder::new(setup, looped);
    let t = std::time::Instant::now();
    for k in 1..=steps {
        mech.step(1.0 / 240.0);
        let report = world.step(&poses(mech));
        feeder.after_step(world, &report);
        if k % 1200 == 0 || k == steps {
            let m = &feeder.meters;
            println!(
                "t={:>5.1} s  spawned {:>4}  in the model {:>4}  delivered {:>4} ({:.0}/min)  escaped {:>3}  jammed {:>3} now ({} in all)  waiting {}",
                world.time,
                m.spawned,
                world.balls.len(),
                m.delivered_total(),
                m.per_minute(world.time),
                m.escaped.len(),
                m.jammed_now,
                m.jammed.len(),
                feeder.owed()
            );
        }
    }
    let m = &feeder.meters;
    for (t, p) in m.escaped.iter().take(10) {
        println!("  escaped at t={t:.2} s at ({:.0}, {:.0}, {:.0})", p[0], p[1], p[2]);
    }
    for (t, p) in m.jammed.iter().take(10) {
        println!("  jammed from t={:.2} s at ({:.0}, {:.0}, {:.0})", t - 5.0, p[0], p[1], p[2]);
    }
    let ms = t.elapsed().as_secs_f64() * 1e3;
    println!("{steps} steps in {ms:.0} ms ({:.2} ms/step, mechanism included)", ms / steps as f64);
}

/// Drops balls at `x,y,z;x,y,z` and prints where they go (default 10 s).
fn drop_points(mech: &mut Mechanism, world: &mut BallWorld, spec: &str, seconds: f64) -> Result<(), String> {
    let points: Vec<[f64; 3]> = spec
        .split(';')
        .filter_map(|s| {
            let v: Vec<f64> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
            (v.len() == 3).then(|| [v[0], v[1], v[2]])
        })
        .collect();
    if points.is_empty() {
        return Err("--ball-test needs list, bins, run[:batch][:loop] or points as x,y,z;x,y,z".into());
    }
    for p in &points {
        world.drop_ball(*p);
    }
    let seconds = if seconds > 0.0 { seconds } else { 10.0 };
    let steps = (seconds * 240.0).round() as usize;
    let t = std::time::Instant::now();
    let mut escaped = 0;
    // KB_BALL_CSV=<file>: every ball's position every 1/40 s (t, ball, x, y, z in model LDU).
    let mut csv = std::env::var_os("KB_BALL_CSV").map(|p| (PathBuf::from(p), String::from("t,ball,x,y,z\n")));
    for k in 1..=steps {
        mech.step(1.0 / 240.0);
        let report = world.step(&poses(mech));
        if let Some((_, text)) = &mut csv
            && k % 6 == 0
        {
            for (b, p) in world.balls.iter().zip(world.ball_positions()) {
                text.push_str(&format!("{:.4},{},{:.1},{:.1},{:.1}\n", k as f64 / 240.0, b.handle.into_raw_parts().0, p[0], p[1], p[2]));
            }
        }
        for e in &report.escaped {
            println!("  t={:.2} s: a ball escaped at ({:.0}, {:.0}, {:.0})", k as f64 / 240.0, e[0], e[1], e[2]);
        }
        escaped += report.escaped.len();
        if k % 120 == 0 {
            let at: Vec<String> = world.ball_positions().map(|p| format!("({:.0},{:.0},{:.0})", p[0], p[1], p[2])).collect();
            println!("t={:>5.1} s  {}", k as f64 / 240.0, at.join(" "));
        }
    }
    if let Some((path, text)) = csv {
        std::fs::write(&path, text).map_err(|e| format!("{}: {e}", path.display()))?;
    }
    let ms = t.elapsed().as_secs_f64() * 1e3;
    println!(
        "{} balls, {escaped} escaped; {steps} steps in {ms:.0} ms ({:.2} ms/step, mechanism included)",
        points.len(),
        ms / steps as f64
    );
    Ok(())
}

/// The mechanism's body poses for [`BallWorld::step`]: row-major rotation, translation in LDU.
pub fn poses(mech: &Mechanism) -> Vec<([[f64; 3]; 3], [f64; 3])> {
    mech.poses
        .iter()
        .map(|p| {
            let m = p.matrix3;
            let r = [[m.x_axis.x, m.y_axis.x, m.z_axis.x], [m.x_axis.y, m.y_axis.y, m.z_axis.y], [m.x_axis.z, m.y_axis.z, m.z_axis.z]];
            (r, p.translation.to_array())
        })
        .collect()
}

/// The balls' pushes of a step, as forces on the mechanism's bodies.
pub fn forces(loads: &[kb_physics::BodyLoad]) -> Vec<kb_mech::dynamics::ExtForce> {
    loads
        .iter()
        .map(|l| kb_mech::dynamics::ExtForce { body: l.body as u32, point: glam::DVec3::from(l.point), force: glam::DVec3::from(l.force) })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{model_setup, setup_lines};
    use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource, parse_document};
    use kb_physics::SinkBin;
    use std::sync::Arc;

    #[test]
    fn ball_lines_read_at_and_the_first_spelling() {
        let dir = tempfile::tempdir().unwrap();
        std::fs::create_dir_all(dir.path().join("parts")).unwrap();
        std::fs::write(dir.path().join("parts/a.dat"), "0 A\r\n0 !LDRAW_ORG Part\r\n").unwrap();
        let root = LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official };
        let lib = Library::open(LibraryConfig { roots: vec![root] }, None).unwrap();
        let text = "0 Run\r\n0 !KINEBRICK BALLSOURCE at=10,-200,5 count=3\r\n0 !KINEBRICK BALLSOURCE at=0,0,0 batch=30 every=30\r\n0 !KINEBRICK BALLSOURCE at=0,0,0 rate=2\r\n0 !KINEBRICK BALLSINK x=1 y=2 z=3 size=60,40,60\r\n0 !KINEBRICK BALLSINK at=1,2 size=6,4,6\r\n";
        let scene = kb_mesh::flatten_scene(&lib, Arc::new(parse_document(text.as_bytes()).0), None);
        let (setup, warnings) = model_setup(&scene);
        let setup = setup.unwrap();
        assert_eq!(setup.sources[0].at, [10.0, -200.0, 5.0]);
        assert_eq!(setup.sources[0].count, Some(3));
        // 30 every 30 s is a batch of 30 at a ball a second; `rate=` is still read.
        assert_eq!((setup.sources[1].batch, setup.sources[1].rate), (Some(30), 1.0));
        assert_eq!((setup.sources[2].batch, setup.sources[2].rate), (None, 2.0));
        assert_eq!(setup.sinks.len(), 1);
        assert_eq!(warnings, ["needs at=X,Y,Z: `BALLSINK at=1,2 size=6,4,6`"]);
        // Written back as lines, they read the same.
        let lines: String = super::setup_lines(&setup)
            .iter()
            .map(|l| {
                format!(
                    "0 !KINEBRICK {l}
"
                )
            })
            .collect();
        let again = kb_mesh::flatten_scene(
            &lib,
            Arc::new(
                parse_document(
                    format!(
                        "0 Run
{lines}"
                    )
                    .as_bytes(),
                )
                .0,
            ),
            None,
        );
        assert!(lines.contains("BALLSOURCE at=0,0,0 batch=30 every=30\n"), "{lines}");
        assert!(lines.contains("BALLSOURCE at=0,0,0 every=0.5\n"), "{lines}");
        let back = model_setup(&again).0.unwrap();
        assert_eq!((&back.sources, &back.sinks), (&setup.sources, &setup.sinks));
        // A sink shown as a bin keeps its choice through its line, a file's name with spaces too.
        let mut binned = back.clone();
        binned.sinks = vec![kb_physics::Zone { lo: [0.0, -224.0, 0.0], hi: [160.0, 0.0, 160.0] }];
        for bin in [SinkBin { file: None, fit: true }, SinkBin { file: Some("My bin.ldr".into()), fit: false }] {
            binned.bin = Some(bin);
            let lines: String = setup_lines(&binned).iter().map(|l| format!("0 !KINEBRICK {l}\r\n")).collect();
            let doc = parse_document(format!("0 Run\r\n{lines}").as_bytes()).0;
            let read = model_setup(&kb_mesh::flatten_scene(&lib, Arc::new(doc), None)).0.unwrap();
            assert_eq!((read.bin, read.sinks), (binned.bin.clone(), binned.sinks.clone()));
        }
    }
}

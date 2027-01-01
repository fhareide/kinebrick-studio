//! The connectivity graph of the loaded model, plus the overlays and inspector text built from it.

use glam::{DVec3, Vec3};
use kb_connect::{ConnectivityGraph, JointKind, MeshKind, PartInst};
use kb_ldraw::Library;
use kb_mesh::{MeshKey, Scene};
use kb_partdata::{ConnKind, Gender, PartDataStore, SecKind};
use std::collections::HashMap;
use std::path::PathBuf;
use std::sync::Arc;

/// Finds the `data/` folder: `KB_DATA`, next to the executable, inside a macOS app bundle
/// (`Contents/Resources/data`), in a Unix install (`bin/../share/kinebrick-studio/data`), or the
/// source checkout.
pub fn find_data_dir() -> Option<PathBuf> {
    if let Some(d) = std::env::var_os("KB_DATA") {
        return Some(d.into());
    }
    let exe = std::env::current_exe().ok()?;
    let mut candidates: Vec<PathBuf> = exe.ancestors().skip(1).take(4).map(|d| d.join("data")).collect();
    if let Some(dir) = exe.parent() {
        candidates.push(dir.join("../Resources/data"));
        candidates.push(dir.join("../share/kinebrick-studio/data"));
    }
    candidates.push(PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data"));
    candidates.into_iter().find(|d| d.join("p").is_dir())
}

/// Whether `data` is the source checkout's (its parent holds the workspace `Cargo.toml`): edits
/// are then made in place, to be committed.
pub fn is_checkout(data: &std::path::Path) -> bool {
    data.parent().is_some_and(|p| p.join("Cargo.toml").is_file() && p.join("crates").is_dir())
}

/// Where the user's own data goes: the source checkout's `data/` when running from one, else the
/// overlay in the settings folder (`%APPDATA%\Kinebrick Studio\data`, …), read over the shipped
/// `data/` (which an installed copy cannot write to).
pub fn user_data_dir() -> Option<PathBuf> {
    match find_data_dir() {
        Some(d) if std::env::var_os("KB_DATA").is_some() || is_checkout(&d) => Some(d),
        _ => Some(crate::paths::config_dir().join("data")),
    }
}

/// The overlay to read over the shipped data, when it is a separate folder that exists.
pub fn overlay_dir() -> Option<PathBuf> {
    let user = user_data_dir()?;
    (find_data_dir().as_deref() != Some(user.as_path()) && user.is_dir()).then_some(user)
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct OverlayOptions {
    pub connectors: bool,
    pub joints: bool,
    pub gears: bool,
    pub clusters: bool,
    /// Range-of-motion fans (drawn by [`crate::motion`], also while the mechanism moves).
    pub motion: bool,
    /// Static torque labels on the turning shafts (drawn by the app while driving).
    pub torque: bool,
    /// The rpm labels on driven gear trains (off by default; JAMMED markers show either way).
    pub rpm: bool,
    /// Build: tint parts without connector data (red) and parts attached to nothing (amber).
    pub missing: bool,
    /// Build: colour parts by build step.
    pub steps: bool,
    /// Build: while placing, mark the other connections the snap considered.
    pub snap_targets: bool,
    /// The pressure labels by cylinders, pumps and tanks, while driving (D) or playing (off by
    /// default).
    pub air: bool,
    /// Parts tinted by the setting that applies to them (contacts off, passing through a part,
    /// fixed to the frame, driven by a hub), with a legend ([`crate::explain::tags`]).
    pub settings: bool,
}

impl OverlayOptions {
    pub fn parse(s: &str) -> Self {
        let has = |w: &str| s.split(',').any(|x| x.trim() == w);
        Self {
            connectors: has("connectors"),
            joints: has("joints"),
            gears: has("gears"),
            clusters: has("clusters"),
            motion: has("motion"),
            torque: has("torque"),
            rpm: has("rpm"),
            missing: has("missing"),
            steps: has("steps"),
            snap_targets: has("snap-targets"),
            air: has("air"),
            settings: has("settings"),
        }
    }

    /// What applies in a mode: Build has its own overlays, Simulate the mechanism's (connectors,
    /// joints and bodies show in both).
    pub fn for_mode(self, build: bool) -> Self {
        if build {
            Self { gears: false, motion: false, torque: false, rpm: false, ..self }
        } else {
            Self { missing: false, steps: false, snap_targets: false, ..self }
        }
    }
}

#[derive(Debug)]
pub struct ConnView {
    pub graph: ConnectivityGraph,
    pub parts: Vec<PartInst>,
    /// Graph part index of each scene instance (`None` for parts without library data).
    pub part_of: Vec<Option<u32>>,
    /// Scene instance index of each graph part.
    pub inst_of: Vec<u32>,
    /// The line that placed each graph part (pieces of a split assembly share one: overrides,
    /// which name lines, can't tell them apart).
    pub line_of: Vec<(u32, u32, u32)>,
    /// Instances with connector data / total, for the coverage readout.
    pub coverage: (usize, usize),
    /// The model's connection overrides (`!KINEBRICK JOINT/MESH/RATIO/GROUND/COLLIDE`), as applied.
    pub overrides: kb_connect::Overrides,
    /// Override lines that could not be read or applied.
    pub override_warnings: Vec<String>,
    /// Pieces of split assemblies set to fit their neighbours (U-joint ends bent onto tilted
    /// axles): scene instance, and where it is now. The scene takes them too.
    pub fitted: Vec<(u32, glam::DAffine3)>,
    /// Each graph part's mass properties, for real springs ([`crate::overrides::apply`]): only in
    /// a model with gravity, shocks or band springs (empty otherwise, or where they could not be
    /// worked out).
    pub masses: Vec<Option<crate::real_motors::PartMass>>,
    /// Its rubber bands, placed ([`crate::overrides::band_mode`] tells belts from springs).
    pub bands: Vec<crate::overrides::PlacedBand>,
    /// Its pneumatic parts and tubes ([`crate::air`]).
    pub air: crate::air::AirParts,
    /// Near misses connected for the simulation (plan `sim-engine.md`, SE4b): the placement
    /// check's safe proposals, made in `parts` only. The file and the scene are as they were;
    /// each is listed in Problems, where **Apply** writes its move.
    pub auto_connected: Vec<crate::placement::Proposal>,
    /// Its flexible axles not made with the helper, drawn turning ([`crate::flex_axles::spins`]).
    pub flex_spins: Vec<crate::flex_axles::FlexSpin>,
}

/// A scene's parts as the graph takes them, before anything is joined.
struct Placed {
    parts: Vec<PartInst>,
    part_of: Vec<Option<u32>>,
    inst_of: Vec<u32>,
    covered: usize,
    flex_axles: Vec<crate::flex_axles::FlexAxle>,
}

fn pack(c: [u8; 4]) -> u32 {
    u32::from_le_bytes(c)
}

impl ConnView {
    pub fn build(lib: &Library, store: &PartDataStore, scene: &Scene, bounds: &dyn Fn(&MeshKey) -> Option<(DVec3, DVec3)>) -> Self {
        let placed = Self::place(lib, store, scene, bounds);
        let first = Self::join(store, scene, &placed, &[]);
        // Near misses the placement check calls safe are closed for the simulation: the bodies
        // stand where its proposals put them, and everything is joined again.
        let names = crate::placement::part_names(scene, &first, lib);
        let name = |g: u32| names[g as usize].clone();
        let auto = crate::placement::check(scene, &first, &name).safe();
        let mut view = if auto.is_empty() {
            first
        } else {
            let moves: Vec<(usize, DVec3)> =
                auto.iter().flat_map(|p| p.moves.iter()).flat_map(|(insts, t)| insts.iter().map(|&i| (i, *t))).collect();
            let mut view = Self::join(store, scene, &placed, &moves);
            view.auto_connected = auto;
            view
        };
        // Axles whose stop sits inside a part are listed with them (the simulation runs with
        // these where they are: an axle slid a little joins the same parts).
        let stops = crate::placement::buried_stops(scene, &view, &name);
        view.auto_connected.extend(stops);
        view
    }

    /// The scene's parts with their data.
    fn place(lib: &Library, store: &PartDataStore, scene: &Scene, bounds: &dyn Fn(&MeshKey) -> Option<(DVec3, DVec3)>) -> Placed {
        let mut parts = Vec::new();
        let mut part_of = Vec::with_capacity(scene.instances.len());
        let mut inst_of = Vec::new();
        let mut covered = 0;
        let mut cache: HashMap<&kb_ldraw::PartName, Arc<kb_partdata::ResolvedPart>> = HashMap::new();
        // By the file, not its name: the name means nothing outside this model.
        let mut bundled = HashMap::new();
        // A shock's spring is posed between its pins (`flex_follow`), joined to nothing.
        let posed = crate::overrides::shock_springs(scene);
        // Flexible axles not made with the helper join nothing: the parts their ends sit in turn
        // together.
        let flex_axles = crate::flex_axles::find(lib, scene, store.flex(), &crate::overrides::curve_files(scene));
        let flex_insts: std::collections::HashSet<usize> = flex_axles.iter().flat_map(|a| a.instances.iter().copied()).collect();
        for (i, inst) in scene.instances.iter().enumerate() {
            if posed.contains(&(inst.origin, inst.parent)) || flex_insts.contains(&i) {
                part_of.push(None);
                continue;
            }
            let (data, part_bounds) = match &inst.mesh {
                MeshKey::Library(name) => (cache.entry(name).or_insert_with(|| store.resolve(lib, name)).clone(), bounds(&inst.mesh)),
                &MeshKey::Doc { doc, file } => {
                    // A print of a library part has that part's data. Of the others only bundled ones
                    // stand in for real parts: helpers make files of their own.
                    let known = bundled.entry((doc, file)).or_insert_with(|| {
                        let (d, f) = scene.doc_file(doc, file)?;
                        let size = bounds(&inst.mesh);
                        // A file beside the model goes by its own name.
                        let beside =
                            || Some(kb_ldraw::PartName::new(&scene.paths.get(doc as usize)?.as_ref()?.file_name()?.to_string_lossy()));
                        let print = f.name.clone().or_else(beside).zip(size).and_then(|(n, b)| store.resolve_print(lib, &n, b));
                        let data = print.or_else(|| kb_ldraw::is_bundled(f).then(|| Arc::new(store.resolve_file(lib, d, f))))?;
                        Some((data, size))
                    });
                    let Some(known) = known.clone() else {
                        part_of.push(None);
                        continue;
                    };
                    known
                }
            };
            if !data.conns.is_empty() {
                covered += 1;
            }
            part_of.push(Some(parts.len() as u32));
            inst_of.push(i as u32);
            parts.push(PartInst { xform: inst.xform, data, bounds: part_bounds });
        }
        Placed { parts, part_of, inst_of, covered, flex_axles }
    }

    /// Joins the placed parts, after moving some (scene instance, by how much).
    fn join(store: &PartDataStore, scene: &Scene, placed: &Placed, moves: &[(usize, DVec3)]) -> Self {
        let Placed { part_of, inst_of, covered, flex_axles, .. } = placed;
        let (part_of, inst_of, covered) = (part_of.clone(), inst_of.clone(), *covered);
        let mut parts = placed.parts.clone();
        for &(i, t) in moves {
            if let Some(p) = part_of[i] {
                parts[p as usize].xform.translation += t;
            }
        }
        let assembly_of: Vec<_> = inst_of
            .iter()
            .map(|&i| {
                let inst = &scene.instances[i as usize];
                inst.assembly.as_ref().map(|_| inst.origin)
            })
            .collect();
        // A straight complete U-joint whose axle comes in tilted bends onto it.
        let pieces: Vec<bool> = assembly_of.iter().map(Option::is_some).collect();
        let fitted = kb_connect::bend_ujoint_ends(&mut parts, &pieces).into_iter().map(|(p, x)| (inst_of[p], x)).collect();
        let refs = crate::overrides::PartRefs { scene, part_of: &part_of, parts: &parts };
        let (overrides, mut texts, mut override_warnings) = crate::overrides::connections(&refs);
        // Flexible axles couple their ends too (not kept as overrides: they come from the helpers).
        let mut with_bands = overrides.clone();
        let (flex_ratios, flex_joints) = crate::flex_axles::couplings(flex_axles, &parts);
        let flex_spins = crate::flex_axles::spins(flex_axles, &parts, scene);
        let (rider_ratios, rider_joints) = crate::overrides::curve_rider_couplings(&refs, store.flex());
        for (r, text) in crate::overrides::curve_couplings(&refs, store.flex()).into_iter().chain(flex_ratios).chain(rider_ratios) {
            with_bands.ratios.push(r);
            texts.ratios.push(text);
        }
        // Shocks slide their rods in their cylinders.
        // Slip clutches turn on their axles, held by their clutches (unless a joint set by hand
        // holds the gear instead).
        let (clutches, clutch_joints) = crate::clutch::clutches(scene, &part_of, &parts, &overrides.clutches_locked, &overrides.joints);
        with_bands.clutches = clutches;
        let clutch_joints = clutch_joints.into_iter().map(|j| (j, "slip clutch".to_string()));
        // Pneumatics: the parts' ports and the tubes on them; valve levers turn on their boxes.
        let air = crate::air::find(&refs, store);
        let valve_joints = crate::air::valve_joints(&air);
        for (j, text) in crate::overrides::shock_joints(&refs)
            .into_iter()
            .chain(flex_joints)
            .chain(crate::overrides::curve_tip_joints(&refs, store.flex()))
            .chain(rider_joints)
            .chain(clutch_joints)
            .chain(valve_joints)
        {
            with_bands.joints.push(j);
            texts.joints.push(text);
        }
        let (mut graph, problems) = kb_connect::build_with(&parts, &kb_connect::riders(&parts, &assembly_of), &with_bands);
        override_warnings.extend(problems.iter().map(|p| texts.message(p)));
        // Rubber bands that are belts couple their pulleys; which they are needs the graph (plan
        // `mechanism-coverage.md` phase 5). The rest are springs, made with the mechanism.
        let bands = crate::overrides::placed_bands(&refs);
        let first = texts.ratios.len();
        let (belts, belt_texts): (Vec<_>, Vec<_>) = crate::overrides::band_couplings(&graph, &bands).into_iter().unzip();
        texts.ratios.extend(belt_texts);
        let problems = kb_connect::add_ratios(&parts, &mut graph, &belts, first);
        override_warnings.extend(problems.iter().map(|p| texts.message(p)));
        let line_of = inst_of.iter().map(|&i| scene.instances[i as usize].origin).collect();
        Self {
            graph,
            parts,
            part_of,
            inst_of,
            line_of,
            coverage: (covered, scene.instances.len()),
            overrides,
            override_warnings,
            fitted,
            masses: Vec::new(),
            bands,
            air,
            auto_connected: Vec::new(),
            flex_spins,
        }
    }

    /// Whether joint `j` was set by hand (a `JOINT` line), not found, nor made by the app for a
    /// slip clutch, a shock, a flexible axle or a valve lever.
    pub fn joint_by_hand(&self, j: &kb_connect::Joint) -> bool {
        matches!(j.source, kb_connect::JointSource::Forced { .. })
            && self.overrides.joints.iter().any(|o| (o.a, o.b) == (j.a, j.b) || (o.a, o.b) == (j.b, j.a))
    }

    /// Debug line segments for the enabled overlays.
    pub fn overlay_lines(&self, o: OverlayOptions) -> Vec<(Vec3, Vec3, u32)> {
        let mut out = Vec::new();
        let v = |p: DVec3| p.as_vec3();
        if o.connectors {
            for p in &self.parts {
                for c in &p.data.conns {
                    let origin = p.xform.transform_point3(c.origin);
                    let axis = (p.xform.matrix3 * c.axis).normalize_or_zero();
                    match &c.kind {
                        ConnKind::Cyl { gender, sections, .. } => {
                            let axle = sections.iter().any(|s| s.kind == SecKind::Axle);
                            let colour = match (gender, axle) {
                                (Gender::Male, false) => [255, 150, 40, 255],
                                (Gender::Male, true) => [255, 80, 200, 255],
                                (Gender::Female, false) => [60, 200, 255, 255],
                                (Gender::Female, true) => [80, 120, 255, 255],
                            };
                            out.push((v(origin), v(origin + axis * c.length()), pack(colour)));
                        }
                        ConnKind::Stud { height } => out.push((v(origin), v(origin + axis * *height), pack([255, 230, 60, 255]))),
                        ConnKind::Ball { .. } => {}
                    }
                }
            }
        }
        if o.joints {
            for j in &self.graph.joints {
                match j.kind {
                    JointKind::Revolute { axis, friction, .. } => {
                        let colour = if friction { [140, 220, 90, 255] } else { [40, 255, 120, 255] };
                        out.push((v(axis.point - axis.dir * 14.0), v(axis.point + axis.dir * 14.0), pack(colour)));
                    }
                    JointKind::Prismatic { axis } => {
                        out.push((v(axis.point - axis.dir * 30.0), v(axis.point + axis.dir * 30.0), pack([60, 200, 255, 255])));
                    }
                    JointKind::Rigid => {}
                }
            }
        }
        if o.gears {
            for m in &self.graph.meshes {
                let bad = m.phase_error.is_some_and(|e| e > 0.25);
                let colour = if bad { [255, 60, 60, 255] } else { [255, 60, 255, 255] };
                let c = m.contact;
                for d in [DVec3::X, DVec3::Y, DVec3::Z] {
                    out.push((v(c - d * 6.0), v(c + d * 6.0), pack(colour)));
                }
                let centre = |(part, _): (u32, u32)| self.parts[part as usize].xform.translation;
                out.push((v(centre(m.a)), v(c), pack(colour)));
                out.push((v(c), v(centre(m.b)), pack(colour)));
            }
        }
        out
    }

    /// Per scene-instance colour override for the cluster view (the frame grey, others hashed).
    /// `frame`: the mechanism's frame, when it is built; else the graph's best guess.
    pub fn cluster_colours(&self, n_instances: usize, frame: Option<u32>) -> Vec<Option<(u32, u32)>> {
        let frame = self.overlay_frame(frame);
        let mut out = vec![None; n_instances];
        for (pi, &inst) in self.inst_of.iter().enumerate() {
            let rgb = self.cluster_rgb_in(self.graph.cluster_of[pi], frame);
            out[inst as usize] = Some((pack([rgb[0], rgb[1], rgb[2], 255]), pack([20, 20, 20, 255])));
        }
        out
    }

    /// One body's colour in the cluster view, `frame` as for [`Self::cluster_colours`] (the
    /// Parts pane's Bodies list shows it while the overlay is on).
    pub fn cluster_rgb(&self, c: u32, frame: Option<u32>) -> [u8; 3] {
        self.cluster_rgb_in(c, self.overlay_frame(frame))
    }

    fn overlay_frame(&self, frame: Option<u32>) -> Option<u32> {
        frame.or(self.graph.ground).or_else(|| self.graph.largest_cluster())
    }

    /// The frame grey, a lone part dark grey, the others a hue hashed from the cluster.
    fn cluster_rgb_in(&self, c: u32, frame: Option<u32>) -> [u8; 3] {
        if Some(c) == frame {
            [150, 150, 150]
        } else if self.graph.clusters.get(c as usize).is_some_and(|k| k.parts.len() == 1) {
            [70, 70, 75]
        } else {
            let h = (c.wrapping_mul(2_654_435_761) >> 8) as f32 / 16_777_216.0;
            hsv(h, 0.75, 0.95)
        }
    }

    /// Missing data: red for parts without connector data (unless something holds them, as a
    /// rim its tyre), amber for parts attached to nothing, the rest grey.
    pub fn missing_colours(&self, n_instances: usize) -> Vec<Option<(u32, u32)>> {
        let mut joined = vec![false; self.parts.len()];
        for j in &self.graph.joints {
            joined[j.a as usize] = true;
            joined[j.b as usize] = true;
        }
        let edge = pack([20, 20, 20, 255]);
        // Parts the graph doesn't know (no library data) count as missing too.
        let mut out = vec![Some((pack([220, 60, 60, 255]), edge)); n_instances];
        for (pi, &inst) in self.inst_of.iter().enumerate() {
            // A part with no connectors that is held anyway (a tyre riding its rim) is fine.
            let rgb = if self.parts[pi].data.conns.is_empty() && !joined[pi] {
                [220, 60, 60]
            } else if !joined[pi] {
                [235, 170, 40]
            } else {
                [140, 140, 145]
            };
            out[inst as usize] = Some((pack([rgb[0], rgb[1], rgb[2], 255]), edge));
        }
        out
    }

    /// Inspector lines for a selected scene instance.
    pub fn describe(&self, inst: usize, lib: &Library, scene: &Scene) -> Vec<String> {
        let Some(Some(pi)) = self.part_of.get(inst).copied() else { return vec!["no connector data".into()] };
        let name_of = |p: u32| -> String {
            let i = self.inst_of[p as usize] as usize;
            match &scene.instances[i].mesh {
                MeshKey::Library(n) => {
                    let d = lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default();
                    format!("{} {}", n.stem(), d)
                }
                MeshKey::Doc { doc, file } => {
                    scene.doc_file(*doc, *file).and_then(|(_, f)| f.name.as_ref()).map_or_else(|| "embedded part".into(), |n| n.to_string())
                }
            }
        };
        let c = self.graph.cluster_of[pi as usize];
        let size = self.graph.clusters[c as usize].parts.len();
        let mut out = vec![format!(
            "{} connectors · body #{c} ({size} part{}){}",
            self.parts[pi as usize].data.conns.len(),
            if size == 1 { "" } else { "s" },
            if Some(c) == self.graph.largest_cluster() { " · frame" } else { "" }
        )];
        for j in self.graph.joints_of(pi).take(24) {
            let other = if j.a == pi { j.b } else { j.a };
            let kind = match j.kind {
                JointKind::Rigid => "rigid".to_string(),
                JointKind::Revolute { friction: true, .. } => "revolute (friction)".to_string(),
                JointKind::Revolute { .. } => "revolute".to_string(),
                JointKind::Prismatic { .. } => "slide".to_string(),
            };
            let edited = if matches!(j.source, kb_connect::JointSource::Forced { .. }) { " · edited" } else { "" };
            out.push(format!("{kind} → {}{edited}", name_of(other)));
        }
        for &(a, b, _) in self.graph.removed.iter().filter(|r| r.0 == pi || r.1 == pi) {
            out.push(format!("not connected → {} · edited", name_of(if a == pi { b } else { a })));
        }
        for m in self.graph.meshes.iter().filter(|m| m.a.0 == pi || m.b.0 == pi) {
            let (other, ratio) = if m.a.0 == pi { (m.b.0, m.ratio) } else { (m.a.0, 1.0 / m.ratio) };
            let kind = match m.kind {
                MeshKind::Spur => "spur",
                MeshKind::Bevel => "bevel",
                MeshKind::Worm => "worm",
                MeshKind::UJoint => "universal joint",
                MeshKind::Ratio => "ratio",
                MeshKind::Chain(_) => "chain",
                MeshKind::Friction => "friction",
                MeshKind::Knob => "knob wheels",
                MeshKind::Clutch => "slip clutch",
                MeshKind::Cv => "CV joint",
            };
            let phase = match m.phase_error {
                Some(e) if e > 0.25 => " · tooth on tooth!",
                Some(_) => " · teeth interleave",
                None => "",
            };
            let edited = if m.forced { " · edited" } else { "" };
            out.push(format!("{kind} mesh, ratio {ratio:+.3} → {}{phase}{edited}", name_of(other)));
        }
        out
    }
}

pub fn hsv(h: f32, s: f32, v: f32) -> [u8; 3] {
    let i = (h * 6.0).floor();
    let f = h * 6.0 - i;
    let (p, q, t) = (v * (1.0 - s), v * (1.0 - f * s), v * (1.0 - (1.0 - f) * s));
    let (r, g, b) = match i as i32 % 6 {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        _ => (v, p, q),
    };
    [(r * 255.0) as u8, (g * 255.0) as u8, (b * 255.0) as u8]
}

//! Placing and moving parts in Build (editor plan E3): a moving set follows the cursor, snapping
//! to connectors near it (`kb_editor::snap`), or onto the ground grid when nothing is near.
//!
//! A *new* moving set (a palette part, a paste, a duplicate) is drawn as extra instances after the
//! model's; a *moved* one is the selected parts themselves, drawn where they would land. A click
//! (or the end of the drag) commits one edit; Esc puts everything back.
//!
//! Snapping never turns the set: only connections that fit it as it is are offered. The arrow
//! keys turn and tip it.

use super::ModelView;
use crate::drag::Projector;
use glam::{DAffine3, DMat3, DMat4, DVec2, DVec3};
use kb_editor::At;
use kb_editor::snap::{Candidate, Landing, Moving, SnapPart, SnapWorld, View, candidates, grid_pose, resolve_overlap};
use kb_ldraw::{ColorCode, Library, Line, PartName};
use kb_mesh::MeshKey;
use kb_render::{Instance, Renderer};
use std::collections::BTreeSet;
use std::sync::Arc;

/// The grid step when nothing snaps (LDU) until the view says: half a stud, the Technic preset.
const GRID: f64 = 10.0;

/// The grid step for the held modifiers: Shift 1 LDU (fine), Ctrl a stud, both a plate's
/// height (8 LDU), neither the building grid's step across (`base`; 0: free).
pub fn grid_for(base: f64, shift: bool, ctrl: bool) -> f64 {
    match (shift, ctrl) {
        (true, true) => 8.0,
        (true, false) => 1.0,
        (false, true) => 20.0,
        (false, false) => base,
    }
}

/// `v` on a grid of `step` (0: as it is).
fn on_grid(v: f64, step: f64) -> f64 {
    if step > 0.0 { (v / step).round() * step } else { v }
}

/// The overlap check of one placing (decision 12): the model's collision world at rest (Low LOD,
/// `crate::interference`) and the moving set's proxies.
#[derive(Debug)]
pub(super) struct OverlapCheck {
    world: Arc<kb_collide::World>,
    /// The instance of each world item (`None`: a moving part's own, never in the way).
    item_inst: Vec<Option<u32>>,
    /// Each moving part's proxy and its place in the anchor's frame. Mirrored parts are left out
    /// (a proxy is placed rigidly).
    parts: Vec<(Arc<kb_collide::Proxy>, DAffine3)>,
}

impl OverlapCheck {
    /// Whether the set at `pose` cuts into a fixed part other than the `joined` instances.
    fn collides(&self, pose: &DAffine3, joined: &[u32]) -> bool {
        let ignore = |i: u32| self.item_inst.get(i as usize).copied().flatten().is_none_or(|k| joined.contains(&k));
        self.parts.iter().any(|(proxy, rel)| self.world.first_hit(proxy, &(*pose * *rel), &ignore).is_some())
    }
}

/// Where a drop at candidate `pick` of `found` (or at `pose`, not snapped) lands: resolved by the
/// overlap check, or `None` without one (the check is off, or its world is not ready): it drops
/// where it is shown.
fn landing(
    check: Option<&OverlapCheck>,
    world: &SnapWorld,
    moving: &Moving,
    found: &[Candidate],
    pick: usize,
    pose: DAffine3,
) -> Option<Landing> {
    let check = check?;
    Some(resolve_overlap(world, moving, found, pick, pose, &mut |pose, joined| check.collides(pose, joined)))
}

/// A rotation without mirror or scale.
fn rigid(m: &DMat3) -> bool {
    (m.transpose() * *m - DMat3::IDENTITY).to_cols_array().iter().all(|v| v.abs() < 1e-6) && m.determinant() > 0.0
}

/// What is being placed.
#[derive(Debug, Clone)]
pub enum PlaceKind {
    /// New lines (a palette part, a paste, a duplicate): their text and transform in the anchor
    /// frame, and the palette part placed (for the recent list).
    New { label: &'static str, lines: Vec<(String, DAffine3)>, part: Option<PartName> },
    /// The selection: its lines (moved as a whole) and its instances with their poses now.
    /// Each level's lines with the submodel they are in (`None`: the model itself).
    Move { lines: Vec<(Option<u32>, BTreeSet<At>)>, insts: Vec<usize>, rel: Vec<DAffine3> },
}

impl PlaceKind {
    /// New lines take `colour`. False for a move: the parts moved are the model's own.
    fn recolour(&mut self, colour: ColorCode) -> bool {
        let PlaceKind::New { lines, .. } = self else { return false };
        for (text, _) in lines {
            if let Some(t) = kb_editor::lines::recoloured(text, colour) {
                *text = t;
            }
        }
        true
    }
}

/// A moving set following the cursor.
#[derive(Debug)]
pub struct Placing {
    pub kind: PlaceKind,
    moving: Moving,
    world: SnapWorld,
    /// The anchor's pose when placing started, and now.
    start: DAffine3,
    pub pose: DAffine3,
    /// The candidates under the cursor now, and which one is shown (Tab).
    pub found: Vec<Candidate>,
    pub pick: usize,
    /// The grabbed connector (Shift+Tab cycles it).
    pub handle: Option<usize>,
    /// The arrow keys' quarter turns and tips, applied to the start orientation.
    pub tilt: DMat3,
    /// Alt is held: no connection snapping (the floor and the grid still apply).
    pub free: bool,
    /// The grid step when nothing snaps (LDU): [`GRID`], or finer or coarser with Shift / Ctrl
    /// ([`grid_for`]).
    pub grid: f64,
    /// New sets: their extra instances start here, one per line.
    ghost_base: usize,
    ghost_keys: Vec<u32>,
    /// The cursor has been over the view since placing started (the set follows it).
    pub followed: bool,
    last_px: Option<DVec2>,
    /// The overlap check (built once the collision world is ready), where the set landed, and
    /// the pose and pick that was resolved (to skip it while they stay).
    check: Option<Arc<OverlapCheck>>,
    pub landing: Option<Landing>,
    landed_from: Option<(DAffine3, usize)>,
    /// The set is drawn red (blocked).
    shown_blocked: bool,
    /// The flexible axles it can go onto, along their bent paths.
    axles: Vec<super::curve_end::AxleRun>,
    /// A palette part picked up with one part selected: where it would go in that part's place.
    pub replace: Option<super::ReplacePlan>,
    /// The pointer is over that part (and the set does not snap onto it): a click or a drop
    /// replaces it, and the set shows where it goes.
    pub over_replace: bool,
}

impl Placing {
    pub fn is_move(&self) -> bool {
        matches!(self.kind, PlaceKind::Move { .. })
    }

    /// The candidate shown, if the set snapped.
    pub fn snapped(&self) -> Option<&Candidate> {
        self.found.get(self.pick % self.found.len().max(1))
    }

    /// The candidate the set lands on: the one shown, or the one the overlap check slid it to.
    /// Whether a click or a drop now replaces the selected part.
    pub fn replaces(&self) -> bool {
        self.over_replace && self.replace.as_ref().is_some_and(|r| r.fit.is_ok())
    }

    pub fn landed(&self) -> Option<&Candidate> {
        match self.landing.and_then(|l| l.pick) {
            Some(k) => self.found.get(k),
            None => self.snapped(),
        }
    }
}

/// The floor under the cursor, on the grid: where the pointer's ray meets the ground plane (LDraw's
/// +Y is down), when it does so in front of the camera and not too far off.
fn floor_pose(proj: &Projector, px: DVec2, current: &DAffine3, ground_y: f64, grid: f64) -> Option<DAffine3> {
    let (o, d) = View::ray(proj, px);
    if d.y < 0.02 {
        return None;
    }
    let t = (ground_y - o.y) / d.y;
    let hit = o + d * t;
    // Near the horizon the floor point runs off to infinity: the vertical grid takes over.
    if t <= 0.0 || hit.distance(o) > 20_000.0 {
        return None;
    }
    let p = DVec3::new(on_grid(hit.x, grid), ground_y, on_grid(hit.z, grid));
    Some(DAffine3 { matrix3: current.matrix3, translation: p })
}

/// The axis a turn (left and right arrows) is about: always the model's vertical, whatever the
/// part's orientation or connection, so it spins flat in the horizontal plane as it is now.
const TURN_AXIS: DVec3 = DVec3::NEG_Y;

/// The axis a tip (up and down arrows) is about: the horizontal model axis most across the view,
/// so the part tips towards or away from the viewer, whatever its orientation.
fn tip_axis(view_dir: DVec3) -> DVec3 {
    if view_dir.x.abs() > view_dir.z.abs() { DVec3::Z } else { DVec3::X }
}

/// Where a new set's line is drawn: at the set's pose, or nowhere (scaled to nothing) while the
/// cursor is not over the view, so it never shows where it would not land.
fn ghost_model(p: &Placing, rel: &DAffine3) -> glam::Mat4 {
    if p.followed { DMat4::from(p.pose * *rel).as_mat4() } else { glam::Mat4::ZERO }
}

impl ModelView {
    /// The resolved connector data of a library part (cached).
    pub(super) fn part_data(
        &mut self,
        lib: &Library,
        store: &kb_partdata::PartDataStore,
        name: &PartName,
    ) -> Arc<kb_partdata::ResolvedPart> {
        if let Some(d) = self.model.part_data.get(name) {
            return d.clone();
        }
        let d = store.resolve(lib, name);
        self.model.part_data.insert(name.clone(), d.clone());
        d
    }

    /// Instance `i` for snapping (library parts, and bundled ones through the graph that worked
    /// them out).
    pub(super) fn snap_part(&mut self, lib: &Library, store: &kb_partdata::PartDataStore, i: usize) -> Option<SnapPart> {
        let inst = &self.model.loaded.scene.instances[i];
        let xform = inst.xform;
        let bounds = self.model.key_bounds.get(self.model.loaded.instance_key[i] as usize).copied().flatten();
        let data = match inst.mesh.clone() {
            MeshKey::Library(name) => self.part_data(lib, store, &name),
            MeshKey::Doc { .. } => {
                let c = self.model.conn.as_ref()?;
                c.parts.get(c.part_of.get(i).copied().flatten()? as usize)?.data.clone()
            }
        };
        Some(SnapPart { xform, data, bounds })
    }

    /// Every part but `except`, for snapping onto.
    pub(super) fn snap_world(&mut self, lib: &Library, store: &kb_partdata::PartDataStore, except: &BTreeSet<usize>) -> SnapWorld {
        let parts: Vec<Option<SnapPart>> = (0..self.model.loaded.scene.instances.len())
            .map(|i| if except.contains(&i) { None } else { self.snap_part(lib, store, i) })
            .collect();
        SnapWorld::build(&parts)
    }

    /// Starts placing new lines (a palette part, a paste, a duplicate). The lines keep their
    /// transforms relative to the first; they are hidden until the cursor is over the view.
    #[allow(clippy::too_many_arguments)]
    pub fn start_place_new(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &'static str,
        texts: &[String],
    ) -> bool {
        self.cancel_place(renderer);
        if self.diff.is_some() {
            self.detach_diff(renderer);
        }
        let parsed: Vec<(String, ColorCode, DAffine3, PartName)> = kb_editor::ops::part_lines(&texts.join("\n"))
            .into_iter()
            .filter_map(|t| match kb_ldraw::parse_line(&t, 0, &mut Vec::new()) {
                Line::Ref { color, xform, file } => Some((t, color, xform, file)),
                _ => None,
            })
            .collect();
        let Some(anchor) = parsed.first().map(|p| p.2) else { return false };
        let inv = anchor.inverse();
        let mut parts = Vec::new();
        let mut lines = Vec::new();
        let mut ghost_keys = Vec::new();
        let mut new_keys = Vec::new();
        for (text, _, xform, file) in &parsed {
            let rel = inv * *xform;
            lines.push((text.clone(), rel));
            let k = self.mesh_key(renderer, file, &mut new_keys);
            ghost_keys.push(k);
            let bounds = self.model.key_bounds.get(k as usize).copied().flatten().or_else(|| {
                let m = cache.get(lib, file, &kb_mesh::BakeSettings::default())?;
                Some((DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from))))
            });
            parts.push(SnapPart { xform: rel, data: self.part_data(lib, store, file), bounds });
        }
        if !new_keys.is_empty() {
            self.model.bake_new(lib, cache, new_keys);
        }
        let part = (parsed.len() == 1).then(|| parsed[0].3.clone());
        let moving = Moving::new(parts);
        let handle = moving.default_port();
        let mut world = self.snap_world(lib, store, &BTreeSet::new());
        let axles = self.add_axle_ports(&mut world, &BTreeSet::new());
        let ghost_base = self.model.loaded.scene.instances.len();
        let replace = part.as_ref().and_then(|n| self.plan_replace(lib, cache, store, n).ok()).filter(|r| r.old != r.new);
        self.placing = Some(Placing {
            kind: PlaceKind::New { label, lines, part },
            moving,
            world,
            start: anchor,
            pose: anchor,
            found: Vec::new(),
            pick: 0,
            handle,
            tilt: DMat3::IDENTITY,
            free: false,
            grid: GRID,
            ghost_base,
            ghost_keys,
            followed: false,
            last_px: None,
            check: None,
            landing: None,
            landed_from: None,
            shown_blocked: false,
            axles,
            replace,
            over_replace: false,
        });
        self.show_ghost(renderer, lib, &parsed.iter().map(|p| p.1).collect::<Vec<_>>());
        true
    }

    /// The mesh key of library part `file`: the model's, or a new one (pushed on `new_keys`, to
    /// be baked).
    pub(super) fn mesh_key(&mut self, renderer: &mut Renderer, file: &PartName, new_keys: &mut Vec<u32>) -> u32 {
        let key = MeshKey::Library(file.clone());
        match self.model.loaded.keys.iter().position(|x| *x == key) {
            Some(k) => k as u32,
            None => {
                self.model.loaded.keys.push(key);
                self.slots.push(renderer.create_slot());
                self.model.spheres.push(None);
                self.model.key_bounds.push(None);
                self.model.ready.push([false; 3]);
                self.model.low.push(None);
                new_keys.push(self.model.loaded.keys.len() as u32 - 1);
                self.model.loaded.keys.len() as u32 - 1
            }
        }
    }

    /// Extra instances drawn after the model's, each library part in its colour, hidden
    /// (scaled to nothing) until [`Renderer::set_instance_model`] poses them: a placed shock's
    /// pieces while its end is dragged. Returns the first one's index.
    pub fn show_extra(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        parts: &[(PartName, ColorCode)],
    ) -> usize {
        let mut new_keys = Vec::new();
        let keys: Vec<u32> = parts.iter().map(|(file, _)| self.mesh_key(renderer, file, &mut new_keys)).collect();
        if !new_keys.is_empty() {
            self.model.bake_new(lib, cache, new_keys);
        }
        let mut list = self.renderer_instances();
        let base = list.len();
        for (&k, (_, c)) in keys.iter().zip(parts) {
            let (color, edge) = super::colours_of(lib, *c);
            list.push(Instance { slot: self.slots[k as usize], model: glam::Mat4::ZERO, color, edge, pick: 0, flags: 0 });
        }
        renderer.set_instances(&list);
        self.restore_flags(renderer);
        base
    }

    /// The extra instances go ([`ModelView::show_extra`]).
    pub fn hide_extra(&mut self, renderer: &mut Renderer) {
        renderer.set_instances(&self.renderer_instances());
        self.restore_flags(renderer);
    }

    /// Draws a new set's extra instances after the model's.
    fn show_ghost(&mut self, renderer: &mut Renderer, lib: &Library, colours: &[ColorCode]) {
        let Some(p) = &self.placing else { return };
        let PlaceKind::New { lines, .. } = &p.kind else { return };
        let mut list = self.renderer_instances();
        for ((_, rel), (&k, &c)) in lines.iter().zip(p.ghost_keys.iter().zip(colours)) {
            let (color, edge) = super::colours_of(lib, c);
            let model = ghost_model(p, rel);
            list.push(Instance { slot: self.slots[k as usize], model, color, edge, pick: 0, flags: 0 });
        }
        renderer.set_instances(&list);
        self.restore_flags(renderer);
    }

    /// A new set on the cursor takes `colour`: it is drawn, and put down, in it. False when no
    /// new set is being placed.
    pub fn recolour_placing(&mut self, renderer: &mut Renderer, lib: &Library, colour: ColorCode) -> bool {
        let Some(p) = &mut self.placing else { return false };
        if !p.kind.recolour(colour) {
            return false;
        }
        // The rebuilt instances lose the blocked mark: drawing puts it back.
        p.shown_blocked = false;
        let colours = vec![colour; p.ghost_keys.len()];
        self.show_ghost(renderer, lib, &colours);
        self.draw_placing(renderer);
        true
    }

    /// The parts of the new set on the cursor (none when no new set is being placed).
    pub fn placing_new_parts(&self) -> Vec<PartName> {
        let Some(PlaceKind::New { lines, .. }) = self.placing.as_ref().map(|p| &p.kind) else { return Vec::new() };
        lines
            .iter()
            .filter_map(|(text, _)| match kb_ldraw::parse_line(text, 0, &mut Vec::new()) {
                Line::Ref { file, .. } => Some(file),
                _ => None,
            })
            .collect()
    }

    /// The selection flags and the view's look again after the instance list was rebuilt.
    pub(super) fn restore_flags(&mut self, renderer: &mut Renderer) {
        for &k in &self.selection {
            renderer.set_instance_flags(k, kb_render::INST_SELECTED);
        }
        self.view_sig = None;
        self.instances_rebuilt = true;
    }

    /// Starts moving the selection (with `inst`, the grabbed part, selected first if it was not).
    /// The grabbed connector is the one nearest `px`.
    pub fn start_place_move(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        store: &Arc<kb_partdata::PartDataStore>,
        inst: usize,
        proj: &Projector,
        px: DVec2,
    ) -> bool {
        self.cancel_place(renderer);
        if !self.selection.contains(&inst) {
            self.select(renderer, inst as u32 + 1);
        }
        // A flexible part (a hose, tube, cable, flexible axle, band, chain or string) never moves
        // as a whole: its ends and points move it, and it follows the parts it is on.
        let doc = self.model.editor.doc();
        let lines: Vec<(Option<u32>, BTreeSet<At>)> = self
            .selected_lines_by_level()
            .into_iter()
            .map(|(level, l)| (level, kb_editor::helpers::without_flexible(doc, &l)))
            .filter(|(_, l)| !l.is_empty())
            .collect();
        // Everything the lines place moves (a submodel brings all its parts).
        let insts = self.instances_of_lines(&lines);
        if insts.is_empty() {
            return false;
        }
        let anchor = self.model.loaded.scene.instances[inst].xform;
        let inv = anchor.inverse();
        let mut parts = Vec::new();
        let mut rel = Vec::new();
        for &i in &insts {
            let r = inv * self.model.loaded.scene.instances[i].xform;
            rel.push(r);
            if let Some(mut sp) = self.snap_part(lib, store, i) {
                sp.xform = r;
                parts.push(sp);
            }
        }
        let mut moving = Moving::new(parts);
        let handle = moving.nearest_port(&anchor, proj, px).or_else(|| moving.default_port());
        if let Some(h) = handle {
            moving.grab_at(h, &anchor, proj, px);
        }
        let except: BTreeSet<usize> = insts.iter().copied().collect();
        let mut world = self.snap_world(lib, store, &except);
        let axles = self.add_axle_ports(&mut world, &except);
        self.start_following(lib, &insts);
        self.placing = Some(Placing {
            kind: PlaceKind::Move { lines, insts, rel },
            moving,
            world,
            start: anchor,
            pose: anchor,
            found: Vec::new(),
            pick: 0,
            handle,
            tilt: DMat3::IDENTITY,
            free: false,
            grid: GRID,
            ghost_base: 0,
            ghost_keys: Vec::new(),
            followed: true,
            last_px: Some(px),
            check: None,
            landing: None,
            landed_from: None,
            shown_blocked: false,
            axles,
            replace: None,
            over_replace: false,
        });
        true
    }

    /// Follows the cursor: the best snap near it (or the Tab-chosen one), else the ground grid.
    pub fn place_hover(&mut self, renderer: &mut Renderer, proj: &Projector, px: DVec2) {
        let snap = self.snap_options;
        let Some(p) = &mut self.placing else { return };
        let moved = p.last_px.is_none_or(|l| l.distance(px) > 0.5);
        if moved {
            p.pick = 0;
        }
        p.last_px = Some(px);
        p.followed = true;
        let t = std::time::Instant::now();
        // The chosen orientation, not the last snap (see `candidates`).
        let chosen = DAffine3 { matrix3: p.tilt * p.start.matrix3, translation: p.pose.translation };
        p.found = if p.free { Vec::new() } else { candidates(&p.world, &p.moving, &chosen, px, proj, p.handle, 0, snap) };
        // Onto a flexible axle: set true to its bent path.
        for c in &mut p.found {
            if let (Some(run), Some(port)) = (p.axles.iter().find(|r| r.targets.contains(&c.target)), p.moving.port(c.handle)) {
                c.pose = super::curve_end::onto_axle(&run.path, port, c.pose);
            }
        }
        // KB_SNAP_DEBUG: what each search saw, what won (and the runner-up) and how long it took.
        if std::env::var_os("KB_SNAP_DEBUG").is_some() {
            let ms = t.elapsed().as_secs_f64() * 1e3;
            let show = |c: &Candidate| format!("target {} score {:.1} at {:.1?}", c.target, c.score, c.pose.translation.to_array());
            eprintln!(
                "snap: px {px:.1}: {} fixed connectors, {} moving, {} candidates in {ms:.2} ms; best {}; next {}",
                p.world.len(),
                p.moving.port_count(),
                p.found.len(),
                p.found.first().map_or("none".into(), show),
                p.found.get(1).map_or("none".into(), show),
            );
        }
        // Over the selected part with a palette part: it shows where it would take that part's
        // place, unless it snaps onto that part (a plate stacked on the selected brick).
        p.over_replace =
            !p.free && p.replace.as_ref().is_some_and(|r| r.under(proj, px) && p.found.first().is_none_or(|c| c.part as usize != r.inst));
        if let Some(Ok((pose, _))) = p.replace.as_ref().filter(|_| p.over_replace).map(|r| r.fit.clone()) {
            p.found.clear();
            p.pose = pose;
            p.landing = None;
            p.landed_from = None;
            self.draw_placing(renderer);
            return;
        }
        p.pose = match p.snapped() {
            Some(c) => c.pose,
            None => {
                let current = chosen;
                let ground = DVec3::new(0.0, self.ground_y, 0.0);
                match floor_pose(proj, px, &current, self.ground_y, p.grid).or_else(|| grid_pose(proj, px, &current, ground, p.grid)) {
                    // On the ground: the set's lowest point rests on it.
                    Some(mut pose) if (pose.translation.y - self.ground_y).abs() < 1e-9 => {
                        // Bricks land on the stud grid, as on a baseplate (unless a finer grid
                        // was asked for).
                        if let Some(off) = p.moving.stud_offset(&pose).filter(|_| p.grid >= GRID) {
                            pose.translation.x += off.x;
                            pose.translation.z += off.y;
                        }
                        if let Some(bottom) = p.moving.lowest(&pose) {
                            pose.translation.y += self.ground_y - bottom;
                        }
                        pose
                    }
                    Some(pose) => pose,
                    None => p.pose,
                }
            }
        };
        self.land();
        self.draw_placing(renderer);
    }

    /// The overlap check for the moving set, once the model's collision world is ready (it is
    /// started on a worker the first time).
    fn overlap_check(&mut self) -> Option<OverlapCheck> {
        let ix = self.model.interference_world()?;
        let p = self.placing.as_ref()?;
        let conn = self.model.conn.as_ref()?;
        let (moving, parts): (Vec<usize>, Vec<(u32, DAffine3)>) = match &p.kind {
            PlaceKind::Move { insts, rel, .. } => {
                (insts.clone(), insts.iter().zip(rel).map(|(&i, r)| (self.model.loaded.instance_key[i], *r)).collect())
            }
            PlaceKind::New { lines, .. } => (Vec::new(), p.ghost_keys.iter().zip(lines).map(|(&k, (_, r))| (k, *r)).collect()),
        };
        let mut proxies: std::collections::HashMap<u32, Option<Arc<kb_collide::Proxy>>> = Default::default();
        let mut out = Vec::new();
        for (key, rel) in parts {
            if !rigid(&rel.matrix3) {
                continue;
            }
            let proxy = proxies
                .entry(key)
                .or_insert_with(|| self.model.low.get(key as usize).cloned().flatten().and_then(|m| m.proxy_at_rest()).map(Arc::new));
            // A part whose Low LOD mesh has not come yet: no check until it has.
            out.push((proxy.clone()?, rel));
        }
        let item_inst =
            ix.item_part.iter().map(|&g| conn.inst_of.get(g as usize).copied().filter(|i| !moving.contains(&(*i as usize)))).collect();
        Some(OverlapCheck { world: ix.world, item_inst, parts: out })
    }

    /// The overlap check (when on): the set slides from the pose shown to where it fits, or is
    /// marked blocked where it is. Off: it drops where it is shown.
    fn land(&mut self) {
        if !self.overlap {
            if let Some(p) = &mut self.placing {
                p.landing = None;
                p.landed_from = None;
            }
            return;
        }
        if self.placing.as_ref().is_some_and(|p| p.check.is_none()) {
            let check = self.overlap_check().map(Arc::new);
            if let Some(p) = &mut self.placing {
                p.check = check;
            }
        }
        let Some(p) = &mut self.placing else { return };
        let Some(check) = p.check.clone() else {
            p.landing = None;
            return;
        };
        let from = (p.pose, p.pick);
        if p.landed_from != Some(from) {
            p.landing = landing(Some(&check), &p.world, &p.moving, &p.found, p.pick, p.pose);
            p.landed_from = Some(from);
        }
        if let Some(l) = p.landing {
            p.pose = l.pose;
        }
    }

    /// Alt held or let go while placing (snapping off or on), or Shift / Ctrl or the building grid
    /// (the grid step; `None`: as it is): shown at once.
    pub fn set_place_free(&mut self, renderer: &mut Renderer, proj: &Projector, free: bool, grid: Option<f64>) {
        let Some(p) = &mut self.placing else { return };
        let grid = grid.unwrap_or(p.grid);
        if p.free == free && p.grid == grid {
            return;
        }
        p.free = free;
        p.grid = grid;
        if let Some(px) = p.last_px.filter(|_| p.followed) {
            p.last_px = None;
            self.place_hover(renderer, proj, px);
        }
    }

    /// The cursor left the view while a new set follows it: the set is hidden (let go now, it is
    /// dropped) until the cursor comes back.
    pub fn place_away(&mut self, renderer: &mut Renderer) {
        let Some(p) = &mut self.placing else { return };
        if p.is_move() || !p.followed {
            return;
        }
        p.followed = false;
        p.last_px = None;
        p.found.clear();
        p.over_replace = false;
        self.draw_placing(renderer);
    }

    /// Tab: the next candidate. Shift+Tab: the next handle. Left and right arrows: a quarter turn;
    /// up and down: a quarter tip towards or away from the viewer.
    #[allow(clippy::too_many_arguments)]
    pub fn place_key(&mut self, renderer: &mut Renderer, proj: &Projector, next_candidate: bool, next_handle: bool, roll: i32, tip: i32) {
        let Some(p) = &mut self.placing else { return };
        let Some(px) = p.last_px else { return };
        if next_candidate && !p.found.is_empty() {
            p.pick = (p.pick + 1) % p.found.len();
            p.pose = p.found[p.pick].pose;
            self.land();
            self.draw_placing(renderer);
            return;
        }
        if next_handle && p.moving.port_count() > 0 {
            p.handle = Some(p.handle.map_or(0, |h| (h + 1) % p.moving.port_count()));
            p.moving.grab = None;
        }
        // Turns and tips apply to the part as it is now, about the model's axes (never the
        // connection's): left/right about the vertical, up/down about a horizontal across the view.
        // Snapping keeps them.
        if roll != 0 {
            p.tilt = DMat3::from_axis_angle(TURN_AXIS, f64::from(roll) * std::f64::consts::FRAC_PI_2) * p.tilt;
        }
        if tip != 0 {
            let axis = tip_axis(View::ray(proj, px).1);
            p.tilt = DMat3::from_axis_angle(axis, f64::from(tip) * std::f64::consts::FRAC_PI_2) * p.tilt;
        }
        p.last_px = None;
        self.place_hover(renderer, proj, px);
    }

    /// Draws the moving set at its pose, and a mark where it connects.
    pub(super) fn draw_placing(&mut self, renderer: &mut Renderer) {
        let blocked = self.placing.as_ref().and_then(|p| p.landing).is_some_and(|l| l.blocked);
        if self.placing.as_ref().is_some_and(|p| p.shown_blocked != blocked) {
            self.show_blocked(renderer, blocked);
        }
        let Some(p) = &self.placing else { return };
        match &p.kind {
            PlaceKind::New { lines, .. } => {
                for (k, (_, rel)) in lines.iter().enumerate() {
                    renderer.set_instance_model(p.ghost_base + k, ghost_model(p, rel));
                }
                // The part it would replace is hidden while the new one shows in its place.
                if let Some(r) = &p.replace {
                    let model = if p.replaces() { glam::Mat4::ZERO } else { DMat4::from(self.model.instance_world(r.inst)).as_mat4() };
                    renderer.set_instance_model(r.inst, model);
                }
            }
            PlaceKind::Move { insts, rel, .. } => {
                for (&i, r) in insts.iter().zip(rel) {
                    renderer.set_instance_model(i, DMat4::from(p.pose * *r).as_mat4());
                }
                // Flexible parts on them follow.
                let moved: Vec<(usize, DAffine3)> = insts.iter().zip(rel).map(|(&i, r)| (i, p.pose * *r)).collect();
                self.draw_following(renderer, &moved);
            }
        }
        let Some(p) = &self.placing else { return };
        let cross = |q: glam::Vec3, s: f32, c: u32| {
            [
                (q - glam::Vec3::X * s, q + glam::Vec3::X * s, c),
                (q - glam::Vec3::Y * s, q + glam::Vec3::Y * s, c),
                (q - glam::Vec3::Z * s, q + glam::Vec3::Z * s, c),
            ]
        };
        let mut marks = Vec::new();
        if p.followed {
            // Snap targets: the other connections considered, small and blue.
            if self.show_snap_targets {
                let shown = p.landed().map(|c| c.point);
                let mut seen: Vec<DVec3> = Vec::new();
                for c in p.found.iter().filter(|c| Some(c.point) != shown) {
                    if seen.iter().all(|s| s.distance(c.point) > 2.0) && seen.len() < 24 {
                        seen.push(c.point);
                        marks.extend(cross(c.point.as_vec3(), 3.0, super::pack([90, 150, 255, 255])));
                    }
                }
            }
            // Where it connects: green, amber when the overlap check slid it there, red when
            // nothing near fits.
            if let Some(c) = p.landed() {
                let colour = match p.landing {
                    Some(l) if l.blocked => [240, 70, 60, 255],
                    Some(l) if l.slid => [250, 180, 40, 255],
                    _ => [60, 230, 90, 255],
                };
                marks.extend(cross(c.point.as_vec3(), 6.0, super::pack(colour)));
            }
        }
        renderer.set_marker_lines(&marks);
    }

    /// Draws the moving set red (it collides where it is and nothing near fits) or as it is.
    fn show_blocked(&mut self, renderer: &mut Renderer, blocked: bool) {
        let Some(p) = &mut self.placing else { return };
        p.shown_blocked = blocked;
        let red = if blocked { kb_render::INST_PROBLEM } else { 0 };
        match &p.kind {
            PlaceKind::New { lines, .. } => {
                for k in 0..lines.len() {
                    renderer.set_instance_flags(p.ghost_base + k, red);
                }
            }
            PlaceKind::Move { insts, .. } => {
                for &i in insts {
                    let sel = if self.selection.contains(&i) { kb_render::INST_SELECTED } else { 0 };
                    renderer.set_instance_flags(i, sel | red);
                }
            }
        }
    }

    /// Puts everything back: a new set's instances go, moved parts return.
    pub fn cancel_place(&mut self, renderer: &mut Renderer) {
        if self.placing.as_ref().is_some_and(|p| p.shown_blocked) {
            self.show_blocked(renderer, false);
        }
        let Some(p) = self.placing.take() else { return };
        renderer.set_marker_lines(&[]);
        self.end_following(renderer, false);
        match p.kind {
            PlaceKind::New { .. } => {
                renderer.set_instances(&self.renderer_instances());
                self.restore_flags(renderer);
            }
            PlaceKind::Move { insts, .. } => {
                for i in insts {
                    renderer.set_instance_model(i, DMat4::from(self.model.instance_world(i)).as_mat4());
                }
            }
        }
    }

    /// Commits the moving set where it is (one undo entry). The palette part placed is returned
    /// for the palette's recent list.
    pub fn commit_place(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<Option<PartName>, String> {
        if self.placing.as_ref().is_some_and(|p| p.shown_blocked) {
            self.show_blocked(renderer, false);
        }
        let Some(p) = &self.placing else { return Ok(None) };
        let pose = p.pose;
        if p.replaces()
            && let Some(plan) = p.replace.clone()
        {
            self.cancel_place(renderer);
            self.replaced = Some(self.apply_replace(renderer, lib, cache, store, &plan)?);
            return Ok(Some(plan.new));
        }
        // One part dropped in: the connector it is held by, for the Connect tool to pick.
        let held = p.handle.filter(|_| matches!(&p.kind, PlaceKind::New { lines, .. } if lines.len() == 1)).and_then(|h| {
            let at = p.moving.grab.or_else(|| p.moving.port(h).map(|port| port.middle()))?;
            Some((h, pose.transform_point3(at), self.model.conn_count))
        });
        match p.kind.clone() {
            PlaceKind::New { label, lines, part } => {
                let texts: Vec<String> = lines
                    .iter()
                    .map(|(text, rel)| {
                        let xform = pose * *rel;
                        kb_mesh::edit::restyle(text, &xform).unwrap_or_else(|| text.clone())
                    })
                    .collect();
                self.cancel_place(renderer);
                // A cable part (an extension wire, a device with its coiled wire) becomes a cable.
                if let [text] = &texts[..]
                    && let Some(placed) = self.place_cable_part(renderer, lib, cache, store, label, text)
                {
                    self.place_note = Some(placed?);
                    return Ok(part);
                }
                self.paste_at(renderer, lib, cache, store, label, &texts, DVec3::ZERO)?;
                self.connect_pick = held;
                Ok(part)
            }
            PlaceKind::Move { lines, insts, rel } => {
                let delta = pose * p.start.inverse();
                // Each level's lines take the move in their own submodel's frame.
                let locals: Vec<(DAffine3, BTreeSet<At>)> =
                    lines.iter().map(|(l, x)| (self.local_delta_in(*l, delta), x.clone())).collect();
                // Flexible parts that can't reach where the parts land come off them.
                let moved: Vec<(usize, DAffine3)> = insts.iter().zip(&rel).map(|(&i, r)| (i, pose * *r)).collect();
                let let_go = self.let_go_unreachable(&moved);
                self.placing = None;
                renderer.set_marker_lines(&[]);
                let still = delta.translation.length() < 1e-9
                    && (delta.matrix3 - glam::DMat3::IDENTITY).to_cols_array().iter().all(|v| v.abs() < 1e-12);
                self.end_following(renderer, !still);
                if delta.translation.length() < 1e-9
                    && (delta.matrix3 - glam::DMat3::IDENTITY).to_cols_array().iter().all(|v| v.abs() < 1e-12)
                {
                    return Ok(None);
                }
                self.edit(renderer, lib, cache, store, "Move", |tx| {
                    for (local, lines) in &locals {
                        for &at in lines {
                            let x = kb_editor::lines::transform(tx.doc(), at)?;
                            let cmd = kb_editor::lines::set_transform(tx.doc(), at, *local * x)?;
                            tx.apply(cmd)?;
                        }
                    }
                    // After the moves (a block's new lines would shift theirs): those no longer
                    // anchor it, so it is not bent to them again.
                    for (id, h) in &let_go {
                        if let Some(b) = kb_editor::helpers::find_block(tx.doc(), 0, id) {
                            kb_editor::helpers::replace(tx, &b, h)?;
                        }
                    }
                    Ok(())
                })?;
                // Say so: a wire (or axle) of a fixed length came off where it can't reach.
                if !let_go.is_empty() {
                    let names: Vec<String> = let_go
                        .iter()
                        .map(|(id, h)| match (h.curve.size, h.curve.part.is_empty()) {
                            (kb_editor::curve::Size::Length(l), false) => format!("{id} ({}, {l:.0} LDU)", h.curve.part),
                            (kb_editor::curve::Size::Length(l), true) => format!("{id} ({l:.0} LDU)"),
                            _ => id.clone(),
                        })
                        .collect();
                    self.place_note = Some(format!(
                        "Too far for {}: it can't stretch, so its end came off the part moved and stays where it was.",
                        names.join(", ")
                    ));
                }
                Ok(None)
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The default camera: above the model, looking down at it.
    fn projector(pitch: f32) -> Projector {
        let cam = kb_render::OrbitCamera { pitch, ..Default::default() };
        Projector::new(cam.view_proj(1.0), 0.0, 0.0, 800.0, 800.0)
    }

    /// Replays dragging a part of a real model along its own axis and logs what snapping does each
    /// step (the snapping half of `place_hover`, with the app's camera framing):
    /// `KB_REPLAY=model.ldr [KB_REPLAY_PART=instance] cargo test -p kb_app replay -- --ignored --nocapture`
    #[test]
    #[ignore]
    fn replay_drag_along_a_part() {
        let Some(path) = std::env::var_os("KB_REPLAY").map(std::path::PathBuf::from) else { return };
        let lib = crate::open_library(None).expect("library");
        let store = crate::load_store();
        let cache = kb_mesh::MeshCache::new(None);
        let loaded = crate::loader::scene_from_bytes(&lib, &store, Some(&path), &std::fs::read(&path).unwrap());
        let insts = &loaded.scene.instances;
        let part = std::env::var("KB_REPLAY_PART").ok().and_then(|s| s.parse().ok()).unwrap_or(insts.len() - 1);
        let snap = |i: usize| {
            let MeshKey::Library(name) = &insts[i].mesh else { return None };
            let m = cache.get(&lib, name, &kb_mesh::BakeSettings::default())?;
            let bounds = (DVec3::from(m.bounds_min.map(f64::from)), DVec3::from(m.bounds_max.map(f64::from)));
            Some((SnapPart { xform: insts[i].xform, data: store.resolve(&lib, name), bounds: Some(bounds) }, m.sphere))
        };
        // The camera as the app frames a model.
        let (mut lo, mut hi) = (glam::Vec3::splat(f32::MAX), glam::Vec3::splat(f32::MIN));
        let mut fixed = Vec::new();
        for i in 0..insts.len() {
            let s = snap(i);
            if let Some((sp, (c, r))) = &s {
                let c = DMat4::from(sp.xform).as_mat4().transform_point3(glam::Vec3::from(*c));
                lo = lo.min(c - glam::Vec3::splat(*r));
                hi = hi.max(c + glam::Vec3::splat(*r));
            }
            fixed.push(if i == part { None } else { s.map(|s| s.0) });
        }
        let mut cam = kb_render::OrbitCamera::default();
        cam.frame((lo + hi) * 0.5, (hi - lo).length() * 0.5);
        let (w, h) = (1000.0, 700.0);
        let proj = Projector::new(cam.view_proj(w / h), 0.0, 0.0, w, h);
        let world = SnapWorld::build(&fixed);
        let mut sp = snap(part).expect("a library part").0;
        let anchor = sp.xform;
        let sp_axis = sp.data.conns.first().map_or(DVec3::Y, |c| c.axis);
        sp.xform = DAffine3::IDENTITY;
        let mut moving = Moving::new(vec![sp]);
        // Picked up a little off its middle, towards one end of its first connector.
        let axis = (anchor.matrix3 * sp_axis).normalize_or_zero();
        let grab_world = anchor.translation + axis * 15.0;
        let px0 = Projector::screen(&proj, grab_world).unwrap();
        let handle = moving.nearest_port(&anchor, &proj, px0).or_else(|| moving.default_port());
        if let Some(hd) = handle {
            moving.grab_at(hd, &anchor, &proj, px0);
        }
        println!(
            "part {part}: {} fixed connectors, {} moving, handle {handle:?}, grab {:?}",
            world.len(),
            moving.port_count(),
            moving.grab
        );
        // Along the part's axis on screen, out and back, then side to side over where it is.
        let along = (Projector::screen(&proj, grab_world + axis * 10.0).unwrap() - px0).normalize_or_zero();
        let across = DVec2::new(-along.y, along.x);
        let mut path: Vec<DVec2> = (0..=40).chain((0..=40).rev()).map(|k| px0 + along * (f64::from(k) - 20.0) * 2.0).collect();
        path.extend((0..=40).map(|k| px0 + across * (f64::from(k) - 20.0) * 1.5));
        let mut pose = anchor;
        for px in path {
            let chosen = DAffine3 { matrix3: anchor.matrix3, translation: pose.translation };
            let found = candidates(&world, &moving, &chosen, px, &proj, handle, 0, kb_editor::snap::SnapOptions::default());
            let rel = px - px0;
            match found.first() {
                Some(c) => {
                    let flipped = (c.pose.matrix3 * sp_axis).dot(axis) < 0.0;
                    let second = found
                        .get(1)
                        .map_or(String::new(), |d| format!(" | next {:.1} t{} {:.0?}", d.score, d.target, d.pose.translation.to_array()));
                    println!(
                        "px {:+6.1} {:+6.1}: t{:<3} score {:6.1} at {:7.1?}{} ({} found){second}",
                        rel.x,
                        rel.y,
                        c.target,
                        c.score,
                        c.pose.translation.to_array(),
                        if flipped { " FLIPPED" } else { "" },
                        found.len()
                    );
                    pose = c.pose;
                }
                None => println!("px {:+6.1} {:+6.1}: nothing", rel.x, rel.y),
            }
        }
        // Right arrow four times where it was picked up: a placed part turns about the vertical (as
        // `place_key` does) and snapping keeps exactly that turn.
        let mut tilt = DMat3::IDENTITY;
        for k in 1..=4 {
            let axis = TURN_AXIS;
            tilt = DMat3::from_axis_angle(axis, std::f64::consts::FRAC_PI_2) * tilt;
            let chosen = DAffine3 { matrix3: tilt * anchor.matrix3, ..pose };
            let found = candidates(&world, &moving, &chosen, px0, &proj, handle, 0, kb_editor::snap::SnapOptions::default());
            let kept = found.first().is_some_and(|c| (c.pose.matrix3 - chosen.matrix3).to_cols_array().iter().all(|v| v.abs() < 1e-9));
            println!(
                "turn {k}: about {axis:.2}, {} found, best t{} at {:.1?}, orientation kept: {kept}",
                found.len(),
                found.first().map_or(u32::MAX, |c| c.target),
                found.first().map(|c| c.pose.translation.to_array())
            );
        }
    }

    #[test]
    fn a_colour_picked_while_placing_goes_to_the_new_lines() {
        let line = |c: u32| (format!("1 {c} 0 0 0 1 0 0 0 1 0 0 0 1 3701.dat"), DAffine3::IDENTITY);
        let mut new = PlaceKind::New { label: "Add part", lines: vec![line(71), line(0)], part: None };
        assert!(new.recolour(ColorCode(4)));
        let PlaceKind::New { lines, .. } = &new else { unreachable!() };
        assert_eq!(lines.iter().map(|l| l.0.clone()).collect::<Vec<_>>(), [line(4).0, line(4).0]);

        let mut moved = PlaceKind::Move { lines: Vec::new(), insts: vec![0], rel: vec![DAffine3::IDENTITY] };
        assert!(!moved.recolour(ColorCode(4)), "a move leaves the colour to the selection");
    }

    #[test]
    fn the_cursor_lands_on_the_floor_grid() {
        let proj = projector(0.55);
        // The middle of the view looks at the target, on the ground.
        let p = floor_pose(&proj, DVec2::new(400.0, 400.0), &DAffine3::IDENTITY, 0.0, GRID).unwrap();
        assert_eq!(p.translation, DVec3::ZERO);
        // Elsewhere: on the floor, on the grid.
        let p = floor_pose(&proj, DVec2::new(250.0, 600.0), &DAffine3::IDENTITY, 0.0, GRID).unwrap();
        assert_eq!(p.translation.y, 0.0);
        assert_eq!(p.translation.x % GRID, 0.0);
        assert_eq!(p.translation.z % GRID, 0.0);
        assert_ne!(p.translation, DVec3::ZERO);
    }

    #[test]
    fn above_the_horizon_there_is_no_floor() {
        // A camera looking almost level: the top of the view looks up, away from the floor.
        assert!(floor_pose(&projector(0.05), DVec2::new(400.0, 0.0), &DAffine3::IDENTITY, 0.0, GRID).is_none());
    }

    #[test]
    fn shift_and_ctrl_change_the_floor_grid() {
        let proj = projector(0.9);
        let px = DVec2::new(250.0, 600.0);
        for (shift, ctrl, step) in [(false, false, 10.0), (true, false, 1.0), (false, true, 20.0), (true, true, 8.0)] {
            assert_eq!(grid_for(10.0, shift, ctrl), step);
            let p = floor_pose(&proj, px, &DAffine3::IDENTITY, 0.0, step).unwrap().translation;
            for v in [p.x, p.z] {
                assert!(((v / step).round() * step - v).abs() < 1e-9, "{v} on a {step} grid");
            }
        }
        // A finer grid lands nearer the pointer's floor point than a coarser one.
        let at = |g| floor_pose(&proj, px, &DAffine3::IDENTITY, 0.0, g).unwrap().translation;
        let exact = at(1e-6);
        assert!(at(1.0).distance(exact) <= at(20.0).distance(exact));
        // The Free grid: where the pointer meets the floor.
        assert_eq!(grid_for(0.0, false, false), 0.0);
        assert!(at(0.0).distance(exact) < 1e-3);
    }

    /// A beam with five holes along Z (instance 0), a block (instance 1) on one side of hole 2,
    /// and a pin picked up over hole 2: the snap world, the moving pin, its candidates and the
    /// overlap check, with the block on the side the best candidate sticks out of.
    fn pin_by_a_block() -> (SnapWorld, Moving, Vec<Candidate>, OverlapCheck) {
        use kb_partdata::{Conn, ConnKind, Gender, ResolvedPart, SecKind, Section};
        let cyl = |gender, origin: DVec3, axis: DVec3, length: f64| Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl {
                gender,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length }],
                caps: (false, false),
                friction: false,
            },
        };
        let holes = (0..5).map(|i| cyl(Gender::Female, DVec3::new(20.0 * f64::from(i), 0.0, -10.0), DVec3::Z, 20.0)).collect();
        let beam = Arc::new(ResolvedPart { conns: holes, ..Default::default() });
        let block = Arc::new(ResolvedPart::default());
        let pin = Arc::new(ResolvedPart {
            conns: vec![cyl(Gender::Male, DVec3::ZERO, DVec3::Y, 20.0), cyl(Gender::Male, DVec3::new(0.0, 20.0, 0.0), DVec3::Y, 20.0)],
            ..Default::default()
        });
        let part = |data, xform| Some(SnapPart { xform, data, bounds: None });
        let world = SnapWorld::build(&[part(beam, DAffine3::IDENTITY), part(block, DAffine3::IDENTITY)]);
        let moving = Moving::new(vec![SnapPart { xform: DAffine3::IDENTITY, data: pin, bounds: None }]);
        struct Top;
        impl View for Top {
            fn screen(&self, p: DVec3) -> Option<DVec2> {
                Some(DVec2::new(p.x, p.z))
            }
            fn ray(&self, px: DVec2) -> (DVec3, DVec3) {
                (DVec3::new(px.x, -1000.0, px.y), DVec3::Y)
            }
        }
        let found =
            candidates(&world, &moving, &DAffine3::IDENTITY, DVec2::new(40.0, 0.0), &Top, None, 0, kb_editor::snap::SnapOptions::default());
        let front = pin_span(&found[0].pose).1 > 15.0;
        // The beam as a solid bar (the pin is in it, joined), the block 5 LDU off its face.
        let cuboid = |lo, hi| Arc::new(kb_collide::Proxy::cuboid(lo, hi, kb_collide::INSET));
        let (z0, z1) = if front { (15.0, 40.0) } else { (-40.0, -15.0) };
        let items = vec![
            kb_collide::Item { proxy: cuboid([-10.0, -10.0, -10.0], [90.0, 10.0, 10.0]), xform: DAffine3::IDENTITY, body: 0 },
            kb_collide::Item { proxy: cuboid([20.0, -10.0, z0], [60.0, 10.0, z1]), xform: DAffine3::IDENTITY, body: 0 },
        ];
        let check = OverlapCheck {
            world: Arc::new(kb_collide::World::new(items, Vec::new(), &|_, _| None)),
            item_inst: vec![Some(0), Some(1)],
            parts: vec![(cuboid([-6.0, 0.0, -6.0], [6.0, 40.0, 6.0]), DAffine3::IDENTITY)],
        };
        (world, moving, found, check)
    }

    /// The pin's ends along the holes (z).
    fn pin_span(pose: &DAffine3) -> (f64, f64) {
        let (a, b) = (pose.transform_point3(DVec3::ZERO).z, pose.transform_point3(DVec3::new(0.0, 40.0, 0.0)).z);
        (a.min(b), a.max(b))
    }

    #[test]
    fn a_colliding_drop_resolves_to_the_other_stop() {
        let (world, moving, found, check) = pin_by_a_block();
        let shown = found[0].pose;
        assert!(check.collides(&shown, &[0]), "the pin sticks into the block");
        assert!(!check.collides(&shown, &[0, 1]));
        let l = landing(Some(&check), &world, &moving, &found, 0, shown).unwrap();
        assert!(l.slid && !l.blocked, "{l:?}");
        // Half in from the other face of the same hole.
        let ((lo, hi), (lo2, hi2)) = (pin_span(&shown), pin_span(&l.pose));
        assert!((lo2 + hi).abs() < 1e-9 && (hi2 + lo).abs() < 1e-9, "{lo}..{hi} to {lo2}..{hi2}");
        assert!((l.pose.translation.x - 40.0).abs() < 1e-9);
        assert!(!check.collides(&l.pose, &[0]));
    }

    #[test]
    fn with_the_overlap_check_off_the_part_drops_in_place() {
        let (world, moving, found, _) = pin_by_a_block();
        assert_eq!(landing(None, &world, &moving, &found, 0, found[0].pose), None, "no landing: it drops where it is shown");
    }
}

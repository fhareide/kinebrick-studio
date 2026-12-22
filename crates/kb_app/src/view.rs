//! The loaded model as the renderer sees it: one slot per unique mesh, one instance per part.

use crate::conn_view::OverlayOptions;
use crate::loader::LoadedScene;
use kb_ldraw::{ColorCode, Library};
use kb_mech::BodyId;

/// How a click changes the selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum SelectMode {
    #[default]
    Replace,
    /// Shift: add the part.
    Add,
    /// Ctrl: add it, or take it out if it is selected.
    Toggle,
}

/// Which parts to show.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Isolation {
    #[default]
    All,
    /// Only parts that move (or can move, before anything is driven).
    MovingOnly,
    /// Moving parts normally, everything else as a faint ghost.
    MovingGhost,
}

/// Hiding parts, with Blender's keys: H the selection, Shift+H everything else, Alt+H shows all.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Hide {
    Selected,
    Others,
    ShowAll,
}
use glam::{DMat4, Vec3};
use kb_mesh::{Lod, MeshKey, PartMesh};
use kb_render::{INST_SELECTED, Instance, Renderer, SlotId};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::time::Instant;

pub(crate) mod cable_drop;
mod curve_end;
mod place;
mod replace;
mod submodel;
pub use curve_end::{Grip, Relax, TWIST_AXIS};
pub use submodel::Entered;
pub mod sink_bin;
mod transform;
pub use place::Placing;
pub use place::grid_for;
pub use replace::ReplacePlan;
pub use transform::{Mode as TransformMode, Transform};

pub use kb_sim::model::{BallStart, COLLIDE_TITLE, Model, Pour, SaveJob, SnapChoice, colours_of, pack};
use kb_sim::model::{editable, sphere_mesh};

/// What the instance flags depend on: the problem or placement row focused, the parts Edit
/// connections keeps solid and whether the rest hides (Close parts only), the isolation, the
/// drivers and the problems.
/// (The last is the overlaps shown as glass: their list's address.)
type ViewSig = (Option<usize>, (Option<Vec<usize>>, bool), Isolation, usize, usize, bool, usize);

/// The undo label of *Paste as unique copy*: [`ModelView::paste_at`] then makes the pasted
/// submodels unique.
pub const PASTE_UNIQUE: &str = "Paste as unique copy";

pub struct ModelView {
    /// The model and its simulation (the engine side); the view derefs to it.
    pub model: Model,
    slots: Vec<SlotId>,
    pub started: Instant,
    /// The selected part the inspector shows (the last one clicked).
    pub selected: Option<usize>,
    /// Every selected instance (a part's pieces, or in Build a submodel's parts, together).
    pub selection: BTreeSet<usize>,
    /// Selected parts taken at another level than the one being edited (clicks taking parts:
    /// Ctrl or Shift+click on a part inside a submodel with parts outside it selected, or the
    /// other way round): each with the submodel it is a line of (`None`: the model itself).
    /// Edits change each part in its own file.
    pub other_levels: BTreeMap<usize, Option<u32>>,
    /// Build mode: nothing runs, the mechanism sits at rest and clicks select parts to edit.
    /// Simulate is drive drag, play and balls.
    pub build: bool,
    /// Build: the timeline plays (Space) to check the motion, with editing locked; stopping it
    /// puts every part back at rest, so the build pose never changes.
    pub build_play: bool,
    /// Build: a part or the selection following the cursor (E3).
    pub placing: Option<Placing>,
    /// The palette's chosen part: what Replace puts in the selected part's place.
    pub replace_with: Option<kb_ldraw::PartName>,
    /// What the last placing click did when it replaced a part (for the status line).
    pub replaced: Option<String>,
    /// How snapping reaches and weighs (the app's settings).
    pub snap_options: kb_editor::snap::SnapOptions,
    /// The overlap check (the app's setting): a drop that would cut into a part slides to where it
    /// fits (`place::land`).
    pub overlap: bool,
    /// Build: a click takes only the clicked part, going into (or out of) the submodel it is a line
    /// of; off, it takes the whole submodel placed at the level being edited (the Select tool's
    /// toggle, the app's setting).
    pub select_parts: bool,
    /// A click takes the clicked part's whole body, every part locked to it (the Select tool's
    /// Body toggle, for the session); the Selection pane then shows the body, not the part.
    pub pick_bodies: bool,
    /// While placing, mark the other connections the snap considered (the Snap targets overlay).
    pub show_snap_targets: bool,
    /// The ground plane's height (LDU, +Y is down): 0, or the model's lowest point below that.
    pub ground_y: f64,
    /// What the ground grid was last drawn for (the model's footprint and height).
    ground_sig: Option<[i64; 5]>,
    /// Original (main, edge) colours, restored when overlays change.
    base_colours: Vec<(u32, u32)>,
    /// Bodies drawn away from their rest pose (so they are put back on reset).
    moved: Vec<bool>,
    /// Index into `problems` being focused (everything else fades).
    pub focus: Option<usize>,
    /// What *Convert pneumatics* would make run (`Some(None)`: worked out, nothing).
    pub pneumatics: Option<Option<crate::pneumatic_convert::Offer>>,
    /// How many sets of loose shock, actuator, cylinder or pump pieces *Make pieces whole* would
    /// swap (worked out with the connections).
    pub loose_sets: usize,
    /// The parts the model names that the library lacks ([`crate::missing_parts`]).
    pub missing: crate::missing_parts::Info,
    /// The parts the model names by numbers the library has moved ([`crate::moved_parts`]).
    pub moved_parts: Vec<crate::moved_parts::Moved>,
    /// LDCad flexible axles the Checks tab offers to convert ([`crate::flex_axle_convert`]).
    pub flex_axle_sets: usize,
    /// Opening converted shocks: the flexible axles convert once the connections are rebuilt.
    pub axles_pending: bool,
    /// Converting on open: pneumatics converted, the loose pieces swapped once the connections
    /// are rebuilt (the note so far).
    pub convert_pending: Option<String>,
    pub isolation: Isolation,
    /// Instances hidden with H (not drawn, not picked; the view only, not saved).
    pub hidden: BTreeSet<usize>,
    /// The next paste is *Paste as unique copy* (set by the menu, which asks for the clipboard).
    pub paste_unique: bool,
    /// The last undo or redo moved or recoloured a hidden part: nothing shows for it in the view.
    pub hidden_edited: bool,
    /// Build: the submodel placement being edited in context (double-click enters, Esc leaves).
    pub entered: Option<Entered>,
    /// Build, a click that takes only the part: the deeper submodel that part is a line of,
    /// edited in place (the view stays where it is, nothing is dimmed or locked). Edits go to it
    /// while the selection lasts.
    pub inline: Option<Entered>,
    /// Edit connections: the instance under the pointer (lit up, its link shown).
    pub link_hover: Option<usize>,
    /// A clip's `linkhover:` set it: the pointer doesn't clear it.
    pub link_hover_pinned: bool,
    /// Inside a submodel, the rest is dimmed (the View menu's setting).
    dim_outside: bool,
    /// What the instance flags were last computed for.
    view_sig: Option<ViewSig>,
    /// The ranges written next to the fans, rings and bands now on screen.
    pub motion_labels: Vec<crate::motion::Label>,
    pub snap_focus: Option<usize>,
    pub snap_after: bool,
    /// The focused problem's preview: After shows the parts its fix links in green.
    pub problem_after: bool,
    /// The placement check runs once by itself when the model has loaded.
    pub snap_on_load: bool,
    /// Instances drawn at a previewed position (put back when the preview changes).
    snap_previewed: Vec<usize>,
    /// Model diff: this model compared with an earlier version (drawn alongside).
    pub diff: Option<crate::diff::DiffView>,
    diff_previewed: Vec<usize>,
    ball_view: Option<BallView>,
    /// While balls run, draw the ball-run helpers (input, sink, drop area, bins); the app keeps
    /// it in step with the setting. They always show while the input and sink are placed.
    pub ball_helpers: bool,
    /// Whether the running ball setup's helpers are drawn now (`None`: not drawn for this run yet).
    helpers_drawn: Option<bool>,
    /// What the last connection change did, for the Connections section.
    pub connection_note: Option<String>,
    /// Edit connections mode: the focused part's links drawn on the model.
    pub links: Option<crate::links::Mode>,
    /// Edit connections: *Close parts only*, the parts away from the focus hidden instead of
    /// greyed. It follows the focus and hides nothing for real (`hidden` is untouched).
    pub links_close: bool,
    /// The renderer's instance list was rebuilt (overlay colours must be applied again).
    instances_rebuilt: bool,
    /// The bin the ball run's sink is shown as.
    pub sink_bin: sink_bin::State,
    /// *Wrap with chain*: the chain being placed (clicks flip its wheels).
    pub chain: Option<crate::chain_ui::Session>,
    /// *Turn on pivot*: the turn in progress (the pointer turns it).
    pub pivot: Option<crate::pivot::PivotTurn>,
    /// R with no joint to turn on: the selection's pins, holes and axles, to click the one to
    /// turn about.
    pub turn_pick: Option<Vec<crate::turn_about::Point>>,
    /// The connector picked to turn about (R's pick, or the Rotate tool's dots).
    pub turn_about: Option<crate::turn_about::About>,
    /// The Connect tool's picks and choices (while it is the tool, in Build).
    pub connect: Option<crate::connect_ui::Connecting>,
    /// A part just dropped in: the connector it was held by, where (model space), and the
    /// connectivity count then; the Connect tool picks that point once connectivity built after
    /// the drop gives the part its points.
    pub connect_pick: Option<(usize, glam::DVec3, u64)>,
    /// G or R in progress: the placing set follows it (`placing` holds the set).
    pub transform: Option<Transform>,
    /// The fitted pieces of the connectivity (`ConnView::fitted`) are drawn where they are.
    fitted_shown: bool,
    /// The instances Connect just placed, to fit into an opening once the connectivity is in
    /// again ([`ModelView::after_connect`]).
    fit_after_connect: Option<Vec<usize>>,
    /// *Add band*: the band being placed (`U`/`I` change its size).
    pub band: Option<crate::band_ui::Session>,
    /// The Limits pane's selected limit (index into the mechanism's limits), drawn in the view.
    pub limit_focus: Option<usize>,
    /// Physics tab, **Make cam**: the parts picked as the cam's driver (instance indices),
    /// waiting for the parts it pushes.
    pub cam_driver: Vec<usize>,
    /// **Make cam** from the menu: the parts selected next are taken as the driver (when none is
    /// set), then as what it pushes, and the cam is made at once.
    pub cam_prompt: bool,
    /// The selection **Make cam** from the menu looked at last (it acts when it changes).
    pub cam_seen: BTreeSet<usize>,
    /// *Flexible axle* or *Hose*: the part being bent in (`U`/`I` change its length).
    pub curve: Option<crate::curve_ui::Session>,
    /// Build: a flexible part's end being dragged by its grip.
    pub curve_end: Option<curve_end::EndDrag>,
    /// Build, *Edit hose* / *Edit tube*: the flexible part (helper id) whose points are being
    /// edited: its points show, a double-click or N adds one.
    pub point_edit: Option<String>,
    /// *Draw floor path*: clicks on the floor add points to the `PATH` override.
    pub path_draw: Option<crate::path_draw::PathDraw>,
    /// The selection last seen by [`ModelView::points_follow_selection`], to see it change.
    points_seen: BTreeSet<usize>,
    /// The point (its index in the edited part's guides) last clicked, dragged or added: it
    /// carries the Move arrows.
    pub point_focus: Option<usize>,
    /// Its handles are rings (R: turning the way the path runs through it), not arrows (G).
    pub point_turn: bool,
    /// Build: a shock absorber's end being dragged onto a pin by its grip.
    pub shock_end: Option<crate::shock_ui::ShockDrag>,
    /// A universal joint's free end dragged onto an axle, or bent by its ring.
    pub ujoint_end: Option<crate::ujoint_ui::UDrag>,
    /// What placing or moving did besides (a cable part became a cable, a wire came off a part
    /// it can't reach): the app shows it and takes it.
    pub place_note: Option<String>,
    /// Build: flexible parts on parts being moved, drawn bent to them as they go, and the library
    /// to draw them with.
    following: Vec<curve_end::Following>,
    following_lib: Option<Arc<Library>>,
    /// Simulate: the model's flexible axles and hoses, following their ends (`None`: not looked
    /// up yet).
    pub curves: Option<Vec<crate::curve_sim::Live>>,
    /// Simulate: the model's shock absorbers, their springs following their pins (`None`: not
    /// looked up yet).
    pub shocks: Option<Vec<crate::shock_sim::Live>>,
    /// Simulate: the angle each flexible axle ([`kb_sim::conn_view::ConnView::flex_spins`]) was
    /// last drawn turned to.
    pub flex_spins: Vec<f64>,
    /// Controllers drawn with their switch or dial at its setting.
    pub poses: crate::control_pose::Poses,
    /// Motors drawn with their output piece turned.
    pub rotors: crate::motor_pose::Rotors,
    /// Build's Drive mode: a controller switched on runs its motors there (Drive mode stays on).
    pub drive_run: bool,
    /// Build's Drive mode is on: hoses and tubes settle, and Keep pose saves them as they lie.
    pub driving: bool,
    /// Shapes Keep pose just saved, by member file: the curves found after it start from them.
    pub curve_seeds: kb_editor::curve::KeptShapes,
    /// *Relax* on the hose, tube or cable whose points are being edited, while it is held.
    pub relaxing: Option<Relax>,
    /// Scripted runs: Relax is held this many more frames.
    pub relax_frames: u32,
}

/// The renderer side of balls: a slot for each kind of ball and a pool of instances after the
/// model's.
#[derive(Debug, Clone)]
struct BallView {
    /// Each kind of ball (basketball, soccer ball): its slot and its main and edge colours. The
    /// balls take them in turn.
    kinds: Vec<(SlotId, u32, u32)>,
    /// The ball mesh's centre in its own frame (LDU).
    center: glam::DVec3,
    /// First pool instance, and how many there are (balls past that are not drawn).
    base: usize,
    cap: usize,
    /// Pool instances shown last frame.
    shown: usize,
    /// A level's balls once delivered (resting in the goal).
    delivered: (u32, u32),
}

/// Where a ball of the run draws: its rotation (row-major) and place, its mesh centred on `center`.
pub fn ball_model(r: &[[f64; 3]; 3], p: &[f64; 3], center: glam::DVec3) -> glam::Mat4 {
    let rot = glam::DMat3::from_cols(
        glam::DVec3::new(r[0][0], r[1][0], r[2][0]),
        glam::DVec3::new(r[0][1], r[1][1], r[2][1]),
        glam::DVec3::new(r[0][2], r[1][2], r[2][2]),
    );
    let xf = glam::DAffine3::from_mat3_translation(rot, glam::DVec3::from(*p)) * glam::DAffine3::from_translation(-center);
    DMat4::from(xf).as_mat4()
}

/// How the balls of a run look, in turn: the part drawn, and its colour (Minifig Basketball with
/// Black Spokes in orange, Minifig Soccer Ball with Black Pentagons in white).
const BALL_LOOKS: [(&str, u32); 2] = [("43702p01.dat", 25), ("72824p01.dat", 15)];

/// A ball part's mesh moved and scaled to a sphere of radius `r` (LDU) around `c`.
fn fit_ball(mesh: &kb_mesh::PartMesh, c: glam::DVec3, r: f64) -> kb_mesh::PartMesh {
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

/// A level's balls once frozen: orange in play, bright green once delivered.
const LEVEL_BALL_COLOURS: [u32; 2] = [25, 10];
/// The submodel *Freeze model* puts the balls in (numbered when the model has one already).
pub const FROZEN_BALLS: &str = "frozen-balls.ldr";

/// The LDraw lines of the balls of a frame, each the ball part where the ball is, turned as it
/// has rolled, in the colour it is drawn in (orange or white, as its basketball or soccer ball). `center` is the ball mesh's centre in its own frame.
pub fn frozen_ball_lines(
    part: &kb_ldraw::PartName,
    balls: &[([[f64; 3]; 3], [f64; 3])],
    delivered: &[bool],
    level: bool,
    center: glam::DVec3,
) -> Vec<String> {
    balls
        .iter()
        .enumerate()
        .map(|(k, (r, p))| {
            let colour = if level {
                LEVEL_BALL_COLOURS[usize::from(delivered.get(k).copied().unwrap_or(false))]
            } else {
                BALL_LOOKS[k % BALL_LOOKS.len()].1
            };
            let rot = glam::DMat3::from_cols(
                glam::DVec3::new(r[0][0], r[1][0], r[2][0]),
                glam::DVec3::new(r[0][1], r[1][1], r[2][1]),
                glam::DVec3::new(r[0][2], r[1][2], r[2][2]),
            );
            let xform = glam::DAffine3::from_mat3_translation(rot, glam::DVec3::from(*p)) * glam::DAffine3::from_translation(-center);
            kb_ldraw::format_line(&kb_ldraw::Line::Ref { color: ColorCode(colour), xform, file: part.clone() })
        })
        .collect()
}

/// Balls drawn at most (the rest are simulated but not shown).
const BALL_POOL: usize = 400;

/// Outlines for a ball setup (model space): every bin found yellow, the input bins green, the
/// sinks blue, the sources' drop areas red.
fn ball_markers(s: &crate::ball_run::Setup) -> Vec<(Vec3, Vec3, u32)> {
    let mut out = Vec::new();
    let mut cuboid = |lo: [f64; 3], hi: [f64; 3], c: [u8; 4]| {
        let c = pack(c);
        let p =
            |i: usize| Vec3::new([lo[0], hi[0]][i & 1] as f32, [lo[1], hi[1]][(i >> 1) & 1] as f32, [lo[2], hi[2]][(i >> 2) & 1] as f32);
        for (a, b) in [(0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7)] {
            out.push((p(a), p(b), c));
        }
    };
    for b in &s.bins {
        cuboid([b.lo[0], b.rim_y, b.lo[1]], [b.hi[0], b.floor_y, b.hi[1]], [230, 200, 40, 255]);
    }
    for z in &s.setup.bins {
        cuboid(z.lo, z.hi, [40, 210, 60, 255]);
    }
    for z in &s.setup.sinks {
        cuboid(z.lo, z.hi, [60, 120, 255, 255]);
    }
    for src in &s.setup.sources {
        let r = src.spread.max(10.0);
        cuboid([src.at[0] - r, src.at[1] - 2.0, src.at[2] - r], [src.at[0] + r, src.at[1] + 2.0, src.at[2] + r], [230, 40, 40, 255]);
    }
    out
}

/// How [`ModelView::set_selection_pose`] turns the selected part: as it is, or to this matrix.
#[derive(Debug, Clone, Copy)]
pub enum Turned {
    Kept,
    To(glam::DMat3),
}

/// The engine side reads through: `view.conn`, `view.mech`, … are the model's.
impl ModelView {
    pub fn new(loaded: LoadedScene, renderer: &mut Renderer, lib: &Library, started: Instant) -> Self {
        let slots: Vec<SlotId> = loaded.keys.iter().map(|_| renderer.create_slot()).collect();
        let instances: Vec<Instance> = loaded
            .scene
            .instances
            .iter()
            .zip(&loaded.instance_key)
            .enumerate()
            .map(|(i, (inst, &k))| {
                let (color, edge) = colours_of(lib, inst.color);
                Instance { slot: slots[k as usize], model: DMat4::from(inst.xform).as_mat4(), color, edge, pick: i as u32 + 1, flags: 0 }
            })
            .collect();
        let base_colours = instances.iter().map(|i| (i.color, i.edge)).collect();
        renderer.set_instances(&instances);
        let mut model = Model::new(loaded);
        // The library's colours, for what the hubs' colour sensors see.
        model.colours = std::sync::Arc::new(lib.colours().clone());
        Self {
            missing: crate::missing_parts::Info::of(&model.loaded.scene),
            moved_parts: crate::moved_parts::find(&model.loaded.scene, lib),
            model,
            slots,
            started,
            selected: None,
            selection: BTreeSet::new(),
            other_levels: BTreeMap::new(),
            build: false,
            build_play: false,
            placing: None,
            replace_with: None,
            replaced: None,
            snap_options: Default::default(),
            overlap: true,
            select_parts: false,
            pick_bodies: false,
            show_snap_targets: false,
            ground_y: 0.0,
            ground_sig: None,
            base_colours,
            moved: Vec::new(),
            focus: None,
            pneumatics: None,
            loose_sets: 0,
            flex_axle_sets: 0,
            axles_pending: false,
            convert_pending: None,
            isolation: Isolation::All,
            hidden: BTreeSet::new(),
            paste_unique: false,
            hidden_edited: false,
            entered: None,
            link_hover: None,
            link_hover_pinned: false,
            inline: None,
            dim_outside: true,
            view_sig: None,
            motion_labels: Vec::new(),
            snap_focus: None,
            snap_after: true,
            problem_after: false,
            snap_on_load: true,
            snap_previewed: Vec::new(),
            diff: None,
            diff_previewed: Vec::new(),
            ball_view: None,
            ball_helpers: false,
            helpers_drawn: None,
            links: None,
            links_close: false,
            connection_note: None,
            instances_rebuilt: false,
            sink_bin: Default::default(),
            chain: None,
            pivot: None,
            turn_pick: None,
            turn_about: None,
            connect: None,
            connect_pick: None,
            transform: None,
            fitted_shown: true,
            fit_after_connect: None,
            band: None,
            limit_focus: None,
            cam_driver: Vec::new(),
            cam_prompt: false,
            cam_seen: BTreeSet::new(),
            curve: None,
            curve_end: None,
            point_edit: None,
            path_draw: None,
            points_seen: BTreeSet::new(),
            point_focus: None,
            point_turn: false,
            shock_end: None,
            ujoint_end: None,
            place_note: None,
            following: Vec::new(),
            following_lib: None,
            curves: None,
            shocks: None,
            flex_spins: Vec::new(),
            poses: Default::default(),
            rotors: Default::default(),
            drive_run: false,
            driving: false,
            curve_seeds: Default::default(),
            relaxing: None,
            relax_frames: 0,
        }
    }

    /// True once after the renderer's instance list was rebuilt (a ball run started): overlay
    /// colours such as the body colours must be applied again.
    pub fn take_instances_rebuilt(&mut self) -> bool {
        std::mem::take(&mut self.instances_rebuilt)
    }

    /// Whether a ball run can start: the mechanism is built and every Low LOD mesh is in, and the
    /// model is not being compared (the comparison owns the extra instances).
    pub fn can_run_balls(&self) -> bool {
        self.model.mech.is_some() && self.model.conn.is_some() && self.model.low.iter().all(Option::is_some) && self.diff.is_none()
    }

    /// Starts a ball run from the current mechanism (its drivers, or the motors). A worker first
    /// looks for the bins and the setup saved for the model; with none saved, or with `choose`, the
    /// user then picks where to pour ([`ModelView::pour`]).
    pub fn start_balls(
        &mut self,
        renderer: &mut Renderer,
        lib: &Library,
        cache: &kb_mesh::MeshCache,
        store: &kb_partdata::PartDataStore,
        start: BallStart,
    ) {
        self.stop_balls(renderer);
        if !self.can_run_balls() {
            return;
        }
        let Some((part, radius)) = self.model.prepare_balls(lib, cache, store, start) else { return };
        self.ensure_ball_view(renderer, lib, cache, &part, radius);
    }

    /// The ball mesh, once per model.
    fn ensure_ball_view(
        &mut self,
        renderer: &mut Renderer,
        lib: &Library,
        cache: &kb_mesh::MeshCache,
        part: &kb_ldraw::PartName,
        radius: f64,
    ) {
        if self.ball_view.is_none() {
            // The ball part's middle, so a run's poses place the balls as before.
            let center =
                cache.get(lib, part, &kb_mesh::BakeSettings { lod: Lod::Normal, ..Default::default() }).map_or(glam::DVec3::ZERO, |mesh| {
                    (glam::DVec3::from(mesh.bounds_min.map(f64::from)) + glam::DVec3::from(mesh.bounds_max.map(f64::from))) * 0.5
                });
            // Orange basketballs and white soccer balls in turn: the library's printed minifig
            // balls, each made the size of the simulated ball (the run's own part where the
            // library lacks one).
            let kinds = BALL_LOOKS
                .iter()
                .map(|&(name, colour)| {
                    let slot = renderer.create_slot();
                    let look = kb_ldraw::PartName::new(name);
                    // Low LOD too: balls are small on screen, so most of them draw at Low, and a
                    // plain sphere there would lose the print (a soccer ball looked like a white
                    // basketball). The part is a sphere of the ball's size, as the balls collide,
                    // and no dearer to draw than the plain sphere (720-768 triangles each).
                    for (lod, bake) in [(Lod::Low, Lod::Normal), (Lod::Normal, Lod::Normal), (Lod::High, Lod::High)] {
                        let settings = kb_mesh::BakeSettings { lod: bake, ..Default::default() };
                        match cache.get(lib, &look, &settings).or_else(|| cache.get(lib, part, &settings)) {
                            Some(mesh) => renderer.set_slot_lod(slot, lod, &fit_ball(&mesh, center, radius)),
                            None if lod == Lod::Low => renderer.set_slot_lod(slot, lod, &sphere_mesh(center, radius)),
                            None => {}
                        }
                    }
                    let (color, edge) = colours_of(lib, ColorCode(colour));
                    (slot, color, edge)
                })
                .collect();
            // In a level, bright green once delivered.
            let delivered = colours_of(lib, ColorCode(10));
            self.ball_view = Some(BallView { kinds, center, base: 0, cap: BALL_POOL, shown: 0, delivered });
        }
    }

    /// What a Fast video needs to run balls of its own, leaving any run on screen alone.
    pub fn ball_clip(
        &mut self,
        renderer: &mut Renderer,
        lib: &Library,
        cache: &kb_mesh::MeshCache,
        store: &kb_partdata::PartDataStore,
    ) -> Option<crate::fast::BallClip> {
        if !self.can_run_balls() {
            return None;
        }
        let (input, part, radius) = self.model.ball_input(lib, cache, store)?;
        self.ensure_ball_view(renderer, lib, cache, &part, radius);
        let bv = self.ball_view.as_ref()?;
        Some(crate::fast::BallClip { input, kinds: bv.kinds.clone(), center: bv.center, delivered: bv.delivered, cap: bv.cap })
    }

    /// Pours where a ray (model LDU, from a click) meets the frame: the input and sink boxes for
    /// that spot become the draft to adjust. False if the ray misses the model.
    pub fn pour_at_ray(&mut self, renderer: &mut Renderer, origin: [f64; 3], dir: [f64; 3]) -> bool {
        let Some(pour) = &self.model.pour else { return false };
        let Some(setup) = pour.prep.setup_at_ray(origin, dir) else { return false };
        self.set_draft(renderer, setup);
        true
    }

    /// The detected input (the green outline) becomes the draft; without `adjust` the run starts
    /// at once and nothing is saved (`--play-balls`).
    pub fn pour_detected(&mut self, renderer: &mut Renderer, adjust: bool) {
        let Some(setup) = self.model.pour.as_ref().and_then(|p| p.prep.det.setup.clone()) else { return };
        if adjust {
            self.set_draft(renderer, setup);
        } else if let Some(pour) = self.model.pour.take() {
            self.run_balls(renderer, pour.prep, setup, pour.start);
        }
    }

    /// The saved setup becomes the draft.
    pub fn pour_saved(&mut self, renderer: &mut Renderer) {
        if let Some(setup) = self.model.pour.as_ref().and_then(|p| p.prep.saved.clone()) {
            self.set_draft(renderer, setup);
        }
    }

    /// Back to clicking where to pour.
    pub fn pour_pick_again(&mut self, renderer: &mut Renderer) {
        if let Some(p) = &mut self.model.pour {
            p.draft = None;
            let preview = crate::ball_run::Setup { setup: p.prep.det.setup.clone().unwrap_or_default(), bins: p.prep.det.bins.clone() };
            renderer.set_marker_lines(&ball_markers(&preview));
        }
    }

    fn set_draft(&mut self, renderer: &mut Renderer, setup: kb_physics::BallSetup) {
        let Some(p) = &mut self.model.pour else { return };
        p.draft = Some(editable(setup, p.radius()));
        p.selected = Pour::INPUT;
        // The draft's boxes are drawn by the editor; the markers keep only the bins found.
        let found = crate::ball_run::Setup { setup: kb_physics::BallSetup::default(), bins: p.prep.det.bins.clone() };
        renderer.set_marker_lines(&ball_markers(&found));
    }

    /// Saves the draft and starts the run. A model with its own ball run lines (written by an
    /// agent or by hand) gets the choice in them, an edit to undo and save: those lines come
    /// before the sidecar, so a choice saved only there went back to the lines' next time.
    pub fn pour_start(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) {
        let Some(setup) = self.model.pour.as_mut().and_then(|p| p.draft.take()) else { return };
        let own_lines = self.model.pour.as_ref().is_some_and(|p| p.prep.input.model_setup.is_some());
        if own_lines && self.within().is_none() {
            let meta = kb_sim::agent_edit::MetaLines {
                drop: vec!["BALLSOURCE", "BALLSINK"],
                lines: kb_sim::balls::setup_lines(&setup),
                lock: false,
            };
            self.model.ball_note =
                Some(match self.edit(renderer, lib, cache, store, "Where to pour", |tx| crate::live_edit::write_meta(tx, &meta)) {
                    Ok(_) => "Saved where to pour in the model's ball run lines: save the model to keep it.".into(),
                    Err(e) => format!("Could not change the model's ball run lines: {e}"),
                });
            if let Some(pour) = self.model.pour.take() {
                self.run_balls(renderer, pour.prep, setup, pour.start);
            }
            return;
        }
        self.pour_with(renderer, setup);
    }

    pub fn cancel_pour(&mut self, renderer: &mut Renderer) {
        if self.model.pour.take().is_some() {
            renderer.set_marker_lines(&[]);
        }
    }

    fn pour_with(&mut self, renderer: &mut Renderer, setup: kb_physics::BallSetup) {
        let Some(pour) = self.model.pour.take() else { return };
        self.model.save_pour(&setup);
        self.run_balls(renderer, pour.prep, setup, pour.start);
    }

    /// Starts the run itself: the ball pool goes after the model's instances.
    fn run_balls(&mut self, renderer: &mut Renderer, prep: crate::ball_run::Prepared, setup: kb_physics::BallSetup, start: BallStart) {
        if self.ball_view.is_none() {
            return;
        }
        let mut list = self.renderer_instances();
        let bv = self.ball_view.as_mut().expect("ball view");
        bv.base = list.len();
        bv.shown = 0;
        for k in 0..bv.cap {
            let (slot, color, edge) = bv.kinds[k % bv.kinds.len()];
            list.push(Instance { slot, model: glam::Mat4::IDENTITY, color, edge, pick: 0, flags: kb_render::INST_HIDDEN });
        }
        renderer.set_instances(&list);
        self.view_sig = None;
        self.apply_view(renderer);
        self.instances_rebuilt = true;
        // The timeline drives the run's mechanism, from where it is now.
        let run = match start.cache {
            Some(ahead) => crate::ball_run::BallRun::start_cached(
                prep,
                setup,
                start.looped,
                start.feed,
                start.count,
                crate::ball_run::CacheOpts { ahead: f64::from(ahead), dir: Some(crate::cache_dir().join("ball-runs")) },
                Some(self.model.timeline.clone()),
            ),
            None => {
                let run = crate::ball_run::BallRun::start(prep, setup, start.looped, start.feed, start.count);
                run.set_timeline(self.model.timeline.clone());
                run
            }
        };
        self.model.balls = Some(run);
        self.model.ball_start = start;
        self.model.playing = false;
        // The pour's boxes go; the run's helpers show once its setup is known, if asked for.
        self.helpers_drawn = None;
        renderer.set_marker_lines(&[]);
    }

    /// Stops the ball run (or its preparing, or the pick): the balls and markers go; the
    /// mechanism stays where the run left it.
    pub fn stop_balls(&mut self, renderer: &mut Renderer) {
        self.model.ball_prep = None;
        self.cancel_pour(renderer);
        if self.model.balls.take().is_none() {
            return;
        }
        if let Some(bv) = &mut self.ball_view {
            for k in 0..bv.shown {
                renderer.set_instance_flags(bv.base + k, kb_render::INST_HIDDEN);
            }
            bv.shown = 0;
        }
        renderer.set_marker_lines(&[]);
    }

    /// Takes the run's latest frame: poses the mechanism, moves the balls, draws the markers.
    pub fn poll_balls(&mut self, renderer: &mut Renderer) {
        // Prepared: run the saved setup, or ask where to pour.
        if let Some((rx, start)) = &self.model.ball_prep
            && let Ok(result) = rx.try_recv()
        {
            let start = *start;
            self.model.ball_prep = None;
            match result {
                Ok(prep) => match prep.saved.clone().filter(|_| !start.choose) {
                    Some(setup) => self.run_balls(renderer, prep, setup, start),
                    None => {
                        let preview =
                            crate::ball_run::Setup { setup: prep.det.setup.clone().unwrap_or_default(), bins: prep.det.bins.clone() };
                        renderer.set_marker_lines(&ball_markers(&preview));
                        self.model.pour = Some(Pour { prep, start, draft: None, selected: Pour::INPUT });
                    }
                },
                Err(e) => self.model.ball_note = Some(e),
            }
        }
        let Some(run) = &mut self.model.balls else { return };
        let new = run.poll();
        if let Some(s) = &run.setup
            && self.helpers_drawn != Some(self.ball_helpers)
        {
            renderer.set_marker_lines(&if self.ball_helpers { ball_markers(s) } else { Vec::new() });
            self.helpers_drawn = Some(self.ball_helpers);
        }
        if !new {
            return;
        }
        self.model.apply_ball_frame();
        let Some(f) = self.model.balls.as_ref().and_then(|r| r.frame.as_ref()) else { return };
        if let Some(bv) = &mut self.ball_view
            && renderer.instance_count() == bv.base + bv.cap
        {
            let n = f.balls.len().min(bv.cap);
            for (k, (r, p)) in f.balls.iter().take(n).enumerate() {
                renderer.set_instance_model(bv.base + k, ball_model(r, p, bv.center));
                if f.level {
                    let (_, color, edge) = bv.kinds[k % bv.kinds.len()];
                    let (color, edge) = if f.delivered.get(k).copied().unwrap_or(false) { bv.delivered } else { (color, edge) };
                    renderer.set_instance_colors(bv.base + k, color, edge);
                }
                if k >= bv.shown {
                    renderer.set_instance_flags(bv.base + k, 0);
                }
            }
            for k in n..bv.shown {
                renderer.set_instance_flags(bv.base + k, kb_render::INST_HIDDEN);
            }
            bv.shown = n;
        }
        self.sync_poses(renderer);
    }

    /// The renderer's instance list for this model alone, in the current pose and colours.
    pub fn renderer_instances(&self) -> Vec<Instance> {
        (0..self.model.loaded.scene.instances.len())
            .map(|i| {
                let (color, edge) = self.base_colours[i];
                let slot = self.rotor_slot(i).or_else(|| self.posed_slot(i)).unwrap_or_else(|| self.slot_of(i));
                Instance { slot, model: DMat4::from(self.model.instance_world(i)).as_mat4(), color, edge, pick: i as u32 + 1, flags: 0 }
            })
            .chain(self.sink_bin.instances.iter().copied())
            .collect()
    }

    /// Compares this model (after) with `before`, which is drawn alongside.
    pub fn attach_diff(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        before: LoadedScene,
        opts: &kb_mesh::diff::DiffOptions,
    ) {
        self.diff = None;
        // The comparison's instances replace the ball pool.
        self.stop_balls(renderer);
        let lookup: std::collections::HashMap<&MeshKey, SlotId> = self
            .model
            .loaded
            .keys
            .iter()
            .zip(&self.slots)
            .filter(|(k, _)| matches!(k, MeshKey::Library(_)))
            .map(|(k, &s)| (k, s))
            .collect();
        let d = crate::diff::DiffView::new(before, &self.model.loaded.scene, lib, cache, renderer, &|k| lookup.get(k).copied(), opts);
        let mut list = self.renderer_instances();
        list.extend(d.extra_instances());
        renderer.set_instances(&list);
        self.selected = None;
        self.selection.clear();
        self.diff = Some(d);
        self.apply_diff(renderer);
    }

    /// Stops comparing: the extra instances go and the model's own look comes back.
    pub fn detach_diff(&mut self, renderer: &mut Renderer) {
        if self.diff.take().is_none() {
            return;
        }
        renderer.set_instances(&self.renderer_instances());
        self.selected = None;
        self.selection.clear();
        self.diff_previewed.clear();
        self.view_sig = None;
        self.apply_view(renderer);
    }

    pub fn poll_diff(&mut self, renderer: &mut Renderer) {
        if let Some(d) = &mut self.diff {
            d.poll(renderer);
        }
    }

    /// Focuses a diff row (or none), switches its Before/After preview or the ghosting of
    /// unchanged parts.
    pub fn set_diff_focus(&mut self, renderer: &mut Renderer, row: Option<usize>) {
        if let Some(d) = &mut self.diff {
            d.focus = row;
            if row.is_some() {
                self.focus = None;
                self.snap_focus = None;
            }
        }
        self.apply_diff(renderer);
    }

    pub fn set_diff_after(&mut self, renderer: &mut Renderer, after: bool) {
        if let Some(d) = &mut self.diff {
            d.after = after;
        }
        self.apply_diff(renderer);
    }

    pub fn set_diff_ghost(&mut self, renderer: &mut Renderer, ghost: bool) {
        if let Some(d) = &mut self.diff {
            d.ghost_unchanged = ghost;
        }
        self.apply_diff(renderer);
    }

    /// Pushes the diff's flags, colours and Before preview to the renderer.
    fn apply_diff(&mut self, renderer: &mut Renderer) {
        for i in std::mem::take(&mut self.diff_previewed) {
            renderer.set_instance_model(i, DMat4::from(self.model.instance_world(i)).as_mat4());
            let (c, e) = self.base_colours[i];
            renderer.set_instance_colors(i, c, e);
        }
        let Some(d) = &mut self.diff else { return };
        d.update(&self.base_colours);
        for (i, &(c, e)) in d.colours.iter().enumerate() {
            renderer.set_instance_colors(i, c, e);
        }
        for &(i, x) in &d.preview {
            renderer.set_instance_model(i, DMat4::from(x).as_mat4());
            self.diff_previewed.push(i);
        }
        self.view_sig = None;
        self.apply_view(renderer);
    }

    /// The diff row the selected part belongs to.
    pub fn selected_diff_row(&self) -> Option<usize> {
        Some(*self.diff.as_ref()?.change_of_b.get(self.selected?)?.as_ref()? as usize)
    }

    pub fn unique_meshes(&self) -> usize {
        self.slots.len()
    }

    pub fn on_mesh(&mut self, renderer: &mut Renderer, key: u32, lod: Lod, mesh: &PartMesh) {
        renderer.set_slot_lod(self.slots[key as usize], lod, mesh);
        self.model.on_mesh(key, lod, mesh);
    }

    /// Draws the ground grid under the model (again when its footprint or lowest point changed):
    /// stud lines, every tenth stronger, reaching 10 studs past the model (20 each way at least).
    pub fn update_ground(&mut self, renderer: &mut Renderer) {
        let (lo, hi) = self.model.model_box().unwrap_or((glam::DVec3::ZERO, glam::DVec3::ZERO));
        // Plates are 8 LDU: the ground sits at 0 or on the plate line under the lowest part.
        self.ground_y = if hi.y > 0.5 { (hi.y / 8.0).ceil() * 8.0 } else { 0.0 };
        renderer.set_floor(Some(self.ground_y as f32));
        const STUD: f64 = 20.0;
        let span = |a: f64, b: f64| {
            let c = ((a + b) * 0.5 / STUD).round() * STUD;
            let half = (((b - a) * 0.5 + 10.0 * STUD) / (10.0 * STUD)).ceil().max(2.0) * 10.0 * STUD;
            (c - half, c + half)
        };
        let (x0, x1) = span(lo.x, hi.x);
        let (z0, z1) = span(lo.z, hi.z);
        let sig = [x0, x1, z0, z1, self.ground_y].map(|v| v.round() as i64);
        if self.ground_sig == Some(sig) {
            return;
        }
        self.ground_sig = Some(sig);
        let y = self.ground_y as f32;
        let minor = pack([62, 66, 74, 255]);
        let major = pack([92, 98, 110, 255]);
        let mut lines = Vec::new();
        let mut x = x0;
        while x <= x1 + 1e-6 {
            let c = if (x / STUD).round() as i64 % 10 == 0 { major } else { minor };
            lines.push((Vec3::new(x as f32, y, z0 as f32), Vec3::new(x as f32, y, z1 as f32), c));
            x += STUD;
        }
        let mut z = z0;
        while z <= z1 + 1e-6 {
            let c = if (z / STUD).round() as i64 % 10 == 0 { major } else { minor };
            lines.push((Vec3::new(x0 as f32, y, z as f32), Vec3::new(x1 as f32, y, z as f32), c));
            z += STUD;
        }
        renderer.set_ground(&lines);
    }

    /// Lights up the instance under the pointer in Edit connections (with the rest of its
    /// assembly), or none.
    pub fn set_link_hover(&mut self, renderer: &mut Renderer, hover: Option<usize>) {
        if self.link_hover == hover {
            return;
        }
        let n = self.model.loaded.scene.instances.len();
        for (h, on) in [(self.link_hover, false), (hover, true)] {
            for k in h.filter(|&i| i < n).map(|i| self.selection_group(i)).unwrap_or_default() {
                let f = renderer.instance_flags(k);
                renderer.set_instance_flags(k, if on { f | kb_render::INST_HOVERED } else { f & !kb_render::INST_HOVERED });
            }
        }
        self.link_hover = hover;
    }

    /// Instances that select together with `i`: the pieces of a split assembly part, or `i` alone.
    fn selection_group(&self, i: usize) -> Vec<usize> {
        let insts = &self.model.loaded.scene.instances;
        if insts[i].assembly.is_none() {
            return vec![i];
        }
        let origin = insts[i].origin;
        (0..insts.len()).filter(|&k| insts[k].origin == origin && insts[k].assembly.is_some()).collect()
    }

    /// What `i` selects at the level being edited: in Build, everything placed by the same line
    /// of the model (a whole submodel) or of the entered submodel, or a helper's generated parts
    /// together; with [`Self::select_parts`] just the part when it is a line of that level (a
    /// deeper one still brings its submodel: a selection stays on one level). In Simulate, the
    /// part (all pieces of a split assembly).
    fn click_group(&self, i: usize) -> Vec<usize> {
        if !self.build {
            return self.selection_group(i);
        }
        let within = self.context();
        match self.build_pick(i, !self.select_parts) {
            Some((level, group)) if level == within => group,
            _ => self.build_pick(i, true).filter(|(level, _)| *level == within).map(|(_, g)| g).unwrap_or_default(),
        }
    }

    /// What a Build click on `i` takes (`whole`: the submodel at the level being edited; else the
    /// part alone, at the level of the file it is a line of) and the level that is; a helper's
    /// generated parts go together. `None` when `whole` and `i` is outside the entered submodel.
    fn build_pick(&self, i: usize, whole: bool) -> Option<(Option<u32>, Vec<usize>)> {
        let scene = &self.model.loaded.scene;
        let own = self.model.editor.docs().len();
        let (level, picked) = kb_editor::ops::click_pick(scene, i, self.context(), whole, own)?;
        // A linear actuator's input is picked alone, to turn it (`R`, drive mode).
        if self.is_actuator_input(i) {
            return Some((level, vec![i]));
        }
        let lines = kb_editor::ops::unit_lines_in(scene, picked, level);
        let lines = kb_editor::helpers::group_lines(self.model.editor.doc(), &lines);
        Some((level, kb_editor::ops::instances_of_in(scene, &lines, level)))
    }

    /// What taking `insts` together selects (L, Alt+L, A, a box) and the level that is. In Build
    /// with clicks taking parts: the parts themselves, at the innermost submodel holding them all
    /// (a deeper part brings its submodel there), so parts linked across submodels are not
    /// widened to the whole submodel the main file places. Otherwise what a click on each takes,
    /// at the level being edited.
    fn group_pick(&self, insts: &BTreeSet<usize>) -> (Option<u32>, BTreeSet<usize>) {
        let each = || insts.iter().flat_map(|&i| self.click_group(i)).collect();
        if !self.build || !self.select_parts {
            return (self.within(), each());
        }
        let scene = &self.model.loaded.scene;
        let own = self.model.editor.docs().len();
        let Some((level, picked)) = kb_editor::ops::parts_pick(scene, insts, self.context(), own) else {
            return (self.within(), each());
        };
        let lines = kb_editor::ops::unit_lines_in(scene, picked, level);
        let lines = kb_editor::helpers::group_lines(self.model.editor.doc(), &lines);
        (level, kb_editor::ops::instances_of_in(scene, &lines, level).into_iter().collect())
    }

    /// Puts the selection on `level` (a submodel edited in place, as a click on a deeper part
    /// does) when it is on another one; the selection starts over then.
    fn take_level(&mut self, renderer: &mut Renderer, level: Option<u32>) {
        if level == self.within() {
            return;
        }
        self.set_selection(renderer, BTreeSet::new(), None);
        let keys = kb_editor::placement_keys(&self.model.loaded.scene, self.model.editor.doc());
        self.inline = level
            .filter(|&p| Some(p) != self.context())
            .and_then(|p| Some(Entered { chain: keys.get(p as usize).cloned().flatten()?, placement: p }));
    }

    /// Selects `insts` taken together ([`Self::group_pick`]); `primary` is shown when selected.
    fn select_together(&mut self, renderer: &mut Renderer, insts: &BTreeSet<usize>, primary: Option<usize>) {
        let (level, set) = self.group_pick(insts);
        self.take_level(renderer, level);
        self.set_selection(renderer, set, primary);
    }

    /// Whether instance `i` is a fitted linear actuator's input (its screw's).
    fn is_actuator_input(&self, i: usize) -> bool {
        let Some(c) = &self.model.conn else { return false };
        let Some(part) = c.part_of.get(i).copied().flatten() else { return false };
        let refs = crate::overrides::PartRefs { scene: &self.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        crate::overrides::shocks(&refs).iter().any(|s| s.input == Some(part))
    }

    /// Selects the picked instance alone (`pick` 0: nothing).
    pub fn select(&mut self, renderer: &mut Renderer, pick: u32) {
        self.select_with(renderer, pick, SelectMode::Replace);
    }

    /// Click (replace), Shift+click (add) or Ctrl+click (toggle) on the picked instance. A part of
    /// a deeper submodel (only the clicked part is taken) is edited in place: see [`Self::inline`].
    pub fn select_with(&mut self, renderer: &mut Renderer, pick: u32, mut mode: SelectMode) {
        let n = self.model.loaded.scene.instances.len();
        let i = (pick > 0 && pick as usize <= n).then(|| pick as usize - 1);
        // Clicks taking bodies: the part's whole body, replacing, added or toggled as one.
        if self.pick_bodies
            && let Some(i) = i.filter(|&i| self.pickable(i))
            && let Some(body) = self.body_insts(i)
        {
            let had = body.is_subset(&self.selection);
            let (set, primary): (BTreeSet<usize>, _) = match mode {
                SelectMode::Replace => (body, Some(i)),
                SelectMode::Toggle if had => {
                    let set: BTreeSet<usize> = self.selection.difference(&body).copied().collect();
                    let primary = self.selected.filter(|p| set.contains(p)).or_else(|| set.iter().next_back().copied());
                    (set, primary)
                }
                _ => (self.selection.union(&body).copied().collect(), Some(i)),
            };
            self.select_together(renderer, &set, primary);
            return;
        }
        // Inside a submodel the rest of the model is locked: a click on it is a click on nothing.
        let hit = i.filter(|&i| self.pickable(i)).and_then(|i| match self.build {
            true => self.build_pick(i, !self.select_parts).map(|(level, g)| (i, level, g)),
            false => Some((i, self.within(), self.selection_group(i))),
        });
        // Clicks taking parts: Shift or Ctrl+click adds a part of another level to the
        // selection (inside a submodel and outside it alike); it is edited in its own file.
        let mixing = self.build && self.select_parts && mode != SelectMode::Replace && !self.selection.is_empty();
        let other = hit.as_ref().filter(|(_, level, _)| mixing && *level != self.within()).map(|(_, level, _)| *level);
        if let Some((_, level, _)) = hit
            && level != self.within()
            && !mixing
        {
            // A selection stays on one level: a part of another one starts a new selection, and
            // a part deeper than the entered submodel is edited in place.
            self.set_selection(renderer, BTreeSet::new(), None);
            let keys = kb_editor::placement_keys(&self.model.loaded.scene, self.model.editor.doc());
            self.inline = level
                .filter(|&p| Some(p) != self.context())
                .and_then(|p| Some(Entered { chain: keys.get(p as usize).cloned().flatten()?, placement: p }));
            mode = SelectMode::Replace;
        }
        let (mut set, mut primary) = match mode {
            SelectMode::Replace => (BTreeSet::new(), None),
            _ => (self.selection.clone(), self.selected),
        };
        if let Some((i, _, group)) = hit {
            if mode == SelectMode::Toggle && set.contains(&i) {
                for k in &group {
                    set.remove(k);
                }
                if primary.is_some_and(|p| group.contains(&p)) {
                    primary = set.iter().next_back().copied();
                }
            } else {
                if let Some(level) = other {
                    for &k in &group {
                        if !set.contains(&k) {
                            self.other_levels.insert(k, level);
                        }
                    }
                }
                set.extend(group);
                primary = Some(i);
            }
        }
        self.set_selection(renderer, set, primary);
    }

    /// Every part that can be picked in the body of instance `i` (the parts locked to it, in any
    /// submodel), `i` among them. `None` before the connections are worked out, or for what is
    /// no part of them.
    fn body_insts(&self, i: usize) -> Option<BTreeSet<usize>> {
        let c = self.model.conn.as_ref()?;
        let body = c.graph.cluster_of[(*c.part_of.get(i)?)? as usize];
        Some(
            (0..c.parts.len())
                .filter(|&p| c.graph.cluster_of[p] == body)
                .map(|p| c.inst_of[p] as usize)
                .filter(|&k| k == i || (self.pickable(k) && !self.hidden.contains(&k)))
                .collect(),
        )
    }

    /// The selection grown to whole bodies (as clicks taking bodies leave it).
    pub fn grow_to_bodies(&mut self, renderer: &mut Renderer) {
        let mut set = self.selection.clone();
        for &i in &self.selection {
            set.extend(self.body_insts(i).unwrap_or_default());
        }
        if set != self.selection {
            let primary = self.selected;
            self.select_together(renderer, &set, primary);
        }
    }

    /// The selected lines by the level each is edited at (the level being edited first), for
    /// edits that change each in its own file and frame.
    pub fn selected_lines_by_level(&self) -> Vec<(Option<u32>, BTreeSet<kb_editor::At>)> {
        let scene = &self.model.loaded.scene;
        let mut by: BTreeMap<Option<u32>, Vec<usize>> = BTreeMap::new();
        let here = self.within();
        for &i in &self.selection {
            by.entry(self.other_levels.get(&i).copied().unwrap_or(here)).or_default().push(i);
        }
        let mut out: Vec<(Option<u32>, BTreeSet<kb_editor::At>)> = by
            .into_iter()
            .map(|(level, insts)| {
                let lines = kb_editor::ops::unit_lines_in(scene, insts, level);
                (level, kb_editor::helpers::group_lines(self.model.editor.doc(), &lines))
            })
            .collect();
        out.sort_by_key(|(level, _)| *level != here);
        out
    }

    /// Every instance the selected lines place (a submodel brings all its parts), each line at
    /// its own level.
    pub fn instances_of_lines(&self, lines: &[(Option<u32>, BTreeSet<kb_editor::At>)]) -> Vec<usize> {
        let scene = &self.model.loaded.scene;
        let mut out: BTreeSet<usize> = BTreeSet::new();
        for (level, l) in lines {
            out.extend(kb_editor::ops::instances_of_in(scene, l, *level));
        }
        out.into_iter().collect()
    }

    /// Box select: the parts `hits` (instances in the box) select as clicks on each would, all at
    /// once: replacing the selection, added to it (Shift) or toggled in it (Ctrl). Hidden and
    /// locked parts are left out.
    pub fn select_box(&mut self, renderer: &mut Renderer, hits: &BTreeSet<usize>, mut mode: SelectMode) {
        // A box takes parts at the entered level: a part edited in place below it is let go.
        if self.inline.is_some() {
            mode = SelectMode::Replace;
            self.set_selection(renderer, BTreeSet::new(), None);
        }
        let n = self.model.loaded.scene.instances.len();
        // Clicks taking bodies: every body with a part in the box, whole.
        if self.pick_bodies && self.model.conn.is_some() {
            let mut boxed = BTreeSet::new();
            for &i in hits.iter().filter(|&&i| i < n && !self.hidden.contains(&i) && self.pickable(i)) {
                if !boxed.contains(&i) {
                    boxed.extend(self.body_insts(i).unwrap_or_else(|| BTreeSet::from([i])));
                }
            }
            let set: BTreeSet<usize> = match mode {
                SelectMode::Replace => boxed.clone(),
                SelectMode::Toggle if boxed.is_subset(&self.selection) => self.selection.difference(&boxed).copied().collect(),
                _ => self.selection.union(&boxed).copied().collect(),
            };
            let primary = self.selected.filter(|p| set.contains(p)).or_else(|| boxed.iter().copied().find(|i| set.contains(i)));
            self.select_together(renderer, &set, primary);
            return;
        }
        // Parts boxed together (clicks taking parts) are taken at the submodel holding them all.
        if self.build && self.select_parts && mode != SelectMode::Toggle {
            let mut set: BTreeSet<usize> =
                hits.iter().copied().filter(|&i| i < n && !self.hidden.contains(&i) && self.pickable(i)).collect();
            if mode == SelectMode::Add {
                set.extend(self.selection.iter().copied());
            }
            let primary = self.selected.filter(|p| set.contains(p)).or_else(|| hits.iter().copied().find(|i| set.contains(i)));
            self.select_together(renderer, &set, primary);
            return;
        }
        let mut groups: Vec<Vec<usize>> = Vec::new();
        let mut seen = BTreeSet::new();
        for &i in hits.iter().filter(|&&i| i < n && !self.hidden.contains(&i) && self.pickable(i)) {
            if seen.insert(i) {
                let g = self.click_group(i);
                seen.extend(g.iter().copied());
                groups.push(g);
            }
        }
        let mut set = if mode == SelectMode::Replace { BTreeSet::new() } else { self.selection.clone() };
        for g in &groups {
            if mode == SelectMode::Toggle && g.iter().all(|k| set.contains(k)) {
                for k in g {
                    set.remove(k);
                }
            } else {
                set.extend(g.iter().copied());
            }
        }
        let primary = self.selected.filter(|p| set.contains(p)).or_else(|| groups.first().and_then(|g| g.first().copied()));
        self.set_selection(renderer, set, primary);
    }

    /// The instances whose origin projects inside the target-pixel box `(x0, y0)`–`(x1, y1)`,
    /// in front of the camera and behind other parts alike (box select with Alt).
    pub fn instances_in_box(&self, proj: &crate::drag::Projector, (x0, y0): (f64, f64), (x1, y1): (f64, f64)) -> BTreeSet<usize> {
        let (lo, hi) = (glam::DVec2::new(x0.min(x1), y0.min(y1)), glam::DVec2::new(x0.max(x1), y0.max(y1)));
        let scene = &self.model.loaded.scene;
        (0..scene.instances.len())
            .filter(|&i| {
                let p = scene.instances[i].xform.translation;
                proj.screen(p).is_some_and(|s| s.cmpge(lo).all() && s.cmple(hi).all())
            })
            .collect()
    }

    /// Replaces the selection (`primary`: the part the inspector shows).
    pub fn set_selection(&mut self, renderer: &mut Renderer, set: BTreeSet<usize>, primary: Option<usize>) {
        for &k in self.selection.difference(&set) {
            renderer.set_instance_flags(k, renderer.instance_flags(k) & !INST_SELECTED);
        }
        for &k in set.difference(&self.selection) {
            renderer.set_instance_flags(k, renderer.instance_flags(k) | INST_SELECTED);
        }
        self.selected = primary.filter(|p| set.contains(p)).or_else(|| set.iter().next().copied());
        if set.is_empty() {
            self.inline = None;
        }
        self.other_levels.retain(|k, _| set.contains(k));
        self.selection = set;
    }

    /// Hides the selection or everything else, or shows every hidden part. Hidden parts leave the
    /// selection. Returns how many parts are hidden now.
    pub fn hide(&mut self, renderer: &mut Renderer, op: Hide) -> usize {
        let before = self.hidden.clone();
        let mut deselected = BTreeSet::new();
        let label = match op {
            Hide::Selected => {
                self.hidden.extend(self.selection.iter().copied());
                deselected = self.selection.clone();
                self.set_selection(renderer, BTreeSet::new(), None);
                "Hide"
            }
            Hide::Others => {
                let n = self.model.loaded.scene.instances.len();
                self.hidden = (0..n).filter(|i| !self.selection.contains(i)).collect();
                "Hide the rest"
            }
            Hide::ShowAll => {
                self.hidden.clear();
                "Show hidden"
            }
        };
        self.hidden_changed(label, before, deselected);
        self.hidden.len()
    }

    /// Shows only `parts` (a Parts pane row's *Show only this*): every other part is hidden, and
    /// leaves the selection. One undo step, as for Shift+H.
    pub fn isolate(&mut self, renderer: &mut Renderer, parts: &BTreeSet<usize>) {
        let before = self.hidden.clone();
        let n = self.model.loaded.scene.instances.len();
        self.hidden = (0..n).filter(|i| !parts.contains(i)).collect();
        let mut deselected = BTreeSet::new();
        if !self.selection.is_subset(parts) {
            deselected = self.selection.clone();
            let primary = self.selected;
            self.set_selection(renderer, deselected.intersection(parts).copied().collect(), primary);
        }
        self.hidden_changed("Show only", before, deselected);
    }

    /// Hides `parts` or shows them again (an eye in the Parts pane). Hidden parts leave the
    /// selection.
    pub fn hide_parts(&mut self, renderer: &mut Renderer, parts: &BTreeSet<usize>, hide: bool) {
        let before = self.hidden.clone();
        let mut deselected = BTreeSet::new();
        if hide {
            self.hidden.extend(parts.iter().copied());
            if !self.selection.is_disjoint(parts) {
                deselected = self.selection.clone();
                let primary = self.selected;
                self.set_selection(renderer, deselected.difference(parts).copied().collect(), primary);
            }
        } else {
            self.hidden.retain(|i| !parts.contains(i));
        }
        self.hidden_changed(if hide { "Hide" } else { "Show" }, before, deselected);
    }

    /// Hides exactly `hidden`, as one undo step named `label` (an agent's). Hidden parts leave the
    /// selection.
    pub fn set_hidden_as(&mut self, renderer: &mut Renderer, hidden: BTreeSet<usize>, label: &str) {
        let before = std::mem::replace(&mut self.hidden, hidden);
        let mut deselected = BTreeSet::new();
        if !self.selection.is_disjoint(&self.hidden) {
            deselected = self.selection.clone();
            let primary = self.selected;
            let kept = deselected.difference(&self.hidden).copied().collect();
            self.set_selection(renderer, kept, primary);
        }
        self.hidden_changed(label, before, deselected);
    }

    /// The hidden parts changed: one undo step, except while a helper is open (Esc takes the helper
    /// off with its undo entry, which has to stay on top).
    fn hidden_changed(&mut self, label: &str, before: BTreeSet<usize>, deselected: BTreeSet<usize>) {
        self.view_sig = None;
        if self.hidden != before && self.chain.is_none() && self.band.is_none() && self.curve.is_none() {
            self.model.editor.hide_step(label, before, self.hidden.clone(), deselected);
        }
    }

    /// A hide step was undone or redone. Parts it took out of the selection come back to it, as
    /// what a click on them takes at the level being edited; hidden parts leave it.
    fn restore_hidden(&mut self, renderer: &mut Renderer, step: &kb_editor::HiddenSet) {
        self.hidden = step.hidden.clone();
        self.view_sig = None;
        let n = self.model.loaded.scene.instances.len();
        let set: BTreeSet<usize> = if step.select.is_empty() {
            self.selection.clone()
        } else {
            step.select.iter().filter(|&&i| i < n && self.pickable(i)).flat_map(|&i| self.click_group(i)).collect()
        };
        let set = set.difference(&self.hidden).copied().collect();
        let primary = self.selected;
        self.set_selection(renderer, set, primary);
    }

    /// True when `changes` moved or recoloured a part that is hidden.
    fn touches_hidden(&self, changes: &kb_editor::ChangeSet) -> bool {
        let (doc, scene) = (self.model.editor.doc(), &self.model.loaded.scene);
        !self.hidden.is_empty()
            && changes
                .moved
                .iter()
                .chain(&changes.recoloured)
                .filter_map(|&id| doc.find(id))
                .any(|at| kb_sim::model_lines::instances_of_line(scene, at).iter().any(|i| self.hidden.contains(i)))
    }

    /// Adds what is attached to the selection: through rigid joints (the same rigid body), or
    /// through every joint (*Connected*, Shift+A or Ctrl+L, Blender's *Select linked*). Needs
    /// connectivity.
    pub fn select_attached(&mut self, renderer: &mut Renderer, every_joint: bool) {
        let Some(c) = &self.model.conn else { return };
        let start: Vec<u32> = self.selection.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
        let parts = if every_joint {
            linked_parts(c.parts.len(), &c.graph.joints, &start, |_| false)
        } else {
            let clusters: BTreeSet<u32> = start.iter().map(|&p| c.graph.cluster_of[p as usize]).collect();
            (0..c.parts.len() as u32).filter(|&p| clusters.contains(&c.graph.cluster_of[p as usize])).collect()
        };
        let mut set = self.selection.clone();
        set.extend(parts.iter().map(|&p| c.inst_of[p as usize] as usize).filter(|&i| self.pickable(i)));
        let primary = self.selected;
        self.select_together(renderer, &set, primary);
    }

    /// *Select same*: adds every shown part like a selected one, the same part (`part`), the same
    /// colour (`colour`) or both, taken as a box of them would be (whole submodels when clicks take
    /// them; hidden and locked parts left out).
    pub fn select_same(&mut self, renderer: &mut Renderer, part: bool, colour: bool) {
        let scene = &self.model.loaded.scene;
        let key = |i: usize| {
            let x = &scene.instances[i];
            (part.then(|| (x.mesh.clone(), x.assembly.clone())), colour.then_some(x.color))
        };
        let keys: BTreeSet<_> = self.selection.iter().filter(|&&i| i < scene.instances.len()).map(|&i| key(i)).collect();
        if keys.is_empty() {
            return;
        }
        let hits: BTreeSet<usize> = (0..scene.instances.len()).filter(|&i| keys.contains(&key(i))).collect();
        self.select_box(renderer, &hits, SelectMode::Add);
    }

    /// *Pick linked* (L over a part, Blender's key): adds part `inst` and every part joined to it,
    /// through every joint but not into the frame (a moving part's linked parts are what moves
    /// with it, not the base it turns on; a frame part's are the frame), to the selection;
    /// `deselect` (Shift+L) takes them out instead. Needs connectivity; a part on its own is
    /// just that part.
    pub fn pick_linked(&mut self, renderer: &mut Renderer, inst: usize, deselect: bool) {
        if !self.pickable(inst) {
            return;
        }
        let ground = self.model.mech.as_deref().map(|m| m.ground);
        let linked: BTreeSet<usize> = match self.model.conn.as_ref().and_then(|c| Some((c, c.part_of.get(inst).copied().flatten()?))) {
            Some((c, p)) => {
                let in_frame = |q: u32| ground.is_some_and(|g| c.graph.cluster_of[q as usize] == g);
                linked_parts(c.parts.len(), &c.graph.joints, &[p], in_frame).iter().map(|&q| c.inst_of[q as usize] as usize).collect()
            }
            None => [inst].into(),
        };
        let linked: BTreeSet<usize> = linked.into_iter().filter(|&i| self.pickable(i)).collect();
        if deselect {
            // Taken out as they were taken: at the level the selection is on.
            let scene = &self.model.loaded.scene;
            let lines = kb_editor::ops::unit_lines_in(scene, linked.iter().copied(), self.within());
            let out: BTreeSet<usize> = if self.build {
                kb_editor::ops::instances_of_in(scene, &lines, self.within()).into_iter().collect()
            } else {
                linked.iter().flat_map(|&i| self.click_group(i)).collect()
            };
            let set = pick_linked_set(&self.selection, &out, true);
            let primary = self.selected.filter(|i| set.contains(i));
            self.set_selection(renderer, set, primary);
        } else {
            let set = pick_linked_set(&self.selection, &linked, false);
            self.select_together(renderer, &set, Some(inst));
        }
    }

    /// *What hangs from it* (Alt+L): the body of part `inst` and every body hanging from it (below
    /// it in the mechanism, away from the frame). Again on the same group: the body alone.
    pub fn select_hanging(&mut self, renderer: &mut Renderer, inst: usize) {
        let (Some(m), Some(c), Some(b)) = (&self.model.mech, &self.model.conn, self.model.body_of_instance(inst)) else { return };
        let inside = crate::pivot::subtree(m, b);
        let of = |bodies: &dyn Fn(usize) -> bool| -> BTreeSet<usize> {
            (0..m.bodies.len())
                .filter(|&x| bodies(x))
                .flat_map(|x| m.bodies[x].parts.iter().map(|&p| c.inst_of[p as usize] as usize))
                .collect()
        };
        let pickable = |set: BTreeSet<usize>| -> BTreeSet<usize> { set.into_iter().filter(|&i| self.pickable(i)).collect() };
        let (linked, body) = (pickable(of(&|x| inside[x])), pickable(of(&|x| x == b as usize)));
        let (level, set) = self.group_pick(&linked);
        let (level, set) = if self.selection == set { self.group_pick(&body) } else { (level, set) };
        self.take_level(renderer, level);
        self.set_selection(renderer, set, Some(inst));
    }

    /// *Turn on pivot* (R): starts turning the selection's body nearest the frame about its
    /// joint, with what hangs from it. An error says why it can't.
    /// Whether *Turn on pivot* has something to turn: the selection's top body turns on a joint,
    /// or a fitted actuator's input is selected.
    pub fn can_pivot(&self) -> bool {
        let Some(m) = &self.model.mech else { return false };
        let bodies: Vec<BodyId> = self.selection.iter().filter_map(|&i| self.model.body_of_instance(i)).collect();
        m.screws.iter().any(|sc| bodies.contains(&sc.input))
            || kb_sim::pivot::top_body(m, bodies.iter().copied())
                .is_some_and(|b| m.bodies.get(b as usize).is_some_and(|x| x.axis.is_some()))
    }

    pub fn start_pivot(&mut self) -> Result<(), String> {
        self.model.end_drag();
        let (Some(m), Some(c)) = (&self.model.mech, &self.model.conn) else { return Err("The connections are not ready yet.".into()) };
        let bodies: Vec<BodyId> = self.selection.iter().filter_map(|&i| self.model.body_of_instance(i)).collect();
        // Loose bodies selected (joined to nothing) ride along; the rest turn on their joints.
        let loose: BTreeSet<BodyId> = crate::report::floating_groups(m).iter().flatten().map(|&p| c.graph.cluster_of[p as usize]).collect();
        let (riders, joined): (Vec<BodyId>, Vec<BodyId>) = bodies.into_iter().partition(|b| loose.contains(b));
        // A fitted linear actuator turns by its input: its piston moves what it holds.
        let refs = crate::overrides::PartRefs { scene: &self.model.loaded.scene, part_of: &c.part_of, parts: &c.parts };
        for s in crate::overrides::shocks(&refs) {
            let Some(input) = s.input else { continue };
            if !self.selection.contains(&(c.inst_of[input as usize] as usize)) {
                continue;
            }
            let body = c.graph.cluster_of[input as usize];
            let Some(si) = m.screws.iter().position(|sc| sc.input == body) else { continue };
            let centre = self.model.instance_world(c.inst_of[input as usize] as usize).translation;
            self.pivot = Some(crate::pivot::PivotTurn::screw(m, si, centre)?);
            return Ok(());
        }
        let top = crate::pivot::top_body(m, joined).ok_or("Select what to turn first (Alt+L selects a part and what hangs from it).")?;
        let mut riders = riders;
        riders.sort_unstable();
        riders.dedup();
        self.pivot = Some(crate::pivot::PivotTurn::start(m, &c.graph, &c.parts, top, riders)?);
        Ok(())
    }

    /// *Move off the dead point*: a driven linkage stuck where it stands is turned the least it
    /// takes to start (the pose is the mechanism's; Keep this pose saves it). Returns the turn
    /// (degrees) and the part turned, or `None` when no pose nearby can start.
    pub fn off_dead_point(&mut self, renderer: &mut Renderer) -> Option<(f64, usize)> {
        let (body, dq) = self.model.mech.as_mut()?.off_dead_point()?;
        self.sync_poses(renderer);
        self.model.playing = true;
        let part = self.model.mech.as_deref()?.bodies[body as usize].parts.first().copied()?;
        Some((dq.to_degrees(), part as usize))
    }

    /// The pose box: the selected part to `pos` (and rotation `rot`, degrees about X, Y, Z), the
    /// rest of the selection moving and turning with it, as one undo entry.
    pub fn set_selection_pose(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        pos: glam::DVec3,
        rot: Turned,
    ) -> Result<(), String> {
        let Some(inst) = self.selected.or_else(|| self.selection.iter().next().copied()) else { return Ok(()) };
        let now = self.model.loaded.scene.instances[inst].xform;
        let m3 = match rot {
            Turned::Kept => now.matrix3,
            Turned::To(m3) => m3,
        };
        let world = glam::DAffine3::from_mat3_translation(m3, pos) * now.inverse();
        // Flexible parts follow the parts they are on, never moved as a whole. Each level's lines
        // take the move in their own submodel's frame.
        let doc = self.model.editor.doc();
        let lines: Vec<(glam::DAffine3, BTreeSet<kb_editor::At>)> = self
            .selected_lines_by_level()
            .into_iter()
            .map(|(level, l)| (self.local_delta_in(level, world), kb_editor::helpers::without_flexible(doc, &l)))
            .filter(|(_, l)| !l.is_empty())
            .collect();
        if lines.is_empty() {
            return Err("a flexible part moves by its ends and points, not as a whole".into());
        }
        self.edit(renderer, lib, cache, store, "Move", |tx| {
            for (delta, lines) in &lines {
                for &at in lines {
                    let x = kb_editor::lines::transform(tx.doc(), at)?;
                    let cmd = kb_editor::lines::set_transform(tx.doc(), at, *delta * x)?;
                    tx.apply(cmd)?;
                }
            }
            Ok(())
        })
        .map(|_| ())
    }

    /// *Turn to mesh*: each part (scene instance) turned by its own turn in model space, on its
    /// own line (a part in a submodel turns inside it, not the whole submodel), as one undo step.
    pub fn turn_parts(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        turns: &[(usize, glam::DAffine3)],
    ) -> Result<(), String> {
        self.turn_parts_as(renderer, lib, cache, store, turns, "Turn to mesh")
    }

    /// [`ModelView::turn_parts`] with its own undo label.
    pub fn turn_parts_as(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        turns: &[(usize, glam::DAffine3)],
        label: &str,
    ) -> Result<(), String> {
        let scene = &self.model.loaded.scene;
        let own = self.model.editor.docs().len() as u32;
        let mut lines = Vec::new();
        for &(inst, turn) in turns {
            let Some(i) = scene.instances.get(inst) else { continue };
            if i.origin.0 >= own {
                return Err("the gear is part of a library model".into());
            }
            lines.push((i.origin, i.xform, turn));
        }
        self.edit(renderer, lib, cache, store, label, |tx| {
            for &(at, world, turn) in &lines {
                // world = parent · line: the line takes the turn in its parent's frame.
                let line = kb_editor::lines::transform(tx.doc(), at)?;
                let parent = world * line.inverse();
                let cmd = kb_editor::lines::set_transform(tx.doc(), at, parent.inverse() * turn * parent * line)?;
                tx.apply(cmd)?;
            }
            Ok(())
        })
        .map(|_| ())
    }

    /// The tool under way, if any: another edit would end it ([`ModelView::edit`]).
    pub fn tool_in_progress(&self) -> Option<&'static str> {
        [
            (self.chain.is_some(), "chain"),
            (self.band.is_some(), "band"),
            (self.curve.is_some(), "curve"),
            (self.pivot.is_some(), "pivot"),
            (self.transform.is_some(), "move or turn"),
            (self.placing.is_some(), "placing"),
        ]
        .into_iter()
        .find_map(|(on, name)| on.then_some(name))
    }

    /// The pointer during a turn.
    pub fn pivot_to(&mut self, renderer: &mut Renderer, proj: &crate::drag::Projector, pointer: glam::DVec2, fine: bool, free: bool) {
        if let (Some(t), Some(m)) = (&mut self.pivot, &mut self.model.mech) {
            t.drag(m, proj, pointer, fine, free);
            self.sync_poses(renderer);
        }
    }

    /// Ends a turn: kept as the model's pose (one undo step), or put back. Returns what happened.
    pub fn end_pivot(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        keep: bool,
    ) -> Result<Option<String>, String> {
        let Some(mut t) = self.pivot.take() else { return Ok(None) };
        if !keep || t.angle == 0.0 {
            if let Some(m) = &mut self.model.mech {
                t.cancel(m);
            }
            self.sync_poses(renderer);
            return Ok(None);
        }
        if let Some(m) = &mut self.model.mech {
            t.finish(m);
        }
        let (n, _, _) = self.keep_pose(renderer, lib, cache, store, "Turn on pivot")?;
        let teeth = match (t.tooth, t.teeth.as_slice()) {
            (Some(tooth), [one]) => format!(" ({:+.0} teeth of the {one}T)", t.angle / tooth),
            _ => String::new(),
        };
        Ok(Some(format!("Turned {:+.1}°{teeth}: {n} line{} moved.", t.angle.to_degrees(), if n == 1 { "" } else { "s" })))
    }

    /// The lines the selection edits as: whole submodel placements in the main file, or the
    /// entered submodel's own lines.
    pub fn selected_lines(&self) -> BTreeSet<kb_editor::At> {
        // A helper's part selected alone (an actuator's input) edits with the rest of it.
        if self.other_levels.is_empty() {
            let lines = kb_editor::ops::unit_lines_in(&self.model.loaded.scene, self.selection.iter().copied(), self.within());
            return kb_editor::helpers::group_lines(self.model.editor.doc(), &lines);
        }
        self.selected_lines_by_level().into_iter().flat_map(|(_, l)| l).collect()
    }

    /// Switches between Build and Simulate. Entering Build stops everything that runs and puts
    /// the mechanism back at rest; parts stay selected.
    pub fn set_build(&mut self, renderer: &mut Renderer, build: bool) {
        if build == self.build {
            return;
        }
        // Leaving a play in Build puts the parts back first.
        self.stop_build_play(renderer);
        self.drive_run = false;
        if build {
            self.model.drag = None;
            self.reset_sim(renderer);
        } else {
            self.cancel_place(renderer);
            // Simulate runs the whole model: a submodel being edited is left.
            self.entered = None;
            self.inline = None;
            self.view_sig = None;
        }
        self.build = build;
        // What a click selects changes with the mode: keep only the clicked parts' groups.
        let primary = self.selected;
        let set: BTreeSet<usize> = self.selection.iter().flat_map(|&i| self.click_group(i)).collect();
        let set = if build { set } else { primary.map(|p| self.selection_group(p).into_iter().collect()).unwrap_or_default() };
        self.set_selection(renderer, set, primary);
    }

    /// Build, editing as usual: not playing the timeline (which locks editing).
    pub fn editing(&self) -> bool {
        self.build && !self.build_play
    }

    /// Why Space can't play in Build now (a tool in use), if it can't.
    pub fn build_play_blocked(&self) -> Option<&'static str> {
        if self.model.mech.is_none() {
            Some("Nothing to play yet: the mechanism is still being built.")
        } else if self.placing.is_some() || self.transform.is_some() || self.pivot.is_some() || self.model.drag.is_some() {
            Some("Put the part down (or Esc) first, then Space plays.")
        } else if self.chain.is_some() || self.band.is_some() || self.curve.is_some() || self.links.is_some() || self.end_dragging() {
            Some("Finish or leave this tool first, then Space plays.")
        } else {
            None
        }
    }

    /// Build: plays the timeline from the start, at rest, with editing locked. Says why not when
    /// a tool is in use.
    pub fn start_build_play(&mut self, renderer: &mut Renderer) -> Result<(), &'static str> {
        if !self.build || self.build_play {
            return Ok(());
        }
        if let Some(why) = self.build_play_blocked() {
            return Err(why);
        }
        self.reset_sim(renderer);
        self.build_play = true;
        self.model.playing = true;
        Ok(())
    }

    /// Build: stops playing and puts every part back where it is built.
    pub fn stop_build_play(&mut self, renderer: &mut Renderer) {
        if !self.build_play {
            return;
        }
        self.build_play = false;
        self.reset_sim(renderer);
    }

    /// Adds a library part to the end of the main model in `colour` and selects it. Until parts
    /// are placed at the cursor (E3) it goes on the model's origin.
    pub fn add_part(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        name: &kb_ldraw::PartName,
        colour: ColorCode,
    ) -> Result<(), String> {
        let line = kb_ldraw::format_line(&kb_ldraw::Line::Ref { color: colour, xform: glam::DAffine3::IDENTITY, file: name.clone() });
        self.paste_at(renderer, lib, cache, store, "Add part", &[line], glam::DVec3::ZERO)
    }

    /// Replaces each selected part with part `file` in `colour`, where it is and turned as it is
    /// (one undo entry). The pieces a helper makes (a chain's links, a cable's plugs) are left as
    /// they are: the helper writes them. Returns how many were replaced.
    pub fn replace_selection(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        file: &kb_ldraw::PartName,
        colour: ColorCode,
    ) -> Result<usize, String> {
        let mut lines = self.selected_lines();
        let doc = self.model.editor.doc();
        for b in self.selected_helpers() {
            for at in b.part_lines(doc) {
                lines.remove(&at);
            }
        }
        lines.retain(|&at| matches!(doc.entry(at).map(|e| &e.line), Some(kb_ldraw::Line::Ref { .. })));
        if lines.is_empty() {
            return Ok(0);
        }
        let n = lines.len();
        self.edit(renderer, lib, cache, store, if n == 1 { "Replace part" } else { "Replace parts" }, |tx| {
            for &at in &lines {
                let cmd = kb_editor::lines::set_part(tx.doc(), at, file, colour)?;
                tx.apply(cmd)?;
            }
            Ok(())
        })?;
        Ok(n)
    }
    /// *Use the new numbers*: every part the model names by a number the library has moved
    /// becomes the new part, where the old one drew it, in its colour (one undo step). Returns
    /// how many lines changed.
    pub fn update_moved(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<usize, String> {
        let doc = self.model.editor.doc();
        let mut lines: Vec<String> = Vec::new();
        let mut at_list: Vec<kb_editor::At> = Vec::new();
        for m in &self.moved_parts {
            for &at in &m.lines {
                if let Some(kb_ldraw::Line::Ref { color, xform, .. }) = doc.entry(at).map(|e| &e.line) {
                    let line = kb_ldraw::Line::Ref { color: *color, xform: *xform * m.xform, file: m.to.clone() };
                    lines.push(kb_ldraw::format_line(&line));
                    at_list.push(at);
                }
            }
        }
        if at_list.is_empty() {
            return Ok(0);
        }
        self.edit(renderer, lib, cache, store, "Use the new part numbers", |tx| {
            for (at, line) in at_list.iter().zip(&lines) {
                tx.apply(kb_editor::Command::ReplaceLine { at: *at, line: kb_editor::NewLine::text(line.clone()) })?;
            }
            Ok(())
        })?;
        Ok(at_list.len())
    }

    /// Swaps the model's missing parts for library parts, as `answers` say (a missing file with
    /// what to use; none leaves it): each where it is, turned as it is, in its own colour (one
    /// undo entry). Returns how many lines were swapped.
    pub fn replace_missing(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        answers: &[(kb_ldraw::PartName, Option<kb_ldraw::PartName>)],
    ) -> Result<usize, String> {
        let doc = self.model.editor.doc();
        let mut swaps: Vec<(kb_editor::At, kb_ldraw::PartName, ColorCode)> = Vec::new();
        for p in &self.missing.parts {
            let Some(to) = answers.iter().find(|(from, _)| *from == p.name).and_then(|(_, to)| to.clone()) else { continue };
            for &at in &p.lines {
                if let Some(kb_ldraw::Line::Ref { color, .. }) = doc.entry(at).map(|e| &e.line) {
                    swaps.push((at, to.clone(), *color));
                }
            }
        }
        if swaps.is_empty() {
            return Ok(0);
        }
        self.edit(renderer, lib, cache, store, "Replace missing parts", |tx| {
            for (at, to, colour) in &swaps {
                let cmd = kb_editor::lines::set_part(tx.doc(), *at, to, *colour)?;
                tx.apply(cmd)?;
            }
            Ok(())
        })?;
        Ok(swaps.len())
    }

    /// Gives the selected parts `colour` (one undo entry). False when nothing was selected.
    pub fn recolour_selection(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        colour: ColorCode,
    ) -> Result<bool, String> {
        let mut lines = self.selected_lines();
        if lines.is_empty() {
            return Ok(false);
        }
        // A fitted shock takes the colour as its own: only its pieces in the shock's colour (the
        // cylinder, and the rod where LEGO makes it the same) change, the spring and a rod of its
        // own colour stay.
        let doc = self.model.editor.doc();
        let shocks: Vec<(u32, kb_editor::shock::Shock, String)> = self
            .selected_helpers()
            .into_iter()
            .filter(|b| b.word.eq_ignore_ascii_case(kb_editor::shock::WORD))
            .filter_map(|b| Some((b.file.0, kb_editor::shock::Shock::parse(&b.intent(doc))?, b.id.as_deref()?.to_string())))
            .collect();
        for b in self.selected_helpers().iter().filter(|b| shocks.iter().any(|(_, _, id)| b.id.as_deref() == Some(id.as_str()))) {
            for at in b.part_lines(doc) {
                lines.remove(&at);
            }
        }
        self.edit(renderer, lib, cache, store, "Colour", |tx| {
            for &at in &lines {
                let cmd = kb_editor::lines::set_colour(tx.doc(), at, colour)?;
                tx.apply(cmd)?;
            }
            for (d, shock, id) in &shocks {
                let b = kb_editor::helpers::find_block(tx.doc(), *d, id)
                    .ok_or_else(|| kb_editor::EditError::Helper("the shock is gone".into()))?;
                kb_editor::helpers::replace(tx, &b, &kb_editor::shock::Shock { colour: colour.0, ..shock.clone() })?;
            }
            Ok(())
        })?;
        // The shocks' pieces are new lines: they stay selected.
        if !shocks.is_empty() {
            let doc = self.model.editor.doc();
            let ats: BTreeSet<kb_editor::At> = shocks
                .iter()
                .filter_map(|(d, _, id)| kb_editor::helpers::find_block(doc, *d, id))
                .flat_map(|b| b.part_lines(doc))
                .collect();
            let mut set = self.selection.clone();
            set.extend(self.model.loaded.scene.instances.iter().enumerate().filter(|(_, i)| ats.contains(&i.origin)).map(|(k, _)| k));
            let primary = self.selected;
            self.set_selection(renderer, set, primary);
        }
        Ok(true)
    }

    /// Deletes the selected parts (one undo entry). False when nothing was selected.
    pub fn delete_selection(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<bool, String> {
        let lines = self.selected_lines();
        if lines.is_empty() {
            return Ok(false);
        }
        let n = self.selection.len();
        self.edit(renderer, lib, cache, store, if n == 1 { "Delete part" } else { "Delete parts" }, |tx| {
            kb_editor::ops::delete(tx, &lines)
        })?;
        Ok(true)
    }

    /// Only flexible parts are selected (hoses, tubes, cables, bands, chains, strings): there is
    /// nothing to move or turn as a whole.
    pub fn only_flexible_selected(&self) -> bool {
        let lines = self.selected_lines();
        !lines.is_empty() && kb_editor::helpers::without_flexible(self.model.editor.doc(), &lines).is_empty()
    }

    /// The helpers whose generated parts are all selected (intact ones: their parts select as
    /// one).
    pub fn selected_helpers(&self) -> Vec<kb_editor::helpers::Block> {
        let lines = self.selected_lines();
        let files: BTreeSet<(u32, u32)> = lines.iter().map(|&(d, f, _)| (d, f)).collect();
        let doc = self.model.editor.doc();
        files
            .into_iter()
            .flat_map(|(d, f)| kb_editor::helpers::blocks(doc, d, f))
            .filter(|b| {
                let parts = b.part_lines(doc);
                b.intact(doc) && !parts.is_empty() && parts.iter().all(|at| lines.contains(at))
            })
            .collect()
    }

    /// Turns the selected helpers' parts into plain parts (one undo entry). False when no
    /// helper was selected.
    pub fn detach_selection(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<bool, String> {
        let mut blocks = self.selected_helpers();
        if blocks.is_empty() {
            return Ok(false);
        }
        // From the bottom up, so the blocks above keep their lines.
        blocks.sort_by_key(|b| (b.file, b.span.0));
        self.edit(renderer, lib, cache, store, "Detach", |tx| {
            for b in blocks.iter().rev() {
                kb_editor::helpers::detach(tx, b)?;
            }
            Ok(())
        })?;
        Ok(true)
    }

    /// The selected parts as LDraw lines (for the clipboard, or to duplicate).
    pub fn copy_selection(&self) -> Vec<String> {
        if self.other_levels.is_empty() {
            return kb_editor::ops::copy_text(self.model.editor.doc(), &self.selected_lines());
        }
        // Parts of several levels: each line taken into the frame of the level being edited.
        let placed = |level: Option<u32>| level.map_or(glam::DAffine3::IDENTITY, |p| self.model.loaded.scene.placements[p as usize].xform);
        let here = placed(self.within()).inverse();
        let mut out = Vec::new();
        for (level, lines) in self.selected_lines_by_level() {
            let to = here * placed(level);
            for t in kb_editor::ops::copy_text(self.model.editor.doc(), &lines) {
                out.push(match kb_ldraw::parse_line(&t, 0, &mut Vec::new()) {
                    kb_ldraw::Line::Ref { xform, .. } => kb_mesh::edit::restyle(&t, &(to * xform)).unwrap_or(t),
                    _ => t,
                });
            }
        }
        out
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn paste_at(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        lines: &[String],
        offset: glam::DVec3,
    ) -> Result<(), String> {
        // Inside a submodel, new lines go at the end of its file, in its frame.
        let (file, lines, offset) = match self.within() {
            Some(p) => {
                let inv = self.frame().inverse();
                let local: Vec<String> = lines
                    .iter()
                    .map(|t| match kb_ldraw::parse_line(t, 0, &mut Vec::new()) {
                        kb_ldraw::Line::Ref { xform, .. } => kb_mesh::edit::restyle(t, &(inv * xform)).unwrap_or_else(|| t.clone()),
                        _ => t.clone(),
                    })
                    .collect();
                (self.model.loaded.scene.placements[p as usize].file, local, inv.transform_vector3(offset))
            }
            None => ((0, 0), lines.to_vec(), offset),
        };
        let mut ids = Vec::new();
        let paste = |tx: &mut kb_editor::Tx| {
            ids = kb_editor::ops::paste(tx, file, &lines, offset)?;
            Ok(())
        };
        // *Paste as unique copy*: the paste and the new files are one undo entry.
        let unique = (label == PASTE_UNIQUE).then(submodel::unique_key);
        match unique {
            Some(key) => self.edit_merged(renderer, lib, cache, store, label, key, paste)?,
            None => self.edit(renderer, lib, cache, store, label, paste)?,
        };
        self.select_new_lines(renderer, &ids);
        if unique.is_some() {
            self.make_selected_unique(renderer, lib, cache, store, PASTE_UNIQUE, unique)?;
        }
        Ok(())
    }

    /// New lines become the selection (in the copy being edited only: the others gain them too).
    pub(super) fn select_new_lines(&mut self, renderer: &mut Renderer, ids: &[kb_editor::LineId]) {
        let ids: BTreeSet<kb_editor::LineId> = ids.iter().copied().collect();
        let prefix = self.inline.as_ref().or(self.entered.as_ref()).map_or(&[][..], |e| e.chain.as_slice());
        let set: BTreeSet<usize> = self
            .model
            .inst_keys
            .iter()
            .enumerate()
            .filter(|(_, k)| {
                k.as_ref().is_some_and(|k| k.chain.starts_with(prefix) && k.chain.get(prefix.len()).is_some_and(|id| ids.contains(id)))
            })
            .map(|(i, _)| i)
            .collect();
        let primary = set.iter().next().copied();
        self.set_selection(renderer, set, primary);
    }

    /// *Append model*: the model at `path` joins this one at the end of the main file, where it
    /// was built, and its parts become the selection (one undo entry). Its submodels and the local
    /// files it uses come along as members of this model. Returns how many parts it brought.
    pub fn append_model(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        path: &std::path::Path,
    ) -> Result<usize, String> {
        let a = read_appended(lib, path)?;
        // It joins the model itself, not a submodel being edited.
        self.leave_to(renderer, 0);
        let here = &self.model.loaded.path;
        let model = here.file_name().map_or_else(|| "model.ldr".to_string(), |n| n.to_string_lossy().into_owned());
        let dir = here.parent().map(std::path::Path::to_path_buf);
        let taken = |n: &str| dir.as_ref().is_some_and(|d| d.join(n).is_file());
        let mut ids = Vec::new();
        self.edit(renderer, lib, cache, store, "Append model", |tx| {
            ids = kb_editor::ops::append(tx, &model, &a, &taken)?;
            Ok(())
        })?;
        let ids: BTreeSet<kb_editor::LineId> = ids.into_iter().collect();
        let set: BTreeSet<usize> = self
            .model
            .inst_keys
            .iter()
            .enumerate()
            .filter(|(_, k)| k.as_ref().is_some_and(|k| ids.contains(&k.chain[0])))
            .map(|(i, _)| i)
            .collect();
        let (n, primary) = (set.len(), set.iter().next().copied());
        self.set_selection(renderer, set, primary);
        Ok(n)
    }

    /// (part name, description, colour name, position) for the selected instance.
    pub fn selection_info(&self, lib: &Library) -> Option<(String, String, String, Vec3)> {
        let i = self.selected?;
        let inst = &self.model.loaded.scene.instances[i];
        let (name, desc) = match (&inst.mesh, &inst.assembly) {
            // A piece of a split assembly: name the assembly the file contains, then the piece.
            (MeshKey::Library(n), Some(a)) => {
                (format!("{} › {}", a.stem(), n.stem()), lib.entry(a).map(|e| e.description.to_string()).unwrap_or_default())
            }
            (MeshKey::Library(n), None) => (n.to_string(), lib.entry(n).map(|e| e.description.to_string()).unwrap_or_default()),
            (MeshKey::Doc { doc, file }, _) => {
                let f = self.model.loaded.scene.doc_file(*doc, *file).map(|(_, f)| f);
                (
                    f.and_then(|f| f.name.as_ref()).map(|n| n.to_string()).unwrap_or_default(),
                    f.map(|f| f.header.description.to_string()).unwrap_or_default(),
                )
            }
        };
        let colour = lib.colours().get(inst.color).map_or_else(|| format!("#{}", inst.color.0), |c| format!("{} ({})", c.name, c.code));
        let pos = inst.xform.translation.as_vec3();
        Some((name, desc, colour, pos))
    }

    /// Collects a finished placement check. True when it arrived.
    pub fn poll_snap(&mut self, renderer: &mut Renderer, name: &dyn Fn(u32) -> String) -> bool {
        let Some(rx) = &self.model.snap_job else { return false };
        let Ok(pc) = rx.try_recv() else { return false };
        self.model.snap_job = None;
        let Some(c) = &self.model.conn else { return false };
        let check = crate::placement::rows(pc, &self.model.loaded.scene, c, name);
        self.model.snap_choice = vec![SnapChoice::Open; check.proposals.len()];
        self.model.snap = Some(check);
        self.set_snap_focus(renderer, None);
        true
    }

    /// Focuses a placement row (or none) and previews it.
    pub fn set_snap_focus(&mut self, renderer: &mut Renderer, row: Option<usize>) {
        self.snap_focus = row;
        if row.is_some() {
            self.focus = None;
        }
        self.view_sig = None;
        self.apply_snap_preview(renderer);
    }

    /// Before (the problem's parts in red) or After (the parts its fix links, in green).
    pub fn set_problem_after(&mut self, after: bool) {
        self.problem_after = after;
        self.view_sig = None;
    }

    pub fn set_snap_after(&mut self, renderer: &mut Renderer, after: bool) {
        self.snap_after = after;
        self.apply_snap_preview(renderer);
    }

    /// Applies the accepted rows (and skips) to the model in memory: the parts move, and
    /// connectivity, the mechanism and the problems are rebuilt on a worker thread. Saving writes
    /// the edited documents. False when there was nothing to apply.
    pub fn apply_snaps(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<bool, String> {
        let pending = self.model.snap_pending();
        if pending.is_empty() {
            return Ok(false);
        }
        self.edit(renderer, lib, cache, store, "Placement fixes", |tx| kb_editor::lines::apply_pending(tx, &pending))?;
        Ok(true)
    }

    /// Writes near misses connected for the simulation to the model, as their placement moves,
    /// or with `apart` marks them to stay unconnected (one Undo). False if there was nothing to
    /// write.
    pub fn apply_auto_connected(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        rows: &[usize],
        apart: bool,
    ) -> Result<bool, String> {
        let pending = self.model.auto_connected_pending(rows, apart);
        if pending.is_empty() {
            return Ok(false);
        }
        self.edit(renderer, lib, cache, store, "Placement fixes", |tx| kb_editor::lines::apply_pending(tx, &pending))?;
        Ok(true)
    }

    /// Replaces the model's connection overrides (`!KINEBRICK JOINT/MESH/RATIO/GROUND`) with `ov`, in
    /// memory: ids are added to the parts it names, connectivity and the mechanism rebuild, *Undo*
    /// puts the previous set back, and saving writes it. Returns the pairs left out, as scene
    /// instances: a link to one copy of a repeated submodel's part that would read back as another
    /// copy's.
    pub fn set_connections(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        ov: &kb_connect::Overrides,
    ) -> Result<Vec<(usize, usize)>, String> {
        self.set_connections_as(renderer, lib, cache, store, ov, "Connections")
    }

    /// [`ModelView::set_connections`] with its own undo label.
    pub fn set_connections_as(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        ov: &kb_connect::Overrides,
        label: &str,
    ) -> Result<Vec<(usize, usize)>, String> {
        let conn = self.model.conn.as_ref().ok_or("connectivity is not built yet")?;
        let refs = crate::overrides::PartRefs { scene: &self.model.loaded.scene, part_of: &conn.part_of, parts: &conn.parts };
        let (lines, ids, unsaved) = crate::overrides::connection_lines(&refs, &conn.inst_of, ov);
        let inst = |p: u32| conn.inst_of[p as usize] as usize;
        let unsaved = unsaved.iter().map(|&(a, b)| (inst(a), inst(b))).collect();
        let pending = kb_mesh::edit::PendingEdits { ids, connections: Some(lines), ..Default::default() };
        self.edit(renderer, lib, cache, store, label, |tx| kb_editor::lines::apply_pending(tx, &pending))?;
        Ok(unsaved)
    }

    /// The mechanism's current pose becomes the model's (as [`ModelView::keep_pose`], without the
    /// hoses) and the connection overrides become `ov`, as one undo entry: Slides with the body
    /// nudged into its opening. Returns the pairs left out, as [`ModelView::set_connections`].
    pub fn keep_pose_and_connections(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        ov: &kb_connect::Overrides,
        label: &str,
    ) -> Result<Vec<(usize, usize)>, String> {
        let conn = self.model.conn.as_ref().ok_or("connectivity is not built yet")?;
        let mech = self.model.mech.as_deref().ok_or("the mechanism is not built yet")?;
        // The axes written in the parts' frames where they are going (as they read back).
        let parts: Vec<kb_connect::PartInst> = conn
            .parts
            .iter()
            .enumerate()
            .map(|(p, part)| {
                let pose = mech.poses.get(conn.graph.cluster_of[p] as usize).copied().unwrap_or(glam::DAffine3::IDENTITY);
                kb_connect::PartInst { xform: pose * part.xform, ..part.clone() }
            })
            .collect();
        let refs = crate::overrides::PartRefs { scene: &self.model.loaded.scene, part_of: &conn.part_of, parts: &parts };
        let (lines, ids, unsaved) = crate::overrides::connection_lines(&refs, &conn.inst_of, ov);
        let inst = |p: u32| conn.inst_of[p as usize] as usize;
        let unsaved = unsaved.iter().map(|&(a, b)| (inst(a), inst(b))).collect();
        let pending = kb_mesh::edit::PendingEdits { ids, connections: Some(lines), ..Default::default() };
        let (moved, _) = self.model.pose_lines_with(self.within(), &[]);
        self.model.playing = false;
        self.edit(renderer, lib, cache, store, label, |tx| {
            for &(at, x) in &moved {
                let cmd = kb_editor::lines::set_transform(tx.doc(), at, x)?;
                tx.apply(cmd)?;
            }
            kb_editor::lines::apply_pending(tx, &pending)
        })?;
        Ok(unsaved)
    }

    /// Runs an edit as one undo entry and rebuilds the scene from the edited documents.
    pub fn edit(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        f: impl FnOnce(&mut kb_editor::Tx) -> Result<(), kb_editor::EditError>,
    ) -> Result<kb_editor::ChangeSet, String> {
        // Any other edit ends placing a chain or band (it stays as it is) and a turn.
        self.chain = None;
        self.band = None;
        self.curve = None;
        self.pivot = None;
        self.transform = None;
        let changes = self.model.run_edit(lib, label, f)?;
        if !changes.is_empty() {
            self.rebuild(renderer, lib, cache, store);
        }
        Ok(changes)
    }

    /// Like [`ModelView::edit`], but folds into the undo entry on top while it has the same `key`
    /// and is open (typing in the Source pane; [`kb_editor::Editor::seal`] ends it).
    #[allow(clippy::too_many_arguments)]
    pub fn edit_merged(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        key: u64,
        f: impl FnOnce(&mut kb_editor::Tx) -> Result<(), kb_editor::EditError>,
    ) -> Result<kb_editor::ChangeSet, String> {
        let changes = self.model.run_edit_merged(lib, label, key, f)?;
        if !changes.is_empty() {
            self.rebuild(renderer, lib, cache, store);
        }
        Ok(changes)
    }

    /// Steps back the last edit, whatever made it (fixes, connections, parts). False when there
    /// was nothing to undo.
    pub fn undo(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> bool {
        self.chain = None;
        self.band = None;
        self.curve = None;
        let before = self.model.editor.docs().to_vec();
        let Some(changes) = self.model.undo_edit() else { return false };
        self.after_history(renderer, lib, cache, store, &changes, &before);
        true
    }

    /// Steps back the last edit, and the hide steps above it: for the panels whose Undo puts back
    /// their own changes. False when there was no edit to undo.
    pub fn undo_edit(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> bool {
        while self.model.editor.hide_on_top() {
            self.undo(renderer, lib, cache, store);
        }
        self.undo(renderer, lib, cache, store)
    }

    pub fn redo(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> bool {
        self.chain = None;
        self.band = None;
        self.curve = None;
        let before = self.model.editor.docs().to_vec();
        let Some(changes) = self.model.redo_edit() else { return false };
        self.after_history(renderer, lib, cache, store, &changes, &before);
        true
    }

    /// After an undo or redo: a hide step only changes the view, a timeline edit reads the timeline
    /// again (the mechanism keeps its pose); anything else rebuilds.
    fn after_history(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        changes: &kb_editor::ChangeSet,
        before: &[Arc<kb_ldraw::Document>],
    ) {
        self.hidden_edited = false;
        if let Some(step) = &changes.hidden {
            self.restore_hidden(renderer, step);
            return;
        }
        if changes.is_empty() {
            return;
        }
        if self.model.mech.is_some() && self.model.only_timeline_changed(before) && self.model.refresh_docs(lib, store) {
            let t = self.model.mech.as_deref().map_or(0.0, |m| m.t);
            self.model.reread_timeline();
            if self.model.balls.is_none() {
                self.model.seek(self.model.timeline.position(t));
                self.sync_poses(renderer);
            }
            return;
        }
        self.rebuild(renderer, lib, cache, store);
        self.hidden_edited = self.touches_hidden(changes);
    }

    /// Replaces the timeline and writes it into the model as one undo entry (`label`): its lines
    /// at the end of the main file. When every part it names has an id the scene is not rebuilt
    /// (the mechanism stays as it is); a part that needs a new id rebuilds it like any edit.
    /// Paused, the mechanism is posed again at the play head with the new speeds.
    pub fn set_timeline(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        tl: kb_sim::timeline::Timeline,
        label: &str,
    ) -> Result<(), String> {
        let (Some(conn), Some(mech)) = (&self.model.conn, &self.model.mech) else { return Err("the mechanism is not built yet".into()) };
        let refs = crate::overrides::PartRefs { scene: &self.model.loaded.scene, part_of: &conn.part_of, parts: &conn.parts };
        let (lines, ids) = tl.lines(mech, &refs, &conn.inst_of);
        let t = mech.t;
        let new_ids = !ids.is_empty();
        let write = |tx: &mut kb_editor::Tx| -> Result<(), kb_editor::EditError> {
            if new_ids {
                kb_editor::lines::apply_pending(tx, &kb_mesh::edit::PendingEdits { ids, ..Default::default() })?;
            }
            let n = tx.doc().file_len(0, 0).unwrap_or(0);
            for l in (0..n).rev() {
                if tx.doc().entry((0, 0, l)).is_some_and(|e| kb_sim::timeline::is_timeline(&e.line)) {
                    tx.remove((0, 0, l), 1)?;
                }
            }
            let end = tx.doc().end_of(0, 0).unwrap_or(0);
            tx.insert((0, 0, end), lines.iter().map(|t| format!("0 !KINEBRICK {t}")))
        };
        let was_playing = self.model.playing;
        if let Some(run) = &self.model.balls {
            run.set_timeline(tl.clone());
        }
        self.model.set_timeline(tl);
        if new_ids {
            self.edit(renderer, lib, cache, store, label, write)?;
            return Ok(());
        }
        let changes = self.model.run_edit(lib, label, write)?;
        if !changes.is_empty() && !self.model.refresh_docs(lib, store) {
            self.rebuild(renderer, lib, cache, store);
            return Ok(());
        }
        if !was_playing && self.model.balls.is_none() {
            self.model.seek(self.model.timeline.position(t));
            self.sync_poses(renderer);
        }
        Ok(())
    }

    /// Sets controller `k` (a battery box's switch, a speed regulator's dial) to `setting`: its
    /// motors run at it at once. Like playing, it is not saved: every controller opens off.
    pub fn set_control(&mut self, k: usize, setting: i32) -> Result<(), String> {
        let Some(c) = self.model.controls.list.get_mut(k) else { return Err("no such controller".into()) };
        let setting = c.clamp(setting);
        if c.setting == setting {
            return Ok(());
        }
        c.setting = setting;
        self.model.timeline.wired = self.model.controls.wired();
        self.model.timeline.wired_free = self.model.controls.wired_free();
        if let Some(run) = &self.model.balls {
            run.set_timeline(self.model.timeline.clone());
        }
        Ok(())
    }

    /// Poses the mechanism at `t` on the timeline (paused there).
    pub fn seek(&mut self, renderer: &mut Renderer, t: f64) {
        if self.model.balls.is_some() {
            return;
        }
        self.model.seek(t);
        self.sync_poses(renderer);
    }

    /// Flattens the edited documents again ([`Model::rescene`]), redraws the parts at their new
    /// rest places and starts rebuilding connectivity. When parts came or went (or changed
    /// colour), the renderer's instances are rebuilt: instances that stay keep their meshes and
    /// selection, and new parts' meshes bake on a worker.
    fn rebuild(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Vec<Option<usize>> {
        // Whatever was following the cursor belongs to the model before the edit.
        self.cancel_place(renderer);
        let (same, map) = self.model.rescene(lib, store);
        self.missing = crate::missing_parts::Info::of(&self.model.loaded.scene);
        self.moved_parts = crate::moved_parts::find(&self.model.loaded.scene, lib);
        self.refind_entered();
        for c in self.curves.take().into_iter().flatten() {
            c.end(renderer);
        }
        self.shocks = None;
        self.flex_spins.clear();
        self.moved.clear();
        self.focus = None;
        self.view_sig = None;
        self.motion_labels.clear();
        self.snap_focus = None;
        self.snap_previewed.clear();
        if same {
            for (i, inst) in self.model.loaded.scene.instances.iter().enumerate() {
                renderer.set_instance_model(i, DMat4::from(inst.xform).as_mat4());
            }
        } else {
            self.restructure(renderer, lib, cache, &map);
        }
        // The chain being built stays outlined; once it is kept or gone, the outline goes.
        crate::chain_ui::outline(self, renderer);
        self.model.start_conn(lib, cache, store);
        map
    }

    /// Rebuilds the scene after commands were run on [`ModelView::editor`] directly (an edit
    /// script). Returns each old instance's new index.
    pub fn reload_from_editor(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Vec<Option<usize>> {
        self.rebuild(renderer, lib, cache, store)
    }

    /// Rebuilds the renderer's instances after parts came or went. `map`: old instance → new.
    fn restructure(&mut self, renderer: &mut Renderer, lib: &Arc<Library>, cache: &Arc<kb_mesh::MeshCache>, map: &[Option<usize>]) {
        let (old_selected, old_selection) = (self.selected, std::mem::take(&mut self.selection));
        // The ball pool and a comparison's instances sit after the model's; they go.
        self.stop_balls(renderer);
        if self.diff.is_some() {
            self.detach_diff(renderer);
        }
        let new_keys = self.model.rekey();
        while self.slots.len() < self.model.loaded.keys.len() {
            self.slots.push(renderer.create_slot());
        }
        self.base_colours = self.model.loaded.scene.instances.iter().map(|i| colours_of(lib, i.color)).collect();
        renderer.set_instances(&self.renderer_instances());
        self.instances_rebuilt = true;
        let carry = |i: Option<usize>| i.and_then(|i| map.get(i).copied().flatten());
        if let Some(l) = &mut self.links {
            l.focus = carry(l.focus);
            l.menu = None;
        }
        // The renderer's list was rebuilt without flags: select the carried parts again.
        let set: BTreeSet<usize> = old_selection.iter().filter_map(|&i| carry(Some(i))).collect();
        for &k in &set {
            renderer.set_instance_flags(k, INST_SELECTED);
        }
        self.selected = carry(old_selected).filter(|p| set.contains(p)).or_else(|| set.iter().next().copied());
        self.selection = set;
        self.hidden = std::mem::take(&mut self.hidden).into_iter().filter_map(|i| carry(Some(i))).collect();
        if !new_keys.is_empty() {
            self.model.bake_new(lib, cache, new_keys);
        }
    }

    /// Takes in meshes baked for parts an edit added.
    pub fn poll_meshes(&mut self, renderer: &mut Renderer) {
        for (k, lod, mesh) in self.model.poll_meshes() {
            renderer.set_slot_lod(self.slots[k as usize], lod, &mesh);
        }
    }

    /// Collects rebuilt connectivity. True when it arrived (the mechanism is then built).
    pub fn poll_conn(&mut self) -> bool {
        if !self.model.poll_conn() {
            return false;
        }
        self.fitted_shown = self.model.conn.as_ref().is_none_or(|c| c.fitted.is_empty());
        true
    }

    /// Draws the pieces the connectivity fitted where they are now (once per connectivity).
    pub fn show_fitted(&mut self, renderer: &mut Renderer) {
        if std::mem::replace(&mut self.fitted_shown, true) {
            return;
        }
        let Some(c) = &self.model.conn else { return };
        for &(i, x) in &c.fitted {
            let pose = self
                .model
                .body_of_instance(i as usize)
                .zip(self.model.mech.as_deref())
                .map_or(glam::DAffine3::IDENTITY, |(b, m)| m.poses[b as usize]);
            renderer.set_instance_model(i as usize, DMat4::from(pose * x).as_mat4());
        }
    }

    /// Draws the focused row's parts at their new place (or puts previewed parts back).
    fn apply_snap_preview(&mut self, renderer: &mut Renderer) {
        let previewed = std::mem::take(&mut self.snap_previewed);
        let pose_of = |i: usize| -> glam::DAffine3 {
            let rest = self.model.loaded.scene.instances[i].xform;
            match (self.model.body_of_instance(i), &self.model.mech) {
                (Some(b), Some(m)) => m.poses[b as usize] * rest,
                _ => rest,
            }
        };
        for i in previewed {
            renderer.set_instance_model(i, DMat4::from(pose_of(i)).as_mat4());
        }
        let mut moved = Vec::new();
        if let Some(p) = self.snap_focus.and_then(|r| self.model.snap.as_ref()?.proposals.get(r))
            && self.snap_after
        {
            for (insts, t) in &p.moves {
                for &i in insts {
                    let model = glam::DAffine3::from_translation(*t) * pose_of(i);
                    renderer.set_instance_model(i, DMat4::from(model).as_mat4());
                    moved.push(i);
                }
            }
        }
        self.snap_previewed = moved;
    }

    /// Pushes the range-of-motion fans for the current poses (or clears them), and keeps their
    /// labels for the UI to write.
    pub fn apply_motion(&mut self, renderer: &mut Renderer, show: bool) {
        match (show, &self.model.mech, &self.model.conn, &self.model.motion) {
            (true, Some(m), Some(c), Some(r)) => {
                let o = crate::motion::overlay(m, c, r);
                renderer.set_overlay(&o.tris, &o.lines);
                self.motion_labels = o.labels;
            }
            _ => {
                renderer.set_overlay(&[], &[]);
                self.motion_labels.clear();
            }
        }
    }

    /// The slot a scene instance draws with.
    pub fn slot_of(&self, inst: usize) -> SlotId {
        self.slots[self.model.loaded.instance_key[inst] as usize]
    }

    /// Turns instance `inst`'s body by `degrees` about its joint axis through the solver (what
    /// it drives follows), as a drag would. For scripted checks (`--ui-actions turn:N:deg`).
    pub fn turn_instance(&mut self, renderer: &mut Renderer, inst: usize, degrees: f64) -> Result<(), String> {
        let body = self.model.body_of_instance(inst).ok_or("that part has no body")?;
        let mech = self.model.mech.as_deref().ok_or("the mechanism is not built yet")?;
        let axis = mech.bodies[body as usize].axis.ok_or("that part does not turn")?;
        let axis = (mech.poses[body as usize].matrix3 * axis.dir).normalize_or_zero();
        let mut turned = crate::chain_ui::turn_body(mech, body, axis, degrees.to_radians(), None)?;
        turned.drivers.clear();
        let before = self.model.mech.replace(turned.into()).map(kb_sim::tracked::Tracked::into_inner);
        if let Some(before) = before {
            self.model.record_drive(before);
        }
        self.sync_poses(renderer);
        Ok(())
    }

    /// Drive mode's Ctrl+Z (`back`) or Ctrl+Y: the pose before the last drive, or the drive
    /// undone last, shown. False with nothing to step to.
    pub fn step_drive(&mut self, renderer: &mut Renderer, back: bool) -> bool {
        let done = if back { self.model.undo_drive() } else { self.model.redo_drive() };
        if done {
            self.sync_poses(renderer);
        }
        done
    }
}

/// Keep pose's bent hoses, tubes and cables (`kept`: their shapes by member file, in their file's
/// frame) written as points that lay each out as it lies ([`kb_editor::curve::Curve::through_shape`]),
/// with their anchors where the edit put them. Returns the member files written so.
fn keep_as_points(
    tx: &mut kb_editor::Tx,
    cat: Option<&kb_partdata::flex::FlexCatalogue>,
    meshes: &Option<kb_editor::curve::PieceMeshes>,
    kept: &kb_editor::curve::KeptShapes,
) -> Result<Vec<String>, kb_editor::EditError> {
    use kb_editor::curve::{Curve, CurveHelper};
    use kb_editor::helpers;
    let mut done = Vec::new();
    let Some(cat) = cat else { return Ok(done) };
    for d in 0..tx.doc().docs().len() as u32 {
        for f in 0..tx.doc().docs()[d as usize].files.len() as u32 {
            // Writing one shifts the blocks after it: from the bottom up.
            for b in helpers::blocks(tx.doc(), d, f).into_iter().rev() {
                if !b.word.eq_ignore_ascii_case(kb_editor::curve::WORD) || !tx.was_intact(&b) {
                    continue;
                }
                let Some(h) = Curve::parse(&b.intent(tx.doc())).and_then(|c| CurveHelper::new(c, cat)) else { continue };
                let file = h.curve.file.to_ascii_lowercase();
                let Some(pts) = kept.get(&file) else { continue };
                let Ok(poses) = helpers::anchor_poses(tx.doc(), d, f, &h) else { continue };
                let Ok(curve) = h.curve.through_shape(&h.family, &poses, pts, KEEP_TOLERANCE) else { continue };
                helpers::replace(tx, &b, &CurveHelper { curve, family: h.family, meshes: meshes.clone(), kept: None })?;
                done.push(file);
            }
        }
    }
    Ok(done)
}

/// Keep pose saves a bent part as points that lay it out within this of where it lies (LDU).
const KEEP_TOLERANCE: f64 = 2.0;

/// The undo key Connect's move and the fit into an opening after it share (one undo step).
const CONNECT_KEY: u64 = 0x0063_6f6e_6e65_6374;

/// How far from the middle of its opening (LDU) a body nudged there may stay and still count as
/// fitted.
pub const FIT_GAP: f64 = 0.5;

impl ModelView {
    /// *Keep this pose* (Simulate), *Keep pose* (drive mode in Build), and a swing let go: the mechanism's
    /// current pose becomes the model's, as one undo entry (`label`), and the simulation starts
    /// again from there. Hoses and tubes are saved as they lie now (settled, in Drive mode).
    /// Returns how many lines moved, how many placements kept their pose because their parts
    /// moved apart, and how many flexible parts were saved as they lie.
    pub fn keep_pose(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
    ) -> Result<(usize, usize, usize), String> {
        self.keep_pose_with(renderer, lib, cache, store, label, &[])
    }

    /// Whether *Freeze model* has something to keep: in Simulate, balls running or the model
    /// moved from where it was built.
    pub fn can_freeze(&self) -> bool {
        !self.build
            && (self.model.posed() || self.model.balls.as_ref().is_some_and(|r| r.frame.as_ref().is_some_and(|f| !f.balls.is_empty())))
    }

    /// *Freeze model*: the model as it is now, one undo step. Every part goes where it has moved to
    /// (as [`ModelView::keep_pose`]), and the ball run's balls, wherever they are (in the sink, on
    /// the floor, in the module), become parts: the ball part in the colour each is drawn in, in a
    /// new submodel ([`FROZEN_BALLS`]) placed once in the main model. The run stops. Returns the
    /// lines moved, the submodel placements kept as built because their parts moved apart (as
    /// Keep this pose), and the balls added.
    pub fn freeze_model(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Result<(usize, usize, usize), String> {
        let center = self.ball_view.as_ref().map_or(glam::DVec3::ZERO, |b| b.center);
        let (part, _) = kb_sim::balls::ball_part(store);
        let balls = match self.model.balls.as_ref().and_then(|r| r.frame.as_ref()) {
            Some(f) => frozen_ball_lines(&part, &f.balls, &f.delivered, f.level, center),
            None => Vec::new(),
        };
        let here = &self.model.loaded.path;
        let model = here.file_name().map_or_else(|| "model.ldr".to_string(), |n| n.to_string_lossy().into_owned());
        let dir = here.parent().map(std::path::Path::to_path_buf);
        let n = balls.len();
        let add = (n > 0).then_some(FrozenBalls { model, dir, lines: balls });
        let (moved, apart, _) = self.keep_pose_and(renderer, lib, cache, store, "Freeze model", &[], add, None)?;
        Ok((moved, apart, n))
    }

    /// [`ModelView::keep_pose`], with instances in `own` posed on their own (moved within their
    /// body).
    pub fn keep_pose_with(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        own: &[(usize, glam::DAffine3)],
    ) -> Result<(usize, usize, usize), String> {
        self.keep_pose_and(renderer, lib, cache, store, label, own, None, None)
    }

    /// [`ModelView::keep_pose_with`], and with `balls` the balls put in as parts in the same edit;
    /// with `merge`, folded into the undo entry on top while it has that key and is open.
    #[allow(clippy::too_many_arguments)]
    fn keep_pose_and(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        own: &[(usize, glam::DAffine3)],
        balls: Option<FrozenBalls>,
        merge: Option<u64>,
    ) -> Result<(usize, usize, usize), String> {
        let (lines, apart) = self.model.pose_lines_with(self.within(), own);
        let kept: kb_editor::curve::KeptShapes = self.curves.iter().flatten().filter_map(crate::curve_sim::Live::kept).collect();
        if lines.is_empty() && kept.is_empty() && balls.is_none() {
            return Ok((0, apart.len(), 0));
        }
        self.stop_balls(renderer);
        self.model.playing = false;
        self.model.ensure_piece_meshes(lib);
        let shapes = Arc::new(kept);
        let kinds = kb_sim::model::helper_kinds_keeping(self.model.flex.clone(), self.model.piece_meshes.clone(), shapes.clone());
        // Those whose ends move regenerate after the edit too: along the same shapes.
        self.model.kept_shapes = (*shapes).clone();
        let mut laid = 0;
        let mut as_points: Vec<String> = Vec::new();
        let cat = self.model.flex.clone();
        let meshes = self.model.piece_meshes.clone();
        let write = |tx: &mut kb_editor::Tx| {
            for &(at, x) in &lines {
                let cmd = kb_editor::lines::set_transform(tx.doc(), at, x)?;
                tx.apply(cmd)?;
            }
            // Each bent one written as points that lay it out as it lies (its points in parts kept),
            // so it stays editable and opens the same; one that can't be is kept as its shape.
            as_points = keep_as_points(tx, cat.as_deref(), &meshes, &shapes)?;
            laid = as_points.len();
            laid += kb_editor::helpers::regenerate_where(tx, &kinds, kb_editor::curve::WORD, |doc, b| {
                kb_editor::curve::Curve::parse(&b.intent(doc)).is_some_and(|c| {
                    let f = c.file.to_ascii_lowercase();
                    shapes.contains_key(&f) && !as_points.contains(&f)
                })
            })?;
            if let Some(b) = &balls {
                b.insert(tx)?;
            }
            Ok(())
        };
        match merge {
            Some(key) => self.edit_merged(renderer, lib, cache, store, label, key, write)?,
            None => self.edit(renderer, lib, cache, store, label, write)?,
        };
        // The rods found again go on from the shapes saved as shapes, so nothing jumps (those saved
        // as points are laid out through them, as Build draws them).
        self.curve_seeds = shapes.iter().filter(|(f, _)| !as_points.contains(f)).map(|(f, p)| (f.clone(), p.clone())).collect();
        Ok((lines.len(), apart.len(), laid))
    }

    /// Advances the simulation (when playing) and moves the parts of moving bodies.
    pub fn sim_step(&mut self, renderer: &mut Renderer, dt: f64) {
        // In Build nothing runs, unless the timeline plays (Space), or springs a drag pushed
        // spring back.
        if self.build && !self.build_play && !self.drive_run {
            if self.model.springing {
                self.model.settle_springs(dt);
                self.sync_poses(renderer);
            }
            return;
        }
        // A ball run moves the mechanism itself (on its worker).
        if self.model.balls.is_some() || self.model.ball_prep.is_some() || self.model.pour.is_some() {
            self.poll_balls(renderer);
            if self.model.balls.is_some() {
                return;
            }
        }
        self.model.step(dt);
        self.sync_poses(renderer);
    }

    /// If problem `i` is a collision: pause and pose the mechanism where it happened.
    pub fn show_hit_pose(&mut self, renderer: &mut Renderer, i: usize) {
        self.model.pose_at_hit(i);
        self.sync_poses(renderer);
    }

    /// Drive mode: turns the dragged part toward the pointer over `dt` seconds. A hanging part
    /// swinging in Build also looks for a loop to close, and shows its pose when it closes.
    pub fn drag_to(
        &mut self,
        renderer: &mut Renderer,
        proj: &crate::drag::Projector,
        pointer: glam::DVec2,
        dt: f64,
        pace: crate::drag::Pace,
    ) {
        if let (Some((d, _)), Some(mech)) = (&mut self.model.drag, &mut self.model.mech) {
            d.drag(mech, proj, pointer, dt, pace);
            self.sync_poses(renderer);
        }
        if let Some(b) = self.model.swing {
            let had = self.model.closing.as_ref().is_some_and(crate::linkage::Closing::closed);
            self.model.closing = crate::linkage::try_close(&self.model, b);
            match &self.model.closing {
                Some(c) if c.closed() => {
                    let trial = c.trial.clone();
                    self.show_mech(renderer, &trial);
                }
                _ if had => {
                    let now = self.model.mech.as_deref().cloned();
                    if let Some(now) = now {
                        self.show_mech(renderer, &now);
                    }
                }
                _ => {}
            }
        }
    }

    /// A part grabbed with the Swing tool (`linkage::swinging`): it swings on its pin. Otherwise
    /// why it can't.
    pub fn start_swing(&mut self, inst: usize, proj: &crate::drag::Projector, pointer: glam::DVec2) -> Result<(), &'static str> {
        let b = crate::linkage::swinging(&self.model, inst).map_err(crate::linkage::NoSwing::reason)?;
        if !self.model.start_drag(inst, proj, pointer) {
            return Err("the mechanism around it is locked");
        }
        self.model.swing = Some(b);
        self.model.closing = None;
        Ok(())
    }

    /// Closes the loop hanging part `inst` reaches where it hangs now, as letting go of a swing
    /// there does (scripted checks). Returns what happened.
    pub fn close_at(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        inst: usize,
    ) -> Result<String, String> {
        let b = crate::linkage::swinging(&self.model, inst).map_err(|e| format!("that part can't swing: {}", e.reason()))?;
        let c = crate::linkage::try_close(&self.model, b).ok_or("its free end reaches no pin or hole")?;
        if !c.closed() {
            return Err(format!("out of reach: {:.1} LDU short", c.gap));
        }
        let moved = self.model.mech.as_deref().map_or(0, |now| crate::linkage::moved_bodies(now, &c.trial).len());
        self.model.mech = Some(c.trial.into());
        let (lines, _, _) = self.keep_pose(renderer, lib, cache, store, "Close linkage")?;
        Ok(format!("Closed the loop: {moved} bodies moved, {lines} lines written."))
    }

    /// Whether Tab steps through something in the view: the Connect tool's points (with what
    /// moves chosen and no way shown), the snaps of a part being placed, a chain's links.
    pub fn wants_tab(&self) -> bool {
        self.placing.is_some()
            || self.chain.is_some()
            || self.connect.as_ref().is_some_and(|c| !c.movers.is_empty() && c.choices.is_empty())
    }

    /// The Connect tool, each frame: on (with `on`) it follows the model and shows the choice
    /// picked; off, a choice being shown is put back.
    pub fn connect_frame(&mut self, renderer: &mut Renderer, on: bool, step: f64) {
        if !on {
            self.connect_pick = None;
            if self.connect.take().is_some_and(|c| !c.choices.is_empty()) {
                self.sync_poses(renderer);
            }
            return;
        }
        let mut c = self.connect.take().unwrap_or_default();
        c.refresh(self, step);
        // A part dropped in: once it is what moves, the point it was held by is picked.
        if let Some((port, at, built)) = self.connect_pick
            && self.model.conn_count > built
            && c.movers.len() == 1
        {
            self.connect_pick = None;
            if c.first.is_none() {
                c.first = c.held_point(&self.model, port, at);
            }
        }
        self.connect = Some(c);
    }

    /// Carries out a Connect tool request: shows the choice now picked, or keeps it (one undo
    /// step). Returns a message for the status line.
    pub fn connect_act(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        act: crate::connect_ui::Act,
    ) -> Option<String> {
        use crate::connect_ui::Act;
        if act == Act::Keep {
            let shown = self.connect.as_ref()?.shown().filter(|c| c.closed())?.clone();
            let own = self.own_poses(&shown.parts);
            self.connect = None;
            let moved = shown.moved;
            // The instances that move: of the bodies that move, and those moving on their own.
            let mut placed: Vec<usize> = own.iter().map(|o| o.0).collect();
            if let (Some(now), Some(c)) = (self.model.mech.as_deref(), &self.model.conn) {
                for b in kb_sim::linkage::moved_bodies(now, &shown.trial) {
                    placed.extend(now.bodies[b as usize].parts.iter().filter_map(|&p| c.inst_of.get(p as usize).map(|&i| i as usize)));
                }
            }
            self.model.mech = Some(shown.trial.into());
            // Open for the fit into an opening once the connectivity is in again (one undo step).
            self.model.editor.seal();
            self.fit_after_connect = None;
            return Some(match self.keep_pose_and(renderer, lib, cache, store, "Connect", &own, None, Some(CONNECT_KEY)) {
                Ok((n, _, _)) => {
                    self.fit_after_connect = Some(placed);
                    format!("Connected: {moved} part{} moved, {n} line{} written.", plural(moved), plural(n))
                }
                Err(e) => {
                    self.model.editor.seal();
                    format!("Could not connect them: {e}")
                }
            });
        }
        let picked = matches!(act, Act::Second(_) | Act::Meet(_));
        let note = crate::connect_ui::apply(self, act);
        // The point it goes to picked: kept at once, one undo step (Ctrl+Z puts it back). Out of
        // reach, the part stays where it was and the status line says how far apart they stay.
        if picked && let Some(shown) = self.connect.as_ref().and_then(|c| c.shown()).cloned() {
            if shown.closed() {
                return self.connect_act(renderer, lib, cache, store, Act::Keep);
            }
            crate::connect_ui::apply(self, Act::Cancel);
            self.sync_poses(renderer);
            return Some(format!("Can't connect them: {:.1} LDU apart at best.", shown.gap));
        }
        if std::env::var_os("KB_CONNECT_DEBUG").is_some()
            && let Some(c) = &self.connect
        {
            for ch in &c.choices {
                println!("connect: gap {:.3} moved {} roll {}", ch.gap, ch.moved, c.roll);
            }
        }
        match self.connect.as_ref().and_then(|c| c.shown()).cloned() {
            Some(ch) => {
                self.show_mech(renderer, &ch.trial);
                // Parts moving on their own, over their body's pose; their body redraws where it
                // is when put back.
                for (inst, pose) in self.own_poses(&ch.parts) {
                    renderer.set_instance_model(inst, DMat4::from(pose * self.model.loaded.scene.instances[inst].xform).as_mat4());
                    if let Some(b) = self.model.body_of_instance(inst).filter(|&b| (b as usize) < self.moved.len()) {
                        self.moved[b as usize] = true;
                    }
                }
            }
            None => self.sync_poses(renderer),
        }
        note
    }

    /// After Connect, once the connectivity is in again: the fit into an opening
    /// ([`ModelView::fit_into_opening`]) of the parts Connect placed, then Connect's undo entry
    /// closes. Returns a message for the status line when it fitted one.
    pub fn after_connect(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
    ) -> Option<String> {
        let placed = self.fit_after_connect.take()?;
        let fitted = self.fit_into_opening(renderer, lib, cache, store, &placed);
        self.model.editor.seal();
        fitted.map(|d| format!("Connected, and fitted into the middle of its opening ({d:.1} LDU) so it slides there. Ctrl+Z undoes both."))
    }

    /// After Connect: a body of the instances just `placed` that sits a little off the middle of
    /// an opening of the frame, walled on both sides in two directions ([`kb_connect::opening_fit`]),
    /// moves there through its linkage, folded into Connect's undo entry; the guide found there
    /// then makes it slide. Returns how far it moved (LDU); `None` leaves everything as it was.
    fn fit_into_opening(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        placed: &[usize],
    ) -> Option<f64> {
        let (c, mech) = (self.model.conn.as_ref()?, self.model.mech.as_deref()?);
        let mut bodies: Vec<u32> = placed.iter().filter_map(|&i| self.model.body_of_instance(i)).filter(|&b| b != mech.ground).collect();
        bodies.sort_unstable();
        bodies.dedup();
        let (body, shift, along) =
            bodies.into_iter().find_map(|b| kb_connect::opening_fit(&c.parts, &c.graph, b, mech.ground).map(|(s, a)| (b, s, a)))?;
        let mut moved = mech.clone();
        if moved.nudge(body, shift, along) >= FIT_GAP {
            return None;
        }
        self.model.mech = Some(moved.into());
        self.keep_pose_and(renderer, lib, cache, store, "Connect", &[], None, Some(CONNECT_KEY)).ok()?;
        Some(shift.length())
    }

    /// Graph parts' own poses as their instances'.
    fn own_poses(&self, parts: &[(u32, glam::DAffine3)]) -> Vec<(usize, glam::DAffine3)> {
        let Some(c) = &self.model.conn else { return Vec::new() };
        parts.iter().filter_map(|&(p, pose)| c.inst_of.get(p as usize).map(|&i| (i as usize, pose))).collect()
    }

    /// Draws every body as `mech` poses it (a trial pose while closing a loop).
    fn show_mech(&mut self, renderer: &mut Renderer, mech: &kb_mech::Mechanism) {
        let Some(c) = &self.model.conn else { return };
        if self.moved.len() != mech.bodies.len() {
            self.moved = vec![false; mech.bodies.len()];
        }
        for (b, body) in mech.bodies.iter().enumerate() {
            // Marked moved, so putting it back (sync_poses) redraws it where it was.
            self.moved[b] |= mech.poses[b] != glam::DAffine3::IDENTITY;
            for &part in &body.parts {
                let inst = c.inst_of[part as usize] as usize;
                renderer.set_instance_model(inst, DMat4::from(mech.poses[b] * self.model.loaded.scene.instances[inst].xform).as_mat4());
            }
        }
    }

    pub fn reset_sim(&mut self, renderer: &mut Renderer) {
        self.stop_balls(renderer);
        self.model.reset_mechanism();
        self.sync_poses(renderer);
    }

    fn sync_poses(&mut self, renderer: &mut Renderer) {
        let (Some(m), Some(c)) = (&self.model.mech, &self.model.conn) else { return };
        // A new mechanism starts with every body at rest.
        if self.moved.len() != m.bodies.len() {
            self.moved = vec![false; m.bodies.len()];
        }
        for (b, body) in m.bodies.iter().enumerate() {
            let pose = m.poses[b];
            let moving = pose != glam::DAffine3::IDENTITY;
            if !moving && !self.moved[b] {
                continue;
            }
            for &part in &body.parts {
                let inst = c.inst_of[part as usize] as usize;
                let model = DMat4::from(pose * self.model.loaded.scene.instances[inst].xform).as_mat4();
                renderer.set_instance_model(inst, model);
            }
            self.moved[b] = moving;
        }
    }

    /// Recomputes the problem list (after the mechanism or its drivers change).
    pub fn refresh_problems(&mut self, name: &dyn Fn(u32) -> String) {
        self.model.refresh_problems(name);
        if self.focus.is_some_and(|f| f >= self.model.problems.len()) {
            self.focus = None;
        }
        self.view_sig = None;
    }

    /// Pushes focus/isolation flags to the renderer when they change.
    pub fn apply_view(&mut self, renderer: &mut Renderer) {
        // Edit connections: the focused part and the parts it links to, the rest greyed.
        // Nothing greys until a part is picked.
        // Show body: the focused part's whole body instead.
        let links_focus = self.links.as_ref().and_then(|l| l.focus);
        let whole_body = self.links.as_ref().is_some_and(|l| l.body);
        let linked: Option<Vec<usize>> = links_focus.map(|i| {
            let c = self.model.conn.as_ref().filter(|_| !self.model.conn_busy());
            let mut v = c
                .and_then(|c| {
                    let p = c.part_of.get(i).copied().flatten()?;
                    Some(if whole_body {
                        crate::body_ui::instances(c, p)
                    } else {
                        crate::links::partner_instances(c, self.model.mech.as_deref(), p)
                    })
                })
                .unwrap_or_default();
            v.push(i);
            v
        });
        // Build's overlap check: a part that cuts into another shows as glass (the smaller of the
        // two), once the overlaps are found.
        let glass = if self.build && self.overlap && !self.model.conn_busy() { self.model.overlaps() } else { None };
        let sig = (
            self.focus.or(self.snap_focus.map(|r| usize::MAX - r)),
            (linked.clone(), self.links_close),
            self.isolation,
            self.model.mech.as_deref().map_or(0, |m| m.drivers.len()),
            self.model.problems.len(),
            self.problem_after,
            glass.as_ref().map_or(0, |g| Arc::as_ptr(g) as usize),
        );
        if self.view_sig.as_ref() == Some(&sig) {
            return;
        }
        self.view_sig = Some(sig);
        let n = self.base_colours.len();
        let mut flags = vec![0u32; n];
        // The diff's extra instances (its earlier version) show only in the diff's own views.
        let extras = self.diff.as_ref().map_or(0, |d| d.extras.len());
        let mut extra_flags = vec![kb_render::INST_HIDDEN; extras];
        let snap_row = self.snap_focus.and_then(|r| self.model.snap.as_ref()?.proposals.get(r));
        let conn = self.model.conn.as_ref();
        let inst = |p: u32| conn.map_or(0, |c| c.inst_of[p as usize] as usize);
        if let Some(d) = self.diff.as_ref().filter(|_| self.focus.is_none() && snap_row.is_none() && self.isolation == Isolation::All) {
            flags.copy_from_slice(&d.flags[..n]);
            extra_flags.copy_from_slice(&d.flags[n..]);
        } else if let Some(p) = snap_row.filter(|_| self.focus.is_none()) {
            // A placement row: the moving parts in their colours, what they snap onto muted,
            // everything else ghosted.
            flags.iter_mut().for_each(|f| *f = kb_render::INST_GHOST);
            for &i in &p.onto {
                flags[i] = kb_render::INST_MUTED;
            }
            for i in p.insts() {
                flags[i] = 0;
            }
        } else if let Some(keep) = linked.as_ref().filter(|_| self.focus.is_none()) {
            // The rest stays solid, greyed, so a part to link to is easy to aim at (see-through
            // only with X-ray, where the focus stays solid). Close parts only: it is hidden.
            let rest = if self.links_close { kb_render::INST_HIDDEN } else { kb_render::INST_MUTED };
            flags.iter_mut().for_each(|f| *f = rest);
            for &i in keep {
                if let Some(f) = flags.get_mut(i) {
                    *f = kb_render::INST_SOLID;
                }
            }
        } else if let Some(pr) = self.focus.and_then(|f| self.model.problems.get(f)) {
            flags.iter_mut().for_each(|f| *f = kb_render::INST_GHOST);
            for &p in &pr.context {
                flags[inst(p)] = kb_render::INST_MUTED;
            }
            if self.problem_after && !pr.fixes.is_empty() {
                // After: the parts the fix links, green; the problem's other parts as context.
                for &p in &pr.culprits {
                    flags[inst(p)] = kb_render::INST_MUTED;
                }
                for f in &pr.fixes {
                    flags[inst(f.a)] = kb_render::INST_FIXED;
                    flags[inst(f.b)] = kb_render::INST_FIXED;
                }
            } else {
                for &p in &pr.culprits {
                    flags[inst(p)] = kb_render::INST_PROBLEM;
                }
            }
        } else if self.isolation != Isolation::All
            && let Some(conn) = conn
        {
            let moving = self.model.moving_bodies();
            let off = if self.isolation == Isolation::MovingOnly { kb_render::INST_HIDDEN } else { kb_render::INST_GHOST };
            flags.iter_mut().for_each(|f| *f = off);
            for (pi, &cl) in conn.graph.cluster_of.iter().enumerate() {
                if moving.get(cl as usize).copied().unwrap_or(false) {
                    flags[inst(pi as u32)] = 0;
                }
            }
        }
        if let Some(g) = &glass {
            for o in g.iter() {
                if let Some(f) = flags.get_mut(inst(o.a)).filter(|f| **f == 0) {
                    *f = kb_render::INST_GLASS;
                }
            }
        }
        // Inside a submodel, the rest of the model is dimmed (and can't be picked: `pickable`).
        if let Some(p) = self.context().filter(|_| self.dim_outside) {
            for (i, f) in flags.iter_mut().enumerate() {
                if *f == 0 && kb_editor::ops::unit_line_in(&self.model.loaded.scene, i, Some(p)).is_none() {
                    *f = kb_render::INST_GHOST;
                }
            }
        }
        for &i in self.hidden.range(..n) {
            flags[i] |= kb_render::INST_HIDDEN;
        }
        for (i, f) in flags.into_iter().enumerate() {
            // Selection and the outline of a helper being built are kept.
            let sel = renderer.instance_flags(i) & (INST_SELECTED | kb_render::INST_OUTLINE | kb_render::INST_HOVERED);
            renderer.set_instance_flags(i, f | sel);
        }
        for (k, f) in extra_flags.into_iter().enumerate() {
            renderer.set_instance_flags(n + k, f);
        }
    }

    /// Pushes overlay lines and colour overrides for `o` to the renderer.
    pub fn apply_overlays(&self, renderer: &mut Renderer, o: OverlayOptions) {
        let Some(conn) = &self.model.conn else {
            renderer.set_debug_lines(&[]);
            return;
        };
        renderer.set_debug_lines(&conn.overlay_lines(o));
        let n = self.base_colours.len();
        let overrides = if o.clusters && self.links.is_some() {
            crate::body_links::colours(conn, self.model.mech.as_deref(), n)
        } else if o.clusters {
            conn.cluster_colours(n, self.model.mech.as_deref().map(|m| m.ground))
        } else if o.missing {
            conn.missing_colours(n)
        } else if o.steps {
            self.step_colours()
        } else if o.settings {
            self.setting_colours()
        } else {
            vec![None; n]
        };
        for (i, (&base, ov)) in self.base_colours.iter().zip(overrides).enumerate() {
            let base = self.diff.as_ref().and_then(|d| d.colours.get(i).copied()).unwrap_or(base);
            let (c, e) = ov.unwrap_or(base);
            renderer.set_instance_colors(i, c, e);
        }
    }

    /// The settings overlay: each part tinted by the setting that applies to it, the rest grey.
    fn setting_colours(&self) -> Vec<Option<(u32, u32)>> {
        let n = self.base_colours.len();
        let Some(conn) = &self.model.conn else { return vec![None; n] };
        let grey = Some((pack([150, 150, 150, 255]), pack([90, 90, 90, 255])));
        let mut out = vec![grey; n];
        let tags = kb_sim::explain::tags(&self.model.loaded.scene, conn, self.model.mech.as_deref());
        for (p, t) in tags.into_iter().enumerate() {
            let Some(t) = t else { continue };
            let [r, g, b] = t.rgb();
            if let Some(&i) = conn.inst_of.get(p) {
                out[i as usize] = Some((pack([r, g, b, 255]), pack([r / 3, g / 3, b / 3, 255])));
            }
        }
        out
    }

    /// Build steps: each step its own hue, in order round the colour wheel.
    fn step_colours(&self) -> Vec<Option<(u32, u32)>> {
        let insts = &self.model.loaded.scene.instances;
        let last = insts.iter().map(|i| i.step).max().unwrap_or(0).max(1);
        insts
            .iter()
            .map(|i| {
                let h = i.step as f32 / (last + 1) as f32 * 0.85;
                let [r, g, b] = crate::conn_view::hsv(h, 0.7, 0.95);
                Some((pack([r, g, b, 255]), pack([20, 20, 20, 255])))
            })
            .collect()
    }

    pub fn all_ready(&self) -> bool {
        // A view made without the loader (a new model) bakes on its own worker.
        (self.model.lod_times.len() == crate::loader::BAKE_ORDER.len() || self.model.without_loader)
            && self.model.mesh_job.is_none()
            && self.model.conn.is_some()
            && self.diff.as_ref().is_none_or(|d| d.meshes_ready())
    }
}

/// The model at `path` as [`kb_editor::ops::Appended`]: its main file's lines, its MPD members,
/// and the local files beside it that it (or they) use.
fn read_appended(lib: &Library, path: &std::path::Path) -> Result<kb_editor::ops::Appended, String> {
    use kb_ldraw::{Line, Meta, Resolved};
    let read = |p: &std::path::Path| -> Result<Arc<kb_ldraw::Document>, String> {
        let (bytes, _) = kb_ldraw::upgrade_legacy(std::fs::read(p).map_err(|e| format!("{}: {e}", p.display()))?);
        Ok(Arc::new(kb_ldraw::parse_document(&bytes).0))
    };
    // A file's lines as text, its `0 FILE` and `0 NOFILE` left out.
    let text = |doc: &Arc<kb_ldraw::Document>, f: u32| -> Vec<String> {
        let ed = kb_editor::EditDoc::new(vec![doc.clone()]);
        (0..ed.file_len(0, f).unwrap_or(0))
            .filter(|&l| !ed.entry((0, f, l)).is_some_and(|e| matches!(e.line, Line::Meta(Meta::File(_) | Meta::NoFile))))
            .map(|l| ed.text((0, f, l)).unwrap_or_default().trim_end().to_string())
            .collect()
    };
    let doc = read(path)?;
    let name = path.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
    let mut out = kb_editor::ops::Appended { name, main: text(&doc, 0), files: Vec::new() };
    for f in 1..doc.files.len() {
        let n = doc.files[f].name.as_ref().map_or_else(|| format!("part{f}.ldr"), |n| n.to_string());
        out.files.push((n, text(&doc, f as u32)));
    }
    // Local files, and the ones they use in turn.
    let mut queue = vec![(doc, path.parent().map(std::path::Path::to_path_buf))];
    while let Some((d, dir)) = queue.pop() {
        for e in d.files.iter().flat_map(|f| &f.lines) {
            let Line::Ref { file, .. } = &e.line else { continue };
            if out.files.iter().any(|(n, _)| n.eq_ignore_ascii_case(file.as_str())) {
                continue;
            }
            if let Resolved::Local(p) = lib.resolve(Some(&d), dir.as_deref(), file) {
                let local = read(&p)?;
                out.files.push((file.to_string(), text(&local, 0)));
                queue.push((local, p.parent().map(std::path::Path::to_path_buf)));
            }
        }
    }
    Ok(out)
}

/// "s" for any count but one.
fn plural(n: usize) -> &'static str {
    if n == 1 { "" } else { "s" }
}

/// Every part reachable from `start` through `joints` (of any kind, rigid or moving), `start`
/// included: what *Connected* and *Pick linked* take. Parts that only touch, with no joint, are
/// not linked.
fn linked_parts(n_parts: usize, joints: &[kb_connect::Joint], start: &[u32], in_frame: impl Fn(u32) -> bool) -> BTreeSet<u32> {
    let mut next: Vec<Vec<u32>> = vec![Vec::new(); n_parts];
    // A joint between the frame and a part off it is not walked: the walk stays on its side.
    for j in joints.iter().filter(|j| in_frame(j.a) == in_frame(j.b)) {
        next[j.a as usize].push(j.b);
        next[j.b as usize].push(j.a);
    }
    let mut parts: BTreeSet<u32> = start.iter().copied().collect();
    let mut todo = start.to_vec();
    while let Some(p) = todo.pop() {
        for &q in &next[p as usize] {
            if parts.insert(q) {
                todo.push(q);
            }
        }
    }
    parts
}

/// The selection after *Pick linked*: `linked` added (L), or taken out (Shift+L).
fn pick_linked_set(selection: &BTreeSet<usize>, linked: &BTreeSet<usize>, deselect: bool) -> BTreeSet<usize> {
    if deselect { selection.difference(linked).copied().collect() } else { selection.union(linked).copied().collect() }
}

/// *Freeze model*'s balls: their part lines, and the model's file name and folder (a member name
/// must not hide a file beside the model).
struct FrozenBalls {
    model: String,
    dir: Option<std::path::PathBuf>,
    lines: Vec<String>,
}

impl FrozenBalls {
    /// Puts the balls in a new member of the model (made MPD content first), placed once at the
    /// end of the main file.
    fn insert(&self, tx: &mut kb_editor::Tx) -> Result<(), kb_editor::EditError> {
        let (stem, ext) = FROZEN_BALLS.rsplit_once('.').unwrap_or((FROZEN_BALLS, "ldr"));
        let free = |n: &str| tx.doc().file_named(0, n).is_none() && !self.dir.as_ref().is_some_and(|d| d.join(n).is_file());
        let name = std::iter::once(FROZEN_BALLS.to_string())
            .chain((2..).map(|k| format!("{stem}-{k}.{ext}")))
            .find(|n| free(n))
            .expect("a free name");
        tx.make_mpd(0, &self.model)?;
        let mut member =
            vec!["0 Frozen balls".to_string(), format!("0 Name: {name}"), "0 Author: Kinebrick Studio (Freeze model)".to_string()];
        member.extend(self.lines.iter().cloned());
        let f = tx.doc().docs()[0].files.len() as u32;
        tx.insert_file(0, f, &name, &member)?;
        let end = tx.doc().end_of(0, 0).ok_or(kb_editor::EditError::NoLine(0, 0, 0))?;
        tx.insert(
            (0, 0, end),
            [String::new(), "0 // Frozen balls (Freeze model)".to_string(), format!("1 16 0 0 0 1 0 0 0 1 0 0 0 1 {name}")],
        )?;
        Ok(())
    }
}

#[cfg(test)]
mod freeze_tests {
    use super::*;

    fn bytes(ed: &kb_editor::Editor) -> String {
        String::from_utf8(kb_ldraw::write_document(&ed.docs()[0])).unwrap()
    }

    #[test]
    fn frozen_balls_go_in_a_submodel_of_their_own_and_undo_takes_them_out() {
        let src = "0 Module\r\n0 Name: module.ldr\r\n1 71 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
        let doc = Arc::new(kb_ldraw::parse_document(src.as_bytes()).0);
        let mut ed = kb_editor::Editor::new(kb_editor::EditDoc::new(vec![doc]));
        let part = kb_ldraw::PartName::new("43702.dat");
        // Two balls, the second turned a quarter about Y; the mesh's centre 20 LDU up its Y.
        let turn = [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]];
        let id = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let balls = [(id, [10.0, -50.0, 0.0]), (turn, [100.0, 0.0, 5.0])];
        let lines = frozen_ball_lines(&part, &balls, &[], false, glam::DVec3::new(0.0, -20.0, 0.0));
        assert_eq!(lines.len(), 2);
        let parsed = kb_ldraw::parse_document(format!("{}\r\n", lines[1]).as_bytes()).0;
        let kb_ldraw::Line::Ref { color, xform, file } = &parsed.files[0].lines[0].line else { panic!("{}", lines[1]) };
        assert_eq!((color.0, file.as_str()), (BALL_LOOKS[1].1, "43702.dat"));
        // The mesh's centre lands on the ball.
        let c = xform.transform_point3(glam::DVec3::new(0.0, -20.0, 0.0));
        assert!(c.abs_diff_eq(glam::DVec3::new(100.0, 0.0, 5.0), 1e-9), "{c}");
        let b = FrozenBalls { model: "module.ldr".into(), dir: None, lines: lines.clone() };
        ed.run("Freeze model", |tx| b.insert(tx)).unwrap();
        ed.run("Freeze model", |tx| b.insert(tx)).unwrap();
        let out = bytes(&ed);
        assert!(out.contains("1 16 0 0 0 1 0 0 0 1 0 0 0 1 frozen-balls.ldr\r\n"), "{out}");
        assert!(out.contains("1 16 0 0 0 1 0 0 0 1 0 0 0 1 frozen-balls-2.ldr\r\n"), "a second freeze, a second submodel: {out}");
        assert!(out.contains("\r\n0 FILE frozen-balls.ldr\r\n0 Frozen balls\r\n"), "{out}");
        assert!(out.contains(&lines[0]), "{out}");
        ed.undo().unwrap();
        ed.undo().unwrap();
        assert_eq!(bytes(&ed), src, "the model as it was, byte for byte");
    }
}

#[cfg(test)]
mod select_linked_tests {
    use super::*;
    use kb_connect::{Joint, JointKind, JointSource};

    fn joint(a: u32, b: u32, kind: JointKind) -> Joint {
        Joint { a, b, kind, contacts: Vec::new(), source: JointSource::Inferred }
    }

    /// 0–1 rigid, 1–2 a moving joint, 3–4 rigid on their own, 5 loose.
    fn joints() -> Vec<Joint> {
        let axis = kb_connect::Line3 { point: glam::DVec3::ZERO, dir: glam::DVec3::X };
        let turn = JointKind::Revolute { axis, friction: false, slides: false };
        vec![joint(0, 1, JointKind::Rigid), joint(1, 2, turn), joint(3, 4, JointKind::Rigid)]
    }

    #[test]
    fn linked_goes_through_every_joint_and_stops_at_the_island() {
        let j = joints();
        assert_eq!(linked_parts(6, &j, &[0], |_| false), [0, 1, 2].into());
        assert_eq!(linked_parts(6, &j, &[2], |_| false), [0, 1, 2].into(), "back up a moving joint too");
        assert_eq!(linked_parts(6, &j, &[4], |_| false), [3, 4].into());
        assert_eq!(linked_parts(6, &j, &[5], |_| false), [5].into(), "a loose part is linked to nothing");
        assert_eq!(linked_parts(6, &j, &[0, 3], |_| false), [0, 1, 2, 3, 4].into(), "Ctrl+L grows every selected island");
        assert!(linked_parts(6, &j, &[], |_| false).is_empty());
    }

    /// The 8094 report: L on the arm took the base it turns on, and with it the whole model.
    #[test]
    fn l_stays_off_the_frame() {
        let j = joints();
        // 0–1 is the frame; 2 turns on it.
        let frame = |p: u32| p <= 1;
        assert_eq!(linked_parts(6, &j, &[2], frame), [2].into(), "a moving part does not take the frame it turns on");
        assert_eq!(linked_parts(6, &j, &[0], frame), [0, 1].into(), "a frame part takes the frame, not what moves on it");
        assert_eq!(linked_parts(6, &j, &[4], frame), [3, 4].into(), "parts off the frame link as before");
    }

    #[test]
    fn l_adds_to_the_selection_and_shift_l_takes_out() {
        let selection: BTreeSet<usize> = [5, 7].into();
        let linked: BTreeSet<usize> = [1, 2, 7].into();
        assert_eq!(pick_linked_set(&selection, &linked, false), [1, 2, 5, 7].into(), "L keeps what was selected");
        assert_eq!(pick_linked_set(&selection, &linked, true), [5].into());
        assert_eq!(pick_linked_set(&BTreeSet::new(), &linked, true), BTreeSet::new());
    }
}

//! Build actions in one list (plan `build-helpers.md` §3.2): the context bar by the selection,
//! the viewport's right-click menu and the action palette (Ctrl+K) all show the actions that fit
//! what is selected, each with its key. Helpers add theirs here.

use crate::UiActions;
use crate::help::HelpExt;
use crate::keymap::{Cmd, Keymap};
use crate::kit::{self, Btn, MenuItem, icon};
use crate::theme;
use crate::view::ModelView;
use kb_render::OrbitCamera;

/// What an action does; [`crate::edit_actions`] runs it.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActionId {
    /// A chain round the selected wheels.
    WrapChain,
    /// The selected chain's session again: its link part, single links, wheels and length.
    EditChain,
    /// The selected parts (built onto one chain link) copied to other links.
    RepeatAlongChain,
    /// A rubber belt round the selected pulleys.
    AddBand,
    EditBand,
    AddString,
    /// A flexible axle or a hose bent between two selected parts' holes.
    AddCurve(kb_editor::curve::CurveKind),
    /// The selected shock absorber fitted between its pin and one in reach.
    FitShock,
    /// The selected universal joint fitted on its axle, its free end on one in reach or free.
    FitUJoint,
    /// The selected valve shortcut split into its box and a lever that works it.
    SplitValve,
    /// The model's LDCad cables become our cables.
    ConvertLdcadCables,
    /// The model's LDCad pneumatics (hoses, loose cylinders, a free hand pump, held valves)
    /// become ones the app simulates.
    ConvertPneumatics,
    /// Loose shock, actuator, cylinder and pump pieces become the whole part.
    MakePiecesWhole,
    /// LDCad flexible axles become ours ([`crate::flex_axle_convert`]).
    ConvertFlexAxles,
    /// The selected hose's, tube's or flexible axle's points: shown, added and moved.
    EditCurve,
    /// The selected helpers' parts become plain parts.
    Detach,
    /// Adds what is rigidly attached (`true`: through every joint).
    Attached(bool),
    /// The selected part's body and what hangs from it.
    Hanging,
    /// Adds every shown part like a selected one: the same part, the same colour, or both.
    Same {
        part: bool,
        colour: bool,
    },
    /// Turns the selection about its pivot.
    TurnPivot,
    /// Edit connections mode on the selected part.
    EditConnections,
    /// The selected parts are a cam's driver: asks for what they push, then makes the cam.
    MakeCam,
    /// Asks a name, then the selected parts become a submodel.
    MakeSubmodel,
    /// The selected submodels go back to loose parts.
    ReleaseSubmodel,
    /// The selected submodels each get a file of their own, so edits change that copy alone.
    MakeUnique,
    /// The selected part swapped for the palette's chosen part, in its place.
    Replace,
    Duplicate,
    Delete,
    /// Simulate: the parts where they have moved to and the running balls as parts, kept in the
    /// model (one undo step).
    FreezeModel,
}

/// Where an action stands in the right-click menu: groups in this order, a line between.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Group {
    /// Connecting and the helpers (chains, bands, hoses…).
    Connect,
    /// Growing the selection.
    Select,
    /// Changes to the model's lines.
    Edit,
    /// Delete, last and in the error tone.
    Delete,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Action {
    pub id: ActionId,
    pub label: &'static str,
    /// The key, as shown (`Shift+D`; the keymap's).
    pub key: String,
    pub hint: &'static str,
    pub group: Group,
    /// Why it doesn't fit now (`None`: it does). The palette shows these greyed, so it teaches
    /// what exists.
    pub why: Option<&'static str>,
}

impl ActionId {
    /// Its page in the manual (`crate::help`).
    pub fn topic(self) -> Option<&'static str> {
        Some(match self {
            ActionId::WrapChain | ActionId::EditChain | ActionId::RepeatAlongChain => "chain",
            ActionId::AddBand | ActionId::EditBand => "band",
            ActionId::AddString => "string",
            ActionId::AddCurve(kb_editor::curve::CurveKind::Axle) => "flex-axle",
            ActionId::AddCurve(kb_editor::curve::CurveKind::Hose) => "hose",
            ActionId::AddCurve(kb_editor::curve::CurveKind::Tube) => "tube",
            ActionId::AddCurve(kb_editor::curve::CurveKind::Cable(_) | kb_editor::curve::CurveKind::Lead(_)) => "cable",
            ActionId::FitShock => "shock",
            ActionId::FitUJoint => "ujoint",
            ActionId::SplitValve => "air",
            ActionId::ConvertLdcadCables => "cable",
            ActionId::ConvertPneumatics => "air",
            ActionId::MakePiecesWhole => "shock",
            ActionId::ConvertFlexAxles => "flex-axle",
            ActionId::EditCurve => "tube",
            ActionId::Detach => "helpers",
            ActionId::Attached(_) | ActionId::Hanging | ActionId::Same { .. } => "select",
            ActionId::TurnPivot => "pivot",
            ActionId::EditConnections => "edit-connections",
            ActionId::MakeCam => "cams",
            ActionId::MakeSubmodel | ActionId::ReleaseSubmodel => "make-submodel",
            ActionId::MakeUnique => "submodels",
            ActionId::FreezeModel => "freeze-model",
            ActionId::Replace => "replace",
            ActionId::Duplicate | ActionId::Delete => return None,
        })
    }

    /// Made for what is selected: a chain round wheels, a band round pulleys, a string, a wire
    /// between electric parts, a tube between nipples, a shock fitted, a valve split. Only these
    /// show on the context bar. A flexible axle or hose fits any two parts with holes, so it is
    /// left to the right-click menu.
    pub fn special(self) -> bool {
        use kb_editor::curve::CurveKind;
        matches!(
            self,
            ActionId::WrapChain
                | ActionId::RepeatAlongChain
                | ActionId::AddBand
                | ActionId::AddString
                | ActionId::AddCurve(CurveKind::Cable(_) | CurveKind::Lead(_) | CurveKind::Tube)
                | ActionId::FitShock
                | ActionId::FitUJoint
                | ActionId::SplitValve
        )
    }

    /// A small icon for the context bar and the menus, where it has one.
    pub fn icon(self) -> Option<&'static str> {
        match self {
            ActionId::Duplicate => Some(icon::DUPLICATE),
            ActionId::Delete => Some(icon::TRASH),
            ActionId::EditConnections => Some(icon::LINK),
            ActionId::WrapChain | ActionId::EditChain | ActionId::AddBand | ActionId::EditBand | ActionId::AddString => {
                Some(icon::LINK_SIMPLE)
            }
            ActionId::MakeSubmodel | ActionId::ReleaseSubmodel | ActionId::MakeUnique => Some(icon::CUBE),
            _ => None,
        }
    }
}

/// An action's button: its topic's card on hover, or its hint when it has none.
fn hint(r: egui::Response, a: &Action) -> egui::Response {
    match a.id.topic() {
        Some(t) => r.help(t),
        None if a.key.is_empty() => r.on_hover_text(a.hint),
        None => r.on_hover_text(format!("{} ({})", a.hint, a.key)),
    }
}

/// The actions that fit the selection, helpers first.
pub fn available(m: &ModelView, keys: &Keymap) -> Vec<Action> {
    catalog(m, keys).into_iter().filter(|a| a.why.is_none()).collect()
}

/// Every Build action, each with why it doesn't fit now when it doesn't (`why`), helpers first.
/// The ones that only change what a selected helper is (Edit chain, Edit band, Edit tube) are
/// listed only when they fit: their Add or Wrap stands for them otherwise.
pub fn catalog(m: &ModelView, keys: &Keymap) -> Vec<Action> {
    use kb_editor::curve::CurveKind;
    let mut out = Vec::new();
    if !m.build {
        out.push(Action {
            id: ActionId::FreezeModel,
            label: "Freeze model",
            key: keys.labels(Cmd::FreezeModel),
            hint: "Keep the model as it is now: every part where it has moved to, and the running balls as parts in a submodel (one undo step)",
            group: Group::Edit,
            why: (!m.can_freeze()).then_some("Simulate balls or play the model first"),
        });
        return out;
    }
    let none = m.selection.is_empty();
    let first = "Select parts first";
    let mut add = |fits: bool, why: &'static str, group: Group, id: ActionId, label: &'static str, key: String, hint: &'static str| {
        let why = if fits { None } else { Some(if none { first } else { why }) };
        out.push(Action { id, label, key, hint, group, why });
    };
    let sel = !none;
    let c = Group::Connect;
    add(
        sel && crate::chain_ui::can_wrap(m),
        "Select only the gears or sprockets to wrap (two or more)",
        c,
        ActionId::WrapChain,
        "Wrap with chain",
        keys.labels(Cmd::WrapChain),
        "A chain or tread round the selected gears or sprockets",
    );
    if sel && crate::chain_ui::editable(m).is_some() {
        add(
            true,
            "",
            c,
            ActionId::EditChain,
            "Edit chain",
            keys.labels(Cmd::WrapChain),
            "Choose its link part, swap single links for ones with a pin or fitting, flip or add wheels",
        );
    }
    add(
        sel && crate::chain_ui::repeatable(m).is_some(),
        "Select parts built onto one chain link",
        c,
        ActionId::RepeatAlongChain,
        "Repeat along chain",
        String::new(),
        "Copy these parts onto other links of their chain: pick the links (1 in every n, clicks), then Copy to picked links",
    );
    add(
        sel && crate::band_ui::can_add(m),
        "Select only the pulleys (two or more)",
        c,
        ActionId::AddBand,
        "Add band",
        keys.labels(Cmd::AddBand),
        "A rubber belt round the selected pulleys, the smallest that reaches",
    );
    if sel && crate::band_ui::editable(m).is_some() {
        add(
            true,
            "",
            c,
            ActionId::EditBand,
            "Edit band",
            keys.labels(Cmd::AddBand),
            "Change its belt size, or whether it is a belt or a spring",
        );
    }
    add(
        sel && crate::string_ui::can_add(m),
        "Select only the pulleys and the part the string is tied to",
        c,
        ActionId::AddString,
        "Add string",
        keys.labels(Cmd::AddString),
        "A string from the part it is tied to over the selected pulleys (to a drum, or to a second tied part)",
    );
    for (kind, label, cmd, why, hint) in [
        (
            CurveKind::Axle,
            "Flexible axle",
            Cmd::AddFlexAxle,
            "Select just the two parts, with free axle holes",
            "A flexible axle bent between the two parts' nearest free holes, the shortest that reaches",
        ),
        (
            CurveKind::Hose,
            "Hose",
            Cmd::AddHose,
            "Select just the two parts, with free holes",
            "A hose bent between the two parts' nearest free holes, cut to length",
        ),
        (
            CurveKind::Tube,
            "Tube",
            Cmd::AddTube,
            "Select just the two pneumatic parts, with free nipples",
            "A pneumatic tube over the two parts' nearest nipples, cut to length; in Simulate air flows through it",
        ),
        (
            CurveKind::CABLE,
            "Cable",
            Cmd::AddCable,
            "Select just the two Power Functions parts, with free sockets",
            "A Power Functions wire from a free socket on each part: a plug on each, the wire cut to length between them",
        ),
    ] {
        add(sel && crate::curve_ui::can_add(m, kind), why, c, ActionId::AddCurve(kind), label, keys.labels(cmd), hint);
    }
    add(
        sel && crate::shock_ui::can_fit(m),
        "Select a shock absorber",
        c,
        ActionId::FitShock,
        "Fit shock",
        keys.labels(Cmd::FitShock),
        "Its free end reaches the pin in line with it within its stroke (drag its end's grip to choose another); the rod slides and springs back in Simulate",
    );
    add(
        sel && crate::ujoint_ui::can_fit(m),
        "Select a universal joint",
        c,
        ActionId::FitUJoint,
        "Fit U-joint",
        keys.labels(Cmd::FitShock),
        "Its free end goes on the axle through its cross most in line with it, or stays free to bend with the ring; drag its end's grip onto another axle",
    );
    if let Some(word) = m.selected_curve_word().filter(|_| sel && m.point_edit.is_none()) {
        add(
            true,
            "",
            c,
            ActionId::EditCurve,
            match word {
                "tube" => "Edit tube",
                "hose" => "Edit hose",
                "cable" => "Edit cable",
                _ => "Edit flexible axle",
            },
            keys.labels(Cmd::EditCurve),
            "Its points: double-click it or press N to add one, drag one into a hole or clip, double-click one to take it away",
        );
    }
    if crate::ldcad_cable_ui::can_convert(m) {
        add(
            true,
            "",
            c,
            ActionId::ConvertLdcadCables,
            "Make cables editable",
            keys.labels(Cmd::ConvertLdcadCables),
            "The model's LDCad cables become Kinebrick cables: their plugs sit on the sockets they are on, a motor's own wire starts at the motor, and E edits their points",
        );
    }
    add(
        sel && crate::valve_ui::can_split(m),
        "Select a pneumatic valve",
        c,
        ActionId::SplitValve,
        "Split valve",
        keys.labels(Cmd::SplitValve),
        "The valve becomes its box and its lever: in Simulate the lever turns and works it (a timeline track or a drag)",
    );
    add(
        sel && !m.selected_helpers().is_empty(),
        "Select a helper's parts (a chain, band, string or flexible axle)",
        c,
        ActionId::Detach,
        "Detach",
        keys.labels(Cmd::Detach),
        "Keep the generated parts as plain parts; the helper that made them goes",
    );
    let conn = m.model.conn.is_some();
    let working = "The connections are still being worked out";
    add(
        sel && conn && m.selection.len() == 1,
        if conn { "Select one part" } else { working },
        c,
        ActionId::EditConnections,
        "Edit connections",
        keys.labels(Cmd::EditConnections),
        "How this part is joined to the others, drawn on the model; change a link or add one",
    );
    let s = Group::Select;
    add(
        sel && conn,
        working,
        s,
        ActionId::Attached(false),
        "Attached",
        keys.labels(Cmd::SelectAttached),
        "Add the parts rigidly attached to the selection",
    );
    add(
        sel && conn,
        working,
        s,
        ActionId::Attached(true),
        "Connected",
        keys.labels(Cmd::SelectAttachedAll),
        "Add every part linked to the selection, through moving joints too (L over a part adds it and its links)",
    );
    let mech = m.model.mech.is_some();
    let moving = "The mechanism is still being worked out";
    add(
        sel && mech,
        moving,
        s,
        ActionId::Hanging,
        "What hangs from it",
        keys.labels(Cmd::SelectHanging),
        "The part's body and everything hanging from it (Alt+L over a part; again: the body alone)",
    );
    for (part, colour, label, cmd, why) in [
        (true, false, "Same part", Cmd::SelectSamePart, "Add every shown part that is the same part as one selected, in any colour"),
        (
            true,
            true,
            "Same part and colour",
            Cmd::SelectSamePartColour,
            "Add every shown part that is the same part in the same colour as one selected",
        ),
        (false, true, "Same colour", Cmd::SelectSameColour, "Add every shown part in a colour of the selection"),
    ] {
        add(sel, "", s, ActionId::Same { part, colour }, label, keys.labels(cmd), why);
    }
    let e = Group::Edit;
    add(
        can_replace(m),
        "Select one part, and choose a different part in the palette",
        e,
        ActionId::Replace,
        "Replace part",
        keys.labels(Cmd::Replace),
        "Put the part chosen in the palette in its place, joined to what it was joined to; its colour and links stay",
    );
    add(
        sel && mech && m.can_pivot(),
        if mech { "Select a part that turns on a joint" } else { moving },
        e,
        ActionId::TurnPivot,
        "Turn on pivot",
        keys.labels(Cmd::TurnPivot),
        "Turn it about its joint with what hangs from it, in whole teeth of the gears it re-meshes",
    );
    add(
        sel && mech,
        "The model has no mechanism yet",
        e,
        ActionId::MakeCam,
        "Make cam…",
        String::new(),
        "The selected part pushes (a lobe or crank, a ramp beside a track, a link of a chain): click what it pushes next, and the cam is made. With two parts selected, it is made at once",
    );
    add(
        sel,
        first,
        e,
        ActionId::MakeSubmodel,
        "Make submodel",
        keys.labels(Cmd::MakeSubmodel),
        "The selected parts become a submodel: they stay where they are, and move, copy and delete as one",
    );
    add(
        sel && !m.releasable().is_empty(),
        "Select a submodel",
        e,
        ActionId::ReleaseSubmodel,
        "Release submodel",
        keys.labels(Cmd::ReleaseSubmodel),
        "Its parts become loose parts where they are; the other copies stay a submodel",
    );
    add(
        sel && !m.uniquable().is_empty(),
        "Select a submodel that has other copies",
        e,
        ActionId::MakeUnique,
        "Make unique",
        String::new(),
        "A file of its own for this copy, so edits inside it change it alone",
    );
    add(sel, first, e, ActionId::Duplicate, "Duplicate", keys.labels(Cmd::Duplicate), "A copy on the cursor");
    add(sel, first, Group::Delete, ActionId::Delete, "Delete", keys.labels(Cmd::Delete), "Delete the selected parts");
    out
}

/// Whether Replace part fits: one part selected and another part chosen in the palette.
pub fn can_replace(m: &ModelView) -> bool {
    m.replace_with.as_ref().is_some_and(|new| m.replace_target().is_ok_and(|(_, _, old)| old != *new))
}

/// The keys of actions that have none elsewhere (the rest are in `build_keys`).
pub fn keys(ui: &egui::Ui, m: &ModelView, keys: &Keymap, act: &mut UiActions) {
    ui.input(|i| {
        if keys.pressed(i, Cmd::Detach) && !m.selection.is_empty() {
            act.action = Some(ActionId::Detach);
        }
        if keys.pressed(i, Cmd::MakeSubmodel) && !m.selection.is_empty() {
            act.action = Some(ActionId::MakeSubmodel);
        }
        if keys.pressed(i, Cmd::Replace) && can_replace(m) {
            act.action = Some(ActionId::Replace);
        }
        if keys.pressed(i, Cmd::ReleaseSubmodel) && !m.releasable().is_empty() {
            act.action = Some(ActionId::ReleaseSubmodel);
        }
        if keys.pressed(i, Cmd::WrapChain) && crate::chain_ui::can_wrap(m) {
            act.action = Some(ActionId::WrapChain);
        } else if keys.pressed(i, Cmd::WrapChain) && crate::chain_ui::editable(m).is_some() {
            act.action = Some(ActionId::EditChain);
        }
        if keys.pressed(i, Cmd::AddBand) && crate::band_ui::can_add(m) {
            act.action = Some(ActionId::AddBand);
        } else if keys.pressed(i, Cmd::AddBand) && crate::band_ui::editable(m).is_some() {
            act.action = Some(ActionId::EditBand);
        }
        if keys.pressed(i, Cmd::AddString) && crate::string_ui::can_add(m) {
            act.action = Some(ActionId::AddString);
        }
        if keys.pressed(i, Cmd::FitShock) && crate::shock_ui::can_fit(m) {
            act.action = Some(ActionId::FitShock);
        } else if keys.pressed(i, Cmd::FitShock) && crate::ujoint_ui::can_fit(m) {
            act.action = Some(ActionId::FitUJoint);
        }
        if keys.pressed(i, Cmd::SplitValve) && crate::valve_ui::can_split(m) {
            act.action = Some(ActionId::SplitValve);
        }
        if keys.pressed(i, Cmd::ConvertLdcadCables) {
            act.action = Some(ActionId::ConvertLdcadCables);
        }
        if keys.pressed(i, Cmd::EditCurve) && m.point_edit.is_none() && m.selected_curve_word().is_some() {
            act.action = Some(ActionId::EditCurve);
        }
        if keys.pressed(i, Cmd::NewPoint) && m.point_edit.is_some() {
            act.new_point = true;
        }
        // Held, not pressed: the part settles while it is down.
        act.relax_hold |= m.point_edit.is_some() && keys.down(i, Cmd::RelaxCurve);
        for (cmd, kind) in [
            (Cmd::AddFlexAxle, kb_editor::curve::CurveKind::Axle),
            (Cmd::AddHose, kb_editor::curve::CurveKind::Hose),
            (Cmd::AddTube, kb_editor::curve::CurveKind::Tube),
            (Cmd::AddCable, kb_editor::curve::CurveKind::CABLE),
        ] {
            if keys.pressed(i, cmd) && crate::curve_ui::can_add(m, kind) {
                act.action = Some(ActionId::AddCurve(kind));
            }
        }
    });
}

/// The selection's box on screen (from its parts' bounds, or an origin where those aren't known),
/// when any of it is in front.
pub fn selection_rect(rect: egui::Rect, m: &ModelView, camera: &OrbitCamera) -> Option<egui::Rect> {
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let mut out: Option<egui::Rect> = None;
    let mut add = |p: glam::Vec3| {
        let clip = vp * p.extend(1.0);
        if clip.w > 0.0 {
            let ndc = clip.truncate() / clip.w;
            let s = egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height());
            out = Some(out.map_or(egui::Rect::from_min_max(s, s), |r| r.union(egui::Rect::from_min_max(s, s))));
        }
    };
    // A big selection: its first parts are enough to place the bar.
    for &i in m.selection.iter().take(512) {
        let xform = m.model.loaded.scene.instances[i].xform;
        let conn = m.model.conn.as_ref();
        match conn.and_then(|c| c.parts.get(c.part_of.get(i).copied().flatten()? as usize)?.bounds) {
            Some((lo, hi)) => {
                for k in 0..8 {
                    let pick = |bit: i32, l: f64, h: f64| if k & bit == 0 { l } else { h };
                    add(xform.transform_point3(glam::DVec3::new(pick(1, lo.x, hi.x), pick(2, lo.y, hi.y), pick(4, lo.z, hi.z))).as_vec3());
                }
            }
            None => add(xform.translation.as_vec3()),
        }
    }
    out
}

/// A button the context bar puts first because of what is going on (Edit connections' suggested
/// link, a problem's fix): its words, its hover, whether it is the one to press, and what a
/// click does.
pub struct BarItem {
    pub label: String,
    pub hint: String,
    pub primary: bool,
    pub run: Box<dyn FnOnce(&mut UiActions)>,
    /// A dropdown instead: the button opens these, and the one clicked runs (`run` is unused).
    pub menu: Vec<BarItem>,
}

impl BarItem {
    pub fn new(label: impl Into<String>, hint: impl Into<String>, run: impl FnOnce(&mut UiActions) + 'static) -> Self {
        Self { label: label.into(), hint: hint.into(), primary: false, run: Box::new(run), menu: Vec::new() }
    }

    /// A button that opens a dropdown of `items`.
    pub fn menu(label: impl Into<String>, hint: impl Into<String>, items: Vec<BarItem>) -> Self {
        Self { menu: items, ..Self::new(label, hint, |_| {}) }
    }

    pub fn primary(label: impl Into<String>, hint: impl Into<String>, run: impl FnOnce(&mut UiActions) + 'static) -> Self {
        Self { primary: true, ..Self::new(label, hint, run) }
    }
}

/// Where `--ui-actions barpick:N` leaves the context bar button to press (counting the words left
/// to right, then the icons).
pub fn bar_pick_id() -> egui::Id {
    egui::Id::unique("context_bar_pick")
}

/// The fix of a problem a selected part is in, when the app knows one: the fixes that touch the
/// selection (a row summing up many problems has one per problem).
fn fix_item(m: &ModelView) -> Option<BarItem> {
    let c = m.model.conn.as_ref().filter(|_| !m.model.conn_busy())?;
    let sel: std::collections::BTreeSet<u32> = m.selection.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
    let p = m.model.problems.iter().find(|p| !p.fixes.is_empty() && p.culprits.iter().any(|x| sel.contains(x)))?;
    let fixes: Vec<_> = p.fixes.iter().filter(|f| sel.contains(&f.a) || sel.contains(&f.b)).cloned().collect();
    let first = fixes.first()?;
    // A fix's label is "Connect A to B: why" (or "rigid to B: why"): the bar keeps "connect to B".
    let core = |f: &kb_sim::problems::Fix| f.label.split(':').next().unwrap_or_default().trim().to_string();
    let to = |f: &kb_sim::problems::Fix| core(f).rsplit_once(" to ").map(|(_, b)| b.to_string());
    let label = match (fixes.len(), to(first)) {
        (1, Some(b)) => format!("Fix: connect to {b}"),
        (1, None) => format!("Fix: {}", core(first)),
        (n, _) => format!("Fix: connect to {n} parts"),
    };
    let hint =
        format!("{}: {}", p.title, if fixes.len() == 1 { first.label.clone() } else { format!("{} suggested connections", fixes.len()) });
    let note = hint.clone();
    let ov = fixes.iter().fold(m.model.connections(), |ov, f| kb_sim::connect_to::with_proposal(&ov, f.a, f.b, f.change));
    Some(BarItem::primary(label, hint, move |act| {
        act.connections_set = Some(ov);
        act.connection_note = Some(note);
    }))
}

/// The gap between the selection and the context bar, and the bar's height (points).
const BAR_GAP: f32 = 36.0;
const BAR_HEIGHT: f32 = 40.0;

/// Where the context bar goes round the selection `sel`, between `top` and `bottom`: its top edge,
/// and whether it is above. It stays on the side it was on (`was_above`) while that has room, so
/// it doesn't jump as the camera turns; otherwise it takes the side with more.
fn bar_place(sel: egui::Rect, top: f32, bottom: f32, was_above: Option<bool>) -> (f32, bool) {
    let (over, under) = (sel.min.y - BAR_GAP - BAR_HEIGHT, sel.max.y + BAR_GAP);
    let (room_over, room_under) = (over - top, bottom - BAR_HEIGHT - under);
    let above = match was_above {
        Some(a) if (if a { room_over } else { room_under }) >= 0.0 => a,
        _ => room_over > room_under,
    };
    // min then max: a view too short starts at its top instead of panicking.
    ((if above { over } else { under }).min(bottom - BAR_HEIGHT).max(top), above)
}

/// The context bar: only what the selection is for. First what fits what is going on (in Edit
/// connections the suggested link for two parts, a problem's fix), then the special actions that
/// fit ([`ActionId::special`]: Wrap with chain, Add band, Cable…) as words with their keys, three
/// words in all. Hidden when there are none: everyday actions are in the right-click menu.
/// Floats clear of the selection above or below, whichever has room, and clear of `around` too
/// (the gizmo's handles) when given. Stays below `top`, what stands at the top of the view.
/// Returns where it is drawn.
#[allow(clippy::too_many_arguments)]
pub fn context_bar(
    ui: &mut egui::Ui,
    rect: egui::Rect,
    top: f32,
    m: &ModelView,
    camera: &OrbitCamera,
    around: Option<egui::Rect>,
    keys: &Keymap,
    name: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) -> Option<egui::Rect> {
    if m.placing.is_some() || m.chain.is_some() || m.band.is_some() || m.curve.is_some() {
        return None;
    }
    // Only what the selection is for: a chain round two wheels, a band round two pulleys, a wire
    // between two electric parts. Everyday actions stay in the right-click menu.
    let mut list = available(m, keys);
    list.retain(|a| a.id.special());
    let mut items = crate::links::bar_items(m, name);
    items.extend(fix_item(m));
    if m.links.is_some() {
        // Edit connections: only its own buttons.
        list.clear();
    }
    // Editing a hose's, tube's or cable's points: Relax, held.
    let relax = m.point_edit.is_some() && m.can_relax();
    if list.is_empty() && items.is_empty() && !relax {
        return None;
    }
    let sel = selection_rect(rect, m, camera)?;
    let sel = around.map_or(sel, |r| sel.union(r));
    // Its width as last drawn (a guess the first time).
    let width = egui::Id::unique("context_bar_width");
    let w: f32 = ui.data(|d| d.get_temp(width)).unwrap_or(360.0);
    // min then max, not clamp: a bar wider than the view starts at its left instead of panicking.
    let x = sel.center().x.min(rect.max.x - w * 0.5 - 8.0).max(rect.min.x + w * 0.5 + 8.0);
    let side = egui::Id::unique("context_bar_side");
    let (y, above) = bar_place(sel, top, rect.max.y - crate::keys_bar::HEIGHT - 4.0, ui.data(|d| d.get_temp(side)));
    ui.data_mut(|d| d.insert_temp(side, above));
    let words: Vec<&Action> = list.iter().take(3usize.saturating_sub(items.len())).collect();
    let shown = egui::Area::new(egui::Id::unique("context_bar")).order(egui::Order::Foreground).fixed_pos(egui::pos2(x - w * 0.5, y)).show(
        ui.ctx(),
        |ui| {
            egui::Frame::popup(ui.style()).fill(theme::P.overlay_bg).inner_margin(egui::Margin::same(3)).show(ui, |ui| {
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    let mut pick: Option<usize> = ui.data_mut(|d| d.remove_temp(bar_pick_id()));
                    let mut run = None;
                    let mut chosen = None;
                    for (k, it) in items.iter().enumerate() {
                        let b = if it.primary { Btn::primary(&it.label).small() } else { Btn::ghost(&it.label).small() };
                        let resp = ui.add(b).on_hover_text(&it.hint);
                        if it.menu.is_empty() {
                            if resp.clicked() || pick == Some(k) {
                                run = Some(k);
                            }
                            continue;
                        }
                        // A dropdown: its items, each with what it does.
                        egui::Popup::menu(&resp).show(|ui| {
                            crate::kit::menu_setup(ui);
                            for (j, sub) in it.menu.iter().enumerate() {
                                if crate::kit::MenuItem::new(&sub.label).show(ui).on_hover_text(&sub.hint).clicked() {
                                    chosen = Some((k, j));
                                }
                            }
                        });
                    }
                    pick = pick.and_then(|n| n.checked_sub(items.len()));
                    if let Some(k) = run {
                        (items.swap_remove(k).run)(act);
                    } else if let Some((k, j)) = chosen {
                        (items.swap_remove(k).menu.swap_remove(j).run)(act);
                    }
                    for (k, a) in words.iter().enumerate() {
                        // The first key only: the bar stays short (the menus list them all).
                        let key = a.key.split([',', '/']).next().unwrap_or_default().trim().to_string();
                        let b = if key.is_empty() { Btn::ghost(a.label).small() } else { Btn::ghost(a.label).key(&key).small() };
                        if hint(ui.add(b), a).clicked() || pick == Some(k) {
                            act.action = Some(a.id);
                        }
                    }
                    if relax {
                        let key = keys.label(Cmd::RelaxCurve).unwrap_or_default();
                        let b = if key.is_empty() { Btn::ghost("Hold to relax").small() } else { Btn::ghost("Hold to relax").key(&key).small() };
                        let held = ui.add(b).on_hover_text(
                            "While held, it settles as a real one would: a little under its weight, as stiff as it is, onto the parts under it and the floor, through its points in clips (free ones let go). Let go: it keeps that shape, as its points",
                        );
                        if held.is_pointer_button_down_on() {
                            act.relax_hold = true;
                        }
                    }
                });
            });
        },
    );
    ui.data_mut(|d| d.insert_temp(width, shown.response.rect.width()));
    Some(shown.response.rect)
}

/// Opens the action palette (the right-click menu's All actions…).
pub fn open_palette(ctx: &egui::Context) {
    let id = palette_id();
    let mut p: Palette = ctx.data(|d| d.get_temp(id)).unwrap_or_default();
    p.open = true;
    p.query.clear();
    p.at = 0;
    ctx.data_mut(|d| d.insert_temp(id, p));
}

/// The viewport's right-click menu in Build: a caps header naming what was clicked (`title`),
/// the actions that fit in their groups, Delete last in the error tone, then All actions….
/// With nothing selected: Paste, Show hidden and Frame all.
/// What the right-click menu offers for the selection: the actions that fit, but a flexible axle
/// or hose (it fits any two parts with holes) only in All actions and on its key.
pub fn menu_actions(m: &ModelView, keys: &Keymap) -> Vec<Action> {
    use kb_editor::curve::CurveKind;
    let mut list = available(m, keys);
    list.retain(|a| !matches!(a.id, ActionId::AddCurve(CurveKind::Axle | CurveKind::Hose)));
    list
}

/// The part every one of `parts` is (a selection's library parts; `None` for one that isn't a
/// library part), for the view menu's *Show in palette*. `None` for mixed parts or none.
pub fn one_part(mut parts: impl Iterator<Item = Option<kb_ldraw::PartName>>) -> Option<kb_ldraw::PartName> {
    let first = parts.next()??;
    parts.all(|p| p.as_ref() == Some(&first)).then_some(first)
}

/// `reveal`: the part the selection is (all of it), and its category in the palette (when known),
/// for *Show in palette*.
pub fn context_menu(
    ui: &mut egui::Ui,
    m: &ModelView,
    keys: &Keymap,
    title: &str,
    reveal: Option<(kb_ldraw::PartName, Option<String>)>,
    act: &mut UiActions,
) {
    kit::menu_setup(ui);
    let list = menu_actions(m, keys);
    if m.selection.is_empty() {
        kit::menu_header(ui, "Model");
        if MenuItem::new("Paste").icon(icon::COPY).key("Ctrl+V").show(ui).clicked() {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::RequestPaste);
            ui.close();
        }
        if MenuItem::new("Paste as unique copy")
            .icon(icon::COPY)
            .show(ui)
            .help("submodels")
            .on_hover_text("Pasted submodels get files of their own, so editing them changes no other copy")
            .clicked()
        {
            act.paste_unique = true;
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::RequestPaste);
            ui.close();
        }
        if MenuItem::new("Show hidden")
            .icon(icon::EYE)
            .key(keys.labels(Cmd::ShowHidden))
            .enabled(!m.hidden.is_empty())
            .why("Nothing is hidden")
            .show(ui)
            .help("hide")
            .clicked()
        {
            act.hide = Some(crate::view::Hide::ShowAll);
            ui.close();
        }
        // With nothing selected it asks for the driver first (a link picked in *Edit chain* is it).
        if MenuItem::new("Make cam…")
            .enabled(m.build && m.model.mech.is_some())
            .why("The model has no mechanism yet")
            .show(ui)
            .help("cams")
            .on_hover_text(
                "Click the part that pushes, then the part it pushes, and the cam is made. With two parts selected, it is made at once",
            )
            .clicked()
        {
            act.action = Some(ActionId::MakeCam);
            ui.close();
        }
        if MenuItem::new("Frame all").icon(icon::FRAME).key(keys.labels(Cmd::FrameAll)).show(ui).help("view-camera").clicked() {
            act.frame_all = true;
            ui.close();
        }
    } else {
        kit::menu_header(ui, title);
        // Growing the selection is one row with its ways in a submenu: the menu keeps to what
        // the selection is for.
        let (grow, rest): (Vec<&Action>, Vec<&Action>) = list.iter().partition(|a| a.group == Group::Select);
        let mut row = |ui: &mut egui::Ui, a: &Action| {
            let mut item = MenuItem::new(a.label).key(a.key.as_str());
            if let Some(i) = a.id.icon() {
                item = item.icon(i);
            }
            if a.group == Group::Delete {
                item = item.danger();
            }
            if hint(item.show(ui), a).clicked() {
                act.action = Some(a.id);
                ui.close();
            }
        };
        let mut last = None;
        let mut grown = grow.is_empty();
        for a in rest {
            if !grown && a.group > Group::Select {
                if last.is_some() {
                    kit::menu_sep(ui);
                }
                MenuItem::new("Select more").submenu(ui, |ui| grow.iter().for_each(|a| row(ui, a)));
                (grown, last) = (true, Some(Group::Select));
            }
            if last.is_some_and(|g| g != a.group) {
                kit::menu_sep(ui);
            }
            last = Some(a.group);
            row(ui, a);
        }
        if !grown {
            if last.is_some() {
                kit::menu_sep(ui);
            }
            MenuItem::new("Select more").submenu(ui, |ui| grow.iter().for_each(|a| row(ui, a)));
        }
        if let Some((name, cat)) = reveal {
            kit::menu_sep(ui);
            if crate::palette_ui::reveal_item(ui, cat.as_deref()) {
                act.pal.show_in_category = Some(name);
                act.show_pane = Some(crate::dock::Pane::Palette);
                ui.close();
            }
        }
    }
    kit::menu_sep(ui);
    if MenuItem::new("All actions…").icon(icon::SEARCH).key(keys.labels(Cmd::CommandPalette)).show(ui).clicked() {
        open_palette(ui.ctx());
        ui.close();
    }
}

/// The viewport's right-click menu in Simulate: drive the clicked part, hide it, or see its links.
pub fn sim_menu(ui: &mut egui::Ui, m: &ModelView, keys: &Keymap, title: &str, act: &mut UiActions) {
    kit::menu_setup(ui);
    if m.selection.is_empty() {
        kit::menu_header(ui, "Model");
    } else {
        kit::menu_header(ui, title);
        if MenuItem::new("Drive mode").icon(icon::DRIVE).key("D").show(ui).help("drive-mode").clicked() {
            act.toggle_drive = true;
            ui.close();
        }
        if MenuItem::new("Hide").icon(icon::EYE_SLASH).key(keys.labels(Cmd::HideSelected)).show(ui).help("hide").clicked() {
            act.hide = Some(crate::view::Hide::Selected);
            ui.close();
        }
        if let Some(sel) = m.selected
            && MenuItem::new("Show its links").icon(icon::LINK).key("C").show(ui).help("edit-connections").clicked()
        {
            act.links_set = Some(Some(crate::links::Mode { focus: Some(sel), ..Default::default() }));
            act.show_pane = Some(crate::dock::Pane::Selection);
            ui.close();
        }
        if let Some(sel) = m.selected
            && MenuItem::new("Follow with the camera")
                .key(keys.labels(Cmd::Follow))
                .tip("The camera goes along with this part while the model plays")
                .show(ui)
                .help("follow-camera")
                .clicked()
        {
            act.follow = Some(crate::follow_cam::Act::Part(sel));
            ui.close();
        }
        kit::menu_sep(ui);
    }
    if MenuItem::new("Show hidden")
        .icon(icon::EYE)
        .key(keys.labels(Cmd::ShowHidden))
        .enabled(!m.hidden.is_empty())
        .why("Nothing is hidden")
        .show(ui)
        .help("hide")
        .clicked()
    {
        act.hide = Some(crate::view::Hide::ShowAll);
        ui.close();
    }
    if !m.selection.is_empty()
        && MenuItem::new("Frame selected")
            .icon(icon::FRAME)
            .key(keys.labels(Cmd::FrameAll))
            .show(ui)
            .help("view-camera")
            .on_hover_text("Brings the selected parts to the middle of the view, and the view then turns round them")
            .clicked()
    {
        act.frame_selected = true;
        ui.close();
    }
    if MenuItem::new("Frame all").icon(icon::FRAME).key(keys.labels(Cmd::FrameAll)).show(ui).help("view-camera").clicked() {
        act.frame_all = true;
        ui.close();
    }
    kit::menu_sep(ui);
    if MenuItem::new("Freeze model")
        .key(keys.labels(Cmd::FreezeModel))
        .enabled(m.can_freeze())
        .why("Simulate balls or play the model first")
        .tip("Keep the model as it is now: every part where it has moved to, and the running balls as parts (one undo step)")
        .show(ui)
        .help("freeze-model")
        .clicked()
    {
        act.freeze_model = true;
        ui.close();
    }
}

/// The action palette: type to filter every action, those that don't fit greyed with why; ↑ ↓
/// choose, Enter runs. Its state lives in egui's memory.
#[derive(Debug, Default, Clone)]
struct Palette {
    open: bool,
    query: String,
    /// The chosen row.
    at: usize,
}

fn palette_id() -> egui::Id {
    egui::Id::unique("action_palette")
}

/// Ctrl+K (the keymap's) opens or closes the action palette; shows it while open.
pub fn palette(ctx: &egui::Context, m: &ModelView, keys: &Keymap, act: &mut UiActions) {
    let id = palette_id();
    let mut p: Palette = ctx.data(|d| d.get_temp(id)).unwrap_or_default();
    p.show(ctx, m, keys, act);
    ctx.data_mut(|d| d.insert_temp(id, p));
}

impl Palette {
    fn show(&mut self, ctx: &egui::Context, m: &ModelView, keys: &Keymap, act: &mut UiActions) {
        if ctx.input(|i| keys.pressed(i, Cmd::CommandPalette)) {
            self.open = !self.open;
            self.query.clear();
            self.at = 0;
        }
        if !self.open {
            return;
        }
        let q = self.query.trim().to_lowercase();
        // The ones that fit first, then the rest greyed; each in the catalog's order.
        let mut list: Vec<Action> = catalog(m, keys)
            .into_iter()
            .filter(|a| q.is_empty() || a.label.to_lowercase().contains(&q) || a.hint.to_lowercase().contains(&q))
            .collect();
        list.sort_by_key(|a| a.why.is_some());
        let fits = list.iter().filter(|a| a.why.is_none()).count();
        let (up, down, enter) =
            ctx.input(|i| (i.key_pressed(egui::Key::ArrowUp), i.key_pressed(egui::Key::ArrowDown), i.key_pressed(egui::Key::Enter)));
        if fits > 0 {
            if down {
                self.at = (self.at + 1) % fits;
            }
            if up {
                self.at = (self.at + fits - 1) % fits;
            }
            self.at = self.at.min(fits - 1);
        }
        let mut close = ctx.input(|i| i.key_pressed(egui::Key::Escape));
        let mut run = None;
        egui::Window::new("Actions")
            .id(egui::Id::unique("action_palette_window"))
            .collapsible(false)
            .resizable(false)
            .title_bar(false)
            .frame(egui::Frame::menu(&ctx.style_of(egui::Theme::Dark)).inner_margin(egui::Margin::same(0)))
            .default_width(460.0)
            .anchor(egui::Align2::CENTER_TOP, [0.0, 80.0])
            .show(ctx, |ui| {
                ui.spacing_mut().item_spacing.y = 0.0;
                // The field: 40 tall, the search icon, no frame of its own.
                egui::Frame::new().inner_margin(egui::Margin::symmetric(12, 10)).show(ui, |ui| {
                    ui.horizontal(|ui| {
                        ui.label(egui::RichText::new(icon::SEARCH).size(16.0).color(theme::P.text_weak));
                        let r = ui.add(
                            egui::TextEdit::singleline(&mut self.query)
                                .frame(egui::Frame::NONE)
                                .hint_text("An action for the selection…")
                                .font(egui::FontId::proportional(15.0))
                                .desired_width(f32::INFINITY),
                        );
                        crate::kit::hold_focus(&r);
                        if r.changed() {
                            self.at = 0;
                        }
                    });
                });
                let (line, _) = ui.allocate_exact_size(egui::vec2(460.0, 1.0), egui::Sense::hover());
                ui.painter().rect_filled(line, 0.0, theme::P.border_weak);
                egui::Frame::new().inner_margin(egui::Margin::same(4)).show(ui, |ui| {
                    ui.set_width(452.0);
                    if list.is_empty() {
                        ui.add_space(6.0);
                        kit::text(ui, "No action matches", theme::P.text_weak);
                        ui.add_space(6.0);
                    }
                    egui::ScrollArea::vertical().max_height(360.0).show(ui, |ui| {
                        ui.set_width(452.0);
                        ui.with_layout(egui::Layout::top_down_justified(egui::Align::Min), |ui| {
                            for (i, a) in list.iter().enumerate() {
                                let mut item = MenuItem::new(a.label).key(a.key.as_str()).enabled(a.why.is_none());
                                if let Some(ic) = a.id.icon() {
                                    item = item.icon(ic);
                                }
                                if let Some(why) = a.why {
                                    item = item.weak(why).why(why);
                                }
                                let r = item.show(ui);
                                if i == self.at && a.why.is_none() {
                                    // The row Enter runs.
                                    ui.painter().rect_stroke(
                                        r.rect,
                                        kit_radius(),
                                        egui::Stroke::new(1.0, theme::P.accent_dim),
                                        egui::StrokeKind::Inside,
                                    );
                                    if up || down {
                                        r.scroll_to_me(None);
                                    }
                                }
                                if hint(r, a).clicked() {
                                    run = Some(a.id);
                                }
                            }
                        });
                    });
                });
                let (line, _) = ui.allocate_exact_size(egui::vec2(460.0, 1.0), egui::Sense::hover());
                ui.painter().rect_filled(line, 0.0, theme::P.border_weak);
                egui::Frame::new().inner_margin(egui::Margin::symmetric(12, 6)).show(ui, |ui| {
                    let n = if m.selection.is_empty() { "Nothing selected".to_string() } else { format!("{} selected", m.selection.len()) };
                    kit::text(ui, format!("↑ ↓ choose · Enter runs · Esc closes · {n}"), theme::P.text_faint);
                });
            });
        if enter && fits > 0 {
            run = run.or(Some(list[self.at].id));
        }
        if let Some(id) = run {
            // Freeze model is Simulate's; Build's actions go through `edit_actions`.
            if id == ActionId::FreezeModel {
                act.freeze_model = true;
            } else {
                act.action = Some(id);
            }
            close = true;
        }
        if close {
            self.open = false;
        }
    }
}

fn kit_radius() -> f32 {
    f32::from(theme::radius::CONTROL)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn show_in_palette_takes_a_selection_of_one_part() {
        let p = |s: &str| Some(kb_ldraw::PartName::new(s));
        assert_eq!(one_part([p("3673.dat")].into_iter()), p("3673.dat"));
        assert_eq!(one_part([p("3673.dat"), p("3673.dat")].into_iter()), p("3673.dat"), "copies of one part");
        assert_eq!(one_part([p("3673.dat"), p("2780.dat")].into_iter()), None, "mixed parts");
        assert_eq!(one_part([p("3673.dat"), None].into_iter()), None, "one isn't a library part");
        assert_eq!(one_part(std::iter::empty()), None);
    }

    /// A selection from `y0` to `y1`, in a view from 0 to 600.
    fn place(y0: f32, y1: f32, was_above: Option<bool>) -> (f32, bool) {
        bar_place(egui::Rect::from_min_max(egui::pos2(100.0, y0), egui::pos2(200.0, y1)), 0.0, 600.0, was_above)
    }

    #[test]
    fn the_bar_takes_the_side_with_room_and_stays_clear() {
        // Low in the view: above it, the whole gap away.
        assert_eq!(place(500.0, 560.0, None), (500.0 - BAR_GAP - BAR_HEIGHT, true));
        // High in the view: below it.
        assert_eq!(place(40.0, 100.0, None), (100.0 + BAR_GAP, false));
    }

    #[test]
    fn the_bar_keeps_its_side_until_that_has_no_room() {
        assert!(place(200.0, 300.0, Some(true)).1 && !place(200.0, 300.0, Some(false)).1);
        // No more room above: it goes below.
        assert!(!place(40.0, 100.0, Some(true)).1);
    }

    #[test]
    fn a_selection_filling_the_view_keeps_the_bar_inside_it() {
        let (y, _) = place(-100.0, 900.0, None);
        assert!((0.0..=600.0 - BAR_HEIGHT).contains(&y));
    }
}

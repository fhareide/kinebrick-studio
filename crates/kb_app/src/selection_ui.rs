//! The Selection pane (plan `pane-kit.md`): the selected part as a title, its properties in one
//! card, its links in a short list, then the actions with one primary (Show in Mechanics). In
//! Build mode the edits (duplicate, copy, delete, select attached) and the play hint are added;
//! with developer mode on, the connector editor and the raw connection lines.

use crate::UiActions;
use crate::help::HelpExt;
use crate::kit::{self, Btn, Chip, IconBtn, Tone, Val, icon};
use crate::theme::P;
use crate::view::ModelView;
use kb_connect::ForcedJoint;
use kb_ldraw::Library;
use kb_sim::connect_to::with_joint;

/// Moved out of the actions: what Space does in Build.
const PLAY_HINT: &str = "Space plays the timeline here, with editing locked. Drive and balls are in Simulate.";

#[allow(clippy::too_many_arguments)]
pub fn pane(
    ui: &mut egui::Ui,
    m: &ModelView,
    lib: &Library,
    store: &kb_partdata::PartDataStore,
    developer: bool,
    physics: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    limits: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    checks: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    act: &mut UiActions,
) {
    // The link markers in the view show while this pane does.
    act.conn_tab_shown = true;
    let label = |p: u32| crate::short_label(lib, crate::m_scene_name(m, p));
    let picked = m.selection_info(lib).zip(m.selected);
    if let Some(((name, desc, colour, pos), sel)) = &picked {
        let n = m.selection.len();
        // Clicks taking bodies: the bodies selected, once the mechanism is worked out.
        let mut ids: Vec<u32> = m.selection.iter().filter_map(|&i| m.model.body_of_instance(i)).collect();
        ids.sort_unstable();
        ids.dedup();
        if let Some(mech) = m.model.mech.as_deref().filter(|_| m.pick_bodies && !ids.is_empty()) {
            bodies(ui, m, mech, &ids, &label, act);
        } else if n > 1 {
            several(ui, m, lib, &label, act);
        } else {
            one(ui, m, lib, store, developer, *sel, name, desc, colour, *pos, &label, act);
        }
        in_view(ui, m, &label, act);
        actions(ui, m, act);
        if developer && n == 1 {
            kit::gap(ui);
            developer_section(ui, m, lib, *sel, act);
        }
    }
    crate::mech_panel::model(ui, m, picked.is_some(), &label, physics, limits, checks, act);
    crate::joint_ui::Hover::keep(ui.ctx(), act.connection_hover);
    if m.build {
        kit::footer(ui, Some(icon::PLAY), PLAY_HINT);
    }
}

/// The link markers in the view (on or off, the body, close parts only), the link clicked there,
/// and the note on the last change.
fn in_view(ui: &mut egui::Ui, m: &ModelView, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    kit::gap(ui);
    kit::section(ui, "In the view", None, |_| {});
    crate::mechanics_ui::view_bar(ui, m, act);
    crate::mechanics_ui::link_detail(ui, m, label, act);
    if let Some(note) = &m.connection_note {
        let undo = m.model.can_undo_edit().then_some("Undo");
        // In the Connections view, which stays open for the next change: how to leave it.
        let note = if m.links.is_some() { format!("{note} Done or C leaves the Connections view.") } else { note.clone() };
        if let (_, Some(r)) = kit::note(ui, Tone::Ok, &note, undo)
            && r.clicked()
        {
            act.connections_undo = true;
        }
    }
}

/// Several parts: how many, the first few names, and the bodies they are in.
fn several(ui: &mut egui::Ui, m: &ModelView, lib: &Library, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let n = m.selection.len();
    let lines = m.selected_lines().len();
    let names: Vec<String> = m.selection.iter().take(3).map(|&i| inst_label(m, lib, i)).collect();
    let more = if n > 3 { format!(" and {} more", n - 3) } else { String::new() };
    let title = if lines == 1 && lines < n { format!("{n} parts selected (one placed submodel)") } else { format!("{n} parts selected") };
    kit::title(ui, &title, &format!("{}{more}", names.join(", ")), |_| {});
    if let Some(mech) = &m.model.mech {
        let mut bodies: Vec<u32> = m.selection.iter().filter_map(|&i| m.model.body_of_instance(i)).collect();
        bodies.sort_unstable();
        bodies.dedup();
        let list = bodies.iter().take(4).map(|b| format!("#{b}")).collect::<Vec<_>>().join(", ");
        let moving = bodies.iter().any(|&b| b != mech.ground && mech.bodies[b as usize].coord.is_some());
        kit::gap(ui);
        kit::card(ui, false, |ui| {
            kit::props(
                ui,
                "sel-several",
                vec![
                    ("Bodies", Val::Text(format!("{} · {list}{}", bodies.len(), if bodies.len() > 4 { "…" } else { "" }))),
                    ("Moving", if moving { Val::Text("Some of them move".into()) } else { Val::Weak("All fixed to the frame".into()) }),
                ],
            );
        });
        if n == 2 {
            crate::mech_panel::pair(ui, m, mech, label, act);
        }
        // Weight is the body's: clicks taking bodies show it.
        physics_rows(ui, m, mech, false, act);
    }
}

/// Clicks taking bodies: the selected body (how it moves, what drives it, its weight, its parts'
/// contacts, the frame), or with several the rows they share.
fn bodies(ui: &mut egui::Ui, m: &ModelView, mech: &kb_mech::Mechanism, ids: &[u32], label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let parts_of = |b: u32| m.model.conn.as_ref().map_or(0, |c| c.graph.cluster_of.iter().filter(|&&x| x == b).count());
    let count = |n: usize| if n == 1 { "1 part".to_string() } else { format!("{n} parts") };
    let to_parts = |ui: &mut egui::Ui, act: &mut UiActions| {
        if ui
            .add(Btn::ghost("Parts").small())
            .on_hover_text("Clicks take parts again, and this pane shows the part")
            .help("pick-body")
            .clicked()
        {
            act.set_pick_bodies = Some(false);
        }
    };
    if let [b] = *ids {
        let frame = b == mech.ground;
        let sub = format!("{}{}", count(parts_of(b)), if frame { " · the frame" } else { "" });
        kit::title(ui, &format!("Body #{b}"), &sub, |ui| to_parts(ui, act));
        let (mut rows, mut chips) = (Vec::new(), Vec::new());
        motion(m, mech, b, &mut rows, &mut chips);
        if !chips.is_empty() {
            kit::gap(ui);
            kit::chips(ui, "sel-status", &chips);
        }
        // How it moves first; every other setting under All settings.
        let card = crate::mech_panel::has_motion_card(m, mech, b);
        crate::mech_panel::motion_card(ui, m, mech, b, label, act);
        kit::gap(ui);
        kit::section(ui, "Properties", None, |_| {});
        kit::card(ui, false, |ui| kit::props(ui, "sel-body-props", rows));
        // Its joints, what drives it and every setting on it.
        if crate::mech_panel::all_settings(ui, card) {
            if let Some(sel) = m.selected {
                crate::why_ui::fold(ui, m, mech, sel, label, act);
            }
            crate::mech_panel::body(ui, m, mech, b, label, act);
        }
        return;
    }
    let total: usize = ids.iter().map(|&b| parts_of(b)).sum();
    kit::title(ui, &format!("{} bodies selected", ids.len()), &count(total), |ui| to_parts(ui, act));
    let list = ids.iter().take(4).map(|b| format!("#{b}")).collect::<Vec<_>>().join(", ");
    let moving = ids.iter().any(|&b| b != mech.ground && mech.bodies[b as usize].coord.is_some());
    kit::gap(ui);
    kit::card(ui, false, |ui| {
        kit::props(
            ui,
            "sel-bodies",
            vec![
                ("Bodies", Val::Text(format!("{list}{}", if ids.len() > 4 { "…" } else { "" }))),
                ("Moving", if moving { Val::Text("Some of them move".into()) } else { Val::Weak("All fixed to the frame".into()) }),
            ],
        );
    });
    // Two bodies: what is between them.
    crate::mech_panel::body_pair(ui, m, mech, ids, label, act);
    physics_rows(ui, m, mech, true, act);
    if ids.contains(&mech.ground) {
        kit::hint(ui, None, "The frame is among them: it stands still and has no weight to set.");
    }
}

/// A scene instance's short name ("3648b Technic Gear 24…").
fn inst_label(m: &ModelView, lib: &Library, i: usize) -> String {
    match &m.model.loaded.scene.instances[i].mesh {
        kb_mesh::MeshKey::Library(p) => crate::short_label(lib, p.clone()),
        kb_mesh::MeshKey::Doc { doc, file } => m
            .model
            .loaded
            .scene
            .doc_file(*doc, *file)
            .and_then(|(_, f)| f.name.as_ref().map(|n| n.to_string()))
            .unwrap_or_else(|| "submodel".into()),
    }
}

/// One part: the title, its warnings, how it moves, its properties and its links.
#[allow(clippy::too_many_arguments)]
fn one(
    ui: &mut egui::Ui,
    m: &ModelView,
    lib: &Library,
    store: &kb_partdata::PartDataStore,
    developer: bool,
    sel: usize,
    name: &str,
    desc: &str,
    colour: &str,
    pos: glam::Vec3,
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let inst = &m.model.loaded.scene.instances[sel];
    let body = m.model.body_of_instance(sel);
    let colour_name = colour.split(" (").next().unwrap_or(colour);
    let stem = name.rsplit_once('.').map_or(name, |(s, _)| s);
    let mut sub = vec![stem.to_string(), colour_name.to_string()];
    if let Some(b) = body {
        sub.push(format!("body #{b}"));
    }
    let title = if desc.is_empty() { name } else { desc };
    let mut more = None;
    kit::title(ui, title, &sub.join(" · "), |ui| {
        if frame_menu_has_items(m, sel) {
            more = Some(ui.add(IconBtn::new(icon::MORE, "More: fix to the frame, undo")));
        }
    });
    if let Some(r) = more {
        egui::Popup::menu(&r).show(|ui| frame_menu(ui, m, sel, label, act));
    }

    // Connectors that may be wrong: about our part data, so for developer mode only.
    if developer
        && let kb_mesh::MeshKey::Library(part) = &inst.mesh
        && let bounds = m.model.loaded.instance_key.get(sel).and_then(|k| m.model.key_bounds.get(*k as usize)).copied().flatten()
        && crate::worked_out(store, part, &store.resolve(lib, part), bounds)
    {
        kit::gap(ui);
        kit::note(ui, Tone::Warn, crate::AUTOMATIC_NOTE, None);
    }
    if developer
        && let kb_mesh::MeshKey::Doc { doc, file } = inst.mesh
        && m.model.loaded.scene.doc_file(doc, file).is_some_and(|(_, f)| kb_ldraw::is_bundled(f))
    {
        kit::gap(ui);
        kit::note(ui, Tone::Warn, crate::BUNDLED_NOTE, None).0.help("bundled-parts");
    }

    let mech = m.model.mech.as_deref();
    let mut rows: Vec<(&str, Val)> = Vec::new();
    let rgba = lib.colours().rgba(inst.color).map(|[r, g, b, _]| egui::Color32::from_rgb(r, g, b));
    rows.push((
        "Colour",
        match rgba {
            Some(c) => Val::Swatch(c, colour.to_string()),
            None => Val::Text(colour.to_string()),
        },
    ));
    rows.push(("Position", Val::Mono(format!("{:.0}, {:.0}, {:.0} LDU", pos.x, pos.y, pos.z))));
    let mut chips = Vec::new();
    if let (Some(mech), Some(b)) = (mech, body) {
        motion(m, mech, b, &mut rows, &mut chips);
    }
    if !chips.is_empty() {
        kit::gap(ui);
        kit::chips(ui, "sel-status", &chips);
    }
    // How its body moves first; every other setting under All settings.
    let card = matches!((mech, body), (Some(mech), Some(b)) if crate::mech_panel::has_motion_card(m, mech, b));
    if let (Some(mech), Some(b)) = (mech, body) {
        crate::mech_panel::motion_card(ui, m, mech, b, label, act);
    }
    kit::gap(ui);
    kit::section(ui, "Properties", None, |_| {});
    kit::card(ui, false, |ui| kit::props(ui, "sel-props", rows));
    // Its body, and the way to it: the weight, drive and frame are set there.
    if let (Some(b), Some(c)) = (body, &m.model.conn) {
        let n = c.graph.cluster_of.iter().filter(|&&x| x == b).count();
        let text = format!("Body #{b} · {n} {}", if n == 1 { "part" } else { "parts" });
        kit::gap(ui);
        if ui
            .add(Btn::ghost(&text).small())
            .on_hover_text("Show the body: its weight, what drives it and whether it is the frame. Clicks take whole bodies from then.")
            .help("pick-body")
            .clicked()
        {
            act.set_pick_bodies = Some(true);
        }
    }
    if let Some(mech) = mech
        && crate::mech_panel::all_settings(ui, card)
    {
        crate::why_ui::fold(ui, m, mech, sel, label, act);
        crate::mech_panel::one(ui, m, mech, sel, label, act);
    }
}

/// (Graph part, body) pairs.
type PartBodies = Vec<(u32, u32)>;

/// The selected parts (graph parts, sorted) and one part for each moving body among them.
fn picked(m: &ModelView, mech: &kb_mech::Mechanism) -> Option<(Vec<u32>, PartBodies)> {
    let c = m.model.conn.as_ref()?;
    let mut parts: Vec<u32> = m.selection.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
    parts.sort_unstable();
    parts.dedup();
    // The frame has no weight to set.
    let mut bodies: Vec<(u32, u32)> =
        parts.iter().map(|&p| (c.graph.cluster_of[p as usize], p)).filter(|&(b, _)| b != mech.ground).collect();
    bodies.sort_unstable_by_key(|&(b, _)| b);
    bodies.dedup_by_key(|&mut (b, _)| b);
    Some((parts, bodies))
}

/// The overrides with every selected part's body given weight `w` (`None`: Auto, once something
/// moves it; `Some(true)`: Always; `Some(false)`: Never), as `WEIGHT` lines. `None` when nothing
/// selected has a body to weigh.
pub fn with_weight(m: &ModelView, mech: &kb_mech::Mechanism, w: Option<bool>) -> Option<kb_connect::Overrides> {
    let c = m.model.conn.as_ref()?;
    let (_, bodies) = picked(m, mech)?;
    if bodies.is_empty() {
        return None;
    }
    // A part in a submodel placed several times: its line is set, so every copy is.
    let scene = &m.model.loaded.scene;
    let firsts: Vec<u32> = bodies.iter().map(|&(_, p)| p).collect();
    let every = kb_sim::explain::spread(scene, c, &firsts).parts;
    let mut all: Vec<u32> = every.iter().map(|&p| c.graph.cluster_of[p as usize]).collect();
    all.extend(bodies.iter().map(|&(b, _)| b));
    let mut out = c.overrides.clone();
    out.weights.retain(|&(q, _)| !all.iter().any(|&b| c.graph.cluster_of.get(q as usize) == Some(&b)));
    if let Some(on) = w {
        out.weights.extend(every.iter().map(|&p| (p, on)));
    }
    Some(out)
}

/// The overrides with every selected part, and no other, in the live contacts (`on`) or left
/// out of them (`NOCONTACTS` lines). What is highlighted is what is set: for a whole body (a
/// pawl and the pin it catches with), select all of it first.
pub fn with_contacts(m: &ModelView, mech: &kb_mech::Mechanism, on: bool) -> Option<kb_connect::Overrides> {
    let (parts, _) = picked(m, mech)?;
    contacts_for(m, &parts, on)
}

/// The overrides with the graph parts `parts`, and no other, in the live contacts (`on`) or
/// left out of them.
pub fn contacts_for(m: &ModelView, parts: &[u32], on: bool) -> Option<kb_connect::Overrides> {
    let c = m.model.conn.as_ref()?;
    if parts.is_empty() {
        return None;
    }
    // A part in a submodel placed several times: its line is set, so every copy is.
    let parts = kb_sim::explain::spread(&m.model.loaded.scene, c, parts).parts;
    let mut out = c.overrides.clone();
    out.no_contacts.retain(|q| !parts.contains(q));
    if !on {
        out.no_contacts.extend(parts.iter().copied());
    }
    Some(out)
}

/// What setting Contacts for the selection reaches: its parts and every copy of them in a
/// submodel placed several times.
pub fn contact_spread(m: &ModelView, mech: &kb_mech::Mechanism) -> Option<(usize, kb_sim::explain::Spread)> {
    let c = m.model.conn.as_ref()?;
    let (parts, _) = picked(m, mech)?;
    let s = kb_sim::explain::spread(&m.model.loaded.scene, c, &parts);
    Some((parts.len(), s))
}

/// Under a setting that reaches every copy of a submodel: how far it goes, before it is changed.
pub fn copies_note(ui: &mut egui::Ui, m: &ModelView, mech: &kb_mech::Mechanism) {
    if let Some((asked, s)) = contact_spread(m, mech)
        && let Some(w) = s.warning(asked)
    {
        kit::note(ui, Tone::Warn, &w, None).0.help("what-affects");
    }
}

/// With gravity on, for every selected part at once: whether their bodies have weight (Auto:
/// once something moves them; Always: from the start, a pendulum let go to the side; Never: they
/// stay where they are put, a lever left up); and with contacts on too, whether the parts stop
/// against what they run into. A selection that differs shows no choice lit, and a pick sets
/// them all.
pub fn physics_rows(ui: &mut egui::Ui, m: &ModelView, mech: &kb_mech::Mechanism, weight: bool, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    let ov = &c.overrides;
    let Some((parts, bodies)) = picked(m, mech) else { return };
    if ov.gravity.is_none() {
        return;
    }
    let weight_of = |b: u32| ov.weights.iter().rev().find(|&&(q, _)| c.graph.cluster_of.get(q as usize) == Some(&b)).map(|&(_, on)| on);
    let same = |v: &[usize]| if v.windows(2).all(|w| w[0] == w[1]) { v.first().copied() } else { None };
    let label = |ui: &mut egui::Ui, text: &str, hint: &str| {
        ui.add_sized([58.0, 22.0], egui::Label::new(egui::RichText::new(text).size(12.0).color(P.text_weak)))
            .on_hover_text(hint)
            .help("gravity");
    };
    let several = m.selection.len() > 1;
    if weight && !bodies.is_empty() {
        let now: Vec<usize> = bodies
            .iter()
            .map(|&(b, _)| match weight_of(b) {
                None => 0,
                Some(true) => 1,
                Some(false) => 2,
            })
            .collect();
        let at = same(&now);
        kit::gap(ui);
        let mut pick = None;
        ui.horizontal(|ui| {
            label(
                ui,
                "Weight",
                "With gravity on, whether these parts' bodies are pulled down.\nAuto: once something moves them (a motor, air, your drag, what they hang from).\nAlways: from the start, as soon as the model plays.\nNever: they stay where they are put.",
            );
            pick = kit::segmented(ui, "sel-weight", &[("Auto", None), ("Always", None), ("Never", None)], at.unwrap_or(usize::MAX), false);
            if at.is_none() {
                ui.weak("mixed");
            }
        });
        if let Some(k) = pick.filter(|&k| Some(k) != at) {
            act.connections_set = with_weight(m, mech, [None, Some(true), Some(false)][k]);
        }
    }
    if ov.contacts_live && !parts.is_empty() {
        let now: Vec<usize> = parts.iter().map(|p| usize::from(ov.no_contacts.contains(p))).collect();
        let at = same(&now);
        kit::gap(ui);
        let mut pick = None;
        ui.horizontal(|ui| {
            label(
                ui,
                "Contacts",
                if several {
                    "Whether these parts stop against what they run into (On), or pass through everything but the stops named for them (Off). It is set for the selected parts and no others."
                } else {
                    "Whether this part stops against what it runs into (On), or passes through everything but the stops named for it and its own vehicle's parts (Off). It is set for this part alone: select Attached (A) first for everything that moves with it."
                },
            );
            pick = kit::segmented(ui, "sel-contacts", &[("On", None), ("Off", None)], at.unwrap_or(usize::MAX), false);
            if at.is_none() {
                ui.weak("mixed");
            }
        });
        if let Some(k) = pick.filter(|&k| Some(k) != at) {
            act.connections_set = with_contacts(m, mech, k == 0);
            act.connection_note = contact_note(m, mech, k == 0);
        }
        copies_note(ui, m, mech);
    }
}

/// The note after Contacts is set: how many parts, in how many copies.
pub fn contact_note(m: &ModelView, mech: &kb_mech::Mechanism, on: bool) -> Option<String> {
    let (parts, _) = picked(m, mech)?;
    contact_note_for(m, &parts, on)
}

/// The note after Contacts is set for the graph parts `parts`.
pub fn contact_note_for(m: &ModelView, parts: &[u32], on: bool) -> Option<String> {
    let s = kb_sim::explain::spread(&m.model.loaded.scene, m.model.conn.as_ref()?, parts);
    let what = if on { "Contacts on" } else { "Contacts off" };
    Some(match s.copies {
        0 | 1 => format!("{what} for {} parts.", s.parts.len()),
        n => format!("{what} for {} parts, in all {n} copies of {}.", s.parts.len(), s.files.join(", ")),
    })
}

/// How body `b` moves: the chips (turning, driven) and the property rows (body, gear train,
/// linkage, limit).
fn motion(m: &ModelView, mech: &kb_mech::Mechanism, b: u32, rows: &mut Vec<(&str, Val)>, chips: &mut Vec<Chip>) {
    let body = &mech.bodies[b as usize];
    // Bodies are numbered in model order: #0 is the first part's body, not the frame.
    if b == mech.ground {
        rows.push(("Body", Val::Text(format!("#{b}, the frame"))));
        chips.push(Chip::status("Part of the frame", Tone::Plain));
        return;
    }
    let Some(coord) = body.coord else {
        rows.push(("Body", Val::Tone(format!("#{b}, fixed: no joint path to the frame"), P.warn)));
        return;
    };
    let way = if body.axis.is_some() { "turns" } else { "slides" };
    let on = match body.parent {
        Some(p) if p == mech.ground => "the frame".to_string(),
        Some(p) => format!("#{p}"),
        None => "the frame".to_string(),
    };
    rows.push(("Body", Val::Text(format!("#{b}, {way} on {on}"))));
    let isl = &mech.islands[mech.island_of[coord]];
    let (state, colour) = crate::state_text(isl.state);
    let tone = match isl.state {
        kb_mech::IslandState::Moving => Tone::Ok,
        kb_mech::IslandState::Idle => Tone::Plain,
        kb_mech::IslandState::Locked | kb_mech::IslandState::AtLimit => Tone::Warn,
        kb_mech::IslandState::Jammed | kb_mech::IslandState::Bound => Tone::Error,
    };
    let rpm = mech.qd[coord] * 60.0 / std::f64::consts::TAU;
    let speed = if body.axis.is_some() { format!(" · {rpm:+.1} rpm") } else { String::new() };
    let state = format!("{}{}", capitalised(state), if tone == Tone::Ok { speed } else { String::new() });
    chips.push(Chip::status(state, tone));
    let (driven, tip) = match (mech.drivers.iter().find(|d| d.body == b), m.model.timeline.track_of(mech, b)) {
        (Some(d), _) => (format!("Driven at {:+.1} rpm", d.speed * 60.0 / std::f64::consts::TAU), "Its track on the Timeline"),
        (None, Some(t)) if m.model.timeline.tracks[t].on => ("Driven by its Timeline track".to_string(), "Its track on the Timeline"),
        (None, Some(_)) => ("Its Timeline track is off".to_string(), "Turn its track on in the Timeline"),
        (None, None) => ("Not driven".to_string(), "Drive it with + Track (selected) on the Timeline."),
    };
    chips.push(Chip::status(driven, Tone::Plain).tip(tip));
    if !isl.couplings.is_empty() {
        let text = format!("{} meshes · {} free DOF", isl.couplings.len(), isl.free_dof);
        rows.push(("Gear train", if tone == Tone::Ok || tone == Tone::Plain { Val::Text(text) } else { Val::Tone(text, colour) }));
    }
    if let Some(cycle) = &isl.conflict {
        rows.push(("Gear loop", Val::Tone(format!("Conflicting, through {} meshes", cycle.len()), P.warn)));
    }
    if mech.in_loop[b as usize] {
        rows.push(("Linkage", Val::Text("Part of a closed loop".into())));
    }
}

fn capitalised(s: &str) -> String {
    let lower = s.to_lowercase();
    let mut c = lower.chars();
    c.next().map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

/// The actions, in Build: duplicate, copy and delete, and the selection helpers.
fn actions(ui: &mut egui::Ui, m: &ModelView, act: &mut UiActions) {
    let n = m.selection.len();
    let some = n > 0;
    if m.build {
        kit::gap(ui);
        kit::bar(
            ui,
            "sel-actions",
            |_| {},
            |ui| {
                if ui.add_enabled(some, IconBtn::new(icon::DUPLICATE, "Duplicate: a copy one stud along X (Ctrl+D)")).clicked() {
                    act.duplicate = true;
                }
                if ui
                    .add_enabled(some, IconBtn::new(icon::COPY, "Copy as LDraw lines, for this model or another editor (Ctrl+C)"))
                    .clicked()
                {
                    act.copy = true;
                }
                if ui.add_enabled(some, IconBtn::new(icon::TRASH, "Delete (Del)").danger()).clicked() {
                    act.delete = true;
                }
            },
        );
    }
    if m.build {
        let ready = some && m.model.conn.is_some();
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 4.0;
            ui.label(egui::RichText::new("Select").size(12.0).color(P.text_weak));
            ui.add_space(4.0);
            if ui.add_enabled(ready, Btn::ghost("Attached").key("A")).on_hover_text("The parts fixed to it").help("select").clicked() {
                act.select_attached = Some(false);
            }
            if ui
                .add_enabled(ready, Btn::ghost("Connected").key("⇧A"))
                .on_hover_text("Everything connected to it, moving or not (Shift+A, Ctrl+L)")
                .help("select")
                .clicked()
            {
                act.select_attached = Some(true);
            }
        });
    }
}

/// Whether the More menu has anything in it.
fn frame_menu_has_items(m: &ModelView, sel: usize) -> bool {
    let frame = m
        .model
        .conn
        .as_ref()
        .zip(m.model.mech.as_deref())
        .is_some_and(|(c, mech)| c.part_of.get(sel).copied().flatten().is_some_and(|p| c.graph.cluster_of[p as usize] != mech.ground));
    frame || m.model.can_undo_edit()
}

/// The More menu: Fix to the frame, and Undo of the last connection change.
fn frame_menu(ui: &mut egui::Ui, m: &ModelView, sel: usize, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    crate::theme::plain_menu(ui);
    if let (Some(c), Some(mech)) = (&m.model.conn, &m.model.mech)
        && let Some(p) = c.part_of.get(sel).copied().flatten()
    {
        let ov = &c.overrides;
        let body = c.graph.cluster_of[p as usize];
        // Which body is the frame, and a loose group's rest, are the Frame and Rest folds.
        if body != mech.ground {
            // Fixed rigidly to the nearest part of the frame.
            let here = c.parts[p as usize].xform.translation;
            let nearest = mech.bodies.get(mech.ground as usize).and_then(|b| {
                b.parts.iter().copied().min_by(|&x, &y| {
                    let d = |k: u32| c.parts[k as usize].xform.translation.distance(here);
                    d(x).total_cmp(&d(y))
                })
            });
            if let Some(f) = nearest
                && ui.button("Fix to the frame").on_hover_text(format!("Rigid to {}, the nearest part of the frame", label(f))).clicked()
            {
                act.connections_set = Some(with_joint(ov, p, f, Some(ForcedJoint::Rigid)));
                act.connection_note = Some(format!("Fixed to {} (the nearest part of the frame).", label(f)));
            }
        }
    }
    if m.model.can_undo_edit() {
        ui.separator();
        if ui
            .button(format!("{} Undo the last change", icon::UNDO))
            .on_hover_text("Put back the last change (connections or placement fixes)")
            .clicked()
        {
            act.connections_undo = true;
        }
    }
}

/// Developer mode: the connector editor, and the raw connection lines.
fn developer_section(ui: &mut egui::Ui, m: &ModelView, lib: &Library, sel: usize, act: &mut UiActions) {
    kit::section(ui, "Developer", None, |_| {});
    if let kb_mesh::MeshKey::Library(part) = &m.model.loaded.scene.instances[sel].mesh
        && ui.add(Btn::secondary("Edit connectors").icon(icon::CODE)).help("connector-editor").clicked()
    {
        act.edit_part = Some(part.clone());
    }
    if let Some(c) = &m.model.conn {
        let lines = c.describe(sel, lib, &m.model.loaded.scene);
        if !lines.is_empty() {
            kit::dev_block(ui, &lines);
        }
    }
}

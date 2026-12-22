//! Edit connections mode (plan `connections-mode.md`): pick a part and its links are drawn on the
//! model, a badge each at the contact (rigid partners share one), with an arrow to the partner and
//! the axis it turns or slides about. A badge or a linked partner opens the link's menu, which says
//! what the link is and why it was found, and changes it; another part opens the new-link popup.
//! Changes go through the same override set as the Connections section.

use crate::UiActions;
use crate::help::HelpExt;
use crate::joint_ui::{Hover, Kind, axis_of, candidate_axes};
use crate::kit::{self, Btn, Dot, Tone};
use crate::theme;
use crate::view::ModelView;
use glam::DVec3;
use kb_connect::{ContactKind, Joint, JointKind, JointSource, Line3, MeshKind, MeshOverride, RatioOverride};
use kb_partdata::FeatureR;
use kb_render::OrbitCamera;
use kb_sim::conn_view::ConnView;
use kb_sim::connect_to::{self, Basis, Proposal, joint_override, with_joint, with_proposal};

/// The mode's state on the model view.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Mode {
    /// The scene instance whose links are shown.
    pub focus: Option<usize>,
    pub menu: Option<Menu>,
    /// Show body: the focused part's whole body and what holds it (`body_ui.rs`), not its links.
    pub body: bool,
    /// Slides along: clicks pick the parts the focused part slides along.
    pub guides: Option<Guides>,
}

/// Slides along (`kb_sim::slide_along`): the guides picked so far (graph parts), the direction
/// chosen, whether it turns as it slides and about which axis (`None`: the app's guess).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Guides {
    pub parts: Vec<u32>,
    pub dir: Option<usize>,
    pub turn: Option<bool>,
    pub turn_axis: Option<usize>,
}

/// Edit connections on scene instance `inst`, picking the parts it slides along (starting with
/// graph parts `guides`).
pub fn slide_along(inst: usize, guides: Vec<u32>) -> Mode {
    Mode { focus: Some(inst), guides: Some(Guides { parts: guides, ..Default::default() }), ..Default::default() }
}

/// The direction's name: the first guide's own axis.
fn axis_name(k: usize) -> &'static str {
    ["X", "Y", "Z"][k.min(2)]
}

/// The Slides along panel, in the Mechanics pane: the guides picked, the direction, Apply and
/// Cancel. Enter applies, Esc cancels (the view's keys).
pub fn guides(ui: &mut egui::Ui, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(mode) = &m.links else { return };
    let Some(g) = &mode.guides else { return };
    let (Some(c), false) = (&m.model.conn, m.model.conn_busy()) else { return };
    let Some(p) = mode.focus.and_then(|i| c.part_of.get(i).copied().flatten()) else { return };
    let dirs = kb_sim::slide_along::directions(c, &g.parts);
    let guess = kb_sim::slide_along::guess(c, p, &g.parts);
    let k = g.dir.unwrap_or(guess);
    let line = Line3 { point: centre(c, p), dir: dirs[k] };
    // Turning as it slides: by default when its body turns on something else (a door leaf).
    let carried = kb_sim::slide_along::carried_turn(c, p, &g.parts).is_some();
    let turns = g.turn.unwrap_or(carried);
    let (turn_options, turn_guess) = kb_sim::slide_along::turn_axes(c, p, &g.parts, k);
    let tk = g.turn_axis.filter(|t| turn_options.contains(t)).unwrap_or(turn_guess);
    // The line it would slide along, drawn as a hovered axis is.
    let partner = c.inst_of[g.parts.first().copied().unwrap_or(p) as usize] as usize;
    act.connection_hover.get_or_insert(Hover { axis: Some(line), partner });
    let apply = |act: &mut UiActions| {
        let turn = turns.then_some(dirs[tk]);
        act.connections_set = Some(kb_sim::slide_along::overrides(c, &c.overrides, p, &g.parts, dirs[k], turn));
        act.links_set = Some(Some(Mode { focus: mode.focus, ..Default::default() }));
    };
    {
        {
            egui::Frame::group(ui.style()).fill(theme::P.raised).show(ui, |ui| {
                ui.strong(format!("{} slides along…", name(p)));
                if g.parts.is_empty() {
                    ui.label("Click the parts it slides along.");
                } else {
                    for &q in &g.parts {
                        ui.horizontal(|ui| {
                            ui.label(name(q));
                            if ui.small_button("Remove").on_hover_text("Not a guide").clicked() {
                                let mut next = g.clone();
                                next.parts.retain(|&x| x != q);
                                act.links_set = Some(Some(Mode { guides: Some(next), ..mode.clone() }));
                            }
                        });
                    }
                    ui.weak("Click a part to add or remove it.");
                }
                ui.separator();
                ui.horizontal(|ui| {
                    ui.label("Along");
                    let first = g.parts.first().map_or_else(String::new, |&q| format!(" of {}", name(q)));
                    let label = |i: usize| format!("{}{first}{}", axis_name(i), if i == guess { " (guess)" } else { "" });
                    egui::ComboBox::from_id_salt("guides_dir").width(200.0).selected_text(label(k)).show_ui(ui, |ui| {
                        for i in 0..3 {
                            if ui.selectable_label(i == k, label(i)).clicked() {
                                let next = Guides { dir: Some(i), ..g.clone() };
                                act.links_set = Some(Some(Mode { guides: Some(next), ..mode.clone() }));
                            }
                        }
                    });
                });
                let mut on = turns;
                if ui
                    .checkbox(&mut on, "Turns as it slides")
                    .on_hover_text("A pin in a slot: it turns on the parts it was fixed to, so what carries it can swing")
                    .changed()
                {
                    let next = Guides { turn: Some(on), ..g.clone() };
                    act.links_set = Some(Some(Mode { guides: Some(next), ..mode.clone() }));
                }
                if carried {
                    ui.weak("Its body also turns on a hinge: without turning, the slide would lock it.");
                }
                if turns {
                    ui.horizontal(|ui| {
                        ui.label("About");
                        let label = |i: usize| format!("{}{}", axis_name(i), if i == turn_guess { " (guess)" } else { "" });
                        egui::ComboBox::from_id_salt("guides_turn").width(120.0).selected_text(label(tk)).show_ui(ui, |ui| {
                            for i in turn_options {
                                if ui.selectable_label(i == tk, label(i)).clicked() {
                                    let next = Guides { turn_axis: Some(i), ..g.clone() };
                                    act.links_set = Some(Some(Mode { guides: Some(next), ..mode.clone() }));
                                }
                            }
                        });
                    });
                }
                ui.weak("It stops where it would run into a part of what it slides on.");
                ui.separator();
                ui.horizontal(|ui| {
                    let enter = ui.input(|i| i.key_pressed(egui::Key::Enter));
                    let ready = !g.parts.is_empty();
                    if ui.add_enabled(ready, egui::Button::new("Apply")).clicked() || (enter && ready) {
                        apply(act);
                    }
                    if ui.button("Cancel").clicked() {
                        act.links_set = Some(Some(Mode { focus: mode.focus, ..Default::default() }));
                    }
                });
            });
        }
    }
}

/// An open link menu, and where on screen it hangs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Menu {
    pub target: Target,
    pub at: egui::Pos2,
}

/// What a badge or menu is about, from the focused part. Partners are graph parts.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Target {
    /// The joint with a partner, or the one removed by an edit.
    Joint(u32),
    /// The joint between two other parts (a step on the way to the body's root).
    Pair(u32, u32),
    /// A gear mesh (or universal joint, or worm) between two (part, feature), on or turned off.
    Mesh((u32, u32), (u32, u32)),
    /// A fixed ratio set by hand.
    Ratio(u32),
    /// Two wheels of one chain.
    Chain(u32),
    /// A cam (cam part, follower part), on or switched off.
    Cam(u32, u32),
    /// Every part rigid with the focused one.
    Rigid,
    /// A part not linked yet.
    New(u32),
}

/// What a badge shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Badge {
    Turn,
    Slide,
    TurnSlide,
    Gear,
    Ratio,
    Chain,
    /// A turning part pushes the other (or is pushed by it).
    Cam,
    /// Not connected (an edit removed the joint or turned the mesh off).
    Removed,
    Rigid,
}

/// One badge: a link of the focused part.
#[derive(Debug, Clone, PartialEq)]
pub struct Link {
    pub target: Target,
    pub badge: Badge,
    pub partners: Vec<u32>,
    /// Where it is drawn (model space): the contact.
    pub at: DVec3,
    /// The line it turns or slides about.
    pub axis: Option<Line3>,
    /// Set or changed by hand.
    pub edited: bool,
}

/// A part's middle: its box's centre, else its origin.
pub(crate) fn centre(c: &ConnView, p: u32) -> DVec3 {
    let part = &c.parts[p as usize];
    match part.bounds {
        Some((lo, hi)) => part.xform.transform_point3((lo + hi) * 0.5),
        None => part.xform.translation,
    }
}

/// The links of graph part `p`: the rigid group first, then each moving joint, removed joint,
/// mesh, ratio and chain.
pub fn links(c: &ConnView, p: u32) -> Vec<Link> {
    let g = &c.graph;
    let mid = |q: u32| (centre(c, p) + centre(c, q)) * 0.5;
    let mut out = Vec::new();
    let (mut rigid, mut rigid_edited) = (Vec::new(), false);
    for j in g.joints_of(p) {
        let q = if j.a == p { j.b } else { j.a };
        let edited = matches!(j.source, JointSource::Forced { .. });
        let badge = match j.kind {
            JointKind::Rigid => {
                rigid.push(q);
                rigid_edited |= edited;
                continue;
            }
            JointKind::Revolute { slides: true, .. } => Badge::TurnSlide,
            JointKind::Revolute { .. } => Badge::Turn,
            JointKind::Prismatic { .. } => Badge::Slide,
        };
        let axis = axis_of(Some(j.kind));
        let at = if j.contacts.is_empty() {
            // On the axis, level with the partner.
            axis.map_or(mid(q), |l| l.point + l.dir * (centre(c, q) - l.point).dot(l.dir))
        } else {
            j.contacts.iter().map(|&k| g.contacts[k as usize].point).sum::<DVec3>() / j.contacts.len() as f64
        };
        out.push(Link { target: Target::Joint(q), badge, partners: vec![q], at, axis, edited });
    }
    for &(a, b, _) in g.removed.iter().filter(|r| r.0 == p || r.1 == p) {
        let q = if a == p { b } else { a };
        let link = match slot_of(g, p, q) {
            // A pin in a slot turns and slides, about the pin.
            Some(ch) => Link {
                target: Target::Joint(q),
                badge: Badge::TurnSlide,
                partners: vec![q],
                at: ch.axis.point,
                axis: Some(ch.axis),
                edited: true,
            },
            None => Link { target: Target::Joint(q), badge: Badge::Removed, partners: vec![q], at: mid(q), axis: None, edited: true },
        };
        out.push(link);
    }
    for m in g.meshes.iter().filter(|m| m.a.0 == p || m.b.0 == p) {
        let q = if m.a.0 == p { m.b.0 } else { m.a.0 };
        let (target, badge) = match m.kind {
            MeshKind::Ratio => (Target::Ratio(q), Badge::Ratio),
            MeshKind::Chain(_) => (Target::Chain(q), Badge::Chain),
            _ => (Target::Mesh(m.a, m.b), Badge::Gear),
        };
        out.push(Link { target, badge, partners: vec![q], at: m.contact, axis: None, edited: m.forced });
    }
    for o in c.overrides.meshes.iter().filter(|o| !o.on && (o.a.0 == p || o.b.0 == p)) {
        let q = if o.a.0 == p { o.b.0 } else { o.a.0 };
        out.push(Link { target: Target::Mesh(o.a, o.b), badge: Badge::Removed, partners: vec![q], at: mid(q), axis: None, edited: true });
    }
    if !rigid.is_empty() {
        out.insert(
            0,
            Link { target: Target::Rigid, badge: Badge::Rigid, partners: rigid, at: centre(c, p), axis: None, edited: rigid_edited },
        );
    }
    out
}

/// [`links`] and the cams graph part `p` is a touching part of (from the mechanism), or one
/// switched off.
pub fn all_links(c: &ConnView, mech: Option<&kb_mech::Mechanism>, p: u32) -> Vec<Link> {
    let mut out = links(c, p);
    for l in &mut out {
        if let Some(&q) = l.partners.first() {
            l.badge = only_turns(c, mech, p, q, l.badge);
        }
    }
    let mid = |q: u32| (centre(c, p) + centre(c, q)) * 0.5;
    let mut seen: Vec<(u32, u32)> = Vec::new();
    for cam in mech.map_or(&[][..], |m| &m.cams[..]) {
        let (a, b) = cam.parts;
        if (a == p || b == p) && !seen.contains(&(a, b)) {
            seen.push((a, b));
            let q = if a == p { b } else { a };
            out.push(Link { target: Target::Cam(a, b), badge: Badge::Cam, partners: vec![q], at: mid(q), axis: None, edited: false });
        }
    }
    for &(a, b) in c.overrides.cams_off.iter().filter(|&&(a, b)| a == p || b == p) {
        let q = if a == p { b } else { a };
        out.push(Link { target: Target::Cam(a, b), badge: Badge::Removed, partners: vec![q], at: mid(q), axis: None, edited: true });
    }
    out
}

/// A turn-and-slide link between graph parts `p` and `q` whose slide is only play (an axle boxed
/// in on its beam: [`kb_mech::Mechanism::slide_is_play`]) is a turn; any other badge stays.
fn only_turns(c: &ConnView, mech: Option<&kb_mech::Mechanism>, p: u32, q: u32, badge: Badge) -> Badge {
    let cl = |x: u32| c.graph.cluster_of.get(x as usize).copied();
    match (badge, mech, cl(p), cl(q)) {
        (Badge::TurnSlide, Some(m), Some(a), Some(b)) if m.slide_is_play(a, b) => Badge::Turn,
        _ => badge,
    }
}

/// The scene instances the focused part's links reach (drawn solid while the rest fades).
pub fn partner_instances(c: &ConnView, mech: Option<&kb_mech::Mechanism>, p: u32) -> Vec<usize> {
    all_links(c, mech, p).iter().flat_map(|l| l.partners.iter().map(|&q| c.inst_of[q as usize] as usize)).collect()
}

/// The link a click on partner `q` opens: its own, or the new-link popup.
pub fn target_for(c: &ConnView, mech: Option<&kb_mech::Mechanism>, p: u32, q: u32) -> Target {
    let all = all_links(c, mech, p);
    // A moving link before the rigid group: it says more.
    all.iter()
        .filter(|l| l.target != Target::Rigid)
        .chain(all.iter().filter(|l| l.target == Target::Rigid))
        .find(|l| l.partners.contains(&q))
        .map_or(Target::New(q), |l| l.target)
}

/// A ratio for reading: at most three decimals, no trailing zeros ("3", "0.333").
pub fn short(v: f64) -> String {
    kb_ldraw::fmt_num((v * 1000.0).round() / 1000.0)
}

/// One line on what each kind means.
pub fn kind_meaning(k: Kind) -> &'static str {
    match k {
        Kind::Rigid => "They move as one.",
        Kind::Turn => "One turns on the other about a line, like a beam on a pin.",
        Kind::Slide => "One slides along the other without turning.",
        Kind::TurnSlide => "Turns and slides along one line, like an axle in a round hole.",
        Kind::Slot => "A pin of one rides in a straight slot of the other: it slides along the slot and turns in it.",
        Kind::None => "Nothing holds them together: they move apart freely.",
    }
}

/// What the app saw that made joint `j`.
pub fn why_joint(c: &ConnView, j: &Joint) -> String {
    if let JointSource::Forced { inferred } = j.source {
        if !c.joint_by_hand(j) {
            return "Made by the app: a slip clutch turns on its axle, a shock or a flexible axle slides, a valve lever turns.".into();
        }
        return format!("Set by hand. The app found: {}.", Kind::of(inferred).label().to_lowercase());
    }
    if j.contacts.is_empty() {
        return "Pieces of one assembly, carried together.".into();
    }
    let mut seen: Vec<(&str, usize)> = Vec::new();
    for &k in &j.contacts {
        let ct = &c.graph.contacts[k as usize];
        let what = match ct.kind {
            ContactKind::Locked if ct.overlap == 0.0 => "a stud in the other part",
            ContactKind::Locked => "an axle in an axle hole",
            ContactKind::Slide => "a keyed sliding fit (a driving ring)",
            ContactKind::Free if ct.slides => "an axle in a round hole",
            ContactKind::Free if ct.friction => "a friction pin in a hole",
            ContactKind::Free => "a pin in a round hole",
        };
        match seen.iter_mut().find(|(w, _)| *w == what) {
            Some((_, n)) => *n += 1,
            None => seen.push((what, 1)),
        }
    }
    let list: Vec<String> = seen.iter().map(|&(w, n)| if n > 1 { format!("{w} ×{n}") } else { w.to_string() }).collect();
    format!("Found: {}.", list.join(", "))
}

/// A gear feature's axis and teeth (model space).
fn gear(c: &ConnView, (p, f): (u32, u32)) -> Option<(Line3, u32)> {
    let part = c.parts.get(p as usize)?;
    match part.data.features.get(f as usize)? {
        FeatureR::Gear { center, axis, teeth, .. } => {
            Some((Line3 { point: part.xform.transform_point3(*center), dir: (part.xform.matrix3 * *axis).normalize_or_zero() }, *teeth))
        }
        _ => None,
    }
}

/// A part's first gear feature.
fn first_gear(c: &ConnView, p: u32) -> Option<u32> {
    c.parts.get(p as usize)?.data.features.iter().position(|f| matches!(f, FeatureR::Gear { .. })).map(|f| f as u32)
}

/// The mesh's kind in words, with the angle between the axes for a bevel pair.
fn mesh_words(c: &ConnView, kind: MeshKind, a: (u32, u32), b: (u32, u32)) -> String {
    match kind {
        MeshKind::Spur => "spur gears side by side".into(),
        MeshKind::Bevel => {
            let angle = match (gear(c, a), gear(c, b)) {
                (Some((la, _)), Some((lb, _))) => la.dir.dot(lb.dir).abs().clamp(0.0, 1.0).acos().to_degrees(),
                _ => 90.0,
            };
            if (angle - 90.0).abs() < 3.0 { "bevel gears at right angles".into() } else { format!("tilted gears, {angle:.0}° apart") }
        }
        MeshKind::Worm => "a worm and its wheel".into(),
        MeshKind::UJoint => "a universal joint".into(),
        MeshKind::Ratio => "a fixed ratio".into(),
        MeshKind::Chain(_) => "a chain".into(),
        MeshKind::Friction => "wheels driving each other by friction (rim to rim)".into(),
        MeshKind::Knob => "knob wheels".into(),
        MeshKind::Cv => "a constant-velocity joint: a ball in its socket, turning the other shaft 1:1 at any angle".into(),
        MeshKind::Clutch => "a slip clutch: the gear turns its axle until the train past it would jam".into(),
    }
}

/// Draws the links over the view: a small marker on each link the Connections list shows (the
/// selected parts' links, or every moving link, thinned so markers don't pile up), coloured by
/// kind, and the focused (selected) part's links as badges. Returns each marker's part, target
/// and screen circle, for clicks.
pub fn draw(
    ui: &egui::Ui,
    rect: egui::Rect,
    camera: &OrbitCamera,
    m: &ModelView,
    name: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) -> Vec<(u32, Target, egui::Pos2, f32)> {
    let painter = ui.painter_at(rect);
    // A frame round the view, as Drive mode has, so clicks doing something else is no surprise.
    painter.rect_stroke(rect.shrink(1.5), 0.0, egui::Stroke::new(3.0, theme::P.ok), egui::StrokeKind::Inside);
    let text = if m.links.as_ref().is_some_and(|l| l.guides.is_some()) {
        "Slides along: click the parts it slides along · Enter: apply · Esc: cancel"
    } else if m.links.as_ref().is_some_and(|l| l.body) {
        "Show body: click a part to trace it · Change… in the Connections section cuts a link · C or Esc: leave"
    } else {
        "Connections: click a marker to see its link · select two bodies to link them · C or Esc: leave"
    };
    let galley = painter.layout(text.into(), egui::FontId::proportional(13.0), theme::P.on_accent, rect.width() * 0.55);
    // A Done button at the hint's end: the view stays open over many changes, and this leaves it.
    let done_w = if m.links.as_ref().is_some_and(|l| l.guides.is_none()) { 64.0 } else { 0.0 };
    let pos = rect.right_bottom() - galley.size() - egui::vec2(20.0 + done_w, crate::keys_bar::HEIGHT + 14.0);
    let pill = egui::Rect::from_min_size(pos, galley.size() + egui::vec2(done_w, 0.0)).expand2(egui::vec2(8.0, 4.0));
    painter.rect_filled(pill, 4.0, theme::P.ok);
    painter.galley(pos, galley, theme::P.on_accent);
    if done_w > 0.0 {
        let at = egui::Rect::from_min_size(egui::pos2(pill.max.x - done_w - 2.0, pill.center().y - 13.0), egui::vec2(done_w - 6.0, 26.0));
        let r = ui.interact(at, ui.scope_id().with("links_done"), egui::Sense::click());
        r.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Button, true, "Done"));
        painter.rect_filled(at, 4.0, if r.hovered() { theme::P.overlay_bg.gamma_multiply(1.4) } else { theme::P.overlay_bg });
        painter.text(at.center(), egui::Align2::CENTER_CENTER, "Done", egui::FontId::proportional(13.0), theme::P.text);
        if r.on_hover_text("Leave the Connections view (C or Esc)").clicked() {
            act.links_set = Some(None);
        }
    }
    let banner = |msg: &str| {
        let g = painter.layout(msg.into(), egui::FontId::proportional(16.0), egui::Color32::WHITE, rect.width() - 60.0);
        let pos = rect.center_top() + egui::vec2(-g.size().x * 0.5, 44.0);
        painter.rect_filled(egui::Rect::from_min_size(pos, g.size()).expand(8.0), 6.0, theme::P.overlay_bg);
        painter.galley(pos, g, egui::Color32::WHITE);
    };
    let (Some(c), false) = (&m.model.conn, m.model.conn_busy()) else {
        banner("Finding connections…");
        return Vec::new();
    };
    let hover_pos = ui.input(|i| i.pointer.latest_pos()).filter(|q| rect.contains(*q));
    // The part under the pointer (lit up by the view) and a tip beside the pointer.
    let hovered = m.link_hover.and_then(|i| c.part_of.get(i).copied().flatten());
    let to_screen = |v: DVec3| crate::gizmo::to_screen(camera, rect, v);
    // Beside the pointer, or the part when a clip hovers it without one.
    let tip_at = hover_pos.or_else(|| hovered.and_then(|q| to_screen(centre(c, q))));
    let tip = |text: String| {
        if let Some(at) = tip_at {
            egui::Tooltip::always_open(
                ui.ctx().clone(),
                ui.layer_id(),
                ui.scope_id().with("part_tip"),
                egui::PopupAnchor::Position(at + egui::vec2(16.0, 16.0)),
            )
            .show(|ui| ui.label(text));
        }
    };
    let focus = m.links.as_ref().and_then(|l| l.focus).and_then(|i| c.part_of.get(i).copied().flatten());
    let body = m.links.as_ref().is_some_and(|l| l.body);
    // The other links the list shows: a small dot each, coloured by kind.
    let mut placed: Vec<(u32, Target, egui::Pos2, f32)> = Vec::new();
    let scope = crate::mechanics_ui::markers(ui.ctx());
    // The glyphs move: a ring spins, a rail's arrows glide.
    let time = ui.input(|i| i.time);
    ui.ctx().request_repaint();
    let mut kinds_shown: Vec<Badge> = Vec::new();
    let legend_at = rect.left_bottom() + egui::vec2(12.0, -(crate::keys_bar::HEIGHT + 14.0));
    if !body {
        let mech = m.model.mech.as_deref();
        // One marker per pair of bodies (plan body-joints, B1): every pair, or the selected parts'
        // bodies'. A click opens the pair's first link.
        let bodies = crate::body_links::Bodies::new(c, mech);
        let names = crate::body_links::names(c, &bodies);
        let sel: Vec<u32> = m.selection.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).map(|p| bodies.of_part(c, p)).collect();
        let body_name = |b: u32| crate::body_links::body_name(&bodies, &names, b, name);
        let mut marks: Vec<(u32, Link, String)> = crate::body_links::body_links(c, &bodies)
            .into_iter()
            .filter(|bl| scope.all || sel.iter().any(|&b| bl.has(b)))
            // The focused part's own links are its badges.
            .filter(|bl| !focus.is_some_and(|p| bl.links.iter().any(|(fr, l)| *fr == p || l.partners.contains(&p))))
            .map(|bl| {
                let label = format!("{} ↔ {} · {}", body_name(bl.a), body_name(bl.b), crate::body_links::kinds(c, &bodies, &bl, name));
                let (from, l) = bl.first();
                (from, Link { badge: bl.badge(), ..l.clone() }, label)
            })
            .collect();
        marks.retain(|(_, l, _)| scope.shows(l.badge));
        // Every link of a big model would cover it: nearest the camera first, and one marker per
        // patch of screen.
        // Each link drawn as what it does (`link_glyphs`). A crowded view gets small still ones,
        // nearest the camera first, one per patch of screen.
        let crowded = marks.len() > 40;
        if crowded {
            let eye = camera.eye().as_dvec3();
            marks.sort_by(|a, b| a.1.at.distance_squared(eye).total_cmp(&b.1.at.distance_squared(eye)));
        }
        let selected = m.links.as_ref().and_then(|l| l.menu).map(|menu| menu.target);
        let mut taken = std::collections::HashSet::new();
        let mut lit: Option<(egui::Pos2, Badge, String)> = None;
        for (from, l, label) in marks {
            let Some(at) = to_screen(l.at) else { continue };
            if !rect.contains(at) || (crowded && !taken.insert(((at.x / 30.0) as i32, (at.y / 30.0) as i32))) {
                continue;
            }
            let hot = hover_pos.is_some_and(|h| h.distance(at) <= 14.0);
            let style = crate::link_glyphs::Style {
                size: if crowded { 22.0 } else { 36.0 },
                hot,
                selected: selected == Some(l.target),
                t: (!crowded).then_some(time),
            };
            crate::link_glyphs::draw(&painter, &to_screen, &glyph(c, from, &l), &style);
            kinds_shown.push(l.badge);
            if hot {
                lit = Some((at, l.badge, label));
            }
            placed.push((from, l.target, at, 14.0));
        }
        if let Some((at, badge, label)) = lit {
            crate::link_glyphs::chip(&painter, at + egui::vec2(18.0, 14.0), badge, &label, crate::link_glyphs::meaning(badge));
        }
    }
    let Some(p) = focus else {
        // (With links marked, the hint at the bottom says what to do.)
        if !scope.all && m.selection.is_empty() {
            banner("Click a part to see its links (All, in the Selection pane, marks every link)");
        }
        if let Some(q) = hovered {
            let n = all_links(c, m.model.mech.as_deref(), q).len();
            tip(format!("{} — {n} link{}", name(q), if n == 1 { "" } else { "s" }));
        }
        legend(&painter, legend_at, &kinds_shown, pill);
        return placed;
    };
    // Show body: the tree of what holds the body, with no badges to click.
    if m.links.as_ref().is_some_and(|l| l.body) {
        let tree = c.graph.body_tree(p);
        banner(&crate::body_ui::headline(c, m.model.mech.as_deref(), p, name));
        let over = hovered.filter(|&q| q != p);
        crate::body_ui::draw(
            &painter,
            c,
            &tree,
            p,
            over.filter(|&q| c.graph.cluster_of[q as usize] == c.graph.cluster_of[p as usize]),
            &to_screen,
        );
        if let Some(q) = over {
            tip(crate::body_ui::tip(c, &tree, p, q, name));
        }
        return Vec::new();
    }
    let all = all_links(c, m.model.mech.as_deref(), p);
    if all.is_empty() {
        banner(&format!("{} is not connected to anything: click a part to link it", name(p)));
    }
    // Hovering another part: its link drawn brighter, or a dashed line to it with the link the
    // app would suggest. The line shows only with one part selected and Ctrl held (about to
    // Ctrl+click the other); the tip always.
    let line = m.selection.len() == 1 && ui.input(|i| i.modifiers.command);
    if let Some(q) = hovered.filter(|&q| q != p) {
        let to = to_screen(centre(c, q));
        let linked = all
            .iter()
            .filter(|l| l.target != Target::Rigid)
            .chain(all.iter().filter(|l| l.target == Target::Rigid))
            .find(|l| l.partners.contains(&q));
        match linked {
            Some(l) => {
                if let (true, Some(a), Some(b)) = (line, to_screen(l.at), to) {
                    painter.line_segment([a, b], egui::Stroke::new(4.0, if l.edited { theme::P.warn } else { theme::P.ok }));
                }
                tip(crate::joint_ui::sentence(c, p, l, name));
            }
            None => {
                if let (true, Some(a), Some(b)) = (line, to_screen(centre(c, p)), to) {
                    painter.extend(egui::Shape::dashed_line(&[a, b], egui::Stroke::new(2.5, theme::P.accent), 8.0, 6.0));
                }
                tip(match connect_to::propose(c, p, q) {
                    None => format!("{} — a piece of the same assembly: no link", name(q)),
                    Some((_, Basis::Apart, _)) => format!("{} — not touching: a link here is set by hand", name(q)),
                    Some((prop, ..)) => format!("{} — suggest: {} (Ctrl+click to select both and link them)", name(q), suggestion(prop)),
                });
            }
        }
    }
    let radius = 11.0;
    let selected = m.links.as_ref().and_then(|l| l.menu).map(|menu| menu.target);
    let first = placed.len();
    let mut labels: Vec<(egui::Pos2, Badge, String, bool)> = Vec::new();
    for l in &all {
        let Some(mut at) = to_screen(l.at) else { continue };
        // Badges at one spot (two pins in one hole row) step aside.
        while placed[first..].iter().any(|(_, _, q, _)| q.distance(at) < radius * 2.0) {
            at += egui::vec2(radius * 2.2, 0.0);
        }
        let colour = kind_colour(l.badge);
        // To the partners: a soft dashed line each (fainter for the parts of the rigid group).
        for &q in &l.partners {
            let Some(to) = to_screen(centre(c, q)) else { continue };
            let d = to - at;
            if d.length() < radius * 2.5 {
                continue;
            }
            let from = at + d.normalized() * radius;
            let alpha = if l.badge == Badge::Rigid { 0.3 } else { 0.55 };
            painter.extend(egui::Shape::dashed_line(&[from, to], egui::Stroke::new(1.2, colour.gamma_multiply(alpha)), 4.0, 4.0));
        }
        let hot = hover_pos.is_some_and(|h| h.distance(at) <= radius + 4.0);
        let chosen = selected == Some(l.target);
        if l.badge == Badge::Rigid {
            // The rigid group: a lock with how many parts, as before.
            if chosen {
                painter.circle_stroke(at, radius + 6.0, egui::Stroke::new(2.0, egui::Color32::WHITE));
            }
            painter.circle(at, if hot { radius + 2.0 } else { radius }, theme::P.overlay_bg, egui::Stroke::new(2.0, colour));
            paint_badge(&painter, at, l.badge, colour, l.partners.len());
        } else {
            let g = glyph(c, p, l);
            let style = crate::link_glyphs::Style { size: 52.0, hot, selected: chosen, t: Some(time) };
            crate::link_glyphs::draw(&painter, &to_screen, &g, &style);
            kinds_shown.push(l.badge);
        }
        if hot && let Some(&q) = l.partners.first().filter(|_| l.badge != Badge::Rigid) {
            act.connection_hover = Some(Hover { axis: l.axis, partner: c.inst_of[q as usize] as usize });
        }
        let who = if l.badge == Badge::Rigid { format!("{} parts", l.partners.len()) } else { name(l.partners[0]) };
        labels.push((at, l.badge, format!("{} · {who}", badge_label(l.badge)), hot || chosen));
        placed.push((p, l.target, at, radius + 4.0));
    }
    // The links' labels: what each is, in full for the one pointed at or selected, else its kind.
    for (at, badge, text, full) in &labels {
        if *full {
            crate::link_glyphs::chip(&painter, *at + egui::vec2(20.0, 16.0), *badge, text, crate::link_glyphs::meaning(*badge));
        } else if *badge != Badge::Rigid {
            let colour = kind_colour(*badge);
            let g = painter.layout_no_wrap(badge_label(*badge).to_string(), egui::FontId::proportional(12.0), colour);
            let pos = *at + egui::vec2(-g.size().x * 0.5, radius + 6.0);
            painter.rect_filled(egui::Rect::from_min_size(pos, g.size()).expand2(egui::vec2(5.0, 2.0)), 4.0, theme::P.overlay_bg);
            painter.galley(pos, g, colour);
        }
    }
    legend(&painter, legend_at, &kinds_shown, pill);
    placed
}

/// The kinds in the view, once each in the legend's order, drawn as the key (above `avoid`, the
/// hint, when they would meet).
fn legend(painter: &egui::Painter, at: egui::Pos2, shown: &[Badge], avoid: egui::Rect) {
    let order = [Badge::Turn, Badge::TurnSlide, Badge::Slide, Badge::Gear, Badge::Chain, Badge::Ratio, Badge::Cam, Badge::Removed];
    let kinds: Vec<Badge> = order.into_iter().filter(|b| shown.contains(b)).collect();
    // A small view keeps the key small: the names alone (pointing at a marker says what it means).
    let compact = painter.clip_rect().width() < 900.0;
    crate::link_glyphs::legend(painter, at, &kinds, avoid, compact);
}

/// Link `l` of graph part `from`, as the overlay draws it: its gears' or chain wheels' places and
/// sizes, and a ratio's numbers.
pub(crate) fn glyph(c: &ConnView, from: u32, l: &Link) -> crate::link_glyphs::Glyph {
    let wheel = |(p, f): (u32, u32), spin: f64| -> Option<crate::link_glyphs::Wheel> {
        let part = c.parts.get(p as usize)?;
        match part.data.features.get(f as usize)? {
            FeatureR::Gear { center, axis, pitch_radius, teeth, .. } => Some(crate::link_glyphs::Wheel {
                centre: part.xform.transform_point3(*center),
                axis: (part.xform.matrix3 * *axis).normalize_or_zero(),
                radius: *pitch_radius,
                teeth: *teeth,
                spin,
            }),
            _ => None,
        }
    };
    let q = l.partners.first().copied().unwrap_or(from);
    let mesh = |a: u32, b: u32| c.graph.meshes.iter().find(|m| (m.a.0 == a && m.b.0 == b) || (m.a.0 == b && m.b.0 == a));
    let (mut wheels, mut ratio) = (Vec::new(), None);
    match l.target {
        Target::Mesh(a, b) => {
            // ω_b = ratio · ω_a about their own axes: the sign says which way b turns.
            let sign = mesh(a.0, b.0).map_or(-1.0, |m| m.ratio.signum());
            wheels.extend(wheel(a, 1.0));
            wheels.extend(wheel(b, sign));
        }
        Target::Chain(_) => {
            if let Some(m) = mesh(from, q) {
                wheels.extend(wheel(m.a, 1.0));
                wheels.extend(wheel(m.b, m.ratio.signum()));
            }
        }
        Target::Ratio(_) => {
            ratio = mesh(from, q).map(|m| {
                let r = m.ratio.abs();
                if r >= 1.0 { format!("{}:1", short(r)) } else { format!("1:{}", short(1.0 / r)) }
            });
        }
        _ => {}
    }
    crate::link_glyphs::Glyph { badge: l.badge, at: l.at, axis: l.axis, wheels, ratio, edited: l.edited }
}

/// A link kind's colour, for markers and the Connections list.
/// The slot a pin of one of `p` and `q` rides in, in the other ([`kb_connect::ForcedJoint::Slot`]).
pub fn slot_of(g: &kb_connect::ConnectivityGraph, p: u32, q: u32) -> Option<&kb_connect::Channel> {
    g.channels.iter().find(|ch| ch.ends.is_some() && ((ch.sides.0, ch.roller) == (p, q) || (ch.sides.0, ch.roller) == (q, p)))
}

pub fn kind_colour(b: Badge) -> egui::Color32 {
    let k = &theme::K;
    match b {
        Badge::Turn | Badge::TurnSlide => k.turn,
        Badge::Slide => k.slide,
        Badge::Gear | Badge::Chain => k.gear,
        Badge::Ratio => k.ratio,
        Badge::Cam => k.cam,
        Badge::Removed => k.removed,
        Badge::Rigid => k.rigid,
    }
}

/// Every moving link in the model, each once with the part it is seen from (rigid groups are
/// left out: a model is mostly rigid). One pass over the graph, for big models.
pub fn model_links(c: &ConnView, mech: Option<&kb_mech::Mechanism>) -> Vec<(u32, Link)> {
    let g = &c.graph;
    let mid = |p: u32, q: u32| (centre(c, p) + centre(c, q)) * 0.5;
    let mut out = Vec::new();
    for j in &g.joints {
        let badge = match j.kind {
            JointKind::Rigid => continue,
            JointKind::Revolute { slides: true, .. } => only_turns(c, mech, j.a, j.b, Badge::TurnSlide),
            JointKind::Revolute { .. } => Badge::Turn,
            JointKind::Prismatic { .. } => Badge::Slide,
        };
        let axis = axis_of(Some(j.kind));
        let at = if j.contacts.is_empty() {
            axis.map_or(mid(j.a, j.b), |l| l.point + l.dir * (centre(c, j.b) - l.point).dot(l.dir))
        } else {
            j.contacts.iter().map(|&k| g.contacts[k as usize].point).sum::<DVec3>() / j.contacts.len() as f64
        };
        let edited = matches!(j.source, JointSource::Forced { .. });
        out.push((j.a, Link { target: Target::Joint(j.b), badge, partners: vec![j.b], at, axis, edited }));
    }
    for &(a, b, _) in &g.removed {
        let link = match slot_of(g, a, b) {
            Some(ch) => Link {
                target: Target::Joint(b),
                badge: Badge::TurnSlide,
                partners: vec![b],
                at: ch.axis.point,
                axis: Some(ch.axis),
                edited: true,
            },
            None => Link { target: Target::Joint(b), badge: Badge::Removed, partners: vec![b], at: mid(a, b), axis: None, edited: true },
        };
        out.push((a, link));
    }
    for m in &g.meshes {
        let (target, badge) = match m.kind {
            MeshKind::Ratio => (Target::Ratio(m.b.0), Badge::Ratio),
            MeshKind::Chain(_) => (Target::Chain(m.b.0), Badge::Chain),
            _ => (Target::Mesh(m.a, m.b), Badge::Gear),
        };
        out.push((m.a.0, Link { target, badge, partners: vec![m.b.0], at: m.contact, axis: None, edited: m.forced }));
    }
    for o in c.overrides.meshes.iter().filter(|o| !o.on) {
        let link = Link {
            target: Target::Mesh(o.a, o.b),
            badge: Badge::Removed,
            partners: vec![o.b.0],
            at: mid(o.a.0, o.b.0),
            axis: None,
            edited: true,
        };
        out.push((o.a.0, link));
    }
    let mut seen: Vec<(u32, u32)> = Vec::new();
    for cam in mech.map_or(&[][..], |m| &m.cams[..]) {
        let (a, b) = cam.parts;
        if !seen.contains(&(a, b)) {
            seen.push((a, b));
            out.push((
                a,
                Link { target: Target::Cam(a, b), badge: Badge::Cam, partners: vec![b], at: mid(a, b), axis: None, edited: false },
            ));
        }
    }
    for &(a, b) in &c.overrides.cams_off {
        out.push((
            a,
            Link { target: Target::Cam(a, b), badge: Badge::Removed, partners: vec![b], at: mid(a, b), axis: None, edited: true },
        ));
    }
    out
}

pub fn badge_label(b: Badge) -> &'static str {
    match b {
        Badge::Turn => "Turns",
        Badge::Slide => "Slides",
        Badge::TurnSlide => "Turns and slides",
        Badge::Gear => "Gears mesh",
        Badge::Ratio => "Fixed ratio",
        Badge::Chain => "Chain",
        Badge::Cam => "Cam",
        Badge::Removed => "Not connected",
        Badge::Rigid => "Rigid",
    }
}

/// A badge's picture, drawn in lines like the tool strip's icons.
pub(crate) fn paint_badge(painter: &egui::Painter, c: egui::Pos2, badge: Badge, colour: egui::Color32, count: usize) {
    let r = 6.0;
    let stroke = egui::Stroke::new(1.5, colour);
    let p = |x: f32, y: f32| c + egui::vec2(x, y) * r;
    let head = |tip: egui::Pos2, dir: egui::Vec2| {
        let (d, n) = (dir.normalized() * 0.45 * r, dir.normalized().rot90() * 0.4 * r);
        painter.line(vec![tip - d + n, tip, tip - d - n], stroke);
    };
    let turn = || {
        let (from, to) = (-0.2 * std::f32::consts::PI, 1.3 * std::f32::consts::PI);
        let arc: Vec<egui::Pos2> =
            (0..=16).map(|i| from + (to - from) * i as f32 / 16.0).map(|a| p(0.8 * a.cos(), -0.8 * a.sin())).collect();
        let end = *arc.last().unwrap();
        painter.line(arc, stroke);
        head(end, egui::vec2(-to.sin(), -to.cos()));
    };
    let slide = |y: f32| {
        painter.line_segment([p(-0.9, y), p(0.9, y)], stroke);
        head(p(0.9, y), egui::vec2(1.0, 0.0));
        head(p(-0.9, y), egui::vec2(-1.0, 0.0));
    };
    match badge {
        Badge::Turn => turn(),
        Badge::Slide => slide(0.0),
        Badge::TurnSlide => {
            turn();
            painter.line_segment([p(-0.35, 0.0), p(0.35, 0.0)], stroke);
        }
        Badge::Gear => {
            painter.circle_stroke(c, 0.55 * r, stroke);
            for k in 0..8 {
                let a = k as f32 * std::f32::consts::TAU / 8.0;
                let d = egui::vec2(a.cos(), a.sin());
                painter.line_segment([c + d * 0.55 * r, c + d * 0.95 * r], stroke);
            }
        }
        Badge::Ratio => {
            painter.text(c, egui::Align2::CENTER_CENTER, "1:n", egui::FontId::proportional(8.5), colour);
        }
        Badge::Chain => {
            painter.circle_stroke(p(-0.4, 0.0), 0.4 * r, stroke);
            painter.circle_stroke(p(0.4, 0.0), 0.4 * r, stroke);
        }
        Badge::Cam => {
            // A lobe on its axle, and the follower it lifts.
            let lobe: Vec<egui::Pos2> = (0..=20)
                .map(|i| i as f32 * std::f32::consts::TAU / 20.0)
                .map(|a| p(-0.2 + (0.45 + 0.3 * a.cos().max(0.0).powi(2)) * a.cos(), 0.25 + 0.45 * a.sin()))
                .collect();
            painter.line(lobe, stroke);
            painter.circle_filled(p(-0.2, 0.25), 1.2, colour);
            painter.line_segment([p(0.6, -0.9), p(0.6, -0.3)], stroke);
            painter.line_segment([p(0.3, -0.3), p(0.9, -0.3)], stroke);
        }
        Badge::Removed => {
            painter.line_segment([p(-0.9, 0.3), p(-0.2, -0.3)], stroke);
            painter.line_segment([p(0.2, 0.3), p(0.9, -0.3)], stroke);
            painter.line_segment([p(-0.3, -0.8), p(0.3, 0.8)], egui::Stroke::new(1.0, colour));
        }
        Badge::Rigid => {
            // A padlock, with how many parts it holds.
            painter.rect_stroke(egui::Rect::from_two_pos(p(-0.75, -0.1), p(0.75, 0.9)), 1.0, stroke, egui::StrokeKind::Middle);
            let arc: Vec<egui::Pos2> =
                (0..=10).map(|i| std::f32::consts::PI * i as f32 / 10.0).map(|a| p(0.45 * a.cos(), -0.1 - 0.7 * a.sin())).collect();
            painter.line(arc, stroke);
            if count > 1 {
                painter.text(
                    c + egui::vec2(r + 5.0, r + 3.0),
                    egui::Align2::LEFT_CENTER,
                    count.to_string(),
                    egui::FontId::proportional(11.0),
                    colour,
                );
            }
        }
    }
}

/// The selected link's details, in the Mechanics pane's Connections tab: what it is, why, and
/// what to change. Choices apply at once (Undo steps back). False when no link is selected.
pub fn detail(ui: &mut egui::Ui, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) -> bool {
    let Some(mode) = &m.links else { return false };
    let Some(menu) = mode.menu else { return false };
    let (Some(c), false) = (&m.model.conn, m.model.conn_busy()) else {
        ui.horizontal(|ui| {
            ui.spinner();
            ui.weak("updating…");
        });
        return true;
    };
    let Some(p) = mode.focus.and_then(|i| c.part_of.get(i).copied().flatten()) else { return false };
    crate::kit::card(ui, true, |ui| match menu.target {
        Target::Joint(q) => joint_menu(ui, m, c, p, q, name, act, false),
        Target::Pair(a, b) => joint_menu(ui, m, c, a, b, name, act, false),
        Target::Mesh(a, b) => mesh_menu(ui, c, p, a, b, name, act, false),
        Target::Ratio(q) => ratio_menu(ui, c, p, q, name, act),
        Target::Chain(q) => {
            kit::heading(ui, Some(Dot::Fill(kind_colour(Badge::Chain))), &format!("Chain to {}", name(q)));
            kit::text(ui, "Found from the chain's links: both wheels turn at the inverse ratio of their teeth.", WHY);
            kit::hint(ui, None, "Change it by moving or removing the chain.");
        }
        Target::Cam(a, b) => cam_menu(ui, m, c, (a, b), name, act),
        Target::Rigid => rigid_menu(ui, c, p, menu.at, name, act),
        Target::New(q) => new_menu(ui, m, c, p, q, name, act),
    });
    true
}

/// The context bar's first buttons in Edit connections (`crate::actions::BarItem`): for two
/// selected parts with no link, the suggested link and Choose… (the pane's other kinds); for two
/// linked parts, their link; for one part, Show body.
pub fn bar_items(m: &ModelView, name: &dyn Fn(u32) -> String) -> Vec<crate::actions::BarItem> {
    use crate::actions::BarItem;
    let mut out = Vec::new();
    let (Some(mode), Some(c), false) = (&m.links, &m.model.conn, m.model.conn_busy()) else { return out };
    if mode.guides.is_some() {
        return out;
    }
    let part = |i: usize| c.part_of.get(i).copied().flatten();
    let sel: Vec<u32> = m.selection.iter().filter_map(|&i| part(i)).collect();
    match sel[..] {
        // A link may be listed on one of the two only (a rigid group's): look from both.
        [a, b] => match (target_for(c, m.model.mech.as_deref(), a, b), target_for(c, m.model.mech.as_deref(), b, a)) {
            (Target::New(_), Target::New(_)) => {
                let (p, q) = (a, b);
                if let Some((prop, basis, why)) = connect_to::propose(c, p, q) {
                    let what = suggestion(prop).to_lowercase();
                    let ov = with_proposal(&c.overrides, p, q, prop);
                    let target = match prop {
                        Proposal::Mesh(a, b) => Target::Mesh(a, b),
                        _ => Target::Joint(q),
                    };
                    let apart = if basis == Basis::Apart { " They don't touch, so this is a link set by hand." } else { "" };
                    let note = made_note(&what, &name(p), &name(q));
                    let focus = c.inst_of[p as usize] as usize;
                    out.push(BarItem::primary(format!("Link: {what}"), format!("The suggested link, because {why}.{apart}"), move |act| {
                        act.connections_set = Some(ov);
                        act.links_set = Some(Some(Mode { focus: Some(focus), ..Default::default() }));
                        act.links_menu = Some(Some(Menu { target, at: egui::Pos2::ZERO }));
                        act.connection_note = Some(note);
                    }));
                }
                // Choose…: rigid (the two bodies become one) at once, or the pane's other kinds.
                let rigid = with_joint(&c.overrides, p, q, Some(kb_connect::ForcedJoint::Rigid));
                let note = made_note("a rigid link", &name(p), &name(q));
                let focus = c.inst_of[p as usize] as usize;
                let choices = vec![
                    BarItem::new("Rigid: one body", "They move as one: the two bodies become one body", move |act| {
                        act.connections_set = Some(rigid);
                        act.links_set = Some(Some(Mode { focus: Some(focus), ..Default::default() }));
                        act.links_menu = Some(Some(Menu { target: Target::Joint(q), at: egui::Pos2::ZERO }));
                        act.connection_note = Some(note);
                    }),
                    BarItem::new("Other kinds…", "Turns, slides, a gear mesh or a ratio: in the Selection pane", move |act| {
                        act.links_set = Some(Some(Mode { focus: Some(focus), ..Default::default() }));
                        act.links_menu = Some(Some(Menu { target: Target::New(q), at: egui::Pos2::ZERO }));
                        act.show_pane = Some(crate::dock::Pane::Selection);
                    }),
                ];
                out.push(BarItem::menu("Choose…", "Other kinds of link", choices));
            }
            (from_a, from_b) => {
                let (p, q, target) = if matches!(from_a, Target::New(_)) { (b, a, from_b) } else { (a, b, from_a) };
                let focus = c.inst_of[p as usize] as usize;
                out.push(BarItem::new(
                    "Show their link",
                    format!("{} and {} are linked: its details in the Selection pane", name(p), name(q)),
                    move |act| {
                        act.links_set = Some(Some(Mode { focus: Some(focus), ..Default::default() }));
                        act.links_menu = Some(Some(Menu { target, at: egui::Pos2::ZERO }));
                        act.show_pane = Some(crate::dock::Pane::Selection);
                    },
                ));
            }
        },
        [p] if !mode.body => {
            let focus = c.inst_of[p as usize] as usize;
            out.push(BarItem::new("Show body", "Every part of its body and why each is there", move |act| {
                act.links_set = Some(Some(Mode { focus: Some(focus), body: true, ..Default::default() }));
            }));
        }
        _ => {}
    }
    out
}

/// The note after making a link.
fn made_note(what: &str, p: &str, q: &str) -> String {
    format!("Made {what}: {p} and {q}. Ctrl+Z undoes it.")
}

/// After making a link: it is selected, with a note saying what was made. Nothing more is made
/// until two parts are picked again.
fn made(act: &mut UiActions, c: &ConnView, p: u32, target: Target, what: &str, name: &dyn Fn(u32) -> String) {
    let q = match target {
        Target::Joint(q) | Target::Ratio(q) => q,
        Target::Mesh(a, b) => {
            if a.0 == p {
                b.0
            } else {
                a.0
            }
        }
        _ => p,
    };
    act.links_set = Some(Some(Mode { focus: Some(c.inst_of[p as usize] as usize), ..Default::default() }));
    act.links_menu = Some(Some(Menu { target, at: egui::Pos2::ZERO }));
    act.connection_note = Some(made_note(what, &name(p), &name(q)));
}

/// The joint (or removed joint) between `p` and `q`: what it is, why, and the kinds to choose.
/// `panel`: in the Selection pane's fold, whose header has the title, the tick (connected or
/// not) and the limit beside it.
#[allow(clippy::too_many_arguments)]
pub(crate) fn joint_menu(
    ui: &mut egui::Ui,
    m: &ModelView,
    c: &ConnView,
    p: u32,
    q: u32,
    name: &dyn Fn(u32) -> String,
    act: &mut UiActions,
    panel: bool,
) {
    let ov = &c.overrides;
    let joint = c.graph.joints_of(p).find(|j| j.a == q || j.b == q);
    let removed = c.graph.removed.iter().find(|r| (r.0, r.1) == (p, q) || (r.0, r.1) == (q, p));
    let (now, inferred, edited) = match (joint, removed) {
        (Some(j), _) => {
            let inferred = match j.source {
                JointSource::Inferred => Some(j.kind),
                JointSource::Forced { inferred } => inferred,
            };
            (Some(j.kind), inferred, matches!(j.source, JointSource::Forced { .. }))
        }
        (None, Some(r)) => (None, r.2, true),
        (None, None) => (None, None, false),
    };
    let slot = joint_override(ov, p, q).and_then(|j| match j.kind {
        kb_connect::ForcedJoint::Slot(a) => Some(a.or(slot_of(&c.graph, p, q).map(|ch| ch.axis))),
        _ => None,
    });
    let kind = if slot.is_some() { Kind::Slot } else { Kind::of(now) };
    // The line shown and offered: the joint's, or the pin's.
    let now_axis = slot.flatten().or(axis_of(now));
    let (title, badge) = match kind {
        Kind::Rigid => ("Rigid with", Badge::Rigid),
        Kind::Turn => ("Turns on", Badge::Turn),
        Kind::Slide => ("Slides on", Badge::Slide),
        Kind::TurnSlide => ("Turns and slides on", Badge::TurnSlide),
        Kind::Slot => ("Pin in slot with", Badge::TurnSlide),
        Kind::None => ("Not connected to", Badge::Removed),
    };
    let dot = if badge == Badge::Removed { Dot::Ring(kind_colour(badge)) } else { Dot::Fill(kind_colour(badge)) };
    if !panel {
        kit::heading(ui, Some(dot), &format!("{title} {}", name(q)));
    }
    match (joint, removed) {
        _ if slot.is_some() => kit::text(
            ui,
            "Set by hand. The pin rides in the slot: it slides along it and turns in it, as far as the slot's ends. Both parts must be held by other joints too.",
            WHY,
        ),
        (Some(j), _) => kit::text(ui, why_joint(c, j), WHY),
        (None, Some(_)) => kit::text(ui, format!("Set by hand. The app found: {}.", Kind::of(inferred).label().to_lowercase()), WHY),
        (None, None) => kit::text(ui, "No joint between them.", WHY),
    };
    if !panel {
        ui.separator();
    }
    let partner = c.inst_of[q as usize] as usize;
    ui.spacing_mut().item_spacing.y = 1.0;
    for k in Kind::ALL {
        let resp = kit::option(ui, k == kind, k.label(), kind_meaning(k));
        if resp.hovered() {
            act.connection_hover = Some(Hover { axis: now_axis, partner });
        }
        if resp.clicked() && k != kind {
            // Back to what was found: drop the edit. Otherwise the axis it has, else the first
            // line both parts share.
            let set = if k == Kind::of(inferred) {
                None
            } else if k.has_axis() && axis_of(inferred).is_none() {
                Some(k.forced(now_axis.or_else(|| candidate_axes(m, p, q, name).first().map(|(_, l)| *l))))
            } else {
                Some(k.forced(None))
            };
            act.connections_set = Some(with_joint(ov, p, q, set));
        }
    }
    ui.spacing_mut().item_spacing.y = theme::space::L;
    // The line, when the kind turns or slides and nothing found gives it (or one was chosen).
    let explicit = joint_override(ov, p, q).and_then(|j| match j.kind {
        kb_connect::ForcedJoint::Turn(a)
        | kb_connect::ForcedJoint::Slide(a)
        | kb_connect::ForcedJoint::TurnSlide(a)
        | kb_connect::ForcedJoint::Slot(a) => a,
        _ => None,
    });
    if kind.has_axis() && (axis_of(inferred).is_none() || explicit.is_some()) {
        let options = candidate_axes(m, p, q, name);
        let current = now_axis;
        let label = options.iter().find(|(_, l)| current.is_some_and(|c| c.same_as(l, 0.5))).map_or("chosen line", |(s, _)| s.as_str());
        ui.horizontal(|ui| {
            ui.add_sized([76.0, 18.0], egui::Label::new(egui::RichText::new("About").size(theme::size::LABEL).color(theme::P.text_weak)));
            egui::ComboBox::from_id_salt(("link_axis", p, q)).width(ui.available_width().min(230.0)).selected_text(label).show_ui(
                ui,
                |ui| {
                    for (s, l) in &options {
                        let resp = ui.selectable_label(current.is_some_and(|c| c.same_as(l, 0.5)), s);
                        if resp.hovered() {
                            act.connection_hover = Some(Hover { axis: Some(*l), partner });
                        }
                        if resp.clicked() {
                            act.connections_set = Some(with_joint(ov, p, q, Some(kind.forced(Some(*l)))));
                        }
                    }
                },
            );
        });
    }
    if now.is_some_and(|k| !matches!(k, JointKind::Rigid)) {
        if !panel {
            ui.separator();
            crate::limits_ui::joint_limit(ui, m, p, q, act);
        }
        crate::limits_ui::joint_play(ui, m, p, q, act);
    }
    ui.horizontal(|ui| {
        if edited
            && ui
                .add(Btn::secondary("Reset to found").small())
                .on_hover_text(format!("Back to what the app found: {}", Kind::of(inferred).label().to_lowercase()))
                .clicked()
        {
            act.connections_set = Some(with_joint(ov, p, q, None));
        }
        if !panel && now.is_some() && ui.add(Btn::danger("Remove").small()).on_hover_text("Not connected: they move apart freely").clicked()
        {
            act.connections_set = Some(with_joint(ov, p, q, Some(kb_connect::ForcedJoint::None)));
        }
    });
}

/// A gear mesh, on or turned off: its kind, ratio, tooth phase, and on/off.
/// `panel`: in the Selection pane's fold, whose header has the title and the tick (on or off).
#[allow(clippy::too_many_arguments)]
pub(crate) fn mesh_menu(
    ui: &mut egui::Ui,
    c: &ConnView,
    p: u32,
    a: (u32, u32),
    b: (u32, u32),
    name: &dyn Fn(u32) -> String,
    act: &mut UiActions,
    panel: bool,
) {
    let ov = &c.overrides;
    let q = if a.0 == p { b.0 } else { a.0 };
    let same = |x: (u32, u32), y: (u32, u32)| (x, y) == (a, b) || (x, y) == (b, a);
    let found = c.graph.meshes.iter().find(|m| same(m.a, m.b));
    match found {
        Some(mesh) => {
            if !panel {
                kit::heading(ui, Some(Dot::Fill(kind_colour(Badge::Gear))), &format!("Meshes with {}", name(q)));
            }
            let ratio = if mesh.a.0 == p { mesh.ratio } else { 1.0 / mesh.ratio };
            let words = mesh_words(c, mesh.kind, mesh.a, mesh.b);
            let ratio_text =
                if ratio.abs() >= 1.0 { format!("{} : 1", short(ratio.abs())) } else { format!("1 : {}", short(1.0 / ratio.abs())) };
            kit::props(
                ui,
                ("mesh", p, q),
                vec![
                    (if mesh.forced { "Set by hand" } else { "Found" }, kit::Val::Text(capitalised(&words))),
                    ("Ratio", kit::Val::Mono(ratio_text)),
                    ("Speed", kit::Val::Text(format!("{}× this one", short(ratio.abs())))),
                    ("Direction", kit::Val::Text(if ratio < 0.0 { "The other way round" } else { "The same way round" }.into())),
                ],
            );
            // Tooth on tooth: the turns that interleave the teeth, when a gear can turn.
            let turns = if mesh.phase_error.is_some_and(|e| e > 0.25) {
                let turns = kb_connect::mesh_turns(&c.graph, &kb_connect::world_gears(&c.parts), mesh.a, mesh.b);
                let text = if turns.is_empty() {
                    "Tooth on tooth: turn one gear half a tooth so the teeth interleave."
                } else {
                    "Tooth on tooth: the teeth don't interleave."
                };
                kit::note(ui, Tone::Warn, text, None);
                turns
            } else {
                Vec::new()
            };
            ui.horizontal(|ui| {
                if !turns.is_empty() {
                    let what = match &turns[..] {
                        [(g, _, a)] => format!("Turns {} by {:.1}° on its axle so the teeth interleave", name(*g), a.to_degrees().abs()),
                        t => format!(
                            "Turns {} gears on their axles, each less than a tooth, so the teeth interleave along the train",
                            t.len()
                        ),
                    };
                    if ui.add(Btn::primary("Turn to mesh").small()).on_hover_text(what).clicked() {
                        let about = |l: kb_connect::Line3, a: f64| {
                            glam::DAffine3::from_translation(l.point)
                                * glam::DAffine3::from_axis_angle(l.dir, a)
                                * glam::DAffine3::from_translation(-l.point)
                        };
                        act.mesh_turns =
                            Some(turns.iter().filter_map(|&(g, l, a)| Some((*c.inst_of.get(g as usize)? as usize, about(l, a)))).collect());
                    }
                }
                if !panel && ui.add(Btn::secondary("Turn off").small()).on_hover_text("The gears no longer drive each other").clicked() {
                    let mut out = ov.clone();
                    out.meshes.retain(|o| !same(o.a, o.b));
                    // A mesh added by hand goes with its edit; one that was found is turned off.
                    if !mesh.forced {
                        out.meshes.push(MeshOverride { a: mesh.a, b: mesh.b, on: false });
                    }
                    act.connections_set = Some(out);
                }
            });
        }
        None => {
            if !panel {
                kit::heading(ui, Some(Dot::Ring(kind_colour(Badge::Removed))), &format!("Gear mesh with {}: off", name(q)));
            }
            kit::text(ui, "Turned off by hand: the gears don't drive each other.", WHY);
            if !panel && ui.add(Btn::secondary("Turn back on").small()).clicked() {
                let mut out = ov.clone();
                out.meshes.retain(|o| !same(o.a, o.b));
                act.connections_set = Some(out);
            }
        }
    }
}

/// A cam (`cam`: a part of the cam, a part of its follower): how far it lifts, and on or off.
pub(crate) fn cam_menu(ui: &mut egui::Ui, m: &ModelView, c: &ConnView, cam: (u32, u32), name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (a, b) = cam;
    let off = c.overrides.cams_off.contains(&cam);
    let found = m.model.mech.as_deref().and_then(|mech| mech.cams.iter().find(|k| k.parts == cam).map(|k| (mech, k)));
    if off {
        kit::heading(ui, Some(Dot::Ring(kind_colour(Badge::Removed))), &format!("Cam: {} on {}: off", name(a), name(b)));
        kit::text(ui, "Switched off by hand: the parts pass through each other, and a collision check warns where they meet.", WHY);
    } else {
        kit::heading(ui, Some(Dot::Fill(kind_colour(Badge::Cam))), &format!("Cam: {} lifts {}", name(a), name(b)));
        if let Some((mech, k)) = found
            && let Some((lo, hi)) = k.reach()
        {
            let how = if mech.bodies[k.follower as usize].axis.is_some() {
                format!("turns it through up to {:.0}°", (hi - lo).to_degrees())
            } else {
                format!("slides it through up to {:.1} LDU", hi - lo)
            };
            kit::text(
                ui,
                format!(
                    "Measured from the parts' shapes: as it turns it {how}. It only pushes: the arm rests on it by its \
                     weight or a spring, and falls back as the lobe passes."
                ),
                WHY,
            );
        }
    }
    if off {
        if ui.add(Btn::secondary("Turn back on").small()).clicked() {
            act.connections_set = Some(connect_to::with_cam(&c.overrides, cam, true));
        }
    } else if ui
        .add(Btn::secondary("Turn off").small())
        .on_hover_text("The turning part no longer pushes the other. It stays off when cams are looked for again.")
        .clicked()
    {
        act.connections_set = Some(connect_to::with_cam(&c.overrides, cam, false));
    }
}

/// A fixed ratio set by hand: its value, and Remove.
pub(crate) fn ratio_menu(ui: &mut egui::Ui, c: &ConnView, p: u32, q: u32, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let pair = |a: u32, b: u32| (a, b) == (p, q) || (a, b) == (q, p);
    let Some(r) = c.overrides.ratios.iter().find(|r| pair(r.a, r.b)) else { return };
    kit::heading(ui, Some(Dot::Fill(kind_colour(Badge::Ratio))), &format!("Fixed ratio with {}", name(q)));
    let ratio = if r.a == p { r.ratio } else { 1.0 / r.ratio };
    kit::text(ui, format!("Set by hand: it turns {}× as fast as this one, like a belt or a rubber band.", short(ratio.abs())), WHY);
    if ui.add(Btn::danger("Remove").small()).clicked() {
        let mut out = c.overrides.clone();
        out.ratios.retain(|r| !pair(r.a, r.b));
        act.connections_set = Some(out);
    }
}

/// The parts rigid with `p`, each with a way to change its link.
pub(crate) fn rigid_menu(ui: &mut egui::Ui, c: &ConnView, p: u32, at: egui::Pos2, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let rigid: Vec<u32> = links(c, p).into_iter().find(|l| l.target == Target::Rigid).map(|l| l.partners).unwrap_or_default();
    kit::heading(
        ui,
        Some(Dot::Fill(kind_colour(Badge::Rigid))),
        &format!("Rigid with {} part{} directly", rigid.len(), if rigid.len() == 1 { "" } else { "s" }),
    );
    kit::text(ui, "They move as one with this part. Change one to let it move.", WHY);
    let inst = c.inst_of[p as usize] as usize;
    let size = crate::body_ui::instances(c, p).len();
    ui.horizontal_wrapped(|ui| {
        ui.label(egui::RichText::new(format!("The whole body is {size} parts.")).size(theme::size::LABEL).color(theme::P.text_weak));
        if ui.add(Btn::ghost("Show body").small()).help("show-body").clicked() {
            act.links_set = Some(Some(Mode { focus: Some(inst), body: true, ..Default::default() }));
        }
    });
    if ui
        .add(Btn::secondary("Slides along…").small())
        .on_hover_text("Pick the parts it slides along; it stops where it would hit another part")
        .clicked()
    {
        act.links_set = Some(Some(slide_along(inst, rigid.clone())));
    }
    egui::ScrollArea::vertical().max_height(260.0).show(ui, |ui| {
        for q in rigid {
            ui.horizontal(|ui| {
                let resp = ui.label(name(q));
                if resp.hovered() {
                    act.connection_hover = Some(Hover { axis: None, partner: c.inst_of[q as usize] as usize });
                }
                if ui.add(Btn::ghost("Change…").small()).clicked() {
                    act.links_menu = Some(Some(Menu { target: Target::Joint(q), at }));
                }
            });
        }
    });
}

/// The link the app suggests, as the new-link popup names it.
fn suggestion(prop: Proposal) -> String {
    match prop {
        Proposal::Joint(k) => Kind::of(k.joint_kind(None).ok().flatten()).label().to_string(),
        Proposal::Remove => "Back to what was found".to_string(),
        Proposal::Mesh(..) => "Gears mesh".to_string(),
        Proposal::SlideOn(_) => "Slides along it".to_string(),
    }
}

/// A part not linked to `p` yet: the app's suggestion first, then every kind.
pub(crate) fn new_menu(ui: &mut egui::Ui, m: &ModelView, c: &ConnView, p: u32, q: u32, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let ov = &c.overrides;
    kit::hint(ui, None, &format!("{} and {}", name(p), name(q)));
    let Some((prop, basis, why)) = connect_to::propose(c, p, q) else {
        kit::text(ui, "They are pieces of one assembly: a link can't name them apart.", WHY);
        return;
    };
    if basis == Basis::Apart {
        kit::note(ui, Tone::Warn, "They don't touch: a link here is one you set by hand.", None);
    }
    let suggested = format!("Suggested: {}", suggestion(prop).to_lowercase());
    if ui.add(Btn::primary(&suggested).small()).on_hover_text(&why).clicked() {
        act.connections_set = Some(with_proposal(ov, p, q, prop));
        let target = match prop {
            Proposal::Mesh(a, b) => Target::Mesh(a, b),
            _ => Target::Joint(q),
        };
        made(act, c, p, target, &suggestion(prop).to_lowercase(), name);
    }
    kit::hint(ui, None, &format!("Because {why}."));
    ui.label(egui::RichText::new("Or choose").size(theme::size::LABEL).color(theme::P.text_weak));
    let axes = candidate_axes(m, p, q, name);
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing = egui::vec2(4.0, 4.0);
        for k in [Kind::Rigid, Kind::Turn, Kind::Slide, Kind::TurnSlide] {
            let resp = ui.add(Btn::secondary(k.label()).small()).on_hover_text(kind_meaning(k));
            if resp.clicked() {
                let axis = if k.has_axis() { axes.first().map(|(_, l)| *l) } else { None };
                act.connections_set = Some(with_joint(ov, p, q, Some(k.forced(axis))));
                made(act, c, p, Target::Joint(q), &format!("a {} link", k.label().to_lowercase()), name);
            }
        }
        if ui
            .add(Btn::secondary("Slides along…").small())
            .on_hover_text("It slides along this part and any others you pick, and stops where it would hit another part")
            .clicked()
        {
            act.links_set = Some(Some(slide_along(c.inst_of[p as usize] as usize, vec![q])));
        }
        // Two gears: mesh them, or couple them at a fixed ratio (a belt the app doesn't see).
        if let (Some(fa), Some(fb)) = (first_gear(c, p), first_gear(c, q)) {
            if ui.add(Btn::secondary("Gears mesh").small()).on_hover_text("They drive each other at the ratio of their teeth").clicked() {
                act.connections_set = Some(with_proposal(ov, p, q, Proposal::Mesh((p, fa), (q, fb))));
                made(act, c, p, Target::Mesh((p, fa), (q, fb)), "a gear mesh", name);
            }
            if let (Some((la, ta)), Some((lb, tb))) = (gear(c, (p, fa)), gear(c, (q, fb)))
                && ui
                    .add(Btn::secondary("Fixed ratio").small())
                    .on_hover_text("They turn at the ratio of their teeth, opposite ways, without touching")
                    .clicked()
            {
                let mut out = ov.clone();
                out.ratios.retain(|r| !((r.a, r.b) == (p, q) || (r.a, r.b) == (q, p)));
                out.ratios.push(RatioOverride { a: p, b: q, a_axis: la, b_axis: lb, ratio: -f64::from(ta) / f64::from(tb) });
                act.connections_set = Some(out);
                made(act, c, p, Target::Ratio(q), "a fixed ratio", name);
            }
        }
        // Two round parts on parallel axles (wheels, disks, pulleys): one drives the other by
        // rubbing, at the inverse ratio of their radii.
        if let (Some((la, ra, _)), Some((lb, rb, _))) =
            (kb_connect::round_part(&c.parts[p as usize]), kb_connect::round_part(&c.parts[q as usize]))
            && la.dir.dot(lb.dir).abs() > 0.9994
        {
            let r = ra / rb;
            if ui
                .add(Btn::secondary("Driven by friction").small())
                .on_hover_text(format!(
                    "They turn opposite ways, {} at {}× the speed of this one, as if their rims touched",
                    name(q),
                    short(r)
                ))
                .clicked()
            {
                let mut out = ov.clone();
                out.ratios.retain(|x| !((x.a, x.b) == (p, q) || (x.a, x.b) == (q, p)));
                out.ratios.push(RatioOverride { a: p, b: q, a_axis: la, b_axis: lb, ratio: -r * la.dir.dot(lb.dir).signum() });
                act.connections_set = Some(out);
                made(act, c, p, Target::Ratio(q), "a friction drive", name);
            }
        }
    });
}

/// Grey-ish body text for what a link is and why.
const WHY: egui::Color32 = egui::Color32::from_rgb(0xd3, 0xd3, 0xcd);

fn capitalised(s: &str) -> String {
    let mut c = s.chars();
    c.next().map_or_else(String::new, |f| f.to_uppercase().chain(c).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DAffine3;
    use kb_connect::{ForcedJoint, JointOverride, Overrides, PartInst};
    use kb_partdata::{GearKind, ResolvedPart};
    use std::sync::Arc;

    fn gear(teeth: u32, at: DVec3) -> PartInst {
        let g = FeatureR::Gear {
            id: "gear".into(),
            teeth,
            kind: GearKind::Spur,
            center: DVec3::ZERO,
            axis: DVec3::Z,
            pitch_radius: 1.25 * f64::from(teeth),
            face_width: 9.5,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        };
        PartInst {
            xform: DAffine3::from_translation(at),
            data: Arc::new(ResolvedPart {
                conns: vec![],
                features: vec![g],
                dropped: 0,
                takes_studs: None,
                link: None,
                under: Default::default(),
            }),
            bounds: None,
        }
    }

    /// An 8T and a 24T in mesh, a part far off, and the overrides applied.
    fn view(ov: Overrides) -> ConnView {
        let parts = vec![gear(8, DVec3::ZERO), gear(24, DVec3::new(40.0, 0.0, 0.0)), gear(8, DVec3::new(0.0, 500.0, 0.0))];
        let (graph, _) = kb_connect::build_with(&parts, &[], &ov);
        ConnView {
            graph,
            part_of: (0..3).map(Some).collect(),
            inst_of: (0..3).collect(),
            line_of: (0..3).map(|i| (0, 0, i)).collect(),
            parts,
            coverage: (3, 3),
            overrides: ov,
            override_warnings: vec![],
            fitted: vec![],
            masses: vec![],
            bands: vec![],
            air: Default::default(),
            auto_connected: Vec::new(),
            flex_spins: Vec::new(),
        }
    }

    #[test]
    fn a_part_has_a_badge_per_link_and_one_for_its_rigid_group() {
        let c = view(Overrides::default());
        let l = links(&c, 0);
        assert_eq!(l.len(), 1);
        assert_eq!((l[0].target, l[0].badge, l[0].edited), (Target::Mesh((0, 0), (1, 0)), Badge::Gear, false));
        assert_eq!(target_for(&c, None, 0, 1), Target::Mesh((0, 0), (1, 0)));
        assert_eq!(target_for(&c, None, 0, 2), Target::New(2), "not linked: the new-link popup");
        assert_eq!(partner_instances(&c, None, 0), vec![1]);

        // Fixed to the far part by hand, the mesh turned off: a rigid group and a removed badge.
        let ov = Overrides {
            joints: vec![JointOverride { a: 0, b: 2, kind: ForcedJoint::Rigid }],
            meshes: vec![MeshOverride { a: (0, 0), b: (1, 0), on: false }],
            ..Default::default()
        };
        let c = view(ov);
        let l = links(&c, 0);
        assert_eq!(l.len(), 2, "{l:?}");
        assert_eq!((l[0].target, l[0].badge, l[0].edited, l[0].partners.clone()), (Target::Rigid, Badge::Rigid, true, vec![2]));
        assert_eq!((l[1].target, l[1].badge), (Target::Mesh((0, 0), (1, 0)), Badge::Removed));
        assert_eq!(target_for(&c, None, 0, 2), Target::Rigid);
    }

    #[test]
    fn a_body_is_every_part_rigid_together() {
        let ov = Overrides { joints: vec![JointOverride { a: 0, b: 2, kind: ForcedJoint::Rigid }], ..Default::default() };
        let c = view(ov);
        assert_eq!(crate::body_ui::instances(&c, 2), vec![0, 2]);
        assert_eq!(crate::body_ui::instances(&c, 1), vec![1]);
    }

    #[test]
    fn the_bodies_view_greys_the_real_frame() {
        let ov = Overrides { joints: vec![JointOverride { a: 0, b: 2, kind: ForcedJoint::Rigid }], ..Default::default() };
        let c = view(ov);
        // The frame isn't the largest body here.
        let grey = c.cluster_colours(3, Some(c.graph.cluster_of[1]))[1];
        assert_eq!(grey, c.cluster_colours(3, Some(c.graph.cluster_of[0]))[0], "the frame's grey, whichever body it is");
    }

    #[test]
    fn kinds_each_have_a_meaning() {
        for k in Kind::ALL {
            assert!(kind_meaning(k).ends_with('.'), "{k:?}");
        }
    }
}

//! Show body, in Edit connections: the whole body of the focused part stays in colour, the links
//! that hold it are drawn as a tree from its root part, and the Connections section says link by
//! link why the part is there and how the body reaches the frame.

use crate::UiActions;
use crate::joint_ui::{Hover, Kind, axis_of};
use crate::links::{Menu, Target, centre, why_joint};
use crate::theme;
use glam::DVec3;
use kb_connect::{BodyLink, BodyTree, Hold, JointKind, JointSource};
use kb_mech::Mechanism;
use kb_sim::conn_view::ConnView;

/// The scene instances of graph part `p`'s body.
pub fn instances(c: &ConnView, p: u32) -> Vec<usize> {
    c.graph.clusters[c.graph.cluster_of[p as usize] as usize].parts.iter().map(|&q| c.inst_of[q as usize] as usize).collect()
}

/// The view's banner.
pub fn headline(c: &ConnView, mech: Option<&Mechanism>, p: u32, name: &dyn Fn(u32) -> String) -> String {
    let body = c.graph.cluster_of[p as usize];
    let n = c.graph.clusters[body as usize].parts.len();
    if mech.is_some_and(|m| m.ground == body) {
        format!("The frame: {n} part{}. Click a part to trace it", if n == 1 { "" } else { "s" })
    } else if n == 1 {
        format!("{} is a body of its own. Click a part to see its body", name(p))
    } else {
        format!("A body of {n} parts. Click a part to trace it")
    }
}

/// The tip beside the pointer over part `q`.
pub fn tip(c: &ConnView, tree: &BodyTree, p: u32, q: u32, name: &dyn Fn(u32) -> String) -> String {
    if c.graph.cluster_of[p as usize] != c.graph.cluster_of[q as usize] {
        return format!("{}: another body. Click to see it", name(q));
    }
    let n = tree.path(q).len();
    format!("{}: {n} link{} from the root. Click to trace it", name(q), if n == 1 { "" } else { "s" })
}

fn edited(c: &ConnView, l: &BodyLink) -> bool {
    match l.hold {
        Hold::Joint(j) => matches!(c.graph.joints[j as usize].source, JointSource::Forced { .. }),
        Hold::Frame => true,
        Hold::Locked { .. } => false,
    }
}

/// A link's colour: green as found, orange set by hand, the accent for a lock.
fn colour(c: &ConnView, l: &BodyLink) -> egui::Color32 {
    match l.hold {
        Hold::Locked { .. } => theme::P.accent,
        _ if edited(c, l) => theme::P.warn,
        _ => theme::P.ok,
    }
}

/// The tree over the view, the routes of the focused part and of `hovered` drawn stronger, and a
/// ring on the root.
pub fn draw(
    painter: &egui::Painter,
    c: &ConnView,
    tree: &BodyTree,
    p: u32,
    hovered: Option<u32>,
    to_screen: &dyn Fn(DVec3) -> Option<egui::Pos2>,
) {
    let line = |l: &BodyLink, width: f32, strength: f32| {
        let (Some(a), Some(b)) = (to_screen(centre(c, l.a)), to_screen(centre(c, l.b))) else { return };
        let stroke = egui::Stroke::new(width, colour(c, l).gamma_multiply(strength));
        if matches!(l.hold, Hold::Locked { .. }) {
            painter.extend(egui::Shape::dashed_line(&[a, b], stroke, 7.0, 5.0));
        } else {
            painter.line_segment([a, b], stroke);
        }
    };
    for l in &tree.links {
        line(l, 1.0, 0.6);
    }
    for l in hovered.iter().flat_map(|&q| tree.path(q)) {
        line(l, 2.5, 1.0);
    }
    for l in tree.path(p) {
        line(l, 3.5, 1.0);
    }
    if let Some(at) = to_screen(centre(c, tree.root)) {
        painter.circle_stroke(at, 8.0, egui::Stroke::new(2.5, theme::P.ok));
        painter.circle_filled(at, 3.0, theme::P.ok);
    }
}

/// Why part `p` is in its body, link by link to the root, and how the body reaches the frame.
pub fn section(ui: &mut egui::Ui, c: &ConnView, mech: Option<&Mechanism>, p: u32, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let tree = c.graph.body_tree(p);
    if tree.root == p {
        ui.weak(if tree.links.is_empty() { "No other part is in this body." } else { "This part is the body's root (the ring)." });
    } else {
        ui.strong(format!("Why it is rigid with {}", name(tree.root)));
    }
    // Often the same part twice over (two beams), so the two ends by what they are here.
    let root = tree.root;
    let call = |q: u32| match q {
        q if q == p => "This part".to_string(),
        q if q == root => "the root".to_string(),
        q => name(q),
    };
    for l in tree.path(p) {
        step(ui, c, &tree, l, &call, act);
    }
    if let Some(mech) = mech {
        ui.add_space(4.0);
        reach(ui, c, mech, p, name);
    }
}

/// A row with a way to change the joint between `a` and `b`, which also marks the joint when hovered.
fn joint_row(ui: &mut egui::Ui, c: &ConnView, text: String, a: u32, b: u32, act: &mut UiActions) {
    let row = ui.horizontal_wrapped(|ui| {
        ui.label(text);
        let change = ui.small_button("Change…").on_hover_text("This link's kinds, Reset and Remove");
        if change.clicked() {
            act.links_menu = Some(Some(Menu { target: Target::Pair(a, b), at: change.rect.left_top() }));
        }
    });
    if row.response.hovered() {
        let joint = c.graph.joints_of(a).find(|j| j.a == b || j.b == b);
        act.connection_hover = Some(Hover { axis: joint.and_then(|j| axis_of(Some(j.kind))), partner: c.inst_of[b as usize] as usize });
    }
}

fn step(ui: &mut egui::Ui, c: &ConnView, tree: &BodyTree, l: &BodyLink, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    match &l.hold {
        Hold::Joint(j) => {
            joint_row(ui, c, format!("{} is rigid with {}", name(l.a), name(l.b)), l.a, l.b, act);
            ui.weak(why_joint(c, &c.graph.joints[*j as usize]));
            if tree.held_elsewhere(l) {
                ui.weak("Other links hold these two as well: this one alone won't free them.");
            }
        }
        Hold::Locked { joints } => {
            ui.colored_label(theme::P.accent, format!("{} is locked to {}", name(l.a), name(l.b)));
            ui.weak("Nothing rigid joins them, but they are held on more than one line, so they can't move. To free them, change these until one line is left:");
            for &j in joints {
                let j = &c.graph.joints[j as usize];
                joint_row(ui, c, format!("{} {} {}", name(j.a), moves_on(j.kind), name(j.b)), j.a, j.b, act);
            }
        }
        Hold::Frame => {
            ui.label(format!("{} and {} are both named as the frame", name(l.a), name(l.b)));
        }
    }
}

/// A joint's verb: "turns on", "is rigid with".
fn moves_on(kind: JointKind) -> &'static str {
    match Kind::of(Some(kind)) {
        Kind::Turn => "turns on",
        Kind::Slide => "slides on",
        Kind::TurnSlide => "turns and slides on",
        Kind::Slot => "rides in a slot of",
        Kind::Rigid | Kind::None => "is rigid with",
    }
}

/// How `p`'s body hangs from the frame: each joint up the tree, then what is at the top.
fn reach(ui: &mut egui::Ui, c: &ConnView, mech: &Mechanism, p: u32, name: &dyn Fn(u32) -> String) {
    let start = c.graph.cluster_of[p as usize];
    if start == mech.ground {
        ui.weak("This body is the frame: it stands still.");
        return;
    }
    ui.strong("How it reaches the frame");
    let mut at = start;
    while let Some(up) = mech.bodies[at as usize].parent {
        let cluster = |q: u32| c.graph.cluster_of[q as usize];
        let between = c.graph.joints.iter().find(|j| (cluster(j.a), cluster(j.b)) == (at, up) || (cluster(j.a), cluster(j.b)) == (up, at));
        ui.label(match between {
            Some(j) => {
                let (mine, other) = if cluster(j.a) == at { (j.a, j.b) } else { (j.b, j.a) };
                format!("{} {} {}", name(mine), moves_on(j.kind), name(other))
            }
            None => "Turns with the gear it meshes with".to_string(),
        });
        at = up;
    }
    ui.weak(if at == mech.ground {
        "Then the frame."
    } else if mech.bodies[at as usize].grounded {
        "No joint reaches the frame: this assembly stands still on its own."
    } else {
        "Nothing joins it to the frame: it is loose."
    });
}

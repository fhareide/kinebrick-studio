//! Pneumatics in the view and the Physics tab (Mechanics pane) (plan `mechanism-coverage.md` phase 7): each
//! cylinder's, pump's and tank's pressure by it (like a motor's rpm), the tubes tinted from blue
//! (open air) to red (full pressure), and the pane's list of what holds air.

use crate::theme;
use crate::view::ModelView;
use kb_mech::air::{AirNet, Node};
use kb_render::OrbitCamera;

/// The pressure a tube shows fully red (bar, gauge): a hand pump's most.
const FULL: f64 = 2.0;

/// A tube's tint at `bar` (gauge): blue at the open air, red at [`FULL`].
pub fn tint(bar: f64) -> ([u8; 4], [u8; 4]) {
    let t = (bar / FULL).clamp(0.0, 1.0) as f32;
    let mix = |a: f32, b: f32| (a + (b - a) * t) as u8;
    let c = [mix(60.0, 235.0), mix(130.0, 60.0), mix(240.0, 40.0), 255];
    (c, [c[0] / 3, c[1] / 3, c[2] / 3, 255])
}

/// Each tube's member instance and its tint now (empty with no air).
pub fn tube_tints(m: &ModelView) -> Vec<(usize, u32, u32)> {
    let Some(net) = m.model.mech.as_deref().and_then(|x| x.air.as_ref()) else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    net.nodes
        .iter()
        .filter(|n| !n.key.is_empty())
        .filter_map(|n| {
            let inst = scene.instances.iter().position(|i| match i.mesh {
                kb_mesh::MeshKey::Doc { doc, file } => {
                    scene.docs[doc as usize].files[file as usize].name.as_ref().is_some_and(|f| f.to_string().eq_ignore_ascii_case(&n.key))
                }
                _ => false,
            })?;
            let (c, e) = tint(n.pressure - 1.0);
            Some((inst, kb_sim::model::pack(c), kb_sim::model::pack(e)))
        })
        .collect()
}

/// What a node shows: the ones worth a label (not tubes, T-pieces or valves' insides).
fn shown(n: &Node) -> bool {
    n.key.is_empty() && !matches!(n.what.as_str(), "T-piece" | "valve" | "tube")
}

/// Pressure labels by cylinders, pumps and tanks.
pub fn labels(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera) {
    let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) else { return };
    let Some(net) = &mech.air else { return };
    let painter = ui.painter_at(rect);
    // One label per part: its chambers together.
    let mut by_part: std::collections::BTreeMap<u32, Vec<&Node>> = std::collections::BTreeMap::new();
    for n in net.nodes.iter().filter(|n| shown(n)) {
        by_part.entry(n.part).or_default().push(n);
    }
    for (part, nodes) in by_part {
        let Some(&inst) = conn.inst_of.get(part as usize) else { continue };
        let Some(p) = crate::gizmo::to_screen(camera, rect, m.model.instance_world(inst as usize).translation) else { continue };
        let text = nodes
            .iter()
            .map(|n| {
                let what = n.what.strip_prefix("cylinder ").map_or(n.what.clone(), |s| s.trim_matches(['(', ')']).to_string());
                format!("{what} {:.2} bar", n.pressure - 1.0)
            })
            .collect::<Vec<_>>()
            .join(" · ");
        let top = nodes.iter().map(|n| n.pressure - 1.0).fold(0.0, f64::max);
        let colour = if top >= FULL - 0.01 { theme::P.warn } else { theme::P.overlay_label };
        let galley = painter.layout_no_wrap(text, egui::FontId::proportional(12.0), colour);
        let r = egui::Rect::from_center_size(p - egui::vec2(0.0, 18.0), galley.size()).expand(3.0);
        painter.rect_filled(r, 3.0, theme::P.overlay_bg);
        painter.rect_stroke(r, 3.0, egui::Stroke::new(1.0, colour), egui::StrokeKind::Inside);
        painter.galley(r.min + egui::vec2(3.0, 3.0), galley, colour);
    }
}

/// The Physics tab's (Mechanics pane) rows: each thing holding air with its pressure, each valve's setting.
pub fn rows(net: &AirNet, mech: &kb_mech::Mechanism, name: &dyn Fn(u32) -> String) -> Vec<(String, Vec<u32>)> {
    let mut out: Vec<(String, Vec<u32>)> = net
        .nodes
        .iter()
        .filter(|n| shown(n))
        .map(|n| (format!("{} {}: {:.2} bar", n.what, name(n.part), n.pressure - 1.0), vec![n.part]))
        .collect();
    for (v, valve) in net.valves.iter().enumerate() {
        let how = match net.valve_position(mech, v) {
            1 => "inlet to a, b open",
            -1 => "inlet to b, a open",
            _ => "closed",
        };
        out.push((format!("Valve {}: {how}", name(valve.part)), vec![valve.part]));
    }
    let tubes = net.nodes.iter().filter(|n| !n.key.is_empty()).count();
    out.push((format!("{tubes} tube{}", if tubes == 1 { "" } else { "s" }), Vec::new()));
    out
}

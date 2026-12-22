//! A cable part dropped in from the parts list (plan `cable-parts.md`): the library draws PF
//! extension wires (60656, 58118), the 9V wire 75652 and the PF and Powered Up devices with a
//! coiled cable (`58120c01` …) in one fixed shape. Placed, such a part becomes a cable helper
//! (`CURVE`) of its family instead, in the same undo step: an extension wire `length=` its stock,
//! its plugs where the part drew them; a device the bare part (with an id) and its own wire on it.
//! The coil is undone: the far plug moves out along the way the wire ran, so the wire bows to its
//! length rather than coiling. A plug dropped onto a socket it fits goes on it.

use super::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::curve::{Curve, CurveEnd, CurveHelper, Hole, Size};
use kb_editor::helpers;
use kb_ldraw::{Library, Line, PartName};
use kb_partdata::flex::{CablePart, EndFit, PathFamily};
use kb_partdata::schema::PlugSystem;
use kb_render::Renderer;
use std::sync::Arc;

/// The far plug is laid this share of the wire's length from the first.
const SPREAD: f64 = 0.6;
/// Subfiles searched for plugs this deep (a coil's own subfile holds its plug).
const DEPTH: u32 = 3;

/// A plug part of a cable and its body's system: the PF plug (either bottom), the 9V plug, the
/// Powered Up plug.
fn plug_body(stem: &str) -> Option<PlugSystem> {
    match stem.to_ascii_lowercase().as_str() {
        "58124c01" | "58124c02" | "58124c03" => Some(PlugSystem::Pf),
        "6625c01" => Some(PlugSystem::NineV),
        "23816a" | "23816c01" => Some(PlugSystem::Pf2),
        _ => None,
    }
}

/// A plug part of a cable, the 9V plug's bottom half (2727ac01, at its seat) too.
pub(crate) fn is_plug(stem: &str) -> bool {
    plug_body(stem).is_some() || stem.eq_ignore_ascii_case("2727ac01")
}

/// The plugs `part` draws, in its frame, in file order: their part stem and pose. Coils (`u9…`
/// subfiles) are searched for theirs.
pub(crate) fn plugs_in(lib: &Library, part: &PartName) -> Vec<(String, DAffine3)> {
    fn go(lib: &Library, part: &PartName, x: DAffine3, depth: u32, out: &mut Vec<(String, DAffine3)>) {
        let Ok(doc) = lib.load(part) else { return };
        let Some(f) = doc.files.first() else { return };
        for e in &f.lines {
            let Line::Ref { xform, file, .. } = &e.line else { continue };
            let stem = file.stem().to_string();
            if plug_body(&stem).is_some() {
                out.push((stem, x * *xform));
            } else if depth < DEPTH && stem.to_ascii_lowercase().starts_with("u9") {
                go(lib, file, x * *xform, depth + 1, out);
            }
        }
    }
    let mut out = Vec::new();
    go(lib, part, DAffine3::IDENTITY, 0, &mut out);
    out
}

/// Where `part` places `device` (its frame): the reference to it, else where the part is.
fn device_in(lib: &Library, part: &PartName, device: &str) -> DAffine3 {
    lib.load(part)
        .ok()
        .and_then(|doc| {
            doc.files.first()?.lines.iter().find_map(|e| match &e.line {
                Line::Ref { xform, file, .. } if file.stem().eq_ignore_ascii_case(device) => Some(*xform),
                _ => None,
            })
        })
        .unwrap_or(DAffine3::IDENTITY)
}

/// A plug's free cable end: its wire's exit, the way it leaves and the plug's top.
fn plug_end(body: PlugSystem, pose: DAffine3) -> CurveEnd {
    let (exit, way) = crate::curve_ui::wire_exit(body);
    CurveEnd {
        on: None,
        at: pose.transform_point3(exit),
        axis: (pose.matrix3 * way).normalize_or_zero(),
        hole: Hole::Round,
        w: 1.0,
        up: Some(pose.matrix3.y_axis.normalize_or_zero()),
    }
}

/// The far end `far` moved, facing as it did, so its point is `SPREAD · length` from `near`'s
/// along the way it lay from it (level, when it lay level enough).
pub(crate) fn spread(near: &CurveEnd, far: &CurveEnd, length: f64) -> CurveEnd {
    let d = far.at - near.at;
    let level = d * DVec3::new(1.0, 0.0, 1.0);
    let way = if level.length() > 1.0 {
        level.normalize()
    } else if d.length() > 1e-6 {
        d.normalize()
    } else {
        near.axis
    };
    CurveEnd { at: near.at + way * (SPREAD * length), ..far.clone() }
}

/// A dropped cable part, laid out: the bare device to place first (its file and pose, model
/// space), and the curve (a device's end `on=` [`DEVICE`]).
#[derive(Debug, Clone)]
pub(crate) struct Laid {
    pub device: Option<(String, DAffine3)>,
    pub curve: Curve,
    pub family: PathFamily,
    /// What it became, for the message.
    pub what: String,
}

/// The device's id until it has one.
pub(crate) const DEVICE: &str = "D";

/// `part` placed at `x` as a cable of its family, or None when it is no cable part (or its
/// library part or data are missing).
pub(crate) fn lay(
    cat: &kb_partdata::flex::FlexCatalogue,
    store: &kb_partdata::PartDataStore,
    lib: &Library,
    part: &PartName,
    x: DAffine3,
) -> Option<Laid> {
    let (fam, what) = cat.cable_part(part)?;
    let path = fam.path.clone()?;
    let EndFit::Plug(body) = path.fit else { return None };
    let plugs = plugs_in(lib, part);
    match what {
        CablePart::Stock(s) => {
            // The plug the family starts with (a PF wire's 9V-bottom one) first.
            let start = path.start.first().map(|p| p.file.trim_end_matches(".dat").to_ascii_lowercase());
            let mut plugs = plugs;
            if let Some(k) = plugs.iter().position(|(n, _)| Some(n.to_ascii_lowercase()) == start) {
                plugs.swap(0, k);
            }
            let [(_, a), (_, b)] = <[(String, DAffine3); 2]>::try_from(plugs).ok()?;
            let near = plug_end(body, x * a);
            let far = spread(&near, &plug_end(body, x * b), s.length);
            let curve = Curve {
                family: fam.id.clone(),
                part: s.name.as_str().into(),
                colour: 0,
                size: Size::Length(s.length),
                file: "x".into(),
                ends: [near, far],
                guides: Vec::new(),
            };
            Some(Laid { device: None, curve, family: path, what: format!("cable {}", crate::curve_ui::stock_words(s)) })
        }
        CablePart::Coiled(c) => {
            let dev = PartName::new(&format!("{}.dat", c.device));
            let cable = store.get(&dev)?.features.iter().find_map(|f| match f {
                kb_partdata::schema::Feature::Electric(e) => e.cable.clone(),
                _ => None,
            })?;
            let v = |a: [f64; 3]| DVec3::from_array(a);
            let dev_x = x * device_in(lib, part, &c.device);
            let lead = CurveEnd {
                on: Some(DEVICE.into()),
                at: v(cable.at),
                axis: v(cable.dir).normalize_or_zero(),
                hole: Hole::Round,
                w: 1.0,
                up: Some(v(cable.up)),
            };
            let (_, plug) = plugs.into_iter().next()?;
            let exit = CurveEnd {
                on: None,
                at: dev_x.transform_point3(lead.at),
                axis: (dev_x.matrix3 * lead.axis).normalize_or_zero(),
                ..lead.clone()
            };
            let far = spread(&exit, &plug_end(body, x * plug), cable.length);
            let size = if cable.length > 0.0 { Size::Length(cable.length) } else { Size::Handle(kb_editor::curve::CUT_HANDLE) };
            let curve =
                Curve { family: fam.id.clone(), part: "".into(), colour: 0, size, file: "x".into(), ends: [lead, far], guides: Vec::new() };
            let what = format!("{} and its own wire ({:.0} LDU)", c.device, cable.length);
            Some(Laid { device: Some((format!("{}.dat", c.device), dev_x)), curve, family: path, what })
        }
    }
}

impl ModelView {
    /// Places cable part line `text` (a library part [`lay`] knows, in the main file) as its
    /// cable instead, one undo entry labelled `label`. None when it is no cable part (place it as
    /// it is); else what it became.
    pub(super) fn place_cable_part(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &Arc<kb_partdata::PartDataStore>,
        label: &str,
        text: &str,
    ) -> Option<Result<String, String>> {
        if self.within().is_some() {
            return None;
        }
        let Line::Ref { color, xform, file } = kb_ldraw::parse_line(text, 0, &mut Vec::new()) else { return None };
        let cat = self.model.flex.clone()?;
        let mut laid = lay(&cat, store, lib, &file, xform)?;
        // A plug dropped onto a socket it fits sits on it.
        let body = match laid.family.fit {
            EndFit::Plug(b) => b,
            _ => return None,
        };
        let mut seated = Vec::new();
        for k in 0..2 {
            let e = &laid.curve.ends[k];
            if e.on.is_some() {
                continue;
            }
            let EndFit::Plug(sits) = laid.family.fit_at(k) else { continue };
            if let Some((at, end)) = crate::curve_ui::socket_at(self, sits, body, false, e.at, e.axis)
                && let Some(line) = self.model.editor.doc().line_id(at)
            {
                seated.push((k, line, end));
            }
        }
        self.model.ensure_piece_meshes(lib);
        let meshes = self.model.piece_meshes.clone();
        let name = self.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
        let mut id = String::new();
        let on = seated.len();
        let edited = self.edit(renderer, lib, cache, store, label, |tx| {
            for (k, line, end) in &seated {
                let Some(at) = tx.doc().find(*line) else { continue };
                let (part, _) = helpers::ensure_id(tx, at)?;
                laid.curve.ends[*k] = CurveEnd { on: Some(part), ..end.clone() };
            }
            tx.make_mpd(0, &name)?;
            if let Some((dev, pose)) = &laid.device {
                let dev_id = helpers::free_id(tx.doc(), 0, "p").to_string();
                let placed = kb_ldraw::format_line(&Line::Ref { color, xform: *pose, file: PartName::new(dev) });
                let end = tx.doc().end_of(0, 0).unwrap_or(0);
                tx.insert((0, 0, end), [format!("0 !KINEBRICK ID {dev_id}"), placed])?;
                laid.curve.ends[0].on = Some(dev_id.into());
            }
            id = helpers::free_id(tx.doc(), 0, "c").to_string();
            laid.curve.file = format!("kb-{id}.dat").into();
            let end = tx.doc().end_of(0, 0).unwrap_or(0);
            let h = CurveHelper { curve: laid.curve.clone(), family: laid.family.clone(), meshes: meshes.clone(), kept: None };
            helpers::insert(tx, (0, 0), end, &id, &h).map(|_| ())
        });
        if let Err(e) = edited {
            return Some(Err(e));
        }
        self.select_curve(renderer, &id);
        let on = match on {
            0 => String::new(),
            1 => " One plug is on the socket it was dropped on.".into(),
            _ => " Both plugs are on the sockets they were dropped on.".into(),
        };
        Some(Ok(format!("Placed as {}: a cable that keeps its length. Drag a plug onto a socket; E edits its points.{on}", laid.what)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn end(at: DVec3, axis: DVec3) -> CurveEnd {
        CurveEnd { on: None, at, axis, hole: Hole::Round, w: 1.0, up: Some(DVec3::Y) }
    }

    #[test]
    fn the_far_plug_goes_out_along_the_way_the_wire_lay() {
        // 60656 as the library draws it: the PF plug 205 LDU along +Z, a little to the side.
        let near = end(DVec3::new(0.0, 7.0, 30.0), DVec3::Z);
        let far = end(DVec3::new(48.0, 7.0, 175.0), -DVec3::Z);
        let out = spread(&near, &far, 500.0);
        assert!((out.at.distance(near.at) - 300.0).abs() < 1e-9);
        assert!((out.at.y - near.at.y).abs() < 1e-9, "level: {:?}", out.at);
        assert_eq!(out.axis, far.axis, "it faces as it did");
        // Straight above: up, not level.
        let above = spread(&near, &end(near.at - DVec3::Y * 20.0, DVec3::Z), 100.0);
        assert!((above.at - (near.at - DVec3::Y * 60.0)).length() < 1e-9);
    }

    #[test]
    fn plugs_name_their_body() {
        assert_eq!(plug_body("58124C02"), Some(PlugSystem::Pf));
        assert_eq!(plug_body("6625c01"), Some(PlugSystem::NineV));
        assert_eq!(plug_body("23816a"), Some(PlugSystem::Pf2));
        assert_eq!(plug_body("58120"), None);
    }
}

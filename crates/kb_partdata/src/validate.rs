//! Data file validation (S03 §6): `cargo xtask validate-data`.

use crate::schema::{Feature, GearKind, PartData, SCHEMA_VERSION, Shape};
use kb_ldraw::{Library, PartName};

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    Warning,
    Error,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Issue {
    pub part: PartName,
    pub severity: Severity,
    pub message: String,
}

/// The `provenance` of data for a file of BrickLink Studio's own (not an LDraw part), worked out
/// from that file's geometry.
pub const STUDIO: &str = "studio-geometry";

/// Checks one data file (and that its part exists, when a library is given).
pub fn validate(part: &PartName, d: &PartData, lib: Option<&Library>) -> Vec<Issue> {
    let mut out = Vec::new();
    let mut push = |severity, message: String| out.push(Issue { part: part.clone(), severity, message });
    if d.schema != SCHEMA_VERSION {
        push(Severity::Error, format!("schema {} (expected {SCHEMA_VERSION})", d.schema));
    }
    // Data for one of BrickLink Studio's own files says so: the LDraw library does not have the
    // file, and the data is used only where Studio's parts folder is an extra parts folder.
    if let Some(lib) = lib
        && d.provenance.as_deref() != Some(STUDIO)
        && lib.entry(part).is_none()
    {
        push(Severity::Error, "no such file in the LDraw library".into());
    }
    if d.provenance.is_none() {
        push(Severity::Warning, "missing provenance".into());
    }
    let mut ids = std::collections::HashSet::new();
    for c in &d.connectors {
        if !ids.insert(c.id.clone()) {
            push(Severity::Error, format!("duplicate connector id {}", c.id));
        }
        let a = glam::DVec3::from(c.axis);
        if a.length() < 1e-9 {
            push(Severity::Error, format!("{}: zero axis", c.id));
        }
        match &c.shape {
            Shape::Cyl { sections, .. } => {
                if sections.is_empty() {
                    push(Severity::Error, format!("{}: no sections", c.id));
                }
                if sections.iter().any(|s| s.radius <= 0.0 || s.length <= 0.0) {
                    push(Severity::Error, format!("{}: non-positive section size", c.id));
                }
            }
            Shape::Stud { height } if *height <= 0.0 => push(Severity::Error, format!("{}: stud height must be > 0", c.id)),
            Shape::Ball { radius, .. } if *radius <= 0.0 => push(Severity::Error, format!("{}: ball radius must be > 0", c.id)),
            _ => {}
        }
    }
    for f in &d.features {
        match f {
            Feature::Gear(g) => {
                if g.teeth == 0 {
                    push(Severity::Error, format!("{}: zero teeth", g.id));
                }
                // The Technic gear rule: module 1 mm, pitch radius = 1.25 LDU per tooth.
                if matches!(g.kind, GearKind::Spur | GearKind::DoubleBevel | GearKind::Crown | GearKind::Internal) {
                    let expect = 1.25 * f64::from(g.teeth);
                    if (g.pitch_radius - expect).abs() > 0.02 * expect {
                        push(Severity::Warning, format!("{}: pitch radius {} differs from the gear rule ({expect})", g.id, g.pitch_radius));
                    }
                }
                if g.face_width <= 0.0 {
                    push(Severity::Error, format!("{}: face width must be > 0", g.id));
                }
            }
            Feature::Motor(m) => {
                if m.outputs.is_empty() || m.rpm <= 0.0 {
                    push(Severity::Error, format!("{}: motor needs outputs and rpm > 0", m.id));
                }
            }
            Feature::UJointCross(_) => {}
            Feature::Track(t) => {
                let (a, b) = (glam::DVec3::from(t.from), glam::DVec3::from(t.to));
                let round = t.centre.map(glam::DVec3::from).is_none_or(|c| ((a - c).length() - (b - c).length()).abs() < 0.5);
                if (a - b).length() < 1.0 || !round {
                    push(
                        Severity::Error,
                        format!("{}: a track needs two ends apart, and an arc's ends the same distance from its centre", t.id),
                    );
                }
            }
            Feature::Electric(e) => {
                for s in &e.sockets {
                    if !matches!(s.turns, 1 | 2 | 4) {
                        push(Severity::Error, format!("{}: a socket fits a plug 1, 2 or 4 ways, not {}", e.id, s.turns));
                    }
                    let m = glam::DMat3::from_cols_array(&s.rows).transpose();
                    if (m.determinant() - 1.0).abs() > 1e-3 {
                        push(Severity::Error, format!("{}: a socket's rows are not a rotation", e.id));
                    }
                }
                if let Some(c) = &e.cable {
                    let (d, u) = (glam::DVec3::from(c.dir), glam::DVec3::from(c.up));
                    if c.length < 0.0 || d.length() < 1e-9 || u.length() < 1e-9 || d.normalize().dot(u.normalize()).abs() > 1e-3 {
                        push(Severity::Error, format!("{}: a fixed cable needs a way out, an up across it and no negative length", e.id));
                    }
                }
                if e.sockets.is_empty() && e.cable.is_none() {
                    push(Severity::Warning, format!("{}: electric with no sockets and no cable", e.id));
                }
            }
            Feature::JointLimit(l) => {
                if !(0.0..=l.insert.1).contains(&l.insert.0) {
                    push(Severity::Error, format!("{}: insert range must satisfy 0 <= min <= max", l.id));
                }
                if !d.connectors.iter().any(|c| c.id == l.conn) {
                    push(Severity::Warning, format!("{}: connector {} is not defined in this file (it may be inherited)", l.id, l.conn));
                }
            }
            Feature::UJoint(u) => {
                if u.axis.iter().all(|v| *v == 0.0) {
                    push(Severity::Error, format!("{}: universal joint needs a shaft axis", u.id));
                }
                if let Some(y) = u.yoke {
                    let dot: f64 = y.iter().zip(&u.axis).map(|(a, b)| a * b).sum();
                    if dot.abs() > 1e-6 || y.iter().all(|v| *v == 0.0) {
                        push(Severity::Error, format!("{}: yoke must be a direction perpendicular to the axis", u.id));
                    }
                }
            }
            Feature::Worm(w) => {
                if w.starts == 0 || w.length <= 0.0 || w.pitch_radius <= 0.0 {
                    push(Severity::Error, format!("{}: invalid worm dimensions", w.id));
                }
            }
            Feature::DrivingRing(r) => {
                let ok = r.groove_inner > 0.0 && r.groove_outer > r.groove_inner && r.groove_width > 0.0 && r.half_length > 0.0;
                if !ok || r.axis.iter().all(|v| *v == 0.0) {
                    push(
                        Severity::Error,
                        format!("{}: driving ring needs an axis, 0 < groove inner < outer, width and half length > 0", r.id),
                    );
                }
            }
            Feature::Clutch(c) => {
                if c.engage <= 0.0 || c.depth < c.engage || c.axis.iter().all(|v| *v == 0.0) {
                    push(Severity::Error, format!("{}: clutch needs an axis and 0 < engage <= depth", c.id));
                }
            }
            Feature::Roller(r) => {
                if r.radius <= 0.0 || r.length <= 0.0 || r.axis.iter().all(|v| *v == 0.0) {
                    push(Severity::Error, format!("{}: roller needs an axis, radius > 0 and length > 0", r.id));
                }
            }
            Feature::Sprocket(s) => {
                if s.links_per_rev < 3 || s.width <= 0.0 || s.axis.iter().all(|v| *v == 0.0) || s.family.is_empty() {
                    push(
                        Severity::Error,
                        format!("{}: sprocket needs a family, an axis, at least 3 links per revolution and width > 0", s.id),
                    );
                }
            }
            Feature::Pulley(p) => {
                if p.groove_radius <= 0.0 || p.width <= 0.0 || p.axis.iter().all(|v| *v == 0.0) {
                    push(Severity::Error, format!("{}: pulley needs an axis, groove radius > 0 and width > 0", p.id));
                }
            }
            Feature::Air(air) => {
                use crate::schema::AirKind;
                let has = |id: &str| air.ports.iter().any(|p| p.id == id);
                let need: &[&str] = match air.kind {
                    AirKind::Cylinder => &["extend"],
                    AirKind::Pump => &["out"],
                    AirKind::Valve => &["in", "a", "b"],
                    AirKind::Tank | AirKind::Junction => &[],
                };
                for id in need {
                    if !has(id) {
                        push(Severity::Error, format!("{}: a {:?} needs a port `{id}`", air.id, air.kind));
                    }
                }
                if air.ports.is_empty() {
                    push(Severity::Error, format!("{}: no ports", air.id));
                }
                if matches!(air.kind, AirKind::Cylinder | AirKind::Pump) && air.bore.is_none_or(|b| b <= 0.0) {
                    push(Severity::Error, format!("{}: a {:?} needs a bore > 0", air.id, air.kind));
                }
                if air.kind == AirKind::Tank && air.volume.is_none_or(|v| v <= 0.0) {
                    push(Severity::Error, format!("{}: a tank needs a volume > 0", air.id));
                }
                if air.kind == AirKind::Valve && air.pivot.is_none() && air.state.is_none() {
                    push(Severity::Error, format!("{}: a valve needs a lever pivot or a held state", air.id));
                }
                // Each port on a nipple: an air hole (a small cone) at its tip.
                if let Some(lib) = lib {
                    let cones = air_holes(lib, part);
                    for port in &air.ports {
                        let at = glam::DVec3::from(port.at);
                        if !cones.iter().any(|c| c.distance(at) <= PORT_FIT) {
                            push(
                                Severity::Error,
                                format!(
                                    "{}: port {} at {:?} is on no nipple (no air hole within {PORT_FIT} LDU)",
                                    air.id, port.id, port.at
                                ),
                            );
                        }
                    }
                }
            }
            Feature::Telescope(t) => {
                let (a, b) = (glam::DVec3::from(t.a), glam::DVec3::from(t.b));
                let span = a.distance(b);
                let u = glam::DVec3::from(t.slide_dir());
                // Each end's axis is across the slide (a pin) or along it (an axle or a stud).
                let fits = |p: [f64; 3]| {
                    let p = glam::DVec3::from(p);
                    p.length() > 0.0 && (p.normalize().dot(u).abs() < 1e-3 || p.normalize().dot(u).abs() > 1.0 - 1e-6)
                };
                let pins = fits(t.pin) && t.pin_b.is_none_or(fits);
                if !pins || span <= 0.0 || !(0.0 < t.min && t.min <= t.rest && t.rest <= t.max) || (span - t.rest).abs() > 1e-6 {
                    push(
                        Severity::Error,
                        format!("{}: telescope needs pins across or along its slide, 0 < min ≤ rest ≤ max and the ends rest apart", t.id),
                    );
                }
                if let Some(sc) = &t.screw
                    && (sc.lead == 0.0 || !t.pieces.iter().any(|p| p.part == sc.piece && p.follows == crate::schema::Follows::A))
                {
                    push(Severity::Error, format!("{}: a screw needs a lead and its input among the pieces on end A", t.id));
                }
                if t.pieces.iter().any(|p| matches!(p.follows, crate::schema::Follows::Stretch { length } if length <= t.max - t.min)) {
                    push(Severity::Error, format!("{}: a stretched piece must be longer than the stroke", t.id));
                }
                if let Some(lib) = lib {
                    for p in telescope_mismatch(lib, part, t, 0.0) {
                        push(Severity::Error, format!("{}: {p}", t.id));
                    }
                    for f in &t.formed {
                        let name = PartName::new(&format!("{}.dat", f.part));
                        if lib.entry(&name).is_none() {
                            push(Severity::Error, format!("{}: formed variant {} is not in the LDraw library", t.id, f.part));
                            continue;
                        }
                        // Its holes as far apart as the slide makes them, within the stroke.
                        let apart = (b + u * f.slide).distance(a);
                        if apart < t.min - 1e-6 || apart > t.max + 1e-6 {
                            push(Severity::Error, format!("{}: formed variant {} is {apart} apart, out of the stroke", t.id, f.part));
                        }
                        for p in telescope_mismatch(lib, &name, t, f.slide) {
                            push(Severity::Error, format!("{} (as {}): {p}", t.id, f.part));
                        }
                    }
                }
            }
            Feature::Rack(r) => {
                let (d, n) = (glam::DVec3::from(r.dir), glam::DVec3::from(r.normal));
                let square = d.length() > 0.0 && n.length() > 0.0 && d.normalize().dot(n.normalize()).abs() < 1e-3;
                if !square || r.length <= 0.0 || r.face_width <= 0.0 || r.teeth == 0 {
                    push(
                        Severity::Error,
                        format!("{}: rack needs perpendicular dir and normal, length and face width > 0 and teeth", r.id),
                    );
                }
            }
        }
    }
    out
}

/// How a telescope's pieces differ from part `part`'s own lines drawn with end B `slid` out from
/// rest (each a library part at its place, turned as the piece is, in its colour), one message
/// each. The pieces on end B are `slid` further along the slide. A stretched piece is at its
/// place in any shape of the same spring: `41355-f2` for `41355-f1`, a stage `48918c02` for
/// `48918`.
fn telescope_mismatch(lib: &Library, part: &PartName, t: &crate::schema::Telescope, slid: f64) -> Vec<String> {
    use crate::schema::Follows;
    let Ok(doc) = lib.load(part) else { return vec!["its part can't be loaded".into()] };
    let Some(file) = doc.main() else { return vec!["its part has no lines".into()] };
    let lines: Vec<(&str, u32, glam::DAffine3)> = file
        .lines
        .iter()
        .filter_map(|e| match &e.line {
            kb_ldraw::Line::Ref { color, xform, file } => Some((file.stem(), color.0, *xform)),
            _ => None,
        })
        .collect();
    let u = glam::DVec3::from(t.slide_dir());
    let mut out = Vec::new();
    if lines.len() != t.pieces.len() {
        out.push(format!("the part has {} sub-parts, the telescope {} pieces", lines.len(), t.pieces.len()));
    }
    for p in &t.pieces {
        let turn = p.turn.map_or(glam::DMat3::IDENTITY, |m| glam::DMat3::from_cols_array(&m).transpose());
        let stretched = matches!(p.follows, Follows::Stretch { .. });
        // A spring whose origin is on end B's side goes with it.
        let with_b = p.follows == Follows::B || (stretched && (turn * glam::DVec3::Y).dot(u) < 0.0);
        let at = glam::DVec3::from(p.at) + if with_b { u * slid } else { glam::DVec3::ZERO };
        let found = lines.iter().any(|(stem, colour, x)| {
            let same =
                if stretched && slid != 0.0 { spring_family(stem) == spring_family(&p.part) } else { stem.eq_ignore_ascii_case(&p.part) };
            same && *colour == p.colour && x.translation.abs_diff_eq(at, 1e-6) && x.matrix3.abs_diff_eq(turn, 1e-6)
        });
        if !found {
            let how = if p.turn.is_some() { "turned" } else { "unturned" };
            out.push(format!("no line {} in colour {} {how} at {:?}", p.part, p.colour, at.to_array()));
        }
    }
    out
}

/// How far (LDU) a port may be from an air hole in the part's geometry.
const PORT_FIT: f64 = 6.0;

/// The air holes in part `part`'s geometry: the small cones (radius at most 1.2 LDU) inside its
/// nipples, where they are in the part's frame.
fn air_holes(lib: &Library, part: &PartName) -> Vec<glam::DVec3> {
    fn walk(lib: &Library, name: &PartName, x: glam::DAffine3, depth: u32, out: &mut Vec<glam::DVec3>) {
        if depth > 12 {
            return;
        }
        let Ok(doc) = lib.load(name) else { return };
        let Some(file) = doc.main() else { return };
        for e in &file.lines {
            let kb_ldraw::Line::Ref { xform, file, .. } = &e.line else { continue };
            let w = x * *xform;
            let stem = file.stem().to_ascii_lowercase();
            let prim = stem.split(['/', '\\']).next_back().unwrap_or(&stem).to_string();
            if prim.contains("con") && prim.chars().next().is_some_and(|c| c.is_ascii_digit()) {
                if w.matrix3.x_axis.length() <= 1.2 {
                    out.push(w.translation);
                }
            } else if !prim.chars().next().is_some_and(|c| c.is_ascii_digit()) || !prim.contains('-') {
                walk(lib, file, w, depth + 1, out);
            }
        }
    }
    let mut out = Vec::new();
    walk(lib, part, glam::DAffine3::IDENTITY, 0, &mut out);
    out
}

/// A spring part's name without its shape (`-f1`, `70450a` / `b`) or stage (`c02`) suffix.
fn spring_family(name: &str) -> String {
    let n = name.to_ascii_lowercase();
    let n = match n.rfind("-f") {
        Some(k) if n[k + 2..].chars().all(|c| c.is_ascii_digit()) && k + 2 < n.len() => n[..k].to_string(),
        _ => n,
    };
    let n = match n.rfind('c') {
        Some(k) if k > 0 && n.len() - k == 3 && n[k + 1..].chars().all(|c| c.is_ascii_digit()) => n[..k].to_string(),
        _ => n,
    };
    let b = n.as_bytes();
    match b {
        [.., d, b'a' | b'b'] if d.is_ascii_digit() => n[..n.len() - 1].to_string(),
        _ => n,
    }
}

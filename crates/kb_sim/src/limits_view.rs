//! Every limit in the mechanism, for the Limits pane: what it bounds, its range and where the
//! joint is now, why it is there, the `LIMIT` line that sets it (if one does), and where to draw
//! it in the view. Angles are in degrees about the moving part's own axis (as `LIMIT` lines give
//! them), slides in LDU, both from the pose in the file.

use crate::conn_view::ConnView;
use glam::DVec3;
use kb_mech::{BodyId, LimitOn, LimitSource, Mechanism};

/// Where a limit is drawn, in model space as the mechanism stands now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Shape {
    /// A turn about `axis` (unit) through `centre`: at value 0 the moving part lies along `zero`
    /// (unit, across the axis), `radius` out.
    Turn { centre: DVec3, axis: DVec3, zero: DVec3, radius: f64 },
    /// A slide along `dir` (unit): `origin` is where the value is 0.
    Slide { origin: DVec3, dir: DVec3 },
}

/// What a limit bounds, as the Limits tab groups them.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RowKind {
    /// A turn (degrees).
    Angle,
    /// A slide (LDU).
    Slide,
    /// A shock's or a pneumatic part's stroke.
    Stroke,
    /// A string's length, a drum's string, a hanging load.
    String,
}

/// One limit, as the pane shows it.
#[derive(Debug, Clone)]
pub struct LimitRow {
    pub kind: RowKind,
    /// Index into the mechanism's limits.
    pub index: usize,
    /// The body that moves against the limit.
    pub body: BodyId,
    /// A graph part of what moves, and of what it moves against.
    pub moving: u32,
    pub other: u32,
    /// A turn (degrees) or a slide or string (LDU).
    pub turn: bool,
    /// A string held to its length (the value is how much longer its path is: 0 taut).
    pub string: bool,
    pub value: f64,
    pub lo: f64,
    pub hi: f64,
    /// Why it is there.
    pub why: String,
    /// It can be set by a `LIMIT` line (a string's own length can't: move its parts).
    pub editable: bool,
    /// The model's `LIMIT` line on this joint (index into its overrides' limits).
    pub set: Option<usize>,
    pub shape: Option<Shape>,
}

/// A drawn turn's radius bounds (LDU).
const RADIUS: (f64, f64) = (20.0, 140.0);

fn source_text(m: &Mechanism, on: LimitOn, body: BodyId, s: LimitSource) -> String {
    match s {
        LimitSource::Engagement => "the end of what it slides on".into(),
        LimitSource::Blocked => "the next part on its axle".into(),
        LimitSource::Data => "the part's stroke".into(),
        LimitSource::Override => "a LIMIT line".into(),
        LimitSource::Clutch => "the driving ring fully home".into(),
        LimitSource::Collision(_) => "the part it runs into".into(),
        LimitSource::String if matches!(on, LimitOn::Rope(_)) => "the string's length".into(),
        LimitSource::String if m.bodies[body as usize].swing.is_some() => "the load reaching its pulley".into(),
        LimitSource::String => "the drum's string fully unwound".into(),
        LimitSource::Teeth(_) => "the gear it meshes with".into(),
        LimitSource::Socket => "the rim of its socket".into(),
        LimitSource::SlotEnd => "the end of its slot".into(),
    }
}

/// A graph part of body `b` (the frame's first part for the frame).
fn part_of(m: &Mechanism, b: BodyId) -> u32 {
    m.bodies[b as usize].parts.first().copied().unwrap_or(0)
}

/// A turn about a joint `axis` (rest coordinates, posed as `frame` is now) of a body whose centre
/// rests at `rest_centre`: its direction from the axis at value 0, as drawn.
fn turn_shape(m: &Mechanism, frame: BodyId, axis: kb_connect::Line3, rest_centre: DVec3) -> Shape {
    let p = m.poses[frame as usize];
    let off = (rest_centre - axis.point).reject_from(axis.dir);
    let (zero, radius) = if off.length() > 1e-6 {
        (off.normalize(), off.length().clamp(RADIUS.0, RADIUS.1))
    } else {
        (axis.dir.any_orthonormal_vector(), 40.0)
    };
    let foot = axis.point + axis.dir * (rest_centre - axis.point).dot(axis.dir);
    Shape::Turn { centre: p.transform_point3(foot), axis: (p.matrix3 * axis.dir).normalize(), zero: (p.matrix3 * zero).normalize(), radius }
}

/// The mechanism's limits, in its order.
pub fn rows(m: &Mechanism, conn: &ConnView) -> Vec<LimitRow> {
    let deg = |x: f64| if x.is_finite() { x.to_degrees() } else { x };
    let set_of = |a: BodyId, b: BodyId| {
        conn.overrides.limits.iter().position(|l| {
            let (ca, cb) = (conn.graph.cluster_of[l.a as usize], conn.graph.cluster_of[l.b as usize]);
            (ca, cb) == (a, b) || (ca, cb) == (b, a)
        })
    };
    let mut out = Vec::new();
    for (li, l) in m.limits.iter().enumerate() {
        // An axle boxed in on its beam only turns: its slide is play, not a limit to show.
        if m.limit_is_play(l) {
            continue;
        }
        let why = |m: &Mechanism| {
            let (a, b) = (source_text(m, l.on, l.body, l.source.0), source_text(m, l.on, l.body, l.source.1));
            let (lo_set, hi_set) = (l.lo.is_finite(), l.hi.is_finite());
            match (lo_set, hi_set) {
                (true, true) if a == b => a,
                (true, true) => format!("{a} one way, {b} the other"),
                (true, false) => a,
                _ => b,
            }
        };
        // A drum's turns and a hanging load's drop narrow by a LIMIT line too; a string's length
        // is the string itself.
        let editable = !matches!(l.on, LimitOn::Rope(_));
        let by_string = l.source.0 == LimitSource::String || l.source.1 == LimitSource::String;
        let stroke = [l.source.0, l.source.1].iter().any(|s| matches!(s, LimitSource::Data));
        let row = match l.on {
            LimitOn::Coord(k) => {
                let b = m.coord_body[k];
                let body = &m.bodies[b as usize];
                let Some(p) = body.parent else { continue };
                let turn = body.axis.is_some() && body.coord == Some(k);
                let shape = match (turn, body.axis) {
                    (true, Some(axis)) => Some(turn_shape(m, p, axis, body.center)),
                    _ => {
                        let dir = match (body.swing, body.axis, body.slide) {
                            (Some(d), _, _) => m.poses[b as usize].matrix3 * d,
                            (None, Some(axis), _) => m.poses[p as usize].matrix3 * axis.dir,
                            (None, None, Some(d)) => m.poses[p as usize].matrix3 * d,
                            _ => DVec3::ZERO,
                        };
                        let centre = m.poses[b as usize].transform_point3(body.center);
                        (dir != DVec3::ZERO).then(|| Shape::Slide { origin: centre - dir.normalize() * m.q[k], dir: dir.normalize() })
                    }
                };
                let f = |x: f64| if turn { deg(x) } else { x };
                let set = set_of(b, p);
                // A shock: its spring joins the rod to the cylinder.
                let shock = m.springs.iter().any(|s| (s.a, s.b) == (b, p) || (s.a, s.b) == (p, b));
                // A shock's stroke is set as an override, with no LIMIT line of the model's.
                let why = |m: &Mechanism| {
                    let w = why(m);
                    if set.is_none() { w.replace("a LIMIT line", "the part's stroke") } else { w }
                };
                let kind = if by_string {
                    RowKind::String
                } else if stroke || shock {
                    RowKind::Stroke
                } else if turn {
                    RowKind::Angle
                } else {
                    RowKind::Slide
                };
                LimitRow {
                    kind,
                    index: li,
                    body: b,
                    moving: part_of(m, b),
                    other: part_of(m, p),
                    turn,
                    string: false,
                    value: f(m.q[k]),
                    lo: f(l.lo),
                    hi: f(l.hi),
                    why: why(m),
                    editable,
                    set,
                    shape,
                }
            }
            // A ball joint's swing has no row yet: it is not set by hand.
            LimitOn::Cone(..) => continue,
            LimitOn::Coaxial(k1, k2, sign) => {
                // About the arm's own axis: sign · (pin + sign · arm).
                let arm = m.coord_body[k2];
                let body = &m.bodies[arm as usize];
                let Some(pin) = body.parent else { continue };
                let Some(grand) = m.bodies[pin as usize].parent else { continue };
                let s = f64::from(sign);
                let (lo, hi) = if sign > 0 { (l.lo, l.hi) } else { (-l.hi, -l.lo) };
                let shape = body.axis.map(|axis| {
                    // The arm's axis, in the pin's frame now: drawn against the grandparent.
                    let p = m.poses[pin as usize];
                    let mut sh = turn_shape(m, grand, axis, body.center);
                    if let Shape::Turn { axis: a, .. } = &mut sh {
                        *a = (p.matrix3 * axis.dir).normalize();
                    }
                    sh
                });
                LimitRow {
                    kind: RowKind::Angle,
                    index: li,
                    body: arm,
                    moving: part_of(m, arm),
                    other: part_of(m, grand),
                    turn: true,
                    string: false,
                    value: deg(s * m.q[k1] + m.q[k2]),
                    lo: deg(lo),
                    hi: deg(hi),
                    why: why(m),
                    editable,
                    set: set_of(arm, grand),
                    shape,
                }
            }
            LimitOn::Closure(ci) => {
                let c = m.closures[ci];
                let dir = (m.poses[c.a as usize].matrix3 * c.line.dir).normalize();
                let at = m.poses[c.b as usize].transform_point3(c.line.point);
                let value = m.limit_value(li);
                LimitRow {
                    kind: RowKind::Slide,
                    index: li,
                    body: c.b,
                    moving: part_of(m, c.b),
                    other: part_of(m, c.a),
                    turn: false,
                    string: false,
                    value,
                    lo: l.lo,
                    hi: l.hi,
                    why: why(m),
                    editable,
                    set: set_of(c.b, c.a),
                    shape: Some(Shape::Slide { origin: at - dir * value, dir }),
                }
            }
            // A pump's stop where its air is at its most: the Air rows tell of it.
            LimitOn::Spring(_) => continue,
            // Gears pressed into mesh: the gears overlay shows them.
            LimitOn::Press(_) => continue,
            LimitOn::Rope(ri) => {
                let r = &m.ropes[ri];
                LimitRow {
                    kind: RowKind::String,
                    index: li,
                    body: l.body,
                    moving: r.anchors.last().copied().unwrap_or(0),
                    other: r.anchors.first().copied().unwrap_or(0),
                    turn: false,
                    string: true,
                    value: m.rope_value(ri),
                    lo: l.lo,
                    hi: l.hi,
                    why: why(m),
                    editable: false,
                    set: None,
                    shape: None,
                }
            }
        };
        out.push(row);
    }
    out
}

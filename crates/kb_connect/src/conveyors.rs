//! Chain and tread loops from placed links (plan `conveyors-chains.md` §3.2). Links whose pins
//! coincide are joined into loops; each bend of a loop is fitted with a circle and matched to the
//! wheel turning on its axis (a gear or sprocket of the link family, else any part on that axis);
//! wheels touching a straight run count too. The links' rigid clusters give the parts attached
//! to them and the loops ganged by cross bars.
//!
//! Positions are model space (LDU). A loop runs anticlockwise about its `normal`.

use crate::{ConnectivityGraph, Line3, PartInst};
use glam::DVec3;
use kb_math::det::Det;
use kb_partdata::flex::{LinkR, pin_circle_radius};
use kb_partdata::{ConnKind, FeatureR, SecKind};
use smol_str::SmolStr;
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};

/// Cosine of the largest angle between pin axes that still join (2°).
const PARALLEL_COS: f64 = 0.999_391;
/// A pin turning by more than this is part of a bend (radians, 3°).
const BEND: f64 = 0.052_36;
/// A bend of less than this (radians, 20°) with no part on its axis is a kink, not a wheel.
const KINK: f64 = 0.349;
/// How far a wheel feature's centre may sit off the loop's plane (LDU).
const PLANE_BAND: f64 = 8.0;
/// Bent pins this close to a wheel's pin circle (LDU, or 15% of the pitch) wrap that wheel.
const RADIUS_TOL: f64 = 3.0;
/// A wide bend with nothing on its axis turning less than this (radians, 100°) is a sagging run.
const SAG_WRAP: f64 = 1.745;
/// A wheel touches a straight run when its pin circle is this close to the run (LDU).
const RUN_TOUCH: f64 = 1.5;
/// A loop is out of plane when its pin axes spread by more than this (2°, S09 §2).
const PLANE_COS: f64 = PARALLEL_COS;

/// A chain or tread loop (or an open run of links).
#[derive(Debug, Clone, PartialEq)]
pub struct Conveyor {
    pub family: SmolStr,
    pub pitch: f64,
    /// Link parts in path order.
    pub links: Vec<u32>,
    /// `pins[k]`: the pin `links[k]` shares with `links[k + 1]` (for an open run the last is
    /// the free front pin of the last link).
    pub pins: Vec<DVec3>,
    pub closed: bool,
    /// Plane normal (unit); a closed loop runs anticlockwise about it.
    pub normal: DVec3,
    /// Wheels in path order.
    pub wheels: Vec<ConveyorWheel>,
    /// Other parts in the link parts' rigid clusters (paddles, cups, beams).
    pub attachments: Vec<u32>,
    /// Other conveyors (indices into [`ConnectivityGraph::conveyors`]) sharing a body with this
    /// one: they move together.
    pub ganged: Vec<usize>,
    /// Links × pitch minus the path length round the wheels (LDU): positive when the links are
    /// longer than the path (slack), negative when they are too short. `None` with fewer than two
    /// wheels.
    pub length_residual: Option<f64>,
    pub problems: Vec<ConveyorProblem>,
}

/// A wheel a loop wraps or touches.
#[derive(Debug, Clone, PartialEq)]
pub struct ConveyorWheel {
    /// The part turning with it: the wheel itself, or (unknown wheel) the part with an axle or
    /// axle hole on its axis nearest the plane. `None`: nothing found on the axis.
    pub part: Option<u32>,
    /// The wheel feature (index into the part's features), when the part data has one.
    pub feature: Option<u32>,
    /// Axis through the wheel centre in the loop's plane, along the loop normal.
    pub axis: Line3,
    /// Links per revolution: from the part data, else from the fitted circle.
    pub links_per_rev: f64,
    /// Radius the pins run on round this wheel (from `links_per_rev`).
    pub pin_radius: f64,
    /// Wrapped from outside the loop (a tensioner or reverse bend): it turns the other way.
    pub outside: bool,
    /// Angle the loop turns round the wheel (radians, ≥ 0; 0 for a wheel on a straight run).
    pub wrap: f64,
    /// Found touching a straight run rather than at a bend.
    pub on_run: bool,
    /// Index into `pins` nearest the wheel (path position).
    pub at_pin: usize,
}

impl ConveyorWheel {
    /// Links per revolution from the part data (not fitted).
    pub fn known(&self) -> bool {
        self.feature.is_some()
    }
}

#[derive(Debug, Clone, PartialEq)]
pub enum ConveyorProblem {
    /// The run has free ends: each end's pin and the distance to the nearest free pin of
    /// another run (if any within two pitches).
    Open { ends: Vec<(DVec3, Option<f64>)> },
    /// More than two links share a pin.
    Branched { at: DVec3 },
    /// The pin axes spread by this many degrees.
    OutOfPlane { degrees: f64 },
    /// A bend with no part data for its wheel: `wheel` indexes `wheels` (its `part` may be
    /// `None` when nothing is on the axis).
    UnknownWheel { wheel: usize },
    /// Fewer than two wheels with parts: the loop can't be driven.
    TooFewWheels,
    /// The links don't fit the wheels: longer (positive, slack) or shorter than the path by this
    /// much (LDU).
    Length { residual: f64 },
    /// Attachment `part` is rigid with two links of this loop, so the hinge between them can't
    /// bend round a wheel.
    LocksHinge { part: u32, links: (u32, u32) },
    /// Ganged with conveyor `other`, but with another pitch or link count.
    GangMismatch { other: usize },
}

/// A link in model space.
struct WLink {
    part: u32,
    link: LinkR,
    pins: [DVec3; 2],
    axis: DVec3,
}

/// Finds every loop and run of links.
pub(crate) fn find_conveyors(parts: &[PartInst], g: &ConnectivityGraph) -> Vec<Conveyor> {
    let links: Vec<WLink> = parts
        .iter()
        .enumerate()
        .filter_map(|(i, p)| {
            let l = p.data.link.clone()?;
            let pins = [p.xform.transform_point3(l.rear), p.xform.transform_point3(l.front)];
            let axis = (p.xform.matrix3 * l.axis).normalize_or_zero();
            Some(WLink { part: i as u32, link: l, pins, axis })
        })
        .collect();
    if links.is_empty() {
        return Vec::new();
    }
    let (nodes, ends) = pin_nodes(&links);
    let comps = components(&links, &nodes, &ends);
    // Wheels can only be near a loop: boxes round each closed loop's pins.
    let boxes: Vec<(DVec3, DVec3)> = comps
        .iter()
        .filter(|c| c.closed)
        .map(|c| {
            let margin = DVec3::splat(PLANE_BAND + 12.0 + links[c.order[0]].link.pitch);
            let (lo, hi) = c.pins.iter().fold((DVec3::MAX, DVec3::MIN), |(lo, hi), &n| (lo.min(nodes[n].0), hi.max(nodes[n].0)));
            (lo - margin, hi + margin)
        })
        .collect();
    let wheels = WheelIndex::new(parts, &boxes);
    let mut out: Vec<Conveyor> = comps.iter().map(|c| conveyor(parts, &links, &nodes, c, &wheels)).collect();
    open_gaps(&mut out, &links, &nodes, &ends, &comps);
    // A lone link is no conveyor (its pins still count as the gaps of the runs near it).
    out.retain(|c| c.closed || c.links.len() > 1);
    attachments(&mut out, g);
    out
}

/// Pin nodes: (point, family, links on it); `ends[i]` are link `i`'s two nodes.
type Nodes = Vec<(DVec3, SmolStr, DVec3, Vec<usize>)>;

/// Merges coinciding pins of one family (within `max(3, 0.15 pitch)` LDU, axes parallel).
fn pin_nodes(links: &[WLink]) -> (Nodes, Vec<[usize; 2]>) {
    let mut nodes: Nodes = Vec::new();
    let mut grid: HashMap<(i64, i64, i64), Vec<usize>> = HashMap::new();
    let mut ends = vec![[0usize; 2]; links.len()];
    for (i, l) in links.iter().enumerate() {
        let tol = (0.15 * l.link.pitch).max(3.0);
        let cell = |p: DVec3| ((p.x / tol).floor() as i64, (p.y / tol).floor() as i64, (p.z / tol).floor() as i64);
        for (e, p) in l.pins.into_iter().enumerate() {
            let (cx, cy, cz) = cell(p);
            let mut found = None;
            'search: for dx in -1..=1 {
                for dy in -1..=1 {
                    for dz in -1..=1 {
                        for &k in grid.get(&(cx + dx, cy + dy, cz + dz)).map_or(&[][..], |v| v.as_slice()) {
                            let (q, fam, ax, _) = &nodes[k];
                            if *fam == l.link.family && q.distance(p) < tol && ax.dot(l.axis).abs() > PARALLEL_COS {
                                found = Some(k);
                                break 'search;
                            }
                        }
                    }
                }
            }
            let k = found.unwrap_or_else(|| {
                nodes.push((p, l.link.family.clone(), l.axis, Vec::new()));
                grid.entry((cx, cy, cz)).or_default().push(nodes.len() - 1);
                nodes.len() - 1
            });
            nodes[k].3.push(i);
            ends[i][e] = k;
        }
    }
    (nodes, ends)
}

/// One connected set of links, ordered along the path where it is a simple loop or run.
struct Comp {
    /// Link indices in path order (a branched set: all of them, unordered).
    order: Vec<usize>,
    /// `pins[k]`: node shared by `order[k]` and `order[k + 1]` (or the last free node).
    pins: Vec<usize>,
    closed: bool,
    /// Nodes with more than two links.
    branches: Vec<usize>,
}

fn components(links: &[WLink], nodes: &Nodes, ends: &[[usize; 2]]) -> Vec<Comp> {
    let mut seen = vec![false; links.len()];
    let mut out = Vec::new();
    for s in 0..links.len() {
        if seen[s] {
            continue;
        }
        let mut all = vec![s];
        seen[s] = true;
        let mut stack = vec![s];
        while let Some(i) = stack.pop() {
            for &n in &ends[i] {
                for &j in &nodes[n].3 {
                    if !seen[j] {
                        seen[j] = true;
                        all.push(j);
                        stack.push(j);
                    }
                }
            }
        }
        let degree = |n: usize| nodes[n].3.len();
        let branches: Vec<usize> = {
            let mut b: Vec<usize> = all.iter().flat_map(|&i| ends[i]).filter(|&n| degree(n) > 2).collect();
            b.sort_unstable();
            b.dedup();
            b
        };
        if !branches.is_empty() {
            out.push(Comp { order: all, pins: Vec::new(), closed: false, branches });
            continue;
        }
        // Walk from a free end if there is one (an open run), else from anywhere.
        let start = all.iter().copied().find(|&i| ends[i].iter().any(|&n| degree(n) == 1)).unwrap_or(s);
        let closed = all.iter().all(|&i| ends[i].iter().all(|&n| degree(n) == 2));
        // Leave the start link through the end that leads on (on a run, away from the free end).
        let mut at = if !closed && degree(ends[start][0]) == 1 { ends[start][1] } else { ends[start][0] };
        let (mut order, mut pins) = (vec![start], vec![at]);
        let mut cur = start;
        while let Some(&nx) = nodes[at].3.iter().find(|&&j| j != cur) {
            if nx == start {
                break;
            }
            at = if ends[nx][0] == at { ends[nx][1] } else { ends[nx][0] };
            order.push(nx);
            pins.push(at);
            cur = nx;
        }
        out.push(Comp { order, pins, closed, branches });
    }
    out
}

/// Every wheel feature in model space, and every axle-shaped cylinder connector (an axle, or an
/// axle hole: a part that turns with its axle, for unknown wheels; a round hole is the frame the
/// axle turns in).
struct WheelIndex {
    /// (part, feature, centre, unit axis)
    features: Vec<(u32, u32, DVec3, DVec3)>,
    /// (part, origin, unit axis, length)
    cylinders: Vec<(u32, DVec3, DVec3, f64)>,
}

impl WheelIndex {
    /// The parts whose world box (when known) meets one of `boxes`.
    fn new(parts: &[PartInst], boxes: &[(DVec3, DVec3)]) -> Self {
        let (mut features, mut cylinders) = (Vec::new(), Vec::new());
        if boxes.is_empty() {
            return WheelIndex { features, cylinders };
        }
        for (pi, p) in parts.iter().enumerate() {
            if p.data.link.is_some() || (p.data.features.is_empty() && p.data.conns.is_empty()) {
                continue;
            }
            let m = p.xform.matrix3;
            if let Some((lo, hi)) = p.bounds {
                let c = p.xform.transform_point3((lo + hi) * 0.5);
                let h = (hi - lo) * 0.5;
                let ext = DVec3::new(m.row(0).abs().dot(h), m.row(1).abs().dot(h), m.row(2).abs().dot(h));
                if !boxes.iter().any(|(blo, bhi)| (c + ext).cmpge(*blo).all() && (c - ext).cmple(*bhi).all()) {
                    continue;
                }
            }
            for (fi, f) in p.data.features.iter().enumerate() {
                if let FeatureR::Gear { center, axis, .. } | FeatureR::Sprocket { center, axis, .. } = f {
                    features.push((pi as u32, fi as u32, p.xform.transform_point3(*center), (m * *axis).normalize_or_zero()));
                }
            }
            for c in &p.data.conns {
                if let ConnKind::Cyl { sections, .. } = &c.kind
                    && sections.iter().any(|s| s.kind == SecKind::Axle)
                {
                    cylinders.push((pi as u32, p.xform.transform_point3(c.origin), (m * c.axis).normalize_or_zero(), c.length()));
                }
            }
        }
        WheelIndex { features, cylinders }
    }
}

/// The plane coordinates of `p` (origin `o`, axes `u`, `v`).
fn in_plane(p: DVec3, o: DVec3, u: DVec3, v: DVec3) -> (f64, f64) {
    ((p - o).dot(u), (p - o).dot(v))
}

fn conveyor(parts: &[PartInst], links: &[WLink], nodes: &Nodes, c: &Comp, wheels: &WheelIndex) -> Conveyor {
    let first = &links[c.order[0]];
    let (family, pitch) = (first.link.family.clone(), first.link.pitch);
    let mut conv = Conveyor {
        family,
        pitch,
        links: c.order.iter().map(|&i| links[i].part).collect(),
        pins: c.pins.iter().map(|&n| nodes[n].0).collect(),
        closed: c.closed,
        normal: first.axis,
        wheels: Vec::new(),
        attachments: Vec::new(),
        ganged: Vec::new(),
        length_residual: None,
        problems: Vec::new(),
    };
    for &b in &c.branches {
        conv.problems.push(ConveyorProblem::Branched { at: nodes[b].0 });
    }
    if !c.branches.is_empty() {
        return conv;
    }
    let spread = c.order.iter().map(|&i| links[i].axis.dot(first.axis).abs()).fold(1.0, f64::min);
    if spread < PLANE_COS {
        conv.problems.push(ConveyorProblem::OutOfPlane { degrees: spread.clamp(-1.0, 1.0).dacos().to_degrees() });
    }
    if !c.closed {
        return conv;
    }
    let pins = &conv.pins;
    let n = pins.len();
    let centre = pins.iter().sum::<DVec3>() / n as f64;
    let area: f64 = (0..n).map(|k| (pins[k] - centre).cross(pins[(k + 1) % n] - centre).dot(conv.normal)).sum();
    if area < 0.0 {
        conv.normal = -conv.normal;
    }
    let normal = conv.normal;
    conv.wheels = find_wheels(parts, &first.link, pins, normal, wheels);
    let with_parts = conv.wheels.iter().filter(|w| w.part.is_some()).count();
    for (wi, w) in conv.wheels.iter().enumerate() {
        if !w.known() && !w.on_run {
            conv.problems.push(ConveyorProblem::UnknownWheel { wheel: wi });
        }
    }
    if with_parts < 2 {
        conv.problems.push(ConveyorProblem::TooFewWheels);
    }
    if conv.wheels.len() >= 2 {
        let wheels: Vec<PathWheel> = conv.wheels.iter().map(PathWheel::from).collect();
        let r = conv.links.len() as f64 * pitch - ChainPath::new(&wheels, normal).length;
        conv.length_residual = Some(r);
        if r.abs() > 0.5 * pitch {
            conv.problems.push(ConveyorProblem::Length { residual: r });
        }
    }
    conv
}

/// Bends fitted with circles and matched to wheels, then wheels touching straight runs; in path
/// order.
fn find_wheels(parts: &[PartInst], link: &LinkR, pins: &[DVec3], normal: DVec3, index: &WheelIndex) -> Vec<ConveyorWheel> {
    let n = pins.len();
    let pitch = link.pitch;
    let turns: Vec<f64> = (0..n)
        .map(|k| {
            let (a, b, c) = (pins[(k + n - 1) % n], pins[k], pins[(k + 1) % n]);
            let (d0, d1) = ((b - a).normalize_or_zero(), (c - b).normalize_or_zero());
            d0.cross(d1).dot(normal).datan2(d0.dot(d1))
        })
        .collect();
    let bent = |k: usize| turns[k].abs() > BEND;
    // Bends: runs of pins turning the same way, walked from a straight pin so none is split.
    let start = (0..n).find(|&k| !bent(k) || turns[k].signum() != turns[(k + n - 1) % n].signum()).unwrap_or(0);
    let mut groups: Vec<Vec<usize>> = Vec::new();
    for s in 0..n {
        let k = (start + s) % n;
        if !bent(k) {
            continue;
        }
        let prev = (k + n - 1) % n;
        match groups.last_mut() {
            Some(g) if g.last() == Some(&prev) && turns[g[0]].signum() == turns[k].signum() => g.push(k),
            _ => groups.push(vec![k]),
        }
    }
    // Wheel features of this family in the loop's plane, and cylinders along its normal.
    let u = normal.any_orthonormal_vector();
    let v = normal.cross(u);
    // The plane through the pins' centroid (a sloppy first pin would tilt nothing but shift it).
    let o = pins.iter().sum::<DVec3>() / n as f64;
    let plane_feats: Vec<(u32, u32, DVec3, u32)> = index
        .features
        .iter()
        .filter(|(_, _, c, a)| a.dot(normal).abs() > PARALLEL_COS && (*c - o).dot(normal).abs() < PLANE_BAND)
        .filter_map(|&(p, f, c, _)| {
            let nl = link.links_per_rev(&parts[p as usize].data.features[f as usize])?;
            Some((p, f, c - normal * (c - o).dot(normal), nl))
        })
        .collect();
    let tol = (pitch * 0.5).max(4.0);
    // Cylinders along the normal that reach the plane band, inside the loop's box in the plane.
    let (mut lo, mut hi) = ((f64::MAX, f64::MAX), (f64::MIN, f64::MIN));
    for p in pins {
        let (x, y) = in_plane(*p, o, u, v);
        (lo, hi) = ((lo.0.min(x), lo.1.min(y)), (hi.0.max(x), hi.1.max(y)));
    }
    let axis_cyls: Vec<(u32, DVec3, f64)> = index
        .cylinders
        .iter()
        .filter(|(_, co, a, len)| {
            if a.dot(normal).abs() <= PARALLEL_COS {
                return false;
            }
            // Its span along the normal must reach the plane band.
            let (t0, t1) = ((*co - o).dot(normal), (*co + *a * *len - o).dot(normal));
            let (x, y) = in_plane(*co, o, u, v);
            t0.min(t1) < PLANE_BAND + 12.0
                && t0.max(t1) > -(PLANE_BAND + 12.0)
                && (lo.0 - tol..=hi.0 + tol).contains(&x)
                && (lo.1 - tol..=hi.1 + tol).contains(&y)
        })
        .map(|&(p, co, a, len)| (p, co, ((co + a * (len * 0.5)) - o).dot(normal)))
        .collect();
    let inside_loop = |q: DVec3| {
        // Winding number of the pin polygon round `q` in the plane.
        let (qx, qy) = in_plane(q, o, u, v);
        let mut wind = 0.0;
        for k in 0..n {
            let (ax, ay) = in_plane(pins[k], o, u, v);
            let (bx, by) = in_plane(pins[(k + 1) % n], o, u, v);
            wind += ((ax - qx) * (by - qy) - (ay - qy) * (bx - qx)).datan2((ax - qx) * (bx - qx) + (ay - qy) * (by - qy));
        }
        wind.abs() > PI
    };
    let mut used: Vec<(u32, u32)> = Vec::new();
    let mut out = Vec::new();
    for g in &groups {
        let wrap: f64 = g.iter().map(|&k| turns[k]).sum();
        let mut pts: Vec<DVec3> = g.iter().map(|&k| pins[k]).collect();
        if pts.len() < 3 {
            pts.insert(0, pins[(g[0] + n - 1) % n]);
            pts.push(pins[(g[g.len() - 1] + 1) % n]);
        }
        let xy: Vec<(f64, f64)> = pts.iter().map(|p| in_plane(*p, o, u, v)).collect();
        let Some((cx, cy, r)) = fit_circle(&xy) else { continue };
        let fit = o + u * cx + v * cy;
        let at_pin = g[g.len() / 2];
        let outside = wrap < 0.0;
        // A wheel feature of the family whose pin circle the bent pins lie on, else the one
        // nearest the fitted centre (a shallow bend fits poorly; sloppy models sit off-centre).
        let bent_pins: Vec<DVec3> = g.iter().map(|&k| pins[k]).collect();
        let radius_error = |c: DVec3, nl: u32| {
            let r = pin_circle_radius(pitch, nl);
            bent_pins.iter().map(|p| ((*p - c).reject_from(normal).length() - r).abs()).fold(0.0, f64::max)
        };
        // A bend into the loop wraps a wheel inside it; one out of it, a wheel outside (a
        // tensioner). The kink where a sagging run leaves a wheel turns out: not that wheel.
        let free = |p: u32, f: u32, c: DVec3| !used.contains(&(p, f)) && inside_loop(c) != outside;
        let feat = plane_feats
            .iter()
            .filter(|(p, f, c, nl)| free(*p, *f, *c) && radius_error(*c, *nl) < RADIUS_TOL.max(0.15 * pitch))
            .min_by(|a, b| radius_error(a.2, a.3).total_cmp(&radius_error(b.2, b.3)))
            .or_else(|| {
                plane_feats
                    .iter()
                    .filter(|(p, f, c, _)| free(*p, *f, *c) && c.distance(fit) < tol)
                    .min_by(|a, b| a.2.distance(fit).total_cmp(&b.2.distance(fit)))
            });
        if let Some(&(p, f, c, nl)) = feat {
            used.push((p, f));
            out.push(ConveyorWheel {
                part: Some(p),
                feature: Some(f),
                axis: Line3 { point: c, dir: normal },
                links_per_rev: f64::from(nl),
                pin_radius: pin_circle_radius(pitch, nl),
                outside,
                wrap: wrap.abs(),
                on_run: false,
                at_pin,
            });
            continue;
        }
        // An unknown wheel: the part on the axis nearest the plane.
        let near_axis = axis_cyls
            .iter()
            .filter(|(_, co, _)| (*co - fit).reject_from(normal).length() < tol)
            .min_by(|a, b| a.2.abs().total_cmp(&b.2.abs()));
        // With nothing on its axis, a bend is no wheel when it is a kink in the placed links
        // (shallow, or turning out of the loop: a tensioner has a part on its axis), or the middle
        // of a slack run hanging in a sag: well under a half turn, wide. Links wrapped round a
        // wheel with no data turn about half a turn tightly: an unknown wheel.
        let sag = wrap.abs() < SAG_WRAP && r > 2.0 * pitch;
        if near_axis.is_none() && (wrap.abs() < KINK || outside || sag) {
            continue;
        }
        let nl = PI / (pitch / (2.0 * r)).clamp(-1.0, 1.0).dasin();
        out.push(ConveyorWheel {
            part: near_axis.map(|x| x.0),
            feature: None,
            axis: Line3 { point: fit, dir: normal },
            links_per_rev: nl,
            pin_radius: r,
            outside,
            wrap: wrap.abs(),
            on_run: false,
            at_pin,
        });
    }
    // Wheels touching a straight run: their pin circle within RUN_TOUCH of a pin segment.
    for &(p, f, c, nl) in &plane_feats {
        // A part the chain already wraps (by another of its features) is not touched as well.
        if used.iter().any(|&(up, _)| up == p) {
            continue;
        }
        let rad = pin_circle_radius(pitch, nl);
        let touch = (0..n).find(|&k| {
            let (a, b) = (pins[k], pins[(k + 1) % n]);
            let d = b - a;
            let t = (c - a).dot(d) / d.length_squared();
            (0.0..=1.0).contains(&t) && ((c - (a + d * t)).length() - rad).abs() < RUN_TOUCH
        });
        if let Some(k) = touch {
            used.push((p, f));
            out.push(ConveyorWheel {
                part: Some(p),
                feature: Some(f),
                axis: Line3 { point: c, dir: normal },
                links_per_rev: f64::from(nl),
                pin_radius: rad,
                outside: !inside_loop(c),
                wrap: 0.0,
                on_run: true,
                at_pin: k,
            });
        }
    }
    out.sort_by_key(|w| w.at_pin);
    out
}

/// A wheel of a [`ChainPath`]: centre (in the plane), pin circle radius, links per revolution,
/// side, and (optional) the wrap the links make round it, to pick between the two arcs that
/// join the same tangents.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PathWheel {
    pub centre: DVec3,
    pub pin_radius: f64,
    pub links_per_rev: f64,
    pub outside: bool,
    pub wrap: Option<f64>,
}

impl From<&ConveyorWheel> for PathWheel {
    fn from(w: &ConveyorWheel) -> Self {
        PathWheel { centre: w.axis.point, pin_radius: w.pin_radius, links_per_rev: w.links_per_rev, outside: w.outside, wrap: Some(w.wrap) }
    }
}

#[derive(Debug, Clone, PartialEq)]
enum Piece {
    Line {
        a: DVec3,
        b: DVec3,
    },
    /// Round `centre` from `centre + start`, turning `sweep` radians about the normal; one
    /// pitch of the path parameter per `2π / N` of turn (`r_eff = N p / 2π`).
    Arc {
        centre: DVec3,
        start: DVec3,
        sweep: f64,
        r_eff: f64,
    },
    /// A slack run hanging between two wheels ([`ChainPath::sagged`]): points along it and the
    /// length up to each.
    Sag {
        pts: Vec<DVec3>,
        at: Vec<f64>,
    },
}

impl Piece {
    fn len(&self) -> f64 {
        match self {
            Piece::Line { a, b } => a.distance(*b),
            Piece::Arc { sweep, r_eff, .. } => sweep.abs() * r_eff,
            Piece::Sag { at, .. } => at.last().copied().unwrap_or(0.0),
        }
    }
}

/// A smooth run from `a` (leaving along `ta`) to `b` (arriving along `tb`): a cubic with both
/// tangents as long as the chord, sampled, with the length up to each sample.
fn hermite_run(a: DVec3, ta: DVec3, b: DVec3, tb: DVec3) -> (Vec<DVec3>, Vec<f64>) {
    let m = a.distance(b);
    let pts: Vec<DVec3> = (0..=SAG_SAMPLES)
        .map(|i| {
            let t = i as f64 / SAG_SAMPLES as f64;
            let (t2, t3) = (t * t, t * t * t);
            a * (2.0 * t3 - 3.0 * t2 + 1.0) + ta * (m * (t3 - 2.0 * t2 + t)) + b * (-2.0 * t3 + 3.0 * t2) + tb * (m * (t3 - t2))
        })
        .collect();
    let mut at = Vec::with_capacity(pts.len());
    let mut total = 0.0;
    for (i, p) in pts.iter().enumerate() {
        if i > 0 {
            total += p.distance(pts[i - 1]);
        }
        at.push(total);
    }
    (pts, at)
}

/// Slack (in links) a chain takes up evenly; from this much it hangs in a sag. The chain helper
/// sizes chains below it (whole links, tight by at most 1/16 of one), so only a chain given more
/// links sags.
pub const SAG_FROM: f64 = 15.0 / 16.0;
/// Points sampled along a sagging run.
const SAG_SAMPLES: usize = 96;

/// A run from `a` to `b` hanging `depth` towards `w` at its middle: its sample points and the
/// length up to each. It leaves both ends along the run (`16 d t² (1 − t)²`, level at the ends),
/// so the chain comes off each wheel smoothly, with no kink where it leaves the tight path.
fn sag_run(a: DVec3, b: DVec3, w: DVec3, depth: f64) -> (Vec<DVec3>, Vec<f64>) {
    let pts: Vec<DVec3> = (0..=SAG_SAMPLES)
        .map(|i| {
            let t = i as f64 / SAG_SAMPLES as f64;
            a.lerp(b, t) + w * (16.0 * depth * t * t * (1.0 - t) * (1.0 - t))
        })
        .collect();
    let mut at = Vec::with_capacity(pts.len());
    let mut total = 0.0;
    for (i, p) in pts.iter().enumerate() {
        if i > 0 {
            total += p.distance(pts[i - 1]);
        }
        at.push(total);
    }
    (pts, at)
}

/// The ideal path of a loop (S09 §2): tangent lines between the wheels' pin circles and arcs
/// round them, anticlockwise about `normal` (wheels wrapped from outside clockwise). It is
/// parametrised by link length: straight runs by distance, arcs by `N p / 2π` per radian, so
/// pins one pitch apart along it are one pitch apart in space on arcs too.
#[derive(Debug, Clone, PartialEq)]
pub struct ChainPath {
    pub normal: DVec3,
    pieces: Vec<Piece>,
    pub length: f64,
}

/// `v` (perpendicular to `n`) turned by `a` about `n`.
fn turn(v: DVec3, n: DVec3, a: f64) -> DVec3 {
    v * a.dcos() + n.cross(v) * a.dsin()
}

impl ChainPath {
    /// The path round `wheels` in order (at least two, centres in one plane).
    pub fn new(wheels: &[PathWheel], normal: DVec3) -> Self {
        let n = wheels.len();
        let u = normal.any_orthonormal_vector();
        let v = normal.cross(u);
        let rho = |w: &PathWheel| if w.outside { -w.pin_radius } else { w.pin_radius };
        // Direction of the tangent from wheel i to wheel i + 1 (angle from u about the normal).
        let theta: Vec<f64> = (0..n)
            .map(|i| {
                let d = wheels[(i + 1) % n].centre - wheels[i].centre;
                let (dx, dy) = (d.dot(u), d.dot(v));
                dy.datan2(dx) - ((rho(&wheels[(i + 1) % n]) - rho(&wheels[i])) / dx.dhypot(dy)).clamp(-1.0, 1.0).dasin()
            })
            .collect();
        let dir = |t: f64| u * t.dcos() + v * t.dsin();
        // Where the path runs in direction t on wheel w: its centre lies to the left (inside).
        let touch = |w: &PathWheel, t: f64| w.centre - normal.cross(dir(t)) * rho(w);
        let mut pieces = Vec::with_capacity(2 * n);
        for i in 0..n {
            let (a, b) = (&wheels[i], &wheels[(i + 1) % n]);
            pieces.push(Piece::Line { a: touch(a, theta[i]), b: touch(b, theta[i]) });
            // Round b from the incoming tangent's direction to the outgoing one: of the two
            // turns that do it, the one nearest the wrap (anticlockwise inside, clockwise outside).
            let s0 = (theta[(i + 1) % n] - theta[i]).rem_euclid(TAU);
            let sweep = match b.wrap {
                Some(w) => {
                    let want = if b.outside { -w } else { w };
                    if (s0 - want).abs() <= (s0 - TAU - want).abs() { s0 } else { s0 - TAU }
                }
                None if b.outside => s0 - TAU,
                None => s0,
            };
            let p = 2.0 * b.pin_radius * (PI / b.links_per_rev).dsin();
            pieces.push(Piece::Arc { centre: b.centre, start: touch(b, theta[i]) - b.centre, sweep, r_eff: b.links_per_rev * p / TAU });
        }
        let length = pieces.iter().map(Piece::len).sum();
        ChainPath { normal, pieces, length }
    }

    /// The point at path parameter `s` (taken modulo the length).
    pub fn point(&self, s: f64) -> DVec3 {
        let mut s = s.rem_euclid(self.length.max(1e-9));
        for piece in &self.pieces {
            let len = piece.len();
            if s <= len {
                return match piece {
                    Piece::Line { a, b } => a.lerp(*b, if len > 0.0 { s / len } else { 0.0 }),
                    Piece::Arc { centre, start, sweep, r_eff } => *centre + turn(*start, self.normal, sweep.signum() * s / r_eff),
                    Piece::Sag { pts, at } => {
                        let i = at.partition_point(|&x| x < s).clamp(1, pts.len() - 1);
                        let span = at[i] - at[i - 1];
                        pts[i - 1].lerp(pts[i], if span > 0.0 { (s - at[i - 1]) / span } else { 0.0 })
                    }
                };
            }
            s -= len;
        }
        self.point(0.0)
    }

    /// The path with `extra` more length (LDU) taken up by its lowest straight run, hanging
    /// towards `down` (model space: LDraw's +Y) between the same two ends and leaving them along
    /// the run, as slack in a chain gathers where gravity pulls it. A run seen end on to `down` (an upright chain) bows out of
    /// the loop. Unchanged without slack or straight runs.
    pub fn sagged(&self, extra: f64, down: DVec3) -> ChainPath {
        if extra <= 1e-6 {
            return self.clone();
        }
        // The lowest run (by its middle), the longer one of two level ones.
        let lowest = self
            .pieces
            .iter()
            .enumerate()
            .filter_map(|(i, p)| match p {
                Piece::Line { a, b } if a.distance(*b) > 1e-6 => Some((i, *a, *b)),
                _ => None,
            })
            .max_by(|x, y| {
                let key = |&(_, a, b): &(usize, DVec3, DVec3)| (((a + b) * 0.5).dot(down) * 10.0).round() / 10.0 + a.distance(b) * 1e-6;
                key(x).total_cmp(&key(y))
            });
        let Some((i, a, b)) = lowest else { return self.clone() };
        let t = (b - a).normalize();
        // Down across the run, in the chain's plane; else out of the loop (it runs anticlockwise:
        // the inside is to the left, `normal × t`).
        let across = (down - t * down.dot(t) - self.normal * down.dot(self.normal)).normalize_or_zero();
        let out_of_loop = -self.normal.cross(t).normalize();
        let w = if across.length_squared() > 0.5 { across } else { out_of_loop };
        // Hanging out of the loop (a bottom run), the chain leaves its wheels earlier and hangs
        // between them along their tangents, as a slack chain does.
        if w.dot(out_of_loop) > 0.5
            && let Some(path) = self.off_the_wheels(i, extra)
        {
            return path;
        }
        // Else (into the loop, or too much slack for the wheels' wraps) the run dips between its
        // own ends. The depth whose run is `extra` longer: halving between none and well past a V of that
        // length (the curve is shallower than a V of the same depth).
        let want = a.distance(b) + extra;
        let (mut lo, mut hi) = (0.0, (want * want / 4.0 - a.distance_squared(b) / 4.0).max(0.0).sqrt() * 4.0 + 1.0);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if *sag_run(a, b, w, mid).1.last().unwrap_or(&0.0) < want {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (pts, at) = sag_run(a, b, w, 0.5 * (lo + hi));
        let mut pieces = self.pieces.clone();
        pieces[i] = Piece::Sag { pts, at };
        let length = pieces.iter().map(Piece::len).sum();
        ChainPath { normal: self.normal, pieces, length }
    }

    /// Straight run `i` with `extra` more length: the chain leaves the wheel before it and meets
    /// the one after it a turn `φ` early and late (less wrap round each), and hangs between the
    /// two points along their tangents; `φ` is the turn that takes up `extra`. `None` when the
    /// run is not between two wheels' arcs or their wraps are too short for it.
    fn off_the_wheels(&self, i: usize, extra: f64) -> Option<ChainPath> {
        let n = self.pieces.len();
        let (ia, ib) = ((i + n - 1) % n, (i + 1) % n);
        let (
            Piece::Arc { centre: ca, start: sa, sweep: wa, r_eff: ra },
            Piece::Line { a, b },
            Piece::Arc { centre: cb, start: sb, sweep: wb, r_eff: rb },
        ) = (&self.pieces[ia], &self.pieces[i], &self.pieces[ib])
        else {
            return None;
        };
        let before = self.pieces[ia].len() + a.distance(*b) + self.pieces[ib].len();
        let nrm = self.normal;
        let build = |phi: f64| {
            let arc_a = Piece::Arc { centre: *ca, start: *sa, sweep: wa - wa.signum() * phi, r_eff: *ra };
            let start_b = turn(*sb, nrm, wb.signum() * phi);
            let arc_b = Piece::Arc { centre: *cb, start: start_b, sweep: wb - wb.signum() * phi, r_eff: *rb };
            let pa = *ca + turn(*sa, nrm, wa - wa.signum() * phi);
            let pb = *cb + start_b;
            // The path's direction there: round each wheel in its arc's sense.
            let ta = nrm.cross(pa - *ca).normalize_or_zero() * wa.signum();
            let tb = nrm.cross(pb - *cb).normalize_or_zero() * wb.signum();
            let (pts, at) = hermite_run(pa, ta, pb, tb);
            (arc_a, Piece::Sag { pts, at }, arc_b)
        };
        let gain = |phi: f64| {
            let (x, y, z) = build(phi);
            x.len() + y.len() + z.len() - before
        };
        let most = (wa.abs().min(wb.abs()) * 0.98).min(1.5);
        if gain(most) < extra {
            return None;
        }
        let (mut lo, mut hi) = (0.0, most);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if gain(mid) < extra {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let (x, y, z) = build(0.5 * (lo + hi));
        let mut pieces = self.pieces.clone();
        (pieces[ia], pieces[i], pieces[ib]) = (x, y, z);
        let length = pieces.iter().map(Piece::len).sum();
        Some(ChainPath { normal: nrm, pieces, length })
    }

    /// The path a chain of `slack` more length than this one (LDU, links of `pitch`) runs on: up
    /// to [`SAG_FROM`] of a link the slack is spread evenly round the loop (the play of the
    /// hinges, and what rounding to whole links leaves), from there it hangs in a sag
    /// ([`ChainPath::sagged`]). The chain helper and the simulation both lay links on it.
    pub fn hang(&self, slack: f64, pitch: f64, down: DVec3) -> ChainPath {
        if slack < SAG_FROM * pitch { self.clone() } else { self.sagged(slack, down) }
    }

    /// How far the path hangs below its tight run at the middle of its sag (LDU), 0 without one.
    pub fn sag_depth(&self) -> f64 {
        self.pieces
            .iter()
            .find_map(|p| match p {
                Piece::Sag { pts, .. } => {
                    let (a, b) = (pts[0], pts[pts.len() - 1]);
                    Some(pts[pts.len() / 2].distance(a.lerp(b, 0.5)))
                }
                _ => None,
            })
            .unwrap_or(0.0)
    }

    /// The path parameter of the point of the path nearest `p`.
    pub fn project(&self, p: DVec3) -> f64 {
        let (mut best, mut best_d, mut at) = (0.0, f64::MAX, 0.0);
        for piece in &self.pieces {
            let len = piece.len();
            let local = match piece {
                Piece::Line { a, b } => {
                    let d = *b - *a;
                    if d.length_squared() > 0.0 { ((p - *a).dot(d) / d.length_squared()).clamp(0.0, 1.0) * len } else { 0.0 }
                }
                Piece::Arc { centre, start, sweep, r_eff } => {
                    // Angle of p round the centre from the start, in the sweep's sense.
                    let q = (p - *centre).reject_from(self.normal);
                    let ang = self.normal.cross(*start).dot(q).datan2(start.dot(q)) * sweep.signum();
                    ang.rem_euclid(TAU).min(sweep.abs()) * r_eff
                }
                Piece::Sag { pts, at } => {
                    // The nearest point of the nearest sample segment.
                    let mut best = (f64::MAX, 0.0);
                    for k in 1..pts.len() {
                        let d = pts[k] - pts[k - 1];
                        let u = if d.length_squared() > 0.0 { ((p - pts[k - 1]).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
                        let dist = pts[k - 1].lerp(pts[k], u).distance(p);
                        if dist < best.0 {
                            best = (dist, at[k - 1] + u * (at[k] - at[k - 1]));
                        }
                    }
                    best.1
                }
            };
            let d = self.point(at + local).distance(p);
            if d < best_d {
                (best, best_d) = (at + local, d);
            }
            at += len;
        }
        best
    }
}

/// Fills the gaps of open runs: the distance from each free end to the nearest free pin of
/// another run.
fn open_gaps(out: &mut [Conveyor], links: &[WLink], nodes: &Nodes, ends: &[[usize; 2]], comps: &[Comp]) {
    let free: Vec<(usize, usize)> = comps
        .iter()
        .enumerate()
        .filter(|(_, c)| !c.closed && c.branches.is_empty())
        .flat_map(|(ci, c)| c.order.iter().flat_map(move |&i| ends[i].iter().map(move |&n| (ci, n))))
        .filter(|&(_, n)| nodes[n].3.len() == 1)
        .collect();
    for (ci, c) in comps.iter().enumerate() {
        if c.closed || !c.branches.is_empty() {
            continue;
        }
        let pitch = links[c.order[0]].link.pitch;
        let ends_here: Vec<(DVec3, Option<f64>)> = free
            .iter()
            .filter(|(fc, _)| *fc == ci)
            .map(|&(_, nd)| {
                let p = nodes[nd].0;
                let near = free
                    .iter()
                    .filter(|&&(oc, on)| oc != ci && nodes[on].1 == nodes[nd].1)
                    .map(|&(_, on)| nodes[on].0.distance(p))
                    .filter(|d| *d < 2.0 * pitch)
                    .fold(None, |m: Option<f64>, d| Some(m.map_or(d, |m| m.min(d))));
                (p, near)
            })
            .collect();
        out[ci].problems.insert(0, ConveyorProblem::Open { ends: ends_here });
    }
}

/// Attachments (non-link parts in the links' clusters), ganged conveyors and locked hinges.
fn attachments(out: &mut [Conveyor], g: &ConnectivityGraph) {
    let mut owner: HashMap<u32, (usize, usize)> = HashMap::new();
    for (ci, c) in out.iter().enumerate() {
        for (k, &p) in c.links.iter().enumerate() {
            owner.insert(p, (ci, k));
        }
    }
    for ci in 0..out.len() {
        let mut clusters: Vec<u32> = out[ci].links.iter().map(|&p| g.cluster_of[p as usize]).collect();
        clusters.sort_unstable();
        clusters.dedup();
        let (mut att, mut ganged, mut problems) = (Vec::new(), Vec::new(), Vec::new());
        for cl in clusters {
            let members = &g.clusters[cl as usize].parts;
            let mine: Vec<u32> = members.iter().copied().filter(|p| owner.get(p).is_some_and(|o| o.0 == ci)).collect();
            for &p in members {
                match owner.get(&p) {
                    Some(&(oc, _)) if oc != ci => {
                        if !ganged.contains(&oc) {
                            ganged.push(oc);
                        }
                    }
                    Some(_) => {}
                    None => att.push(p),
                }
            }
            if mine.len() >= 2 {
                let part = members.iter().copied().find(|p| !owner.contains_key(p)).unwrap_or(mine[0]);
                problems.push(ConveyorProblem::LocksHinge { part, links: (mine[0], mine[1]) });
            }
        }
        att.sort_unstable();
        ganged.sort_unstable();
        for &o in &ganged {
            if out[o].pitch != out[ci].pitch || out[o].links.len() != out[ci].links.len() {
                problems.push(ConveyorProblem::GangMismatch { other: o });
            }
        }
        let c = &mut out[ci];
        c.attachments = att;
        c.ganged = ganged;
        c.problems.extend(problems);
    }
}

/// Least-squares circle through 2D points (Kåsa): centre and radius.
fn fit_circle(p: &[(f64, f64)]) -> Option<(f64, f64, f64)> {
    // x² + y² + D x + E y + F = 0 by the normal equations.
    let mut m = [[0.0f64; 3]; 3];
    let mut rhs = [0.0f64; 3];
    for &(x, y) in p {
        let row = [x, y, 1.0];
        let b = -(x * x + y * y);
        for i in 0..3 {
            for j in 0..3 {
                m[i][j] += row[i] * row[j];
            }
            rhs[i] += row[i] * b;
        }
    }
    let mat = glam::DMat3::from_cols_array_2d(&m).transpose();
    if mat.determinant().abs() < 1e-9 {
        return None;
    }
    let s = mat.inverse() * DVec3::from(rhs);
    let (cx, cy) = (-s.x / 2.0, -s.y / 2.0);
    let r2 = cx * cx + cy * cy - s.z;
    (r2 > 0.0 && r2.is_finite()).then(|| (cx, cy, r2.sqrt()))
}

/// The chain couplings of the conveyors (`MeshKind::Chain`): in each closed loop, its first wheel
/// with a part to every other wheel with a part on another body; between ganged loops, their
/// first wheels. A wheel turning positively about the loop normal moves the links anticlockwise
/// about it (from inside; clockwise from outside), at `ω N p / 2π`; equal link speeds give
/// `ω_b = σ_a σ_b (N_a / N_b) ω_a` about the wheels' axes (`σ` = −1 for a wheel wrapped from
/// outside), times the sign between two ganged loops' normals.
pub(crate) fn chain_meshes(g: &ConnectivityGraph) -> Vec<crate::GearMesh> {
    fn first(c: &Conveyor) -> Option<&ConveyorWheel> {
        c.wheels.iter().find(|w| w.part.is_some())
    }
    use crate::{GearMesh, MeshKind, NO_FEATURE};
    let sigma = |w: &ConveyorWheel| if w.outside { -1.0 } else { 1.0 };
    let side = |w: &ConveyorWheel| (w.part.unwrap_or_default(), w.feature.unwrap_or(NO_FEATURE));
    let mesh = |ci: usize, a: &ConveyorWheel, b: &ConveyorWheel, ratio: f64| GearMesh {
        a: side(a),
        b: side(b),
        kind: MeshKind::Chain(ci as u32),
        ratio,
        contact: (a.axis.point + b.axis.point) * 0.5,
        phase_error: None,
        forced: false,
        axes: Some((a.axis, b.axis)),
    };
    let body = |w: &ConveyorWheel| w.part.map(|p| g.cluster_of[p as usize]);
    let mut out = Vec::new();
    for (ci, c) in g.conveyors.iter().enumerate() {
        if !c.closed {
            continue;
        }
        let Some(w0) = first(c) else { continue };
        for w in c.wheels.iter().filter(|w| w.part.is_some() && body(w) != body(w0)) {
            out.push(mesh(ci, w0, w, sigma(w0) * sigma(w) * w0.links_per_rev / w.links_per_rev));
        }
        // Ganged loops of the same pitch move with the lowest-numbered one.
        for &o in c.ganged.iter().filter(|&&o| o > ci) {
            let other = &g.conveyors[o];
            if !other.closed || other.pitch != c.pitch {
                continue;
            }
            let Some(wo) = first(other) else { continue };
            if body(wo) == body(w0) {
                continue;
            }
            let same_way = c.normal.dot(other.normal).signum();
            out.push(mesh(ci, w0, wo, same_way * sigma(w0) * sigma(wo) * w0.links_per_rev / wo.links_per_rev));
        }
    }
    out
}

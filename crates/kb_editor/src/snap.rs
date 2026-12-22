//! Connection-first snapping (S12 §5, editor plan E3).
//!
//! While a part or a selection (the *moving set*) follows the cursor, it snaps as in LDCad
//! (with the agreement of its author, Roland Melkert): the fixed connectors whose axis the
//! pointer's ray passes within the connector's radius plus 5 LDU are the targets, the nearest along the ray first,
//! hidden behind other parts or not. Each of the moving set's connectors within 30 LDU of where it
//! was picked up (as in Studio) is tried against them. Each compatible pair gives candidate poses:
//! the axes lined up, the moving set turned the least from the orientation the user chose (square
//! to the fixed part where that is about as near), and pushed in to a stop where the two
//! connectors' ends or whole hole lengths meet (a pin half-way, an axle flush) or, for an axle,
//! any 10 LDU slide step. On the nearest target, the stop putting the grabbed point nearest the
//! cursor wins, with a bonus per other connector of the set that engages there (a beam landing on
//! two pins beats one landing on one). A loose fit (an axle in a round hole, a pin in an axle
//! hole) loses [`SnapOptions::loose_fit_ldu`]: a gear goes onto an axle by its axle hole unless
//! the pointer is clearly nearer where one of its pin holes would put it. When the ray passes no
//! connector, nothing snaps: the part comes off.
//!
//! Studs: a part that takes studs gets anti-studs where its data declares sockets (LDCad's,
//! mostly), and in cells it leaves out that the part's own surface clearly takes a stud in
//! ([`kb_partdata::Surface`]). A part without declared sockets gets one per stud cell of its
//! footprint, where its surface can take a stud.

use glam::{DAffine3, DMat3, DQuat, DVec2, DVec3};
use kb_partdata::flex::EndFit;
use kb_partdata::{ConnKind, FeatureR, Gender, ResolvedPart, SecKind, Section};
use smol_str::SmolStr;
use std::collections::HashMap;
use std::sync::Arc;

/// A part for snapping: its pose, resolved connectors and local mesh bounds.
#[derive(Debug, Clone)]
pub struct SnapPart {
    pub xform: DAffine3,
    pub data: Arc<ResolvedPart>,
    pub bounds: Option<(DVec3, DVec3)>,
}

/// What a connector is, for snapping.
#[derive(Debug, Clone, PartialEq)]
pub enum PortKind {
    Male {
        sections: Vec<Section>,
    },
    Female {
        sections: Vec<Section>,
        caps: (bool, bool),
    },
    /// `origin`: the stud's base; `axis`: towards its tip.
    Stud,
    /// The bottom of a part where a stud goes; `axis` like the stud it takes.
    AntiStud,
}

/// A connector in some frame.
#[derive(Debug, Clone, PartialEq)]
pub struct Port {
    pub origin: DVec3,
    pub axis: DVec3,
    pub kind: PortKind,
    /// A grouped connector joins only its own group, an ungrouped one only ungrouped ones (the
    /// rule `kb_connect` connects by).
    pub group: Option<SmolStr>,
}

impl Port {
    pub fn length(&self) -> f64 {
        match &self.kind {
            PortKind::Male { sections } | PortKind::Female { sections, .. } => sections.iter().map(|s| s.length).sum(),
            _ => 0.0,
        }
    }

    pub(crate) fn moved(&self, x: &DAffine3) -> Port {
        Port {
            origin: x.transform_point3(self.origin),
            axis: (x.matrix3 * self.axis).normalize_or_zero(),
            kind: self.kind.clone(),
            group: self.group.clone(),
        }
    }

    /// Its radius (a stud's for studs and anti-studs).
    fn radius(&self) -> f64 {
        match &self.kind {
            PortKind::Male { sections } | PortKind::Female { sections, .. } => sections.iter().map(|s| s.radius).fold(0.0, f64::max),
            _ => 6.0,
        }
    }

    /// Its axis as a segment: (start, end); a stud's from its base to its tip.
    pub fn segment(&self) -> (DVec3, DVec3) {
        let len = match self.kind {
            PortKind::Stud | PortKind::AntiStud => STUD_HEIGHT,
            _ => self.length(),
        };
        (self.origin, self.origin + self.axis * len)
    }

    /// A point to show and score the connector by: its middle.
    pub fn middle(&self) -> DVec3 {
        self.origin + self.axis * (self.length() * 0.5)
    }
}

/// Stud cell size and a stud's height (LDU).
const STUD: f64 = 20.0;
const STUD_HEIGHT: f64 = 4.0;
/// The underside of a plate-high part, a little over (LDU; LDraw parts start at Y 0 on top).
const PLATE_BOTTOM: f64 = 8.5;
/// A plate's and a brick's height, a stud's width, and how far a part's clip or handle may hang
/// below its underside (LDU).
const PLATE: f64 = 8.0;
const BRICK: f64 = 24.0;
const STUD_ACROSS: f64 = 12.0;
const HANGS: f64 = 2.5;
/// Heights this close are one level (LDU).
const LEVEL: f64 = 0.4;

/// The connectors snapping uses, in the part's frame: its cylinders and studs, plus anti-studs.
/// A motor's output (a connector that spins) counts too: an axle goes into it.
pub fn ports(data: &ResolvedPart, bounds: Option<(DVec3, DVec3)>) -> Vec<Port> {
    let mut out: Vec<Port> = data
        .conns
        .iter()
        .filter_map(|c| {
            let kind = match &c.kind {
                ConnKind::Cyl { gender: Gender::Male, sections, .. } => PortKind::Male { sections: sections.clone() },
                ConnKind::Cyl { gender: Gender::Female, sections, caps, .. } => {
                    PortKind::Female { sections: sections.clone(), caps: *caps }
                }
                ConnKind::Stud { .. } => PortKind::Stud,
                ConnKind::Ball { .. } => return None,
            };
            Some(Port { origin: c.origin, axis: c.axis.normalize_or_zero(), kind, group: c.group.clone() })
        })
        .collect();
    // Anti-studs under parts that take studs (the rule `kb_connect` uses for stud contacts).
    if data.takes_studs() {
        out.extend(anti_studs(data, bounds).into_iter().map(|(origin, axis)| Port { origin, axis, kind: PortKind::AntiStud, group: None }));
    }
    out
}

/// Where studs go into the part, each with the way into it: the sockets its data declares, with
/// the places its data leaves out beside them ([`left_out`]). When it names none opening downwards,
/// places under the cells of its box, checked against its surface.
fn anti_studs(data: &ResolvedPart, bounds: Option<(DVec3, DVec3)>) -> Vec<(DVec3, DVec3)> {
    let mut out: Vec<(DVec3, DVec3)> = data.under.sockets.iter().map(|s| (s.at, s.axis.normalize_or(DVec3::NEG_Y))).collect();
    let below: Vec<DVec3> = out.iter().filter(|(_, axis)| axis.dot(DVec3::NEG_Y) > PARALLEL_COS).map(|&(at, _)| at).collect();
    let Some(b) = bounds else { return out };
    let more = if below.is_empty() { on_surface(data, from_box(data, b)) } else { left_out(data, b, &below) };
    out.extend(more.into_iter().map(|at| (at, DVec3::NEG_Y)));
    out
}

/// Cells of the box the data declares no socket in (`below`: those it does) though the part's
/// surface clearly takes a stud there, level with its base or with a declared socket. LDCad leaves some
/// out (the inner cells of a brick with an open centre); any other level is more likely the curve
/// under an arch than a place for a stud.
fn left_out(data: &ResolvedPart, bounds: (DVec3, DVec3), below: &[DVec3]) -> Vec<DVec3> {
    let Some(surface) = data.under.surface.as_deref().filter(|_| data.under.check) else { return Vec::new() };
    from_box(data, bounds)
        .into_iter()
        .filter(|p| !below.iter().any(|q| (q.x - p.x).abs() < 1.0 && (q.z - p.z).abs() < 1.0))
        .filter_map(|p| {
            let y = surface.clear_stud_level(p.x, p.z)?;
            let level = (y - bounds.1.y).abs() < LEVEL || below.iter().any(|q| (y - q.y).abs() < LEVEL);
            level.then_some(DVec3::new(p.x, y, p.z))
        })
        .collect()
}

/// The places worked out from the box (`at`), each moved to the level its part's surface takes a
/// stud at, and left out where it takes none (the air under an arch). A surface that takes a stud
/// at none of them says nothing: an underside of an unusual shape keeps the box's places.
fn on_surface(data: &ResolvedPart, at: Vec<DVec3>) -> Vec<DVec3> {
    let Some(surface) = data.under.surface.as_deref().filter(|_| data.under.check) else { return at };
    let found: Vec<DVec3> = at.iter().filter_map(|p| surface.stud_level(p.x, p.z).map(|y| DVec3::new(p.x, y, p.z))).collect();
    if found.is_empty() { at } else { found }
}

/// Where studs would go by the part's box: one per stud cell of its bottom face.
fn from_box(data: &ResolvedPart, (lo, hi): (DVec3, DVec3)) -> Vec<DVec3> {
    let cells = |a: f64, b: f64| {
        let n = ((b - a) / STUD).round();
        (n >= 1.0 && ((b - a) - n * STUD).abs() < 1.0).then_some(n as usize)
    };
    match (cells(lo.x, hi.x), cells(lo.z, hi.z)) {
        (Some(nx), Some(nz)) if nx * nz <= 256 => {
            let grid: Vec<DVec3> = (0..nx)
                .flat_map(|i| (0..nz).map(move |k| (i, k)))
                .map(|(i, k)| DVec3::new(lo.x + STUD * (i as f64 + 0.5), hi.y, lo.z + STUD * (k as f64 + 0.5)))
                .collect();
            // A plate-high 2 x 2 part with one socket under it, off those cells, sits on that
            // stud alone (a dish). Not larger parts (a round plate's middle hole comes with
            // real anti-studs round it) nor taller ones (a 2 x 2 slope's socket is the tube
            // between four studs).
            let sockets = under_sockets(data, hi.y);
            let lone =
                (nx, nz) == (2, 2) && hi.y <= PLATE_BOTTOM && sockets.len() == 1 && !grid.iter().any(|g| g.distance(sockets[0]) < 1.0);
            if lone { sockets } else { grid }
        }
        (Some(_), Some(_)) => Vec::new(),
        _ => off_grid_anti_studs(data, (lo, hi)),
    }
}

/// Where studs go under a part whose box is not a whole number of stud cells.
///
/// With studs on top (a plate with a handle or a clip, its box reaching past its cells): one
/// under each of the topmost studs, a plate or a brick down. Nowhere when the box ends at neither
/// (a bracket's flange hanging down): where its underside is, the box does not say. A clip may
/// hang a little below it.
///
/// Without studs on top and no wider than a cell (an antenna, a minifig leg with its stud at the
/// back): one at its one socket, or the middle of its bottom.
fn off_grid_anti_studs(data: &ResolvedPart, (lo, hi): (DVec3, DVec3)) -> Vec<DVec3> {
    let studs = data.conns.iter().filter(|c| matches!(c.kind, ConnKind::Stud { .. }));
    let upright: Vec<DVec3> = studs.filter(|c| c.axis.normalize_or_zero().dot(DVec3::NEG_Y) > PARALLEL_COS).map(|c| c.origin).collect();
    if let Some(top) = upright.iter().map(|o| o.y).min_by(f64::total_cmp) {
        let deep = [PLATE, BRICK].into_iter().find(|d| (-0.5..=HANGS).contains(&(hi.y - top - d)));
        return deep.map_or_else(Vec::new, |d| upright.iter().filter(|o| o.y - top < 0.5).map(|o| DVec3::new(o.x, top + d, o.z)).collect());
    }
    let narrow = |v: f64| (STUD_ACROSS..=STUD + 0.5).contains(&v);
    if !narrow(hi.x - lo.x) || !narrow(hi.z - lo.z) {
        return Vec::new();
    }
    match under_sockets(data, hi.y)[..] {
        [socket] => vec![socket],
        _ => vec![DVec3::new((lo.x + hi.x) * 0.5, hi.y, (lo.z + hi.z) * 0.5)],
    }
}

/// Whether the part has anti-studs, declared or worked out from its `bounds`.
pub fn has_anti_studs(data: &ResolvedPart, bounds: (DVec3, DVec3)) -> bool {
    ports(data, Some(bounds)).iter().any(|p| p.kind == PortKind::AntiStud)
}

/// Where the part's round sockets open downwards at its underside (`bottom`: the Y of its bounds).
fn under_sockets(data: &ResolvedPart, bottom: f64) -> Vec<DVec3> {
    data.conns
        .iter()
        .filter(|c| {
            matches!(&c.kind, ConnKind::Cyl { gender: Gender::Female, sections, .. }
            if sections.first().is_some_and(|s| s.kind == SecKind::Round && (s.radius - 6.0).abs() < 0.5))
        })
        .filter(|c| c.axis.normalize_or_zero().dot(DVec3::NEG_Y) > 0.99 && (c.origin.y - bottom).abs() < 0.5)
        .map(|c| c.origin)
        .collect()
}

/// A fixed connector in the model.
#[derive(Debug, Clone)]
struct WorldPort {
    part: u32,
    port: Port,
    /// The part's rotation (orientations are squared to it).
    rot: DMat3,
}

/// The fixed parts' connectors, on a grid.
#[derive(Debug, Clone, Default)]
pub struct SnapWorld {
    ports: Vec<WorldPort>,
    grid: HashMap<(i32, i32, i32), Vec<u32>>,
    /// Connectors hidden behind other parts in the view: not snapped to (empty: none known).
    hidden: Vec<bool>,
    /// The fixed parts' gears: a gear snapped beside one turns to the tooth phase.
    gears: Vec<kb_connect::WorldGear>,
    /// The track laid among the fixed parts: its centre lines (pieces joined end to end), and
    /// each track part's own line, to name the part a train is set on.
    tracks: Vec<kb_connect::PathLine>,
    track_pieces: Vec<(u32, kb_connect::PathLine)>,
}

const CELL: f64 = 20.0;

fn cell_of(p: DVec3) -> (i32, i32, i32) {
    ((p.x / CELL).floor() as i32, (p.y / CELL).floor() as i32, (p.z / CELL).floor() as i32)
}

impl SnapWorld {
    /// `parts[i]` is part `i`; `None` parts (the moving set) are left out.
    pub fn build(parts: &[Option<SnapPart>]) -> Self {
        let mut w = SnapWorld::default();
        for (i, p) in parts.iter().enumerate() {
            let Some(p) = p else { continue };
            for port in ports(&p.data, p.bounds) {
                w.add(WorldPort { part: i as u32, port: port.moved(&p.xform), rot: p.xform.matrix3 });
            }
            w.gears.extend(kb_connect::part_gears(i as u32, p.xform, &p.data));
        }
        let inst = |p: &SnapPart| kb_connect::PartInst { xform: p.xform, data: p.data.clone(), bounds: p.bounds };
        let laid: Vec<(u32, kb_connect::PartInst)> = parts
            .iter()
            .enumerate()
            .filter_map(|(i, p)| {
                p.as_ref().filter(|p| p.data.features.iter().any(|f| matches!(f, FeatureR::Track { .. }))).map(|p| (i as u32, inst(p)))
            })
            .collect();
        for (i, p) in &laid {
            w.track_pieces.extend(kb_connect::track_paths(std::slice::from_ref(p)).0.into_iter().map(|l| (*i, l)));
        }
        w.tracks = kb_connect::track_paths(&laid.into_iter().map(|(_, p)| p).collect::<Vec<_>>()).0;
        w
    }

    fn add(&mut self, wp: WorldPort) {
        let k = self.ports.len() as u32;
        let len = wp.port.length();
        let n = (len / 10.0).ceil().max(0.0) as usize;
        let mut seen = Vec::new();
        for s in 0..=n {
            let p = wp.port.origin + wp.port.axis * (len * s as f64 / n.max(1) as f64);
            let c = cell_of(p);
            if !seen.contains(&c) {
                seen.push(c);
                self.grid.entry(c).or_default().push(k);
            }
        }
        self.ports.push(wp);
    }

    pub fn len(&self) -> usize {
        self.ports.len()
    }

    /// Adds a connector of part `part` (model space), turned as `rot` (orientations are squared
    /// to it): one the part has no data for, such as a flexible axle's along its bent path.
    /// Returns its target index.
    pub fn add_port(&mut self, part: u32, port: Port, rot: DMat3) -> u32 {
        let k = self.ports.len() as u32;
        self.add(WorldPort { part, port, rot });
        if !self.hidden.is_empty() {
            self.hidden.push(false);
        }
        k
    }

    /// The part connector `target` belongs to.
    pub fn port_part(&self, target: u32) -> Option<u32> {
        self.ports.get(target as usize).map(|wp| wp.part)
    }

    /// The axis of fixed connector `target` (a candidate's), model space.
    pub fn axis(&self, target: u32) -> Option<DVec3> {
        self.ports.get(target as usize).map(|wp| wp.port.axis)
    }

    /// Fixed connector `target`, model space.
    pub fn port(&self, target: u32) -> Option<&Port> {
        self.ports.get(target as usize).map(|wp| &wp.port)
    }

    /// Marks each fixed connector hidden or not: `hidden` gets its start, middle and end (model
    /// space; a stud's base, and its tip twice) and says whether all of them are out of sight.
    pub fn set_hidden(&mut self, hidden: impl Fn([DVec3; 3]) -> bool) {
        self.hidden = self
            .ports
            .iter()
            .map(|wp| {
                let p = &wp.port;
                let end = match p.kind {
                    PortKind::Stud => p.origin + p.axis * STUD_HEIGHT,
                    _ => p.origin + p.axis * p.length(),
                };
                hidden([p.origin, if p.kind == PortKind::Stud { end } else { p.middle() }, end])
            })
            .collect();
    }

    /// The index of part `part`'s connector `k` (as [`ports`] lists them) among the fixed ones.
    pub fn port_of(&self, part: u32, k: usize) -> Option<u32> {
        self.ports.iter().enumerate().filter(|(_, wp)| wp.part == part).nth(k).map(|(i, _)| i as u32)
    }

    /// How many fixed connectors are hidden.
    pub fn hidden_count(&self) -> usize {
        self.hidden.iter().filter(|h| **h).count()
    }

    /// Hidden and all fixed connectors per kind (studs, anti-studs, male, female), for logs.
    pub fn hidden_by_kind(&self) -> [(&'static str, usize, usize); 4] {
        let mut out = [("studs", 0, 0), ("anti-studs", 0, 0), ("male", 0, 0), ("female", 0, 0)];
        for (i, wp) in self.ports.iter().enumerate() {
            let k = match wp.port.kind {
                PortKind::Stud => 0,
                PortKind::AntiStud => 1,
                PortKind::Male { .. } => 2,
                PortKind::Female { .. } => 3,
            };
            out[k].1 += usize::from(self.is_hidden(i));
            out[k].2 += 1;
        }
        out
    }

    fn is_hidden(&self, i: usize) -> bool {
        self.hidden.get(i).copied().unwrap_or(false)
    }

    pub fn is_empty(&self) -> bool {
        self.ports.is_empty()
    }

    /// Fixed connectors near a point (its cell and the ones around).
    fn near(&self, p: DVec3) -> impl Iterator<Item = u32> + '_ {
        let (x, y, z) = cell_of(p);
        (-1..=1)
            .flat_map(move |dx| (-1..=1).flat_map(move |dy| (-1..=1).map(move |dz| (x + dx, y + dy, z + dz))))
            .flat_map(|c| self.grid.get(&c).into_iter().flatten().copied())
    }
}

/// How the screen maps to the model.
pub trait View {
    /// The pixel a model point lands on (`None` behind the camera).
    fn screen(&self, p: DVec3) -> Option<DVec2>;
    /// The camera ray through a pixel: (origin, unit direction).
    fn ray(&self, px: DVec2) -> (DVec3, DVec3);
}

/// The moving set: parts in the anchor's frame (the first part's frame for one part).
#[derive(Debug, Clone)]
pub struct Moving {
    pub parts: Vec<SnapPart>,
    /// Every connector of the moving set in the anchor frame, with its part.
    ports: Vec<(usize, Port)>,
    /// Where on the handle the set was picked up (anchor frame); its middle when unset.
    pub grab: Option<DVec3>,
}

impl Moving {
    pub fn new(parts: Vec<SnapPart>) -> Self {
        let ports = parts
            .iter()
            .enumerate()
            .flat_map(|(i, p)| ports(&p.data, p.bounds).into_iter().map(move |port| (i, port.moved(&p.xform))))
            .collect();
        Self { parts, ports, grab: None }
    }

    /// Records where on connector `handle` (at `pose`) the pixel `px` grabs it: the point of the
    /// connector's axis nearest the pointer's ray (an axle grabbed at its end slides by its end).
    pub fn grab_at(&mut self, handle: usize, pose: &DAffine3, view: &dyn View, px: DVec2) {
        let Some((_, p)) = self.ports.get(handle) else { return };
        let (a, dir, len) = (pose.transform_point3(p.origin), (pose.matrix3 * p.axis).normalize_or_zero(), p.length());
        let (o, d) = view.ray(px);
        // Closest points of two lines: the segment's parameter, clamped to it.
        let w = a - o;
        let (b, dd, e) = (dir.dot(d), d.dot(w), dir.dot(w));
        let den = 1.0 - b * b;
        let t = if den.abs() < 1e-9 { 0.0 } else { (b * dd - e) / den };
        let point = a + dir * t.clamp(0.0, len);
        self.grab = Some(pose.inverse().transform_point3(point));
    }

    /// The lowest point (largest Y, LDraw's down) of the moving set's mesh bounds at `pose`.
    pub fn lowest(&self, pose: &DAffine3) -> Option<f64> {
        let mut y: Option<f64> = None;
        for p in &self.parts {
            let Some((a, b)) = p.bounds else { continue };
            let x = *pose * p.xform;
            for i in 0..8 {
                let c =
                    DVec3::new(if i & 1 == 0 { a.x } else { b.x }, if i & 2 == 0 { a.y } else { b.y }, if i & 4 == 0 { a.z } else { b.z });
                let v = x.transform_point3(c).y;
                y = Some(y.map_or(v, |w| w.max(v)));
            }
        }
        y
    }

    /// On the floor: how far to shift the set (X, Z) so its anti-studs sit on the stud grid
    /// (stud centres at 10 + 20k LDU, as on a baseplate at the origin), as Studio's ghost studs
    /// place it. `None` when it has no upright anti-studs. The anti-stud nearest the grabbed point
    /// is the one aligned.
    pub fn stud_offset(&self, pose: &DAffine3) -> Option<DVec2> {
        let up = |p: &Port| (pose.matrix3 * p.axis).dot(DVec3::NEG_Y) > PARALLEL_COS;
        let grab = self.grab.unwrap_or(DVec3::ZERO);
        let a = self
            .ports
            .iter()
            .filter(|(_, p)| p.kind == PortKind::AntiStud && up(p))
            .min_by(|a, b| a.1.origin.distance(grab).total_cmp(&b.1.origin.distance(grab)))?;
        let w = pose.transform_point3(a.1.origin);
        let cell = |v: f64| ((v - STUD * 0.5) / STUD).round() * STUD + STUD * 0.5 - v;
        Some(DVec2::new(cell(w.x), cell(w.z)))
    }

    pub fn port_count(&self) -> usize {
        self.ports.len()
    }

    /// Moving connector `i`, in the anchor frame.
    pub fn port(&self, i: usize) -> Option<&Port> {
        self.ports.get(i).map(|(_, p)| p)
    }

    /// The connector nearest a pixel at `pose` (the grabbed one), for the handle.
    pub fn nearest_port(&self, pose: &DAffine3, view: &dyn View, px: DVec2) -> Option<usize> {
        self.ports
            .iter()
            .enumerate()
            .filter_map(|(i, (_, p))| Some((i, view.screen(pose.transform_point3(p.middle()))?.distance(px))))
            .min_by(|a, b| a.1.total_cmp(&b.1))
            .map(|(i, _)| i)
    }

    /// The default handle: the connector closest to the moving set's middle.
    pub fn default_port(&self) -> Option<usize> {
        let c = self.parts.iter().map(|p| p.xform.translation).sum::<DVec3>() / self.parts.len().max(1) as f64;
        self.ports.iter().enumerate().min_by(|a, b| a.1.1.middle().distance(c).total_cmp(&b.1.1.middle().distance(c))).map(|(i, _)| i)
    }
}

/// A pose the moving set can snap to.
#[derive(Debug, Clone)]
pub struct Candidate {
    /// The anchor's pose in the model.
    pub pose: DAffine3,
    /// The moving connector used.
    pub handle: usize,
    /// The fixed part it connects to, and the fixed connector (what `stick` names).
    pub part: u32,
    pub target: u32,
    /// Moving connectors that engage at this pose (the handle included).
    pub matches: u32,
    pub score: f64,
    /// Where the connection is (model space), for the overlay.
    pub point: DVec3,
}

/// Snapping settings: how it picks and weighs candidates. Saved in the app's settings and
/// adjustable live in its developer mode.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct SnapOptions {
    /// A fixed connector is a target while the pointer's ray passes within its radius plus this
    /// of its axis (LDU; LDCad's 5).
    pub pick_margin_ldu: f64,
    /// At most this many fixed connectors (the nearest along the ray) are tried.
    pub max_targets: usize,
    /// Moving connectors further than this from where the set was picked up are not tried (LDU),
    /// as in Studio: a long beam connects by the end it is held at.
    pub grab_reach_ldu: f64,
    /// Pixels a candidate gains per connector of the set that engages (a beam on two pins beats
    /// one on one), on the same fixed connector.
    pub per_match_px: f64,
    /// How much nearer a loose fit (an axle in a round hole, a pin in an axle hole) must put the
    /// grabbed point to win over a keyed one (LDU at the set's depth): a gear goes onto an axle
    /// by its axle hole.
    pub loose_fit_ldu: f64,
}

impl Default for SnapOptions {
    fn default() -> Self {
        Self { pick_margin_ldu: 5.0, max_targets: 24, grab_reach_ldu: 30.0, per_match_px: 30.0, loose_fit_ldu: 15.0 }
    }
}

/// Candidates checked for other engaged connectors (the best placed).
const MAX_CHECKED: usize = 48;
const MIN_OVERLAP: f64 = 1.0;
const PARALLEL_COS: f64 = 0.9998;
/// A part held lined up with a connector turns up to this (degrees) about it to lie square to the
/// part it joins: a little over 45°, so a quarter turn from the arrow keys always gets there, and
/// no more, so hovering near other connectors doesn't swing it round.
const SQUARE_TURN: f64 = 50.0;
const COLINEAR: f64 = 0.5;

/// The candidates for the moving set under `cursor`, best first, as LDCad picks: the fixed
/// connectors the pointer's ray passes near ([`ray_targets`]), the nearest along the ray first; on
/// each, the stops that put the grabbed point nearest the cursor. The set turns to fit, the least
/// from `current` (the orientation the user chose, square to the fixed part where that is about
/// as near; never the last snapped pose, or the choice between orientations would feed back on
/// itself and flip). `handle`: the grabbed connector. `roll`: quarter turns about the connection
/// axis (the arrow keys). Nothing under the pointer: no candidates (the part comes off).
#[allow(clippy::too_many_arguments)]
pub fn candidates(
    world: &SnapWorld,
    moving: &Moving,
    current: &DAffine3,
    cursor: DVec2,
    view: &dyn View,
    handle: Option<usize>,
    roll: i32,
    opt: SnapOptions,
) -> Vec<Candidate> {
    // Pixels per LDU at the set's depth (one pixel per LDU when the set is behind the camera).
    let per_ldu = {
        let p = current.translation;
        let side = view.ray(cursor).1.cross(DVec3::Y).try_normalize().unwrap_or(DVec3::X);
        match (view.screen(p), view.screen(p + side * 20.0)) {
            (Some(a), Some(b)) => a.distance(b) / 20.0,
            _ => 1.0,
        }
    };
    let loose = opt.loose_fit_ldu * per_ldu;
    // A track piece over a track end joins it end to end, before the studs on that end.
    let track = moving.ports.iter().any(|(_, p)| is_track(p));
    let tier = |t: u32| u32::from(track && !is_track(&world.ports[t as usize].port));
    let mut targets = ray_targets(world, view.ray(cursor), opt.pick_margin_ldu, usize::MAX);
    targets.sort_by_key(|t| tier(t.0));
    targets.truncate(opt.max_targets);
    // The grabbed point: where the handle was picked up, else its middle (else each connection's
    // own point).
    let grab = moving.grab.or_else(|| handle.and_then(|h| moving.ports.get(h)).map(|(_, p)| p.middle()));
    // Only the connectors near the grabbed point (the nearest one when none is that near).
    let near_grab = |p: &Port| grab.map_or(0.0, |g| segment_distance(p, g));
    let closest = moving.ports.iter().map(|(_, p)| near_grab(p)).fold(f64::INFINITY, f64::min);
    let reach = opt.grab_reach_ldu.max(closest);
    // Targets at about one depth (within 1 LDU, as the holes of a beam seen face on) rank alike:
    // between them the fit and the pointer decide.
    let mut rank = 0;
    let ranks: Vec<u32> = targets
        .iter()
        .enumerate()
        .map(|(i, t)| {
            if i > 0 && (t.1 - targets[i - 1].1 > 1.0 || tier(t.0) != tier(targets[i - 1].0)) {
                rank += 1;
            }
            rank
        })
        .collect();
    let mut out: Vec<Candidate> = Vec::new();
    for (&(ti, _), &rank) in targets.iter().zip(&ranks) {
        let wp = &world.ports[ti as usize];
        for (mi, (_, mp)) in moving.ports.iter().enumerate() {
            // Either end of a track piece can join, wherever it is held: the grabbed point
            // nearest the pointer picks the end (and so which way a curve turns).
            if near_grab(mp) > reach && !is_track(mp) {
                continue;
            }
            for pose in poses(mp, wp, current, roll, -1.0) {
                let point = pose.transform_point3(mp.middle());
                let grabbed = grab.map_or(point, |g| pose.transform_point3(g));
                let Some(px) = view.screen(grabbed) else { continue };
                // The connector nearest along the ray wins; on it, the stop nearest the pointer.
                let score = -1e6 * f64::from(rank) - px.distance(cursor) - loose * looseness(&mp.moved(&pose), &wp.port);
                out.push(Candidate { pose, handle: mi, part: wp.part, target: ti, matches: 1, score, point });
            }
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out.truncate(MAX_CHECKED);
    for c in &mut out {
        // A gear beside a gear turns about its connection to the tooth phase, unless that takes
        // other connectors of the set out.
        if let Some(phased) = in_mesh(world, moving, c)
            && engaged(world, moving, &phased) >= engaged(world, moving, &c.pose)
        {
            c.pose = phased;
        }
        c.matches = engaged(world, moving, &c.pose).max(1);
        c.score += opt.per_match_px * f64::from(c.matches);
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    // The same pose reached through several connector pairs counts once.
    let mut kept: Vec<Candidate> = Vec::new();
    for c in out {
        if !kept.iter().any(|k| same_pose(&k.pose, &c.pose)) {
            kept.push(c);
        }
    }
    // A train (anything with rail wheels) over track sets on it first; `Tab` gives the rest.
    if let Some(c) = rail_candidate(world, moving, current, view.ray(cursor)) {
        kept.insert(0, c);
    }
    kept
}

/// Without a camera (an agent's mate): every pose joining moving connector `handle` to fixed
/// connector `target`, either way round, turned `roll` quarter turns about the connection, at
/// each stop along it. A gear beside a fixed gear turns to mesh. Best first: the most connectors
/// engaged, then the moving connector's middle nearest the fixed one's. `matches` counts them.
pub fn mate(world: &SnapWorld, moving: &Moving, handle: usize, target: u32, roll: i32) -> Vec<Candidate> {
    let (Some((_, mp)), Some(wp)) = (moving.ports.get(handle), world.ports.get(target as usize)) else { return Vec::new() };
    // Start square, and turned end for end, so both ways round are offered.
    let across = mp.axis.any_orthonormal_vector();
    let flipped = DAffine3::from_mat3(DMat3::from_axis_angle(across, std::f64::consts::PI));
    let mut out: Vec<Candidate> = Vec::new();
    for current in [DAffine3::IDENTITY, flipped] {
        for pose in poses(mp, wp, &current, roll, -1.0) {
            let point = pose.transform_point3(mp.middle());
            let mut c = Candidate { pose, handle, part: wp.part, target, matches: 0, score: 0.0, point };
            if let Some(phased) = in_mesh(world, moving, &c)
                && engaged(world, moving, &phased) >= engaged(world, moving, &c.pose)
            {
                c.pose = phased;
            }
            c.matches = engaged(world, moving, &c.pose).max(1);
            c.score = f64::from(c.matches) * 1000.0 - point.distance(wp.port.middle());
            if !out.iter().any(|k| same_pose(&k.pose, &c.pose)) {
                out.push(c);
            }
        }
    }
    out.sort_by(|a, b| b.score.total_cmp(&a.score));
    out
}

/// LDCad's pick: the fixed connectors whose axis the pointer's ray passes within the connector's
/// radius + `margin` LDU, nearest along the ray first, at most `max`. Hidden ones count: the nearest wins.
fn ray_targets(world: &SnapWorld, (o, d): (DVec3, DVec3), margin: f64, max: usize) -> Vec<(u32, f64)> {
    let mut targets: Vec<(u32, f64)> = world
        .ports
        .iter()
        .enumerate()
        .filter_map(|(i, wp)| {
            let (a, b) = wp.port.segment();
            let (dist, depth) = ray_segment(o, d, a, b);
            (dist <= wp.port.radius() + margin).then_some((i as u32, depth))
        })
        .collect();
    targets.sort_by(|a, b| a.1.total_cmp(&b.1));
    targets.truncate(max);
    targets
}

/// How near a ray (origin, unit direction) passes a segment, and how far along the ray.
fn ray_segment(o: DVec3, d: DVec3, a: DVec3, b: DVec3) -> (f64, f64) {
    let u = b - a;
    let len2 = u.length_squared();
    let w = a - o;
    // Closest points of the two lines, the segment's clamped to it and the ray's to ahead.
    let (bu, dw, uw) = (d.dot(u), d.dot(w), u.dot(w));
    let den = len2 - bu * bu;
    let mut s = if len2 < 1e-12 || den.abs() < 1e-9 { 0.0 } else { ((bu * dw - uw) / den).clamp(0.0, 1.0) };
    let mut t = (dw + bu * s).max(0.0);
    if len2 >= 1e-12 {
        s = ((o + d * t - a).dot(u) / len2).clamp(0.0, 1.0);
        t = (a + u * s - o).dot(d).max(0.0);
    }
    let p = a + u * s;
    (p.distance(o + d * t), t)
}

/// Candidate `c` turned about its connection so a gear of the moving set meets a fixed gear it
/// meshes with tooth to gap (S04 §6, S12 §5). Only a gear on the connection's axis turns this way
/// (one put on by a pin hole off its axis would come off); `None` when no gear meshes, or the
/// teeth already interleave.
fn in_mesh(world: &SnapWorld, moving: &Moving, c: &Candidate) -> Option<DAffine3> {
    if world.gears.is_empty() {
        return None;
    }
    let (_, hp) = moving.ports.get(c.handle)?;
    let axis = kb_connect::Line3 { point: c.pose.transform_point3(hp.origin), dir: (c.pose.matrix3 * hp.axis).normalize_or_zero() };
    for p in &moving.parts {
        for g in kb_connect::part_gears(0, c.pose * p.xform, &p.data) {
            if !g.line().same_as(&axis, 0.5) {
                continue;
            }
            for f in &world.gears {
                let Some(turn) = kb_connect::spur_turn(f, &g) else { continue };
                if turn.abs() <= 0.02 * std::f64::consts::TAU / f64::from(g.teeth) {
                    return None;
                }
                let about =
                    DAffine3::from_translation(g.center) * DAffine3::from_axis_angle(g.axis, turn) * DAffine3::from_translation(-g.center);
                return Some(about * c.pose);
            }
        }
    }
    None
}

fn same_pose(a: &DAffine3, b: &DAffine3) -> bool {
    a.translation.distance(b.translation) < 0.05 && (a.matrix3 - b.matrix3).to_cols_array().iter().all(|v| v.abs() < 1e-4)
}

/// The 24 rotations that keep a frame square.
fn square_rotations() -> Vec<DMat3> {
    let axes = [DVec3::X, DVec3::NEG_X, DVec3::Y, DVec3::NEG_Y, DVec3::Z, DVec3::NEG_Z];
    let mut out = Vec::new();
    for &a in &axes {
        for &b in &axes {
            if a.dot(b).abs() < 0.5 {
                out.push(DMat3::from_cols(a, b, a.cross(b)));
            }
        }
    }
    out
}

/// How far apart two rotations are (0: the same).
fn rot_distance(a: &DMat3, b: &DMat3) -> f64 {
    3.0 - (a.transpose() * *b).to_cols_array().iter().step_by(4).sum::<f64>()
}

/// Rotations putting the moving connector's axis along the fixed one's (`sign` −1: against it):
/// square to the fixed part and nearest the current one, or else the least turn from now.
fn orient(m_axis: DVec3, wp: &WorldPort, current: &DMat3, sign: f64) -> DMat3 {
    let want = wp.port.axis * sign;
    // Square to the fixed part; for a connector at an angle on it (the 157.5° connector's arm),
    // square to the part's frame tipped onto that connector, so what goes on it keeps to the
    // part's plane instead of a roll of its own.
    let near = [wp.rot.x_axis, wp.rot.y_axis, wp.rot.z_axis, -wp.rot.x_axis, -wp.rot.y_axis, -wp.rot.z_axis]
        .into_iter()
        .max_by(|a, b| a.dot(wp.port.axis).total_cmp(&b.dot(wp.port.axis)))
        .unwrap_or(DVec3::Z);
    let tipped = DMat3::from_quat(DQuat::from_rotation_arc(near.normalize_or_zero(), wp.port.axis)) * wp.rot;
    for frame in [wp.rot, tipped] {
        let squares =
            square_rotations().into_iter().map(|q| frame * q).filter(|r| (*r * m_axis).normalize_or_zero().dot(want) > PARALLEL_COS);
        if let Some(best) = squares.min_by(|a, b| rot_distance(a, current).total_cmp(&rot_distance(b, current))) {
            return best;
        }
    }
    let now = (*current * m_axis).normalize_or_zero();
    DMat3::from_quat(DQuat::from_rotation_arc(now, want)) * *current
}

/// The orientation for joining moving connector axis `m_axis` (anchor frame) to `wp` (`sign` −1:
/// against its axis), as LDCad lines a dragged part up on the connector under the mouse: as it is
/// when it already points that way; else turned the least, square to the fixed part when that is
/// about as near, while the turn's cosine is over `limit` (−1: any turn); else `None`.
fn kept(m_axis: DVec3, wp: &WorldPort, current: &DMat3, sign: f64, limit: f64) -> Option<DMat3> {
    let (now, want) = ((*current * m_axis).normalize_or_zero(), wp.port.axis * sign);
    let cos = now.dot(want);
    if cos > PARALLEL_COS {
        // Already lined up: turned about the connection to lie square to the fixed part when that
        // is within SQUARE_TURN (a connector on a part turned 22.5° takes the next part turned so
        // too), else as it is. Never in `stop_poses`' search, which holds the pose (`limit` 1).
        if limit < PARALLEL_COS {
            let square = orient(m_axis, wp, current, sign);
            let lined = (square * m_axis).normalize_or_zero().dot(want) > PARALLEL_COS;
            if lined && rot_distance(&square, current) <= 2.0 - 2.0 * SQUARE_TURN.to_radians().cos() + 1e-9 {
                return Some(square);
            }
        }
        return Some(*current);
    }
    if cos < limit {
        return None;
    }
    // 2 - 2cos θ is `rot_distance` for a turn of θ.
    let square = orient(m_axis, wp, current, sign);
    if rot_distance(&square, current) <= 2.0 - 2.0 * limit + 1e-9 {
        return Some(square);
    }
    Some(DMat3::from_quat(DQuat::from_rotation_arc(now, want)) * *current)
}

/// Where a connector can line up with another, along it: its ends and every whole hole length
/// (20 LDU) from its start. A pin's collar and groove boundaries are left out: they gave stops a
/// couple of LDU off the real ones (a pin half in, or a hole length through).
fn boundaries(sections: &[Section]) -> Vec<f64> {
    let len: f64 = sections.iter().map(|s| s.length).sum();
    let mut b: Vec<f64> = (0..).map(|k| f64::from(k) * HOLE).take_while(|&t| t < len - 1e-6).collect();
    b.push(len);
    b
}

/// A Technic hole's length (LDU): the step a pin goes in by.
const HOLE: f64 = 20.0;

fn section_at(sections: &[Section], t: f64) -> Option<&Section> {
    let mut acc = 0.0;
    for s in sections {
        if t >= acc - 1e-6 && t <= acc + s.length + 1e-6 {
            return Some(s);
        }
        acc += s.length;
    }
    None
}

/// Whether a male in a female fits, with the male starting at `s0` along the female's axis and
/// running `dir` (±1) along it. A rim pair (`rim`: a tyre's bore on a rim's seat, the two of one
/// group) fits by its group: any overlap, whatever the radii.
fn fits(male: &[Section], female: &[Section], caps: (bool, bool), s0: f64, dir: f64, rim: bool) -> bool {
    let (ml, fl) = (male.iter().map(|s| s.length).sum::<f64>(), female.iter().map(|s| s.length).sum::<f64>());
    let s1 = s0 + dir * ml;
    let (a, b) = (s0.min(s1), s0.max(s1));
    if (caps.0 && a < -0.01) || (caps.1 && b > fl + 0.01) {
        return false;
    }
    let (lo, hi) = (a.max(0.0), b.min(fl));
    if hi - lo < MIN_OVERLAP {
        return false;
    }
    if rim {
        return true;
    }
    let mid_f = (lo + hi) * 0.5;
    let (Some(ms), Some(fs)) = (section_at(male, (mid_f - s0).abs()), section_at(female, mid_f)) else { return false };
    match (ms.kind, fs.kind) {
        (SecKind::Axle, SecKind::Axle) => (ms.radius - fs.radius).abs() < 0.6,
        (_, SecKind::Round) => ms.radius <= fs.radius + 0.6,
        (SecKind::Round, SecKind::Axle) => ms.radius <= 4.5,
    }
}

/// Where a male may start along a female (in the female's axial coordinate): where their
/// [`boundaries`] meet, plus 10 LDU slide steps for an axle. A rim pair (see [`fits`]) goes where
/// their starts or their middles meet: a tyre sits on its rim, it does not slide along it.
fn stops(male: &[Section], female: &[Section], caps: (bool, bool), dir: f64, rim: bool) -> Vec<f64> {
    let (mb, fb) = (boundaries(male), boundaries(female));
    let mut s: Vec<f64> = if rim {
        let (ml, fl) = (mb[mb.len() - 1], fb[fb.len() - 1]);
        vec![0.0, (fl - dir * ml) * 0.5]
    } else {
        fb.iter().flat_map(|f| mb.iter().map(move |m| f - dir * m)).collect()
    };
    if !rim && male.iter().any(|x| x.kind == SecKind::Axle) {
        let (ml, fl) = (mb[mb.len() - 1], fb[fb.len() - 1]);
        let mut t = (-ml / 10.0).floor() * 10.0;
        while t <= fl + ml {
            s.push(t);
            t += 10.0;
        }
    }
    let ok = |s0: f64| fits(male, female, caps, s0, dir, rim) && (rim || kb_connect::buried_stop(male, female, s0, dir).is_none());
    s.retain(|&s0| ok(s0));
    if !rim {
        // An axle's stop rests on the face of a hole too narrow for it (where the face has a
        // recess the stop sits in that, flush: a stop above).
        let (ml, fl) = (mb[mb.len() - 1], fb[fb.len() - 1]);
        for m in kb_connect::shoulders(male) {
            let width = m.min(ml - m);
            for c in [0.0, fl].map(|f| f - dir * m) {
                if ok(c) && !s.iter().any(|b| (b - c).abs() <= width + 1e-6) {
                    s.push(c);
                }
            }
        }
    }
    s.sort_by(f64::total_cmp);
    s.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    s
}

/// Which way round a pin or axle goes in: the direction nearer the chosen orientation only (an
/// axle turned end for end lands its grabbed point in nearly the same place, so offering both made
/// it flip back and forth). Both when they are equally near, as for a part held across the hole.
/// Only turns whose cosine is over `limit` ([`kept`]).
fn directions(mp: &Port, wp: &WorldPort, current: &DAffine3, limit: f64) -> Vec<(f64, DMat3)> {
    let both: Vec<(f64, DMat3, f64)> = [1.0, -1.0]
        .into_iter()
        .filter_map(|s| kept(mp.axis, wp, &current.matrix3, s, limit).map(|r| (s, r, rot_distance(&r, &current.matrix3))))
        .collect();
    let best = both.iter().map(|b| b.2).fold(f64::INFINITY, f64::min);
    both.into_iter().filter(|b| b.2 - best < 1e-6).map(|(s, r, _)| (s, r)).collect()
}

/// The anchor poses that join moving connector `mp` (anchor frame) to fixed `wp`, turned from
/// `current` by a turn whose cosine is over `limit` ([`kept`]).
fn poses(mp: &Port, wp: &WorldPort, current: &DAffine3, roll: i32, limit: f64) -> Vec<DAffine3> {
    let f = &wp.port;
    let turn = |r: DMat3| DMat3::from_axis_angle(f.axis, f64::from(roll) * std::f64::consts::FRAC_PI_2) * r;
    let mut out = Vec::new();
    if mp.group != f.group {
        return out;
    }
    if is_track(f) {
        return track_pose(mp, wp).into_iter().collect();
    }
    let rim = rim_pair(mp, f);
    match (&mp.kind, &f.kind) {
        (PortKind::Stud, PortKind::AntiStud) | (PortKind::AntiStud, PortKind::Stud) => {
            let Some(r) = kept(mp.axis, wp, &current.matrix3, 1.0, limit) else { return out };
            let r = turn(r);
            out.push(DAffine3 { matrix3: r, translation: f.origin - r * mp.origin });
        }
        (PortKind::Male { sections: male }, PortKind::Female { sections: female, caps }) => {
            for (sign, r) in directions(mp, wp, current, limit) {
                let r = turn(r);
                for s0 in stops(male, female, *caps, sign, rim) {
                    // The male's origin goes to s0 along the female's axis.
                    out.push(DAffine3 { matrix3: r, translation: f.origin + f.axis * s0 - r * mp.origin });
                }
            }
        }
        (PortKind::Female { sections: female, caps }, PortKind::Male { sections: male }) => {
            for (sign, r) in directions(mp, wp, current, limit) {
                let r = turn(r);
                // The moving female's axis is `sign` times the male's; the fixed male starts at
                // s0 along it, so the female's origin sits s0 back from the male's origin.
                let fa = f.axis * sign;
                for s0 in stops(male, female, *caps, sign, rim) {
                    out.push(DAffine3 { matrix3: r, translation: f.origin - fa * s0 - r * mp.origin });
                }
            }
        }
        _ => {}
    }
    out
}

/// How far `g` is from a connector's axis segment (a stud: its point).
fn segment_distance(p: &Port, g: DVec3) -> f64 {
    let t = (g - p.origin).dot(p.axis).clamp(0.0, p.length());
    g.distance(p.origin + p.axis * t)
}

/// How many moving connectors engage fixed ones at `pose`.
fn engaged(world: &SnapWorld, moving: &Moving, pose: &DAffine3) -> u32 {
    let mut n = 0;
    for (_, mp) in &moving.ports {
        let p = mp.moved(pose);
        let hit = world.near(p.middle()).chain(world.near(p.origin)).any(|i| engages(&p, &world.ports[i as usize].port));
        if hit {
            n += 1;
        }
    }
    n
}

/// The fixed connectors the moving set is joined to at `pose` (where a moved part sits now: its
/// connectors start sticky).
pub fn engaged_ports(world: &SnapWorld, moving: &Moving, pose: &DAffine3) -> Vec<u32> {
    let mut out = Vec::new();
    for (_, mp) in &moving.ports {
        let p = mp.moved(pose);
        for i in world.near(p.middle()).chain(world.near(p.origin)) {
            if !out.contains(&i) && engages(&p, &world.ports[i as usize].port) {
                out.push(i);
            }
        }
    }
    out
}

/// The fixed parts the moving set is joined to at `pose`: a pin in a beam's hole is not the pin
/// overlapping the beam.
pub fn engaged_parts(world: &SnapWorld, moving: &Moving, pose: &DAffine3) -> Vec<u32> {
    let mut parts: Vec<u32> = engaged_ports(world, moving, pose).into_iter().map(|i| world.ports[i as usize].part).collect();
    parts.sort_unstable();
    parts.dedup();
    parts
}

/// The fixed connectors `port` (model space) is joined to.
pub(crate) fn engaged_by(world: &SnapWorld, port: &Port) -> Vec<u32> {
    let mut out: Vec<u32> =
        world.near(port.middle()).chain(world.near(port.origin)).filter(|&i| engages(port, &world.ports[i as usize].port)).collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// Every pose joining connector `mp` (in its part's frame) to fixed connector `target`: both
/// ways round and at each quarter turn about it, square to the fixed part (nearest `current`),
/// at every stop along it. Replacing a part tries them all.
pub(crate) fn every_pose(world: &SnapWorld, target: u32, mp: &Port, current: &DMat3) -> Vec<DAffine3> {
    let Some(wp) = world.ports.get(target as usize) else { return Vec::new() };
    let mut out: Vec<DAffine3> = Vec::new();
    for sign in [1.0, -1.0] {
        let r0 = orient(mp.axis, wp, current, sign);
        for k in 0..4 {
            let r = DMat3::from_axis_angle(wp.port.axis, f64::from(k) * std::f64::consts::FRAC_PI_2) * r0;
            for p in poses(mp, wp, &DAffine3 { matrix3: r, translation: DVec3::ZERO }, 0, PARALLEL_COS) {
                if !out.iter().any(|o| same_pose(o, &p)) {
                    out.push(p);
                }
            }
        }
    }
    out
}

/// How far apart two rotations are (0: the same; a half turn: 4).
pub(crate) fn turn_between(a: &DMat3, b: &DMat3) -> f64 {
    rot_distance(a, b)
}

/// Where a drop lands with the overlap check on (S12 §4, the editor plan's decision 12).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Landing {
    pub pose: DAffine3,
    /// The candidate it lands on (an index into the list), when it snapped.
    pub pick: Option<usize>,
    /// It slid off the pose it was shown at first: to another stop or candidate.
    pub slid: bool,
    /// Nothing near fits: it drops where it is (the ghost shows red).
    pub blocked: bool,
}

/// At most this many poses are checked for one drop.
const MAX_LANDING_TRIES: usize = 24;

/// Resolves a drop at candidate `pick` of `found` (or at `pose` when it did not snap) so it does
/// not cut into a fixed part. `collides(pose, joined)`: whether the set at `pose` overlaps a
/// fixed part other than the `joined` ones (it connects to those). The order (decision 12): the
/// pose itself; the other stops along the same connection, nearest first (pin depth, axle slide
/// steps); the next-best candidates. If none fits it is `blocked` where it was.
pub fn resolve_overlap(
    world: &SnapWorld,
    moving: &Moving,
    found: &[Candidate],
    pick: usize,
    pose: DAffine3,
    collides: &mut dyn FnMut(&DAffine3, &[u32]) -> bool,
) -> Landing {
    let mut tries = 0;
    let mut clear = |pose: &DAffine3| {
        tries += 1;
        tries <= MAX_LANDING_TRIES && !collides(pose, &engaged_parts(world, moving, pose))
    };
    let Some(c) = found.get(pick) else {
        return Landing { pose, pick: None, slid: false, blocked: !clear(&pose) };
    };
    if clear(&c.pose) {
        return Landing { pose: c.pose, pick: Some(pick), slid: false, blocked: false };
    }
    if let Some(s) = stop_poses(world, moving, c).into_iter().find(|s| clear(s)) {
        return Landing { pose: s, pick: Some(pick), slid: true, blocked: false };
    }
    if let Some((k, o)) = found.iter().enumerate().filter(|(k, _)| *k != pick).find(|(_, o)| clear(&o.pose)) {
        return Landing { pose: o.pose, pick: Some(k), slid: true, blocked: false };
    }
    Landing { pose: c.pose, pick: Some(pick), slid: false, blocked: true }
}

/// The other poses along candidate `c`'s connection, as it is turned now, nearest first.
fn stop_poses(world: &SnapWorld, moving: &Moving, c: &Candidate) -> Vec<DAffine3> {
    let (Some((_, mp)), Some(wp)) = (moving.ports.get(c.handle), world.ports.get(c.target as usize)) else { return Vec::new() };
    let mut out: Vec<DAffine3> = poses(mp, wp, &c.pose, 0, PARALLEL_COS).into_iter().filter(|p| !same_pose(p, &c.pose)).collect();
    let from = c.pose.translation;
    out.sort_by(|a, b| a.translation.distance(from).total_cmp(&b.translation.distance(from)));
    out
}

/// Whether two connectors in the same frame are joined.
fn engages(a: &Port, b: &Port) -> bool {
    match (&a.kind, &b.kind) {
        (PortKind::Stud, PortKind::AntiStud) | (PortKind::AntiStud, PortKind::Stud) => {
            a.origin.distance(b.origin) < COLINEAR && a.axis.dot(b.axis) > PARALLEL_COS
        }
        (PortKind::Male { .. }, PortKind::Female { .. }) => cyl_engages(a, b),
        (PortKind::Female { .. }, PortKind::Male { .. }) => cyl_engages(b, a),
        _ => false,
    }
}

fn cyl_engages(m: &Port, f: &Port) -> bool {
    let (PortKind::Male { sections: male }, PortKind::Female { sections: female, caps }) = (&m.kind, &f.kind) else { return false };
    if m.group != f.group {
        return false;
    }
    let c = m.axis.dot(f.axis);
    if c.abs() < PARALLEL_COS || (m.origin - f.origin).reject_from(f.axis).length() > COLINEAR {
        return false;
    }
    fits(male, female, *caps, (m.origin - f.origin).dot(f.axis), c.signum(), rim_pair(m, f))
}

/// How loose a joined pair fits, 0 to 1: the share of their overlap where an axle sits in a round
/// hole or a round pin in an axle hole (it spins free, or barely goes in), not a matching kind.
/// Studs and tyres on rims fit as they are (0).
fn looseness(a: &Port, b: &Port) -> f64 {
    let (m, f) = match (&a.kind, &b.kind) {
        (PortKind::Male { .. }, PortKind::Female { .. }) => (a, b),
        (PortKind::Female { .. }, PortKind::Male { .. }) => (b, a),
        _ => return 0.0,
    };
    let (PortKind::Male { sections: male }, PortKind::Female { sections: female, .. }) = (&m.kind, &f.kind) else { return 0.0 };
    if rim_pair(m, f) {
        return 0.0;
    }
    let s0 = (m.origin - f.origin).dot(f.axis);
    let dir = m.axis.dot(f.axis).signum();
    let (ml, fl) = (male.iter().map(|s| s.length).sum::<f64>(), female.iter().map(|s| s.length).sum::<f64>());
    let s1 = s0 + dir * ml;
    let (lo, hi) = (s0.min(s1).max(0.0), s0.max(s1).min(fl));
    if hi - lo < MIN_OVERLAP {
        return 0.0;
    }
    // Sampled along the overlap (section ends left out: a pin's collar is a short stretch).
    const N: usize = 8;
    let off = (0..N)
        .filter(|&i| {
            let t = lo + (hi - lo) * (i as f64 + 0.5) / N as f64;
            match (section_at(male, (t - s0).abs()), section_at(female, t)) {
                (Some(ms), Some(fs)) => ms.kind != fs.kind,
                _ => false,
            }
        })
        .count();
    off as f64 / N as f64
}

/// How far above a track's centre line its rails' tops are (LDU; −Y is up): 9V and plastic
/// track alike, rail heads centred 51 LDU either side of it.
pub const RAIL_TOP: f64 = 16.0;
/// How far (across the floor) from a track's centre line the pointer may be for a train to set
/// on it: the track's width and a little.
const RAIL_REACH: f64 = 90.0;

/// A train wheel's tread ([`kb_partdata::ldcad::is_rail_wheel_group`]).
fn is_rail_wheel(p: &Port) -> bool {
    p.group.as_deref().is_some_and(kb_partdata::ldcad::is_rail_wheel_group)
}

/// Wheels on one axle line (anchor frame): the middle between their treads, the axle's
/// direction and the treads' radius.
#[derive(Debug, Clone, Copy)]
struct WheelSet {
    mid: DVec3,
    axle: DVec3,
    radius: f64,
}

/// The moving set's wheel sets: its rail wheels grouped by axle line.
fn wheel_sets(moving: &Moving) -> Vec<WheelSet> {
    let mut sets: Vec<(Vec<DVec3>, DVec3, f64)> = Vec::new();
    for (_, p) in moving.ports.iter().filter(|(_, p)| is_rail_wheel(p)) {
        let m = p.middle();
        match sets.iter_mut().find(|(ms, a, _)| a.cross(p.axis).length() < 0.01 && (m - ms[0]).reject_from(*a).length() < 1.0) {
            Some(set) => set.0.push(m),
            None => sets.push((vec![m], p.axis, p.radius())),
        }
    }
    sets.into_iter().map(|(ms, axle, radius)| WheelSet { mid: ms.iter().sum::<DVec3>() / ms.len() as f64, axle, radius }).collect()
}

fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}

/// The point of a line nearest `q` across the floor: (segment, how far along it 0..1, distance).
/// Segment `i` runs from point `i` to the next (on a closed line the last back to the first).
fn locate(line: &kb_connect::PathLine, q: DVec3) -> Option<(usize, f64, f64)> {
    let n = line.points.len();
    let segs = if line.closed { n } else { n.saturating_sub(1) };
    let mut best: Option<(usize, f64, f64)> = None;
    for i in 0..segs {
        let (a, b) = (level(line.points[i]), level(line.points[(i + 1) % n]));
        let len2 = (b - a).length_squared();
        let t = if len2 < 1e-12 { 0.0 } else { ((level(q) - a).dot(b - a) / len2).clamp(0.0, 1.0) };
        let d = level(q).distance(a.lerp(b, t));
        if best.is_none_or(|x| d < x.2) {
            best = Some((i, t, d));
        }
    }
    best
}

/// The point `dist` LDU (across the floor) along a line from segment `i` at `t`, back when
/// negative; an open line stops at its ends.
fn walk(line: &kb_connect::PathLine, mut i: usize, mut t: f64, dist: f64) -> DVec3 {
    let n = line.points.len();
    let segs = if line.closed { n } else { n - 1 };
    let pt = |i: usize, t: f64| line.points[i].lerp(line.points[(i + 1) % n], t);
    let len = |i: usize| level(line.points[(i + 1) % n] - line.points[i]).length();
    let forward = dist >= 0.0;
    let mut left = dist.abs();
    for _ in 0..4 * n + 4 {
        let l = len(i);
        let room = if forward { (1.0 - t) * l } else { t * l };
        if l > 1e-9 && left <= room {
            return pt(i, if forward { t + left / l } else { t - left / l });
        }
        left -= room;
        if forward {
            if i + 1 == segs && !line.closed {
                return line.points[n - 1];
            }
            (i, t) = ((i + 1) % segs, 0.0);
        } else {
            if i == 0 && !line.closed {
                return line.points[0];
            }
            (i, t) = ((i + segs - 1) % segs, 1.0);
        }
    }
    pt(i, t)
}

/// A turn about the vertical taking level direction `from` to `to`.
fn yaw(from: DVec3, to: DVec3) -> DMat3 {
    let angle = |v: DVec3| (-v.z).atan2(v.x);
    DMat3::from_rotation_y(angle(to) - angle(from))
}

/// The moving set on the track under the pointer, when it has rail wheels: its frontmost and
/// rearmost wheel sets on the track's centre line (on a curve, a chord of it), treads on the rail
/// tops, turned only about the vertical, facing the way nearer `current`.
fn rail_candidate(world: &SnapWorld, moving: &Moving, current: &DAffine3, (o, d): (DVec3, DVec3)) -> Option<Candidate> {
    let sets = wheel_sets(moving);
    if sets.is_empty() || world.tracks.is_empty() || d.y.abs() < 1e-9 {
        return None;
    }
    // Where the pointer's ray crosses each line's rail tops: the nearest line there.
    let mut best: Option<(&kb_connect::PathLine, usize, f64, f64)> = None;
    for line in world.tracks.iter().filter(|l| l.points.len() >= 2) {
        let s = (line.points[0].y - RAIL_TOP - o.y) / d.y;
        if s < 0.0 {
            continue;
        }
        if let Some((i, t, dist)) = locate(line, o + d * s)
            && dist <= RAIL_REACH
            && best.is_none_or(|b| dist < b.3)
        {
            best = Some((line, i, t, dist));
        }
    }
    let (line, i, t, _) = best?;
    // The train's length: across its axles, level.
    let fwd = level(sets[0].axle.cross(DVec3::Y)).try_normalize()?;
    let along = |s: &WheelSet| s.mid.dot(fwd);
    let front = *sets.iter().max_by(|a, b| along(a).total_cmp(&along(b)))?;
    let rear = *sets.iter().min_by(|a, b| along(a).total_cmp(&along(b)))?;
    let span = along(&front) - along(&rear);
    let (centre, heading, at) = if span < 1.0 {
        (front.mid, level(walk(line, i, t, 1.0) - walk(line, i, t, -1.0)), walk(line, i, t, 0.0))
    } else {
        // The chord as long as the set's span, about the point under the pointer.
        let mut half = span * 0.5;
        for _ in 0..8 {
            let chord = level(walk(line, i, t, half) - walk(line, i, t, -half)).length();
            if chord < 1e-9 {
                break;
            }
            half *= span / chord;
        }
        let (f, r) = (walk(line, i, t, half), walk(line, i, t, -half));
        ((front.mid + rear.mid) * 0.5, level(f - r), (f + r) * 0.5)
    };
    let heading = heading.try_normalize()?;
    let r = [heading, -heading]
        .map(|h| yaw(fwd, h))
        .into_iter()
        .min_by(|a, b| rot_distance(a, &current.matrix3).total_cmp(&rot_distance(b, &current.matrix3)))?;
    let mut translation = at - r * centre;
    translation.y = at.y - RAIL_TOP - front.radius - centre.y;
    let pose = DAffine3 { matrix3: r, translation };
    let part = world
        .track_pieces
        .iter()
        .filter_map(|(p, l)| Some((*p, locate(l, at)?.2)))
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map_or(u32::MAX, |(p, _)| p);
    let handle = moving.ports.iter().position(|(_, p)| is_rail_wheel(p))?;
    Some(Candidate { pose, handle, part, target: u32::MAX, matches: sets.len() as u32, score: f64::MAX, point: at })
}

/// A train track end's peg or hole ([`kb_partdata::ldcad::is_track_group`]).
fn is_track(p: &Port) -> bool {
    p.group.as_deref().is_some_and(kb_partdata::ldcad::is_track_group)
}

/// A track end joined to a fixed one: the peg in the hole, flush, with the moving set's up (its
/// anchor's −Y) along the fixed part's. Track lies flat, so this is the one pose: no turn from
/// the orientation held, no roll, no stops. A curve's ends are not square to its frame, so the
/// square-to-the-fixed-part rule of other connectors would tip it over.
fn track_pose(mp: &Port, wp: &WorldPort) -> Option<DAffine3> {
    let f = &wp.port;
    let pair =
        matches!((&mp.kind, &f.kind), (PortKind::Male { .. }, PortKind::Female { .. }) | (PortKind::Female { .. }, PortKind::Male { .. }));
    if !pair {
        return None;
    }
    let frame = |axis: DVec3, up: DVec3| {
        let up = up.reject_from(axis).try_normalize()?;
        Some(DMat3::from_cols(axis, up, axis.cross(up)))
    };
    let r = frame(f.axis, wp.rot * DVec3::Y)? * frame(mp.axis, DVec3::Y)?.transpose();
    Some(DAffine3 { matrix3: r, translation: f.origin - r * mp.origin })
}

/// Two connectors of one tyre-on-rim group ([`kb_partdata::ldcad::is_rim_group`]).
fn rim_pair(a: &Port, b: &Port) -> bool {
    a.group == b.group && a.group.as_deref().is_some_and(kb_partdata::ldcad::is_rim_group)
}

/// A connector a flexible part's end can go to (plan `flex-editing.md` §3.5).
#[derive(Debug, Clone, PartialEq)]
pub struct EndTarget {
    /// The fixed part and its connector.
    pub part: u32,
    pub target: u32,
    /// Where the end's point goes and the way out of the connector towards the path (model
    /// space): a hole's middle, a nozzle's tip, a stud's base.
    pub point: DVec3,
    pub axis: DVec3,
    /// A hole that keys an axle's cross.
    pub keyed: bool,
    /// How far from the cursor it is on screen (pixels).
    pub px: f64,
}

/// Where a flexible part's end that fits `fit` can go within `radius_px` of `cursor`, nearest
/// first. `toward`: where the path goes on to (the other end, or the next guide point); the end
/// leaves its connector on that side (across it, as B5 did: upwards). Connectors hidden behind
/// other parts are left out.
pub fn end_targets(world: &SnapWorld, view: &dyn View, cursor: DVec2, radius_px: f64, fit: EndFit, toward: DVec3) -> Vec<EndTarget> {
    // The way out of a hole at `p` along `a`: towards `toward`, or up when it lies across.
    let out = |p: DVec3, a: DVec3| {
        let to = (toward - p).normalize_or_zero();
        let dot = a.dot(to);
        let sign = if dot.abs() > 0.2 {
            dot.signum()
        } else if a.dot(DVec3::NEG_Y) < 0.0 {
            -1.0
        } else {
            1.0
        };
        a * sign
    };
    let mut out_targets: Vec<EndTarget> = world
        .ports
        .iter()
        .enumerate()
        .filter(|(i, _)| !world.is_hidden(*i))
        .filter_map(|(i, wp)| {
            let port = &wp.port;
            let (point, axis, keyed) = match (&port.kind, fit) {
                (PortKind::Female { sections, .. }, EndFit::Hole { min_radius }) => {
                    let r = sections.iter().map(|s| s.radius).fold(f64::MAX, f64::min);
                    if sections.is_empty() || r < min_radius {
                        return None;
                    }
                    let mid = port.middle();
                    // Near anywhere along the hole on screen (a deep one seen from the side is
                    // long), not only its middle.
                    let (a, b) = port.segment();
                    let px = screen_segment_distance(view, a, b, cursor)?;
                    return (px <= radius_px).then_some(EndTarget {
                        part: wp.part,
                        target: i as u32,
                        point: mid,
                        axis: out(mid, port.axis),
                        keyed: sections.iter().any(|s| s.kind == SecKind::Axle),
                        px,
                    });
                }
                (PortKind::Male { sections }, EndFit::Over { radius }) => {
                    let r = sections.iter().map(|s| s.radius).fold(0.0, f64::max);
                    if sections.is_empty() || (r - radius).abs() > 1.0 {
                        return None;
                    }
                    // Over the tip nearer where the path goes on.
                    let (a, b) = (port.origin, port.origin + port.axis * port.length());
                    if a.distance(toward) < b.distance(toward) { (a, -port.axis, false) } else { (b, port.axis, false) }
                }
                (PortKind::AntiStud, EndFit::Stud) => (port.origin, -port.axis, false),
                _ => return None,
            };
            let px = view.screen(point)?.distance(cursor);
            (px <= radius_px).then_some(EndTarget { part: wp.part, target: i as u32, point, axis, keyed, px })
        })
        .collect();
    out_targets.sort_by(|a, b| a.px.total_cmp(&b.px));
    out_targets
}

/// How far `cursor` is from the segment `a`–`b` on screen (pixels); `None` when neither end is
/// in front of the camera.
fn screen_segment_distance(view: &dyn View, a: DVec3, b: DVec3, cursor: DVec2) -> Option<f64> {
    match (view.screen(a), view.screen(b)) {
        (Some(p), Some(q)) => {
            let d = q - p;
            let t = if d.length_squared() > 1e-9 { ((cursor - p).dot(d) / d.length_squared()).clamp(0.0, 1.0) } else { 0.0 };
            Some((p + d * t).distance(cursor))
        }
        (Some(p), None) | (None, Some(p)) => Some(p.distance(cursor)),
        (None, None) => None,
    }
}

/// Holes and clips this wide or wider hold a flexible part's guide point (LDU): a pin or axle
/// hole, a clip for a bar (a tube or hose runs through or clips into them).
pub const HOLDER_RADIUS: f64 = 3.9;

/// Where a flexible part's guide point can be held within `radius_px` of `cursor`, nearest first:
/// the middle of a hole or clip (female, at least [`HOLDER_RADIUS`] wide), along its axis, aimed
/// from `from` towards `to` (the path's knots either side). Hidden connectors are left out.
pub fn guide_targets(world: &SnapWorld, view: &dyn View, cursor: DVec2, radius_px: f64, from: DVec3, to: DVec3) -> Vec<EndTarget> {
    let way = (to - from).normalize_or_zero();
    let mut out: Vec<EndTarget> = world
        .ports
        .iter()
        .enumerate()
        .filter(|(i, _)| !world.is_hidden(*i))
        .filter_map(|(i, wp)| {
            let port = &wp.port;
            let PortKind::Female { sections, .. } = &port.kind else { return None };
            let r = sections.iter().map(|s| s.radius).fold(f64::MAX, f64::min);
            if sections.is_empty() || r < HOLDER_RADIUS {
                return None;
            }
            let point = port.middle();
            let axis = if port.axis.dot(way) < 0.0 { -port.axis } else { port.axis };
            let px = view.screen(point)?.distance(cursor);
            let keyed = sections.iter().any(|s| s.kind == SecKind::Axle);
            (px <= radius_px).then_some(EndTarget { part: wp.part, target: i as u32, point, axis, keyed, px })
        })
        .collect();
    out.sort_by(|a, b| a.px.total_cmp(&b.px));
    out
}

/// The pose on the working plane under the cursor when nothing snaps: the anchor's origin on
/// the grid (`step` LDU) where the cursor ray meets the plane through `through` facing the camera's
/// main axis (horizontal when looking down, upright when looking along).
pub fn grid_pose(view: &dyn View, cursor: DVec2, current: &DAffine3, through: DVec3, step: f64) -> Option<DAffine3> {
    let (o, d) = view.ray(cursor);
    let normal = if d.y.abs() >= 0.5 {
        DVec3::Y
    } else if d.x.abs() > d.z.abs() {
        DVec3::X
    } else {
        DVec3::Z
    };
    let denom = d.dot(normal);
    if denom.abs() < 1e-6 {
        return None;
    }
    let t = (through - o).dot(normal) / denom;
    if t <= 0.0 {
        return None;
    }
    let hit = o + d * t;
    let snapped = if step > 0.0 { (hit / step).round() * step } else { hit };
    // Keep the plane coordinate exact.
    let p = snapped - normal * (snapped - through).dot(normal);
    Some(DAffine3 { matrix3: current.matrix3, translation: p })
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_partdata::Conn;

    /// Looking straight down: a pixel is an LDU of X and Z.
    struct Top;
    impl View for Top {
        fn screen(&self, p: DVec3) -> Option<DVec2> {
            Some(DVec2::new(p.x, p.z))
        }
        fn ray(&self, px: DVec2) -> (DVec3, DVec3) {
            (DVec3::new(px.x, -1000.0, px.y), DVec3::Y)
        }
    }

    fn sec(kind: SecKind, radius: f64, length: f64) -> Section {
        Section { kind, radius, length }
    }

    fn cyl(gender: Gender, origin: DVec3, axis: DVec3, sections: Vec<Section>) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl { gender, sections, caps: (false, false), friction: false },
        }
    }

    fn part(conns: Vec<Conn>) -> Arc<ResolvedPart> {
        Arc::new(ResolvedPart { conns, ..Default::default() })
    }

    /// A thick beam along X with `n` round holes along Z (each 20 long, centred on z = 0).
    fn beam(n: usize) -> Arc<ResolvedPart> {
        part(
            (0..n)
                .map(|i| cyl(Gender::Female, DVec3::new(20.0 * i as f64, 0.0, -10.0), DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)]))
                .collect(),
        )
    }

    /// A pin: two 20 LDU halves.
    fn pin() -> Arc<ResolvedPart> {
        part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::Y, vec![sec(SecKind::Round, 6.0, 20.0), sec(SecKind::Round, 6.0, 20.0)])])
    }

    fn axle(len: f64) -> Arc<ResolvedPart> {
        part(vec![cyl(Gender::Male, DVec3::new(0.0, -len / 2.0, 0.0), DVec3::Y, vec![sec(SecKind::Axle, 6.0, len)])])
    }

    /// A 2 × 2 brick: four studs on top, 24 LDU tall.
    fn brick() -> (Arc<ResolvedPart>, Option<(DVec3, DVec3)>) {
        let studs = [(-10.0, -10.0), (10.0, -10.0), (-10.0, 10.0), (10.0, 10.0)].map(|(x, z)| Conn {
            id: "s".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, 0.0, z),
            axis: DVec3::NEG_Y,
            kind: ConnKind::Stud { height: 4.0 },
        });
        (part(studs.to_vec()), Some((DVec3::new(-20.0, 0.0, -20.0), DVec3::new(20.0, 24.0, 20.0))))
    }

    fn fixed(p: Arc<ResolvedPart>, bounds: Option<(DVec3, DVec3)>, xform: DAffine3) -> Option<SnapPart> {
        Some(SnapPart { xform, data: p, bounds })
    }

    fn moving(p: Arc<ResolvedPart>, bounds: Option<(DVec3, DVec3)>) -> Moving {
        Moving::new(vec![SnapPart { xform: DAffine3::IDENTITY, data: p, bounds }])
    }

    #[test]
    fn a_pin_goes_half_into_the_hole_under_the_cursor() {
        let world = SnapWorld::build(&[fixed(beam(5), None, DAffine3::IDENTITY)]);
        let m = moving(pin(), None);
        // Cursor on the third hole.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(40.0, 0.0), &Top, None, 0, SnapOptions::default());
        let best = &c[0];
        let pin_axis = best.pose.matrix3 * DVec3::Y;
        assert!(pin_axis.dot(DVec3::Z).abs() > 0.9999, "the pin lies along the hole: {pin_axis}");
        let start = best.pose.translation;
        assert!((start.x - 40.0).abs() < 1e-9 && start.y.abs() < 1e-9, "on the hole's axis: {start}");
        // Half in: the pin's middle boundary is at one end of the hole.
        let mid = best.pose.transform_point3(DVec3::new(0.0, 20.0, 0.0));
        assert!((mid.z.abs() - 10.0).abs() < 1e-9, "the pin's middle at a face of the beam: {mid}");
        // Other stops (fully through, the other half) can be cycled to.
        assert!(c.len() >= 2);
    }

    /// The Y of each anti-stud's (X, Z), for parts that take studs.
    fn anti_studs_of(data: &ResolvedPart, lo: DVec3, hi: DVec3) -> Vec<DVec3> {
        ports(data, Some((lo, hi))).into_iter().filter(|p| p.kind == PortKind::AntiStud).map(|p| p.origin).collect()
    }

    /// The antenna 3957b: a 16 LDU round base, under one stud cell.
    #[test]
    fn an_antenna_narrower_than_a_stud_cell_goes_on_a_stud() {
        let socket = cyl(Gender::Female, DVec3::new(0.0, 8.0, 0.0), DVec3::NEG_Y, vec![sec(SecKind::Round, 6.0, 5.0)]);
        let antenna = ResolvedPart { conns: vec![socket], takes_studs: Some(true), ..Default::default() };
        let found = anti_studs_of(&antenna, DVec3::new(-8.0, -88.0, -8.0), DVec3::new(8.0, 8.0, 8.0));
        assert_eq!(found, [DVec3::new(0.0, 8.0, 0.0)]);
    }

    /// The plate with a handle 2540: the handle makes its box 36 LDU deep, off the stud grid.
    #[test]
    fn a_plate_with_a_handle_keeps_its_anti_studs() {
        let studs = [-10.0, 10.0].map(|x| Conn {
            id: "s".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, 0.0, 0.0),
            axis: DVec3::NEG_Y,
            kind: ConnKind::Stud { height: 4.0 },
        });
        let plate = ResolvedPart { conns: studs.to_vec(), ..Default::default() };
        let found = anti_studs_of(&plate, DVec3::new(-20.0, -4.0, -26.0), DVec3::new(20.0, 8.0, 10.0));
        assert_eq!(found, [DVec3::new(-10.0, 8.0, 0.0), DVec3::new(10.0, 8.0, 0.0)]);
        // A clip hanging a little below the plate (11476) leaves them at the plate's underside.
        assert_eq!(anti_studs_of(&plate, DVec3::new(-20.0, -5.4, -24.0), DVec3::new(20.0, 9.4, 10.0)), found);
        // A flange hanging well below (a bracket): where the underside is, the box does not say.
        assert!(anti_studs_of(&plate, DVec3::new(-20.0, -4.0, -26.0), DVec3::new(20.0, 20.0, 10.0)).is_empty());
    }

    #[test]
    fn a_narrow_part_thinner_than_a_stud_takes_none() {
        let bar = ResolvedPart { takes_studs: Some(true), ..Default::default() };
        assert!(anti_studs_of(&bar, DVec3::new(-4.0, 0.0, -4.0), DVec3::new(4.0, 60.0, 4.0)).is_empty());
    }

    /// A rim group's keyed cylinder from `z` along −Z.
    fn rim_seat(group: &str, gender: Gender, radius: f64, z: f64, len: f64) -> Conn {
        Conn { group: Some(group.into()), ..cyl(gender, DVec3::new(0.0, 0.0, z), DVec3::NEG_Z, vec![sec(SecKind::Axle, radius, len)]) }
    }

    #[test]
    fn a_tyre_seats_centred_on_a_rim_of_its_group() {
        // A 42610-like rim (seat z = 10..−10, radius 14) and a 50951-like tyre (bore z = 8..−8).
        let rim = part(vec![
            cyl(Gender::Female, DVec3::new(0.0, 0.0, 10.0), DVec3::NEG_Z, vec![sec(SecKind::Round, 6.0, 20.0)]),
            rim_seat("rim11_8", Gender::Male, 14.0, 10.0, 20.0),
        ]);
        let world = SnapWorld::build(&[fixed(rim.clone(), None, DAffine3::IDENTITY)]);
        let tyre = |group: &str, radius: f64| part(vec![rim_seat(group, Gender::Female, radius, 8.0, 16.0)]);
        let c = candidates(
            &world,
            &moving(tyre("rim11_8", 14.0), None),
            &DAffine3::IDENTITY,
            DVec2::ZERO,
            &Top,
            None,
            0,
            SnapOptions::default(),
        );
        let best = c.first().expect("the tyre snaps onto the rim");
        assert!(best.pose.translation.length() < 1e-9, "centred on the rim: {:?}", best.pose);
        assert!((best.pose.matrix3 * DVec3::Z).dot(DVec3::Z).abs() > 0.9999);
        // Only its own group: a tyre of another rim does not snap there.
        let c = candidates(
            &world,
            &moving(tyre("rim8_6", 14.0), None),
            &DAffine3::IDENTITY,
            DVec2::ZERO,
            &Top,
            None,
            0,
            SnapOptions::default(),
        );
        assert!(c.is_empty(), "{c:?}");
        // The group is the fit, not the radii: a 59895-like bore (radius 8, z = 2..−2) on LDCad's
        // 4624 seat (radius 10, z = 0..−3.5) sits with its middle on the seat's.
        let rim = part(vec![rim_seat("rim8_6", Gender::Male, 10.0, 0.0, 3.5)]);
        let world = SnapWorld::build(&[fixed(rim, None, DAffine3::IDENTITY)]);
        let small = part(vec![rim_seat("rim8_6", Gender::Female, 8.0, 2.0, 4.0)]);
        let c = candidates(&world, &moving(small, None), &DAffine3::IDENTITY, DVec2::ZERO, &Top, None, 0, SnapOptions::default());
        let best = c.first().expect("the small tyre snaps onto its rim");
        let middle = best.pose.transform_point3(DVec3::ZERO);
        assert!((middle - DVec3::new(0.0, 0.0, -1.75)).length() < 1e-9, "{middle}");
    }

    #[test]
    fn a_pin_stops_only_half_in_either_way() {
        // 3673's sections (collars, grooves) in beamhole.dat's: no stops a collar's width off.
        let pin = [
            (SecKind::Round, 6.25, 2.0),
            (SecKind::Round, 6.0, 16.0),
            (SecKind::Round, 8.0, 4.0),
            (SecKind::Round, 6.0, 16.0),
            (SecKind::Round, 6.25, 2.0),
        ]
        .map(|(k, r, l)| sec(k, r, l));
        let hole = [(SecKind::Round, 8.0, 2.0), (SecKind::Round, 6.0, 16.0), (SecKind::Round, 8.0, 2.0)].map(|(k, r, l)| sec(k, r, l));
        assert_eq!(stops(&pin, &hole, (false, false), 1.0, false), vec![-20.0, 0.0]);
        assert_eq!(stops(&pin, &hole, (false, false), -1.0, false), vec![20.0, 40.0]);
        // A pin half (connect.dat, one cap) seats fully, once.
        let half = [(SecKind::Round, 8.0, 2.0), (SecKind::Round, 6.0, 16.0), (SecKind::Round, 6.25, 2.0)].map(|(k, r, l)| sec(k, r, l));
        assert_eq!(stops(&half, &hole, (false, false), 1.0, false), vec![0.0]);
    }

    #[test]
    fn an_axles_stop_rests_on_the_face_of_an_axle_hole_and_in_a_beams_recess() {
        // 87083 (axle 4 with stop): 78 of axle, then the stop, 2 long and as wide as a pin's collar.
        let axle = [sec(SecKind::Axle, 6.0, 78.0), sec(SecKind::Round, 8.0, 2.0)];
        // A gear's axle hole has no recess: the stop stays outside, against the far face.
        let gear = [sec(SecKind::Axle, 6.0, 20.0)];
        let s = stops(&axle, &gear, (false, false), 1.0, false);
        assert!(s.contains(&-58.0), "the stop against the face: {s:?}");
        assert!(!s.contains(&-60.0) && !s.contains(&-70.0), "not inside the hole: {s:?}");
        assert!(s.contains(&-50.0) && s.contains(&10.0), "the axle still slides through: {s:?}");
        // Turned end for end, the same from the other face.
        let s = stops(&axle, &gear, (false, false), -1.0, false);
        assert!(s.contains(&78.0) && !s.contains(&80.0), "{s:?}");
        // A beam's hole takes it in its recess, flush, as it takes a pin's collar; not further in.
        let beam = [sec(SecKind::Round, 8.0, 2.0), sec(SecKind::Round, 6.0, 16.0), sec(SecKind::Round, 8.0, 2.0)];
        let s = stops(&axle, &beam, (false, false), 1.0, false);
        assert!(s.contains(&-60.0) && !s.contains(&-58.0) && !s.contains(&-70.0), "{s:?}");
        // 24316 has its stop first.
        let short = [sec(SecKind::Round, 8.0, 2.0), sec(SecKind::Axle, 6.0, 58.0)];
        let s = stops(&short, &gear, (false, false), 1.0, false);
        assert!(s.contains(&-2.0) && !s.contains(&0.0) && !s.contains(&10.0), "{s:?}");
    }

    #[test]
    fn an_axle_in_an_axle_hole_is_keyed_square() {
        let hole = part(vec![Conn {
            id: "h".into(),
            spins: false,
            group: None,
            origin: DVec3::new(0.0, 0.0, -10.0),
            axis: DVec3::Z,
            kind: ConnKind::Cyl {
                gender: Gender::Female,
                sections: vec![sec(SecKind::Axle, 6.0, 20.0)],
                caps: (false, false),
                friction: false,
            },
        }]);
        // The fixed part turned 30° about Y: the axle must come out square to it.
        let turn = DAffine3::from_rotation_y(30f64.to_radians());
        let world = SnapWorld::build(&[fixed(hole, None, turn)]);
        let m = moving(axle(80.0), None);
        let target = turn.transform_point3(DVec3::ZERO);
        let c =
            candidates(&world, &m, &DAffine3::from_rotation_x(0.2), DVec2::new(target.x, target.z), &Top, None, 0, SnapOptions::default());
        let r = c[0].pose.matrix3;
        let q = turn.matrix3.transpose() * r;
        for v in q.to_cols_array() {
            assert!(v.abs() < 1e-9 || (v.abs() - 1.0).abs() < 1e-9, "square to the hole's part: {q}");
        }
        // Slide steps: several stops along the axle (those within the release distance of the
        // pointer).
        assert!(c.len() >= 3, "{}", c.len());
    }

    #[test]
    fn a_brick_sits_on_the_studs_of_another() {
        let (b, bounds) = brick();
        let world = SnapWorld::build(&[fixed(b.clone(), bounds, DAffine3::IDENTITY)]);
        let m = moving(b, bounds);
        // Pointed at a stud (LDCad picks the stud under the pointer).
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(10.0, 10.0), &Top, None, 0, SnapOptions::default());
        let best = &c[0];
        assert_eq!(best.matches, 4, "all four studs engage");
        assert!(best.pose.translation.distance(DVec3::new(0.0, -24.0, 0.0)) < 1e-9, "{}", best.pose.translation);
        assert!(rot_distance(&best.pose.matrix3, &DMat3::IDENTITY) < 1e-9);
    }

    #[test]
    fn a_brick_keeps_its_orientation_on_studs() {
        let (b, bounds) = brick();
        let world = SnapWorld::build(&[fixed(b.clone(), bounds, DAffine3::IDENTITY)]);
        let m = moving(b, bounds);
        // Turned a quarter about the vertical: it lands turned so, every candidate. Turned 30° (or
        // 60°), it lands square to the brick under it, the nearest way (0°, or a quarter).
        for (turn, lands) in [(90.0, 90.0), (30.0, 0.0), (60.0, 90.0)] {
            let turned = DAffine3::from_rotation_y(f64::to_radians(turn));
            let want = DMat3::from_rotation_y(f64::to_radians(lands));
            let c = candidates(&world, &m, &turned, DVec2::new(10.0, -10.0), &Top, None, 0, SnapOptions::default());
            assert!(!c.is_empty());
            assert!(c.iter().all(|c| rot_distance(&c.pose.matrix3, &want) < 1e-9), "held at {turn}°");
        }
    }

    #[test]
    fn an_axle_in_an_angled_arm_lies_square_to_the_arm() {
        // An axle hole tipped 22.5° off Z about X (the 157.5° connector's arm); an axle held
        // turned 30° about its own length goes in square to the arm, not keeping that roll.
        let d = DVec3::new(0.0, -22.5f64.to_radians().sin(), 22.5f64.to_radians().cos());
        let hole = part(vec![cyl(Gender::Female, DVec3::ZERO, d, vec![sec(SecKind::Axle, 6.0, 20.0)])]);
        let world = SnapWorld::build(&[fixed(hole, None, DAffine3::IDENTITY)]);
        let m = moving(axle(20.0), None);
        let held = DAffine3::from_rotation_y(30f64.to_radians());
        let c = candidates(&world, &m, &held, DVec2::new(0.0, 10.0), &Top, Some(0), 0, SnapOptions::default());
        assert!(!c.is_empty());
        let arm = DMat3::from_quat(DQuat::from_rotation_arc(DVec3::Z, d));
        let local = arm.transpose() * c[0].pose.matrix3;
        assert!(local.to_cols_array().iter().all(|v| v.abs() < 1e-6 || (v.abs() - 1.0).abs() < 1e-6), "{local:?}");
    }

    #[test]
    fn a_part_on_a_turned_pin_lies_square_to_that_part() {
        // A pin along Z on a part turned 22.5° about Z, as the second part of a ring of 157.5°
        // connectors; a beam (holes along Z) held square to the model goes on it turned 22.5° too.
        let pin = part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)])]);
        let tilt = DMat3::from_rotation_z(22.5f64.to_radians());
        let world = SnapWorld::build(&[fixed(pin, None, DAffine3::from_mat3(tilt))]);
        let m = moving(beam(3), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(0.0, 10.0), &Top, Some(0), 0, SnapOptions::default());
        assert!(!c.is_empty());
        assert!(rot_distance(&c[0].pose.matrix3, &tilt) < 1e-9, "{:?}", c[0].pose.matrix3);
    }

    #[test]
    fn the_point_picked_up_goes_to_the_cursor() {
        // One pin standing up at the origin; a beam picked up by its last hole.
        let pin = part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)])]);
        let world = SnapWorld::build(&[fixed(pin, None, DAffine3::IDENTITY)]);
        let mut m = moving(beam(5), None);
        m.grab_at(4, &DAffine3::IDENTITY, &Top, DVec2::new(80.0, 0.0));
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(0.0, 0.0), &Top, Some(4), 0, SnapOptions::default());
        let hole4 = c[0].pose.transform_point3(DVec3::new(80.0, 0.0, 0.0));
        assert!(hole4.x.abs() < 1e-9 && hole4.y.abs() < 1e-9, "the picked hole is on the pin: {hole4}");
    }

    /// The pin's two ends along the hole (z), at `pose`.
    fn pin_span(pose: &DAffine3) -> (f64, f64) {
        let (a, b) = (pose.transform_point3(DVec3::ZERO).z, pose.transform_point3(DVec3::new(0.0, 40.0, 0.0)).z);
        (a.min(b), a.max(b))
    }

    #[test]
    fn a_colliding_drop_slides_to_the_next_stop() {
        let world = SnapWorld::build(&[fixed(beam(5), None, DAffine3::IDENTITY)]);
        let m = moving(pin(), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(40.0, 0.0), &Top, None, 0, SnapOptions::default());
        // Half in, sticking out on one side: a part stands on that side, 5 LDU off the beam.
        let (lo, hi) = pin_span(&c[0].pose);
        let out_front = hi > 15.0;
        let mut joined_seen = Vec::new();
        let mut collides = |pose: &DAffine3, joined: &[u32]| {
            joined_seen = joined.to_vec();
            let (lo, hi) = pin_span(pose);
            if out_front { hi > 15.0 } else { lo < -15.0 }
        };
        let l = resolve_overlap(&world, &m, &c, 0, c[0].pose, &mut collides);
        assert!(!l.blocked && l.slid, "{l:?}");
        assert_eq!(l.pick, Some(0), "the same connection");
        // The other half-in stop: out the other side, still in the third hole.
        let (lo2, hi2) = pin_span(&l.pose);
        assert!((lo2 + hi).abs() < 1e-9 && (hi2 + lo).abs() < 1e-9, "from {lo}..{hi} to {lo2}..{hi2}");
        assert!((l.pose.translation.x - 40.0).abs() < 1e-9);
        // The beam it is pinned to does not count as an overlap.
        assert_eq!(joined_seen, vec![0]);
    }

    #[test]
    fn a_drop_with_nothing_near_that_fits_stays_and_is_blocked() {
        let world = SnapWorld::build(&[fixed(beam(5), None, DAffine3::IDENTITY)]);
        let m = moving(pin(), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(40.0, 0.0), &Top, None, 0, SnapOptions::default());
        let l = resolve_overlap(&world, &m, &c, 0, c[0].pose, &mut |_, _| true);
        assert!(l.blocked && !l.slid);
        assert_eq!(l.pose, c[0].pose, "drops where it is");
        // Nothing snapped (on the floor): it is checked where it is.
        let at = DAffine3::from_translation(DVec3::new(0.0, 0.0, 200.0));
        assert!(resolve_overlap(&world, &m, &[], 0, at, &mut |_, _| true).blocked);
        let l = resolve_overlap(&world, &m, &[], 0, at, &mut |_, _| false);
        assert!(!l.blocked && l.pose == at && l.pick.is_none());
    }

    #[test]
    fn a_colliding_drop_with_no_free_stop_takes_the_next_candidate() {
        let world = SnapWorld::build(&[fixed(beam(5), None, DAffine3::IDENTITY)]);
        let m = moving(pin(), None);
        // Between holes 2 and 3.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(50.0, 0.0), &Top, None, 0, SnapOptions::default());
        // The hole of the best is taken (something in it): every pose there collides.
        let taken = c[0].pose.translation.x;
        let l = resolve_overlap(&world, &m, &c, 0, c[0].pose, &mut |p, _| (p.translation.x - taken).abs() < 1.0);
        let k = l.pick.unwrap();
        assert!(!l.blocked && l.slid && k != 0, "{l:?}");
        assert_eq!(l.pose, c[k].pose);
        assert!((l.pose.translation.x - taken).abs() > 19.0, "the other hole: {}", l.pose.translation);
    }

    #[test]
    fn the_connector_nearest_along_the_ray_wins_hidden_or_not() {
        // Two beams, one 40 LDU nearer the camera (Top looks along +Y) and 8 LDU over.
        let mut world = SnapWorld::build(&[
            fixed(beam(1), None, DAffine3::IDENTITY),
            fixed(beam(1), None, DAffine3::from_translation(DVec3::new(8.0, -40.0, 0.0))),
        ]);
        let m = moving(pin(), None);
        let at = |w: &SnapWorld, x: f64| candidates(w, &m, &DAffine3::IDENTITY, DVec2::new(x, 0.0), &Top, None, 0, SnapOptions::default());
        // 2 LDU from the far hole's axis, 6 from the near one's (both within radius + 5): the near
        // one, though the far one is nearer on screen.
        assert_eq!(at(&world, 2.0)[0].part, 1);
        // Marked hidden (the view's depth test, used for hose ends) changes nothing.
        world.set_hidden(|_| true);
        assert_eq!(at(&world, 2.0)[0].part, 1);
        // Off both by more than radius + 5: nothing, the part comes off.
        assert!(at(&world, -14.0).is_empty());
    }

    #[test]
    fn a_part_turns_to_fit_the_connector_under_the_pointer() {
        let world = SnapWorld::build(&[fixed(beam(5), None, DAffine3::IDENTITY)]);
        let m = moving(axle(40.0), None);
        // Standing up (along Y) over holes that run along Z: it lies down into the hole.
        let upright = DAffine3::from_translation(DVec3::new(40.0, 0.0, 0.0));
        let c = candidates(&world, &m, &upright, DVec2::new(40.0, 0.0), &Top, Some(0), 0, SnapOptions::default());
        assert!(!c.is_empty());
        assert!((c[0].pose.matrix3 * DVec3::Y).dot(DVec3::Z).abs() > PARALLEL_COS, "{:?}", c[0].pose.matrix3);
        // Lying along the holes already: it connects exactly as it is.
        let along = DAffine3::from_rotation_x(std::f64::consts::FRAC_PI_2);
        let c = candidates(&world, &m, &along, DVec2::new(40.0, 0.0), &Top, Some(0), 0, SnapOptions::default());
        assert!(!c.is_empty() && c.iter().all(|c| rot_distance(&c.pose.matrix3, &along.matrix3) < 1e-12));
        // A brick tipped 20° and turned 10° lands square on the studs, all four in.
        let (b, bounds) = brick();
        let world = SnapWorld::build(&[fixed(b.clone(), bounds, DAffine3::IDENTITY)]);
        let m = moving(b, bounds);
        let tipped = DAffine3::from_rotation_y(10f64.to_radians()) * DAffine3::from_rotation_x(20f64.to_radians());
        let c = candidates(&world, &m, &tipped, DVec2::new(10.0, 10.0), &Top, None, 0, SnapOptions::default());
        assert_eq!(c[0].matches, 4);
        assert!(rot_distance(&c[0].pose.matrix3, &DMat3::IDENTITY) < 1e-9, "{:?}", c[0].pose.matrix3);
    }

    #[test]
    fn a_lone_socket_under_a_two_by_two_replaces_the_worked_out_anti_studs() {
        let socket_at = |x: f64, y: f64, z: f64| kb_partdata::Conn {
            id: "socket".into(),
            spins: false,
            group: None,
            origin: DVec3::new(x, y, z),
            axis: DVec3::NEG_Y,
            kind: ConnKind::Cyl {
                gender: Gender::Female,
                sections: vec![Section { kind: SecKind::Round, radius: 6.0, length: 12.0 }],
                caps: (false, false),
                friction: false,
            },
        };
        let stud = kb_partdata::Conn {
            id: "stud".into(),
            spins: false,
            group: None,
            origin: DVec3::ZERO,
            axis: DVec3::NEG_Y,
            kind: ConnKind::Stud { height: 4.0 },
        };
        let socket = |x: f64, z: f64| socket_at(x, 8.0, z);
        let anti_in = |half: f64, bottom: f64, conns: Vec<kb_partdata::Conn>| {
            let data = ResolvedPart { conns, features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() };
            let bounds = (DVec3::new(-half, -4.0, -half), DVec3::new(half, bottom, half));
            ports(&data, Some(bounds)).into_iter().filter(|p| p.kind == PortKind::AntiStud).map(|p| p.origin).collect::<Vec<_>>()
        };
        let anti = |conns| anti_in(20.0, 8.0, conns);
        assert_eq!(anti(vec![stud.clone()]).len(), 4, "the cells of its bounds");
        let bare = ResolvedPart { conns: vec![], features: vec![], dropped: 0, takes_studs: None, link: None, under: Default::default() };
        let box_of = |x: f64| (DVec3::new(-x, 0.0, -x), DVec3::new(x, 8.0, x));
        assert!(has_anti_studs(&bare, box_of(20.0)), "a tile");
        assert!(!has_anti_studs(&bare, box_of(13.0)), "off the stud grid: nothing worked out");
        assert_eq!(anti_in(40.0, 8.0, vec![stud.clone(), socket(0.0, 0.0)]).len(), 16, "a round plate's hole keeps its anti-studs");
        assert_eq!(anti_in(20.0, 24.0, vec![stud.clone(), socket_at(0.0, 24.0, 0.0)]).len(), 4, "a 2 x 2 slope's tube keeps them too");
        assert_eq!(anti(vec![stud.clone(), socket(0.0, 0.0)]), [DVec3::new(0.0, 8.0, 0.0)], "a dish: its one socket");
        assert_eq!(anti(vec![stud, socket(10.0, 10.0)]).len(), 4, "a socket on a cell keeps the cells");
    }

    #[test]
    fn only_connectors_near_the_grab_are_tried() {
        // One pin standing up at the origin; a beam held by its first hole: its far holes are
        // out of reach, so even with the cursor where hole 4 would fit, hole 0 goes there.
        let pin = part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)])]);
        let world = SnapWorld::build(&[fixed(pin, None, DAffine3::IDENTITY)]);
        let mut m = moving(beam(5), None);
        m.grab_at(0, &DAffine3::IDENTITY, &Top, DVec2::new(0.0, 0.0));
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(0.0, 0.0), &Top, Some(0), 0, SnapOptions::default());
        assert!(c.iter().all(|c| c.handle <= 1), "{:?}", c.iter().map(|c| c.handle).collect::<Vec<_>>());
    }

    #[test]
    fn bricks_on_the_floor_sit_on_the_stud_grid() {
        let (b, bounds) = brick();
        let m = moving(b, bounds);
        // Anti-studs at ±10: already on the grid at the origin; 5 off, shifted back.
        assert_eq!(m.stud_offset(&DAffine3::IDENTITY), Some(DVec2::ZERO));
        assert_eq!(m.stud_offset(&DAffine3::from_translation(DVec3::new(5.0, 0.0, 20.0))), Some(DVec2::new(-5.0, 0.0)));
        // Tipped over: no upright anti-studs, no shift.
        assert_eq!(m.stud_offset(&DAffine3::from_rotation_x(std::f64::consts::FRAC_PI_2)), None);
        // A Technic beam takes no studs.
        assert_eq!(moving(beam(3), None).stud_offset(&DAffine3::IDENTITY), None);
    }

    #[test]
    fn a_beam_on_two_pins_beats_one_pin() {
        // Two pins standing up from a fixed part, 40 LDU apart (holes 0 and 2 of a beam).
        let pins = part(vec![
            cyl(Gender::Male, DVec3::new(0.0, 0.0, 0.0), DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)]),
            cyl(Gender::Male, DVec3::new(40.0, 0.0, 0.0), DVec3::Z, vec![sec(SecKind::Round, 6.0, 20.0)]),
        ]);
        let world = SnapWorld::build(&[fixed(pins, None, DAffine3::IDENTITY)]);
        let m = moving(beam(5), None);
        // The cursor near the first pin.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(3.0, 10.0), &Top, None, 0, SnapOptions::default());
        let best = &c[0];
        assert_eq!(best.matches, 2, "both pins engage: {:?}", c.iter().map(|c| c.matches).collect::<Vec<_>>());
        // Every hole lies along a pin's axis.
        let hole = |i: f64| best.pose.transform_point3(DVec3::new(20.0 * i, 0.0, 0.0));
        let on_pin = |p: DVec3| (p.x.abs() < 1e-9 || (p.x - 40.0).abs() < 1e-9) && p.y.abs() < 1e-9;
        assert!(on_pin(hole(0.0)) || on_pin(hole(2.0)), "{} {}", hole(0.0), hole(2.0));
    }

    /// A gear lying flat (holes along Y, 20 deep): an axle hole in the middle and round pin holes
    /// 20 LDU either side of it along X.
    fn gear() -> Arc<ResolvedPart> {
        let hole = |x: f64, kind| cyl(Gender::Female, DVec3::new(x, -10.0, 0.0), DVec3::Y, vec![sec(kind, 6.0, 20.0)]);
        part(vec![hole(0.0, SecKind::Axle), hole(-20.0, SecKind::Round), hole(20.0, SecKind::Round)])
    }

    /// Where the gear's middle (its axle hole) lands, on screen.
    fn gear_middle(c: &Candidate) -> DVec2 {
        let p = c.pose.transform_point3(DVec3::ZERO);
        DVec2::new(p.x, p.z)
    }

    #[test]
    fn a_gear_goes_onto_an_axle_by_its_axle_hole() {
        let world = SnapWorld::build(&[fixed(axle(40.0), None, DAffine3::IDENTITY)]);
        let mut m = moving(gear(), None);
        // Picked up by a pin hole (x = 20).
        m.grab = Some(DVec3::new(20.0, 0.0, 0.0));
        let best = |x: f64| candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(x, 0.0), &Top, Some(2), 0, SnapOptions::default());
        // The pointer 5 LDU from the axle: the pin hole would land the grabbed point nearer (5
        // against 15), but the axle hole wins.
        let c = best(5.0);
        assert!(
            gear_middle(&c[0]).length() < 1e-9,
            "axle hole on the axle: {:?}",
            c.iter().map(|c| (gear_middle(c), c.score)).collect::<Vec<_>>()
        );
        // Without the weighting, it went on by the pin hole.
        let even = SnapOptions { loose_fit_ldu: 0.0, ..SnapOptions::default() };
        let c0 = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(5.0, 0.0), &Top, Some(2), 0, even);
        assert!((gear_middle(&c0[0]) - DVec2::new(-20.0, 0.0)).length() < 1e-9, "{}", gear_middle(&c0[0]));
        // Right over the axle the looser fit is still there to take: a pin hole on it.
        let c = best(0.0);
        assert!((gear_middle(&c[0]) - DVec2::new(-20.0, 0.0)).length() < 1e-9, "{}", gear_middle(&c[0]));
    }

    /// A spur gear of `teeth` lying flat (axis Y), an axle hole through its middle, tooth phase 0.
    fn spur(teeth: u32) -> Arc<ResolvedPart> {
        let hole = cyl(Gender::Female, DVec3::new(0.0, -10.0, 0.0), DVec3::Y, vec![sec(SecKind::Axle, 6.0, 20.0)]);
        let g = kb_partdata::FeatureR::Gear {
            id: "gear".into(),
            teeth,
            kind: kb_partdata::GearKind::Spur,
            center: DVec3::ZERO,
            axis: DVec3::Y,
            pitch_radius: 1.25 * f64::from(teeth),
            face_width: 9.5,
            ref_dir: DVec3::X,
            tooth_phase_deg: 0.0,
        };
        Arc::new(ResolvedPart { conns: vec![hole], features: vec![g], ..Default::default() })
    }

    #[test]
    fn a_gear_snapped_beside_a_gear_turns_so_the_teeth_interleave() {
        // A 24T at the origin; an axle two studs away, where an 8T meshes with it.
        let at = DAffine3::from_translation(DVec3::new(40.0, 0.0, 0.0));
        let g24 = spur(24);
        let world = SnapWorld::build(&[fixed(g24.clone(), None, DAffine3::IDENTITY), fixed(axle(40.0), None, at)]);
        let m = moving(spur(8), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(40.0, 0.0), &Top, None, 0, SnapOptions::default());
        let pose = c
            .iter()
            .map(|c| c.pose)
            .find(|p| p.translation.y.abs() < 1e-6)
            .unwrap_or_else(|| panic!("level with the 24T: {:?}", c.iter().map(|c| c.pose.translation).collect::<Vec<_>>()));
        assert!(pose.translation.distance(DVec3::new(40.0, pose.translation.y, 0.0)) < 1e-6, "on the axle: {pose:?}");
        let fixed24 = &kb_connect::part_gears(0, DAffine3::IDENTITY, &g24)[0];
        // As it is the teeth meet; the snap turns the 8T into the gaps.
        let square = DAffine3::from_translation(pose.translation);
        let before = kb_connect::spur_turn(fixed24, &kb_connect::part_gears(1, square, &m.parts[0].data)[0]).unwrap();
        assert!(before.abs() > 0.3, "tooth on tooth unturned: {before}");
        let after = kb_connect::spur_turn(fixed24, &kb_connect::part_gears(1, pose, &m.parts[0].data)[0]).unwrap();
        assert!(after.abs() < 1e-6, "interleaved: {after}");
    }

    #[test]
    fn an_axle_goes_into_a_gear_by_its_axle_hole() {
        let world = SnapWorld::build(&[fixed(gear(), None, DAffine3::IDENTITY)]);
        let m = moving(axle(40.0), None);
        // Over both the axle hole and a pin hole (each in reach): the axle hole wins.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(10.0, 0.0), &Top, None, 0, SnapOptions::default());
        assert_eq!(c[0].target, 0, "{:?}", c.iter().map(|c| (c.target, c.score)).collect::<Vec<_>>());
        // Over the pin hole only, it goes there.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(20.0, 0.0), &Top, None, 0, SnapOptions::default());
        assert_eq!(c[0].target, 2);
    }

    #[test]
    fn looseness_is_the_share_of_mismatched_kinds() {
        let p = |gender, kinds: &[SecKind]| {
            let c = cyl(gender, DVec3::ZERO, DVec3::Y, kinds.iter().map(|&k| sec(k, 6.0, 20.0)).collect());
            ports(&part(vec![c]), None).remove(0)
        };
        use SecKind::{Axle, Round};
        assert_eq!(looseness(&p(Gender::Male, &[Axle]), &p(Gender::Female, &[Axle])), 0.0);
        assert_eq!(looseness(&p(Gender::Male, &[Round]), &p(Gender::Female, &[Round])), 0.0);
        assert_eq!(looseness(&p(Gender::Male, &[Axle]), &p(Gender::Female, &[Round])), 1.0);
        assert_eq!(looseness(&p(Gender::Female, &[Axle]), &p(Gender::Male, &[Round])), 1.0);
        // An axle-pin (axle half, then pin half) with its pin half in a round hole: a good fit.
        let mut ap = p(Gender::Male, &[Axle, Round]);
        ap.origin = DVec3::new(0.0, -20.0, 0.0);
        assert_eq!(looseness(&ap, &p(Gender::Female, &[Round])), 0.0);
    }

    #[test]
    fn roll_turns_about_the_connection_and_handles_rank() {
        let world = SnapWorld::build(&[fixed(beam(3), None, DAffine3::IDENTITY)]);
        let m = moving(axle(40.0), None);
        let a = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(20.0, 0.0), &Top, None, 0, SnapOptions::default());
        let b = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(20.0, 0.0), &Top, None, 1, SnapOptions::default());
        let (ra, rb) = (a[0].pose.matrix3, b[0].pose.matrix3);
        // A quarter turn about the hole's axis (Z).
        let d = rb * ra.transpose();
        assert!((d * DVec3::Z).distance(DVec3::Z) < 1e-9 && (d * DVec3::X).dot(DVec3::X).abs() < 1e-9);
        // Nothing near the cursor: no candidates.
        assert!(candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(500.0, 500.0), &Top, None, 0, SnapOptions::default()).is_empty());
    }

    #[test]
    fn the_grid_fallback_lands_on_the_ground_grid() {
        let p = grid_pose(&Top, DVec2::new(33.0, -47.0), &DAffine3::IDENTITY, DVec3::ZERO, 10.0).unwrap();
        assert_eq!(p.translation, DVec3::new(30.0, 0.0, -50.0));
    }

    /// The surface of hollow plate-high cells (rim from x = -10 + 20 i, z from -10, rim bottom at
    /// `y`, ceiling 4 above), for the cells `i` given.
    fn hollow(cells: &[(f64, f64)]) -> Arc<kb_partdata::Surface> {
        let mut tris = Vec::new();
        for &(x, y) in cells {
            let mut face = |x0: f64, x1: f64, z0: f64, z1: f64, y: f64| {
                let [a, b, c, d] = [(x0, z0), (x1, z0), (x1, z1), (x0, z1)].map(|(x, z)| DVec3::new(x, y, z));
                tris.extend([[a, b, c], [a, c, d]]);
            };
            face(x - 10.0, x - 6.0, -10.0, 10.0, y);
            face(x + 6.0, x + 10.0, -10.0, 10.0, y);
            face(x - 6.0, x + 6.0, -10.0, -6.0, y);
            face(x - 6.0, x + 6.0, 6.0, 10.0, y);
            face(x - 6.0, x + 6.0, -6.0, 6.0, y - 4.0);
        }
        Arc::new(kb_partdata::Surface::new(tris))
    }

    /// A part three cells long and 24 high, with these sockets declared and this underside.
    fn three_long(sockets: &[DVec3], surface: &[(f64, f64)]) -> Vec<DVec3> {
        let sockets = sockets.iter().map(|&at| kb_partdata::Socket { at, axis: DVec3::NEG_Y }).collect();
        let under = kb_partdata::Underside { sockets, surface: Some(hollow(surface)), check: true };
        let data = ResolvedPart { takes_studs: Some(true), under, ..Default::default() };
        anti_studs_of(&data, DVec3::new(-10.0, 0.0, -10.0), DVec3::new(50.0, 24.0, 10.0))
    }

    #[test]
    fn declared_sockets_stand_in_for_the_box() {
        // An arch: sockets under its end and, higher up, under its middle; nothing under the rest.
        let sockets = [DVec3::new(0.0, 24.0, 0.0), DVec3::new(20.0, 8.0, 0.0)];
        assert_eq!(three_long(&sockets, &[(0.0, 24.0), (20.0, 8.0)]), sockets);
    }

    #[test]
    fn a_cell_the_data_leaves_out_comes_back_only_at_a_known_level() {
        let declared = [DVec3::new(0.0, 24.0, 0.0)];
        // The middle cell's rim is at the base, the far one's on a curve between.
        let found = three_long(&declared, &[(0.0, 24.0), (20.0, 24.0), (40.0, 17.0)]);
        assert_eq!(found, [declared[0], DVec3::new(20.0, 24.0, 0.0)]);
    }

    #[test]
    fn without_declared_sockets_the_surface_drops_air_and_finds_the_level() {
        let found = three_long(&[], &[(0.0, 24.0), (20.0, 8.0)]);
        assert_eq!(found, [DVec3::new(0.0, 24.0, 0.0), DVec3::new(20.0, 8.0, 0.0)]);
        // A surface that takes a stud nowhere says nothing: the box's places stay.
        assert_eq!(three_long(&[], &[]).len(), 3);
    }

    #[test]
    fn anti_studs_cover_the_footprint() {
        let (b, bounds) = brick();
        let anti: Vec<DVec3> = ports(&b, bounds).into_iter().filter(|p| p.kind == PortKind::AntiStud).map(|p| p.origin).collect();
        assert_eq!(anti.len(), 4);
        assert!(anti.contains(&DVec3::new(-10.0, 24.0, -10.0)));
        // A beam (Technic, no studs) takes none.
        assert!(ports(&beam(3), Some((DVec3::splat(-10.0), DVec3::splat(10.0)))).iter().all(|p| p.kind != PortKind::AntiStud));
    }

    #[test]
    fn a_hose_end_goes_in_the_hole_under_the_cursor_facing_the_path() {
        // A beam of three holes along Z at x 0, 20, 40; the path goes on above it (−Y).
        let world = SnapWorld::build(&[fixed(beam(3), None, DAffine3::IDENTITY)]);
        let fit = EndFit::Hole { min_radius: 3.5 };
        let t = end_targets(&world, &Top, DVec2::new(22.0, 0.0), 30.0, fit, DVec3::new(20.0, -100.0, 0.0));
        assert_eq!(t.len(), 3);
        assert_eq!((t[0].target, t[0].point), (1, DVec3::new(20.0, 0.0, 0.0)));
        // Across the hole (it runs along Z, the path is above): along the hole either way.
        assert!(t[0].axis.dot(DVec3::Z).abs() > 0.99);
        // Towards the path along the hole: it leaves that way.
        let t = end_targets(&world, &Top, DVec2::new(22.0, 0.0), 30.0, fit, DVec3::new(20.0, 0.0, 200.0));
        assert_eq!(t[0].axis, DVec3::Z);
        // An axle (r 4.5 or more) does not go in a clip-sized hole; out of reach is left out.
        assert!(end_targets(&world, &Top, DVec2::new(22.0, 0.0), 30.0, EndFit::Hole { min_radius: 6.5 }, DVec3::ZERO).is_empty());
        assert_eq!(end_targets(&world, &Top, DVec2::new(100.0, 0.0), 30.0, fit, DVec3::ZERO).len(), 0);
    }

    #[test]
    fn a_guide_point_is_held_in_a_hole_or_clip_aimed_along_the_path() {
        // A beam of three holes along Z; the path comes from behind (−Z) and goes on in front.
        let world = SnapWorld::build(&[fixed(beam(3), None, DAffine3::IDENTITY)]);
        let t = guide_targets(&world, &Top, DVec2::new(38.0, 0.0), 30.0, DVec3::new(40.0, 0.0, -100.0), DVec3::new(40.0, 0.0, 100.0));
        assert_eq!((t[0].target, t[0].point, t[0].axis), (2, DVec3::new(40.0, 0.0, 0.0), DVec3::Z));
        // The other way through.
        let t = guide_targets(&world, &Top, DVec2::new(38.0, 0.0), 30.0, DVec3::new(40.0, 0.0, 100.0), DVec3::new(40.0, 0.0, -100.0));
        assert_eq!(t[0].axis, DVec3::NEG_Z);
        // A nozzle (male) holds nothing.
        let nozzle = part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::NEG_Y, vec![sec(SecKind::Round, 4.0, 10.0)])]);
        let world = SnapWorld::build(&[fixed(nozzle, None, DAffine3::IDENTITY)]);
        assert!(guide_targets(&world, &Top, DVec2::ZERO, 30.0, DVec3::ZERO, DVec3::Y).is_empty());
    }

    #[test]
    fn a_tube_end_goes_over_the_nozzle_tip_nearer_the_path() {
        // A nozzle (male r 4) from y 0 to y −10.
        let nozzle = part(vec![cyl(Gender::Male, DVec3::ZERO, DVec3::NEG_Y, vec![sec(SecKind::Round, 4.0, 10.0)])]);
        let world = SnapWorld::build(&[fixed(nozzle, None, DAffine3::IDENTITY)]);
        let fit = EndFit::Over { radius: 4.0 };
        let t = end_targets(&world, &Top, DVec2::ZERO, 30.0, fit, DVec3::new(0.0, -100.0, 50.0));
        assert_eq!((t[0].point, t[0].axis), (DVec3::new(0.0, -10.0, 0.0), DVec3::NEG_Y));
        // Holes and pins of other sizes are not nozzles.
        let world = SnapWorld::build(&[fixed(pin(), None, DAffine3::IDENTITY), fixed(beam(1), None, DAffine3::IDENTITY)]);
        assert!(end_targets(&world, &Top, DVec2::ZERO, 30.0, fit, DVec3::ZERO).is_empty());
    }

    /// A train track end at `p` running out along `out` (flat), as `data/parts/s/2867as05.ron`
    /// has it: a peg 20 LDU to the side of out × Y, a hole 20 LDU to the other.
    fn track_end(p: DVec3, out: DVec3) -> [Conn; 2] {
        let side = out.cross(DVec3::Y) * 20.0;
        let end = |gender, origin, axis| Conn {
            group: Some("traintrk".into()),
            ..cyl(gender, origin, axis, vec![sec(SecKind::Axle, 30.0, 4.0)])
        };
        [end(Gender::Male, p + side, out), end(Gender::Female, p - side, -out)]
    }

    /// A 16-stud straight along X (ports: −X peg, −X hole, +X peg, +X hole) with two studs on
    /// its +X end sleeper.
    fn straight() -> (Arc<ResolvedPart>, Option<(DVec3, DVec3)>) {
        let mut conns = [track_end(DVec3::new(-160.0, 0.0, 0.0), DVec3::NEG_X), track_end(DVec3::new(160.0, 0.0, 0.0), DVec3::X)].concat();
        conns.extend([-10.0, 10.0].map(|z| Conn {
            id: "s".into(),
            spins: false,
            group: None,
            origin: DVec3::new(150.0, 0.0, z),
            axis: DVec3::NEG_Y,
            kind: ConnKind::Stud { height: 4.0 },
        }));
        (part(conns), Some((DVec3::new(-160.0, 0.0, -40.0), DVec3::new(160.0, 8.0, 40.0))))
    }

    /// A curve: 22.5° of a circle of radius 800 about (0, 0, −800), ports as [`straight`]'s.
    fn curve() -> Arc<ResolvedPart> {
        let (s, c) = 11.25f64.to_radians().sin_cos();
        let (x, z) = (800.0 * s, -800.0 * (1.0 - c));
        part(
            [track_end(DVec3::new(-x, 0.0, z), DVec3::new(-c, 0.0, -s)), track_end(DVec3::new(x, 0.0, z), DVec3::new(c, 0.0, -s))].concat(),
        )
    }

    fn upright(m: &DMat3) -> bool {
        (*m * DVec3::Y).distance(DVec3::Y) < 1e-9
    }

    #[test]
    fn a_straight_joins_either_end_of_a_straight_by_either_of_its_ends() {
        let (s, bounds) = straight();
        let world = SnapWorld::build(&[fixed(s.clone(), bounds, DAffine3::IDENTITY)]);
        let m = moving(s, bounds);
        // (moving port, fixed port, where the moving straight's middle lands)
        for (handle, k, x) in [(0, 3, 320.0), (2, 1, -320.0), (0, 1, -320.0), (2, 3, 320.0)] {
            let target = world.port_of(0, k).unwrap();
            let c = mate(&world, &m, handle, target, 0);
            assert_eq!(c.len(), 1, "one pose: track lies flat");
            let c = &c[0];
            assert!(c.pose.translation.distance(DVec3::new(x, 0.0, 0.0)) < 1e-9, "{handle} on {k}: {}", c.pose.translation);
            assert!(upright(&c.pose.matrix3));
            assert_eq!(c.matches, 2, "peg in hole both ways");
        }
    }

    #[test]
    fn a_curve_continues_a_straight_flat_and_tangent() {
        let (s, bounds) = straight();
        let world = SnapWorld::build(&[fixed(s, bounds, DAffine3::IDENTITY)]);
        let m = moving(curve(), None);
        // By its −X end (which turns towards −Z) and by its +X end (towards +Z, turned about).
        for (handle, side) in [(0, -1.0), (2, 1.0)] {
            let c = &mate(&world, &m, handle, world.port_of(0, 3).unwrap(), 0)[0];
            assert!(upright(&c.pose.matrix3));
            assert_eq!(c.matches, 2);
            // The curve's middle is 156 on and 15 aside from the straight's end, on that side.
            let mid = c.pose.transform_point3(DVec3::ZERO);
            let (sn, cs) = 11.25f64.to_radians().sin_cos();
            let want = DVec3::new(160.0 + 800.0 * sn, 0.0, side * 800.0 * (1.0 - cs));
            assert!(mid.distance(want) < 1e-6, "{mid} vs {want}");
        }
    }

    #[test]
    fn sixteen_curves_close_a_circle() {
        let one = curve();
        let mut placed = vec![fixed(one.clone(), None, DAffine3::IDENTITY)];
        let m = moving(one.clone(), None);
        for i in 1..16 {
            let world = SnapWorld::build(&placed);
            // The −X end's peg into the last curve's +X hole.
            let c = &mate(&world, &m, 0, world.port_of(i - 1, 3).unwrap(), 0)[0];
            assert!(upright(&c.pose.matrix3));
            placed.push(fixed(one.clone(), None, c.pose));
        }
        // The last curve's free end meets the first curve's: both its pegs are in holes.
        let last = placed.pop().unwrap().unwrap();
        let world = SnapWorld::build(&placed);
        let m = moving(one, None);
        assert_eq!(engaged(&world, &m, &last.xform), 4, "the circle closes");
    }

    #[test]
    fn a_track_end_under_the_pointer_wins_over_the_studs_on_it() {
        let (s, bounds) = straight();
        let world = SnapWorld::build(&[fixed(s.clone(), bounds, DAffine3::IDENTITY)]);
        let m = moving(s, bounds);
        // Over a stud on the end sleeper, which is nearer the camera than the end's peg and hole.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(152.0, 10.0), &Top, None, 0, SnapOptions::default());
        let best = &c[0];
        assert_eq!(best.pose.translation.y, 0.0, "beside it, not stacked on its studs");
        assert!((best.pose.translation.x.abs() - 320.0).abs() < 1e-9 || best.pose.translation.x.abs() < 1e-9, "{}", best.pose.translation);
        assert!(best.pose.translation.x > 100.0, "joined at the +X end: {}", best.pose.translation);
        assert_eq!(best.matches, 2);
    }

    /// A piece of track with only its centre line (a `Track` feature): straight along X, or the
    /// 22.5° curve about (0, 0, −800).
    fn laid(curved: bool) -> Arc<ResolvedPart> {
        let (s, c) = 11.25f64.to_radians().sin_cos();
        let (from, to, centre) = if curved {
            (
                DVec3::new(-800.0 * s, 0.0, -800.0 * (1.0 - c)),
                DVec3::new(800.0 * s, 0.0, -800.0 * (1.0 - c)),
                Some(DVec3::new(0.0, 0.0, -800.0)),
            )
        } else {
            (DVec3::new(-160.0, 0.0, 0.0), DVec3::new(160.0, 0.0, 0.0), None)
        };
        Arc::new(ResolvedPart { features: vec![FeatureR::Track { id: "track".into(), from, to, centre }], ..Default::default() })
    }

    /// Wheel sets along local Z at `zs`: per set, two treads (radius 20.75) on an axle along X at
    /// y = 34, their middles 49.25 either side, as the 2878 bogie's.
    fn train(zs: &[f64]) -> Arc<ResolvedPart> {
        let tread = |x: f64, z: f64, axis: DVec3| Conn {
            group: Some("railwheel".into()),
            ..cyl(Gender::Female, DVec3::new(x, 34.0, z), axis, vec![sec(SecKind::Round, 20.75, 5.5)])
        };
        part(zs.iter().flat_map(|&z| [tread(52.0, z, DVec3::NEG_X), tread(-52.0, z, DVec3::X)]).collect())
    }

    /// Where a wheel set's middle (anchor frame `z`) lands, and how high its treads' bottoms are.
    fn set_at(pose: &DAffine3, z: f64) -> (DVec3, f64) {
        let mid = pose.transform_point3(DVec3::new(0.0, 34.0, z));
        (mid, mid.y + 20.75)
    }

    #[test]
    fn a_bogie_over_track_sets_on_the_rails_across_it() {
        let world = SnapWorld::build(&[fixed(laid(false), None, DAffine3::IDENTITY)]);
        let m = moving(train(&[0.0]), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(50.0, 30.0), &Top, None, 0, SnapOptions::default());
        let best = &c[0];
        assert_eq!(best.part, 0);
        assert!(upright(&best.pose.matrix3));
        // The axle across the track, its middle on the centre line, treads on the rail tops.
        assert!((best.pose.matrix3 * DVec3::X).dot(DVec3::Z).abs() > 1.0 - 1e-9, "axle across");
        let (mid, bottom) = set_at(&best.pose, 0.0);
        assert!(level(mid).distance(DVec3::new(50.0, 0.0, 0.0)) < 1e-9, "{mid}");
        assert!((bottom + RAIL_TOP).abs() < 1e-9, "treads on the rail tops: {bottom}");
        // Off the track nothing sets it there.
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(50.0, 200.0), &Top, None, 0, SnapOptions::default());
        assert!(c.is_empty());
    }

    #[test]
    fn a_train_keeps_the_way_it_faces() {
        let world = SnapWorld::build(&[fixed(laid(false), None, DAffine3::IDENTITY)]);
        let m = moving(train(&[-100.0, 100.0]), None);
        // Held with its front (local +Z) towards +X, then towards −X.
        for (turn, way) in [(90f64, 1.0), (-90.0, -1.0)] {
            let current = DAffine3::from_rotation_y(turn.to_radians());
            let c = candidates(&world, &m, &current, DVec2::new(0.0, 0.0), &Top, None, 0, SnapOptions::default());
            let front = (c[0].pose.matrix3 * DVec3::Z).x;
            assert!((front - way).abs() < 1e-9, "{turn}: {front}");
            assert_eq!(c[0].matches, 2);
        }
    }

    #[test]
    fn a_train_on_a_curve_has_both_ends_on_the_line() {
        let world = SnapWorld::build(&[fixed(laid(true), None, DAffine3::IDENTITY)]);
        let m = moving(train(&[-100.0, 100.0]), None);
        let c = candidates(&world, &m, &DAffine3::IDENTITY, DVec2::new(0.0, 0.0), &Top, None, 0, SnapOptions::default());
        let pose = c[0].pose;
        assert!(upright(&pose.matrix3));
        for z in [-100.0, 100.0] {
            let (mid, bottom) = set_at(&pose, z);
            // On the arc (the drawn arc's pieces of half a degree cut in by under 0.03 LDU).
            let r = level(mid - DVec3::new(0.0, 0.0, -800.0)).length();
            assert!((r - 800.0).abs() < 0.05, "set at {z}: {r}");
            assert!((bottom + RAIL_TOP).abs() < 1e-9);
        }
    }
}

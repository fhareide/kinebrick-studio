//! Controllers in the model (plan `play-controls.md` §2, step 4): a battery box or speed regulator
//! (`data/power.ron` `controllers`) and the motors wired to it by cables. The wires are the cable
//! `CURVE` helpers: each joins the parts its ends are on (a plug stacked on another cable's plug
//! joins that cable), so a box, the cables and the motors on them make one net. A motor in a
//! controller's net runs at its setting ([`crate::timeline::Timeline::wired`]) and, with *Real
//! motors*, on its power unit (one supply per controller, its motors sharing its output).
//!
//! The setting is saved as `0 !KINEBRICK CONTROL <id> at=<step>` (−steps…steps, 0 off).

use crate::conn_view::ConnView;
use crate::overrides::{Origin, PartRefs};
use glam::DVec3;
use kb_ldraw::{Line, Meta};
use kb_mech::Mechanism;
use kb_mesh::Scene;
use kb_partdata::FeatureR;
use kb_partdata::power::{ControlKind, PowerTable};
use kb_partdata::schema::plug_polarity;
use std::collections::{BTreeMap, HashMap};

/// Path families that are wires.
pub fn is_wire(family: &str) -> bool {
    matches!(family, "pf_cable" | "9v_cable" | "pf_lead" | "pup_lead" | "pup_cable")
}

/// A controller part in the model and the motors wired to it.
#[derive(Debug, Clone, PartialEq)]
pub struct Controller {
    /// Its part's id (`ID` line).
    pub id: String,
    /// Its graph part.
    pub part: u32,
    pub name: String,
    pub unit: String,
    pub kind: ControlKind,
    /// −steps…steps, 0 off.
    pub setting: i32,
    /// The motors it drives (indices into [`Mechanism::motors`]).
    pub motors: Vec<usize>,
    /// Each motor's way round (+1 or −1, beside [`Self::motors`]): how its plugs are seated.
    pub polarity: Vec<f64>,
    /// The motors it drives that turn nothing (indices into [`Mechanism::unconnected_motors`]),
    /// each with its way round: only their outputs' own pieces turn.
    pub free: Vec<(usize, f64)>,
    /// The line that places its part.
    pub origin: Option<crate::overrides::Origin>,
    /// Its part's LDraw file (`58119.dat`).
    pub file: String,
    /// The piece of it that is worked (the switch, the dial).
    pub piece: Option<kb_partdata::power::ControlPiece>,
}

impl Controller {
    /// Its setting as a motor command, −1…1.
    pub fn value(&self) -> f64 {
        f64::from(self.setting) / f64::from(self.kind.steps())
    }

    /// The setting clamped to its travel.
    pub fn clamp(&self, setting: i32) -> i32 {
        let n = self.kind.steps() as i32;
        setting.clamp(-n, n)
    }
}

/// The model's controllers.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Controls {
    pub list: Vec<Controller>,
}

impl Controls {
    /// Each wired motor's command, −1…1 (for [`crate::timeline::Timeline::wired`]).
    pub fn wired(&self) -> BTreeMap<usize, f64> {
        self.list
            .iter()
            .flat_map(|c| c.motors.iter().enumerate().map(move |(k, &m)| (m, c.value() * c.polarity.get(k).copied().unwrap_or(1.0))))
            .collect()
    }

    /// Each wired unconnected motor's command, −1…1 (for
    /// [`crate::timeline::Timeline::wired_free`]).
    pub fn wired_free(&self) -> BTreeMap<usize, f64> {
        self.list.iter().flat_map(|c| c.free.iter().map(move |&(k, sign)| (k, c.value() * sign))).collect()
    }

    /// The controller driving motor `m`.
    pub fn of_motor(&self, m: usize) -> Option<&Controller> {
        self.list.iter().find(|c| c.motors.contains(&m))
    }
}

/// `CONTROL p2 at=1` (the text after `!KINEBRICK`): the part id and its step.
pub fn parse_line(text: &str) -> Option<(String, i32)> {
    let mut w = text.split_whitespace();
    if !w.next()?.eq_ignore_ascii_case("CONTROL") {
        return None;
    }
    let id = w.next()?.to_string();
    let at = w.find_map(|x| x.strip_prefix("at="))?.parse().ok()?;
    Some((id, at))
}

/// The line for part `id` at `step` (after `0 !KINEBRICK `).
pub fn format_line(id: &str, step: i32) -> String {
    format!("CONTROL {id} at={step}")
}

/// True for a `0 !KINEBRICK CONTROL` line.
pub fn is_control(line: &Line) -> bool {
    matches!(line, Line::Meta(Meta::Kinebrick(t)) if parse_line(t).is_some())
}

/// Union-find over part and cable ids, with each id's polarity against its root (+1 or −1): a
/// plug seated the other way round reverses what is beyond it.
#[derive(Default)]
struct Nets(HashMap<String, (String, f64)>);

impl Nets {
    fn root(&self, id: &str) -> String {
        self.find(id).0
    }

    /// Its root and its polarity against it.
    fn find(&self, id: &str) -> (String, f64) {
        let (mut r, mut sign) = (id.to_string(), 1.0);
        while let Some((p, s)) = self.0.get(&r).filter(|(p, _)| *p != r) {
            sign *= s;
            r = p.clone();
        }
        (r, sign)
    }

    /// Its polarity against its net's root.
    fn sign(&self, id: &str) -> f64 {
        self.find(id).1
    }

    #[cfg(test)]
    fn join(&mut self, a: &str, b: &str) {
        self.join_signed(a, b, 1.0);
    }

    /// Joins `b` to `a` so that `b`'s polarity is `a`'s times `sign`.
    fn join_signed(&mut self, a: &str, b: &str, sign: f64) {
        let ((ra, pa), (rb, pb)) = (self.find(a), self.find(b));
        if ra == rb {
            return;
        }
        self.0.entry(ra.clone()).or_insert_with(|| (ra.clone(), 1.0));
        self.0.insert(rb, (ra, pa * sign * pb));
    }
}

/// `x,y,z`.
fn vec3(s: &str) -> Option<DVec3> {
    let v: Vec<f64> = s.split(',').map(|x| x.trim().parse().ok()).collect::<Option<_>>()?;
    (v.len() == 3).then(|| DVec3::new(v[0], v[1], v[2]))
}

/// The polarity of a cable end at `at` leaving along `axis` (the part's frame) on a part with
/// `features`: that of the way its plug sits on the socket there ([`plug_polarity`]); +1 off any
/// socket (a device's own wire leaving it).
fn end_polarity(features: &[FeatureR], at: DVec3, axis: DVec3) -> f64 {
    for f in features {
        let FeatureR::Electric { sockets, .. } = f else { continue };
        for (sys, poses) in sockets {
            let (exit, way) = sys.wire_exit();
            if let Some(k) = poses
                .iter()
                .position(|p| p.transform_point3(exit).distance(at) < 0.5 && (p.matrix3 * way).normalize_or_zero().dot(axis) > 0.99)
            {
                return plug_polarity(poses.len(), k);
            }
        }
    }
    1.0
}

/// The nets the scene's cables make: each part id or cable id → its net's root, with polarity.
/// `polarity(on, at, axis)`: a cable end's, on part `on` (see [`end_polarity`]).
/// A cable end's polarity from (part it is on, where, which way): see [`end_polarity`].
type Polarity<'a> = dyn Fn(&str, Option<DVec3>, Option<DVec3>) -> f64 + 'a;
/// A cable end: the part it is on, where, which way.
type CableEnd = (String, Option<DVec3>, Option<DVec3>);
/// A controller with the part ids on its net, each with its sign.
type SignedWiring<'t> = (String, &'t kb_partdata::power::ControllerPart, Vec<(String, f64)>);

fn nets(scene: &Scene, polarity: &Polarity<'_>) -> Nets {
    let mut nets = Nets::default();
    for doc in &scene.docs {
        for file in &doc.files {
            // The open curve: its id, whether it is a wire, and its ends (part, where, which way).
            let mut open: Option<(String, bool, Vec<CableEnd>)> = None;
            for e in &file.lines {
                let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
                let words: Vec<&str> = text.split_whitespace().collect();
                if !words.first().is_some_and(|w| w.eq_ignore_ascii_case("CURVE")) {
                    continue;
                }
                match words.get(1).map(|w| w.to_ascii_uppercase()).as_deref() {
                    Some("BEGIN") => open = words.iter().find_map(|w| w.strip_prefix("id=")).map(|id| (id.to_string(), false, Vec::new())),
                    Some("END") => {
                        if let Some((id, true, ends)) = open.take() {
                            for (end, at, axis) in ends {
                                // A plug on another cable's plug: that cable (its piece `c3.0`),
                                // taken as stacked the same way round.
                                let part = end.split('.').next().unwrap_or(&end);
                                let sign = if part == end { polarity(part, at, axis) } else { 1.0 };
                                nets.join_signed(&id, part, sign);
                            }
                        }
                    }
                    _ => {
                        let Some((_, wire, ends)) = open.as_mut() else { continue };
                        let field = |k: &str| words.iter().find_map(|w| w.strip_prefix(k));
                        if let Some(f) = field("family=") {
                            *wire = is_wire(f);
                        }
                        if let Some(on) = field("on=")
                            && field("end=").is_some()
                        {
                            ends.push((on.to_string(), field("at=").and_then(vec3), field("axis=").and_then(vec3)));
                        }
                    }
                }
            }
        }
    }
    nets
}

/// The scene line an origin is, if it places a part: its file.
fn part_file(scene: &Scene, (d, f, l): Origin) -> Option<&str> {
    match &scene.docs.get(d as usize)?.files.get(f as usize)?.lines.get(l as usize)?.line {
        Line::Ref { file, .. } => Some(file.as_str()),
        _ => None,
    }
}

/// Each controller part's id, its controller entry and the ids in its net (not itself).
pub fn wiring<'t>(scene: &Scene, table: &'t PowerTable) -> Vec<(String, &'t kb_partdata::power::ControllerPart, Vec<String>)> {
    wiring_signed(scene, table, &|_, _, _| 1.0).into_iter().map(|(id, c, net)| (id, c, net.into_iter().map(|(o, _)| o).collect())).collect()
}

/// [`wiring`], each id in a net with its polarity against the controller's.
fn wiring_signed<'t>(scene: &Scene, table: &'t PowerTable, polarity: &Polarity<'_>) -> Vec<SignedWiring<'t>> {
    let ids = crate::overrides::ids(scene);
    let nets = nets(scene, polarity);
    let mut out = Vec::new();
    let mut names: Vec<&String> = ids.keys().collect();
    names.sort();
    for id in &names {
        let Some(c) = part_file(scene, ids[*id]).and_then(|f| table.controller(f)) else { continue };
        let (root, own) = nets.find(id);
        let net: Vec<(String, f64)> =
            names.iter().filter(|o| **o != *id && nets.root(o) == root).map(|o| (o.to_string(), nets.sign(o) * own)).collect();
        out.push((id.to_string(), c, net));
    }
    out
}

/// A 9V controller's motors turn the other way to a PF one's for the same seating of plugs: so
/// that on the 4548 speed regulator, seen from its dial and turned up (▶), the wire leaving to
/// the left turns a 9V Mini-Motor clockwise seen from its axle hole, and straight back or to the
/// right anticlockwise.
fn unit_polarity(unit: &str) -> f64 {
    if unit.starts_with("9v") { -1.0 } else { 1.0 }
}

/// The model's controllers, their settings (`CONTROL` lines) and the motors each drives, each the
/// way round its plugs make it turn. A motor in two controllers' nets goes with the first (by id);
/// the warnings say so.
pub fn find(scene: &Scene, conn: &ConnView, mech: &Mechanism, table: &PowerTable) -> (Controls, Vec<String>) {
    let ids = crate::overrides::ids(scene);
    let refs = PartRefs { scene, part_of: &conn.part_of, parts: &conn.parts };
    let polarity = |on: &str, at: Option<DVec3>, axis: Option<DVec3>| -> f64 {
        let (Some(at), Some(axis)) = (at, axis) else { return 1.0 };
        let Some(p) = refs.copies(&ids, on).ok().and_then(|p| p.first().copied()) else { return 1.0 };
        conn.parts.get(p as usize).map_or(1.0, |inst| end_polarity(&inst.data.features, at, axis.normalize_or_zero()))
    };
    let mut warnings = Vec::new();
    let mut taken: Vec<usize> = Vec::new();
    let mut taken_free: Vec<usize> = Vec::new();
    let mut list = Vec::new();
    for (id, c, net) in wiring_signed(scene, table, &polarity) {
        let Some(part) = refs.copies(&ids, &id).ok().and_then(|p| p.first().copied()) else { continue };
        let mut motors = Vec::new();
        let mut signs = Vec::new();
        let mut free = Vec::new();
        for (other, sign) in &net {
            for p in refs.copies(&ids, other).unwrap_or_default() {
                for (k, _) in mech.unconnected_motors.iter().enumerate().filter(|(_, mo)| mo.part == p) {
                    if !taken_free.contains(&k) {
                        taken_free.push(k);
                        free.push((k, sign * unit_polarity(c.unit.as_ref())));
                    }
                }
                for (i, _) in mech.motors.iter().enumerate().filter(|(_, mo)| mo.part == p) {
                    if taken.contains(&i) {
                        warnings.push(format!("CONTROL: motor {other} is wired to two controllers; the first drives it"));
                    } else {
                        taken.push(i);
                        motors.push(i);
                        signs.push(sign * unit_polarity(c.unit.as_ref()));
                    }
                }
            }
        }
        let ctl = Controller {
            id: id.clone(),
            part,
            name: c.name.clone(),
            unit: c.unit.to_string(),
            kind: c.kind,
            setting: 0,
            motors,
            polarity: signs,
            free,
            origin: ids.get(&id).copied(),
            file: ids.get(&id).and_then(|&at| part_file(scene, at)).unwrap_or_default().to_string(),
            piece: c.piece.clone(),
        };
        list.push(ctl);
    }
    (Controls { list }, warnings)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_lines_read_and_write_back() {
        assert_eq!(parse_line("CONTROL p2 at=-3"), Some(("p2".into(), -3)));
        assert_eq!(format_line("p2", -3), "CONTROL p2 at=-3");
        assert_eq!(parse_line("CURVE BEGIN id=c1"), None);
        assert_eq!(parse_line("CONTROL p2"), None);
    }

    #[test]
    fn cables_join_parts_into_nets_through_stacked_plugs() {
        let mut n = Nets::default();
        n.join("c1", "p1");
        n.join("c1", "p2");
        n.join("c2", "c1");
        n.join("c2", "p7");
        n.join("c3", "p8");
        assert_eq!(n.root("p7"), n.root("p1"));
        assert_ne!(n.root("p8"), n.root("p1"));
    }

    #[test]
    fn a_cable_stacked_on_another_cables_plug_is_in_its_net() {
        // c1 from the regulator (p1); c2's plug stacked on c1's plug (`on=c1.0`) to the motor
        // (p2); c3 on nothing wired.
        let text = "\
0 !KINEBRICK ID p1\n1 7 0 0 0 1 0 0 0 1 0 0 0 1 2869c02.dat\n\
0 !KINEBRICK ID p2\n1 71 360 -24 0 1 0 0 0 1 0 0 0 1 58120.dat\n\
0 !KINEBRICK CURVE BEGIN id=c1\n0 !KINEBRICK CURVE family=pf_cable part=8886 length=500 file=kb-c1.dat\n\
0 !KINEBRICK CURVE end=a on=p1 at=0,-9,-50 axis=0,0,-1\n0 !KINEBRICK CURVE end=b at=200,0,0 axis=1,0,0\n\
0 !KINEBRICK CURVE END\n\
0 !KINEBRICK CURVE BEGIN id=c2\n0 !KINEBRICK CURVE family=pf_lead length=540 file=kb-c2.dat\n\
0 !KINEBRICK CURVE end=a on=p2 at=0,-23,118 axis=0,0,1\n0 !KINEBRICK CURVE end=b on=c1.0 at=0,-25,-50 axis=0,0,-1\n\
0 !KINEBRICK CURVE END\n\
0 !KINEBRICK CURVE BEGIN id=c3\n0 !KINEBRICK CURVE family=pf_cable part=8886 length=500 file=kb-c3.dat\n\
0 !KINEBRICK CURVE end=a at=0,0,0 axis=1,0,0\n0 !KINEBRICK CURVE end=b at=200,0,0 axis=1,0,0\n\
0 !KINEBRICK CURVE END\n";
        let doc = kb_ldraw::parse_document(text.as_bytes()).0;
        let scene = Scene { docs: vec![std::sync::Arc::new(doc)], ..Default::default() };
        let n = nets(&scene, &|_, _, _| 1.0);
        assert_eq!(n.root("p2"), n.root("p1"));
        assert_ne!(n.root("c3"), n.root("p1"));
    }

    #[test]
    fn a_plug_turned_round_reverses_what_is_beyond_it() {
        let mut n = Nets::default();
        // Regulator p1 to motor p2 by c1 (its plug on p1 reversed); motor p3 on c2, stacked on c1.
        n.join_signed("c1", "p1", -1.0);
        n.join_signed("c1", "p2", 1.0);
        n.join_signed("c2", "c1", 1.0);
        n.join_signed("c2", "p3", -1.0);
        let rel = |n: &Nets, a: &str, b: &str| n.sign(a) * n.sign(b);
        assert_eq!(rel(&n, "p1", "p2"), -1.0);
        assert_eq!(rel(&n, "p1", "p3"), 1.0);
        assert_eq!(rel(&n, "p2", "p3"), -1.0);
    }

    /// The 9V speed regulator example's seating: its socket's four ways, seen from the dial.
    #[test]
    fn the_regulators_wire_to_the_left_differs_from_straight_back_and_right() {
        use kb_partdata::schema::PlugSystem;
        // 2869c02's socket: the plug seated at (0, −16, −20), turned so its +X is the part's −Z.
        let seat = glam::DAffine3::from_mat3_translation(
            glam::DMat3::from_cols_array(&[0.0, 0.0, 1.0, 0.0, 1.0, 0.0, -1.0, 0.0, 0.0]).transpose(),
            DVec3::new(0.0, -16.0, -20.0),
        );
        let poses: Vec<glam::DAffine3> =
            (0..4).map(|k| seat * glam::DAffine3::from_rotation_y(std::f64::consts::FRAC_PI_2 * f64::from(k))).collect();
        let features = [FeatureR::Electric {
            id: "power".into(),
            sockets: vec![(PlugSystem::NineV, poses.clone())],
            blocked: vec![vec![0]],
            cable: None,
            eye: None,
            device: None,
        }];
        let (exit, way) = PlugSystem::NineV.wire_exit();
        let sign_leaving = |dir: DVec3| {
            let p = poses.iter().find(|p| (p.matrix3 * way).dot(dir) > 0.99).unwrap();
            end_polarity(&features, p.transform_point3(exit), dir)
        };
        // The dial is at −Z: left is −X, straight back +Z, right +X.
        let (left, back, right) = (sign_leaving(-DVec3::X), sign_leaving(DVec3::Z), sign_leaving(DVec3::X));
        assert_eq!(back, right);
        assert_eq!(left, -back);
        // The example's wire (straight back, at 0,−11.5,−3) is found on its socket.
        assert_eq!(end_polarity(&features, DVec3::new(0.0, -11.5, -3.0), DVec3::Z), back);
    }
}

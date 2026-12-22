//! The model's pneumatics (plan `mechanism-coverage.md` phase 7), from its parts and tubes: the
//! pneumatic parts' ports where they are (a fitted cylinder's or pump's from its telescope data,
//! on its body piece), the `CURVE` tubes (`pneumatic_tube`) whose ends sit on them, and each
//! valve box's lever turning on its pivot. [`build`] makes the mechanism's air network from them.

use crate::overrides::{PartRefs, PlacedShock};
use glam::DVec3;
use kb_connect::Line3;
use kb_mech::Mechanism;
use kb_mech::air::{AirNet, Node, Pump, Push, Setting, Valve, Volume};
use kb_partdata::schema::AirKind;
use kb_partdata::{FeatureR, PartDataStore};
use smol_str::SmolStr;

/// The tube family in `data/flex.ron`.
pub const TUBE_FAMILY: &str = "pneumatic_tube_bulged";
/// Tubes drawn with plain ends carry air too.
const PLAIN_TUBE_FAMILY: &str = "pneumatic_tube";
/// A tube's end sits on a port this close (LDU).
const ON_PORT: f64 = 10.0;
/// A tube's inside radius (LDU): 1.5 mm.
const TUBE_BORE: f64 = 3.75;
/// What is left in a chamber at the end of its stroke, as LDU of its bore.
const DEAD: f64 = 8.0;
/// A junction's own air (LDU³).
const JUNCTION: f64 = 300.0;
/// A valve lever's throw each way (degrees).
const LEVER_THROW: f64 = 30.0;
/// A cylinder's push damping (N·s/m): a little, so the push doesn't ring.
const PUSH_DAMPING: f64 = 0.5;

/// A pneumatic part where it is in the model.
#[derive(Debug, Clone)]
pub struct AirPart {
    /// The graph part its ports are on (a fitted cylinder's body piece).
    pub part: u32,
    pub kind: AirKind,
    /// Its ports: id, nipple tip and the way out of it (model space).
    pub ports: Vec<(SmolStr, DVec3, DVec3)>,
    pub bore: f64,
    pub rod: f64,
    pub volume: f64,
    pub most: f64,
    pub state: Option<i8>,
    /// A valve box: its pivot (model space) and its lever's graph part, when it is there.
    pub pivot: Option<Line3>,
    pub lever: Option<u32>,
    /// A cylinder or pump: its shock (index into [`crate::overrides::shocks`]).
    pub shock: Option<usize>,
}

/// A tube: the graph parts (`None`: a free end, on a fitted cylinder's piece) and points its two
/// ends are on, and its length.
#[derive(Debug, Clone)]
pub struct Tube {
    pub ends: [(Option<u32>, DVec3); 2],
    pub length: f64,
    /// Its member's file (the drawing finds it by it).
    pub file: String,
}

/// The model's pneumatic parts and tubes.
#[derive(Debug, Clone, Default)]
pub struct AirParts {
    pub parts: Vec<AirPart>,
    pub tubes: Vec<Tube>,
}

impl AirParts {
    pub fn is_empty(&self) -> bool {
        self.tubes.is_empty()
    }
}

/// An `Air` feature placed in the model: kind, ports, [bore, rod, volume, most], held state,
/// pivot and lever.
type FeatureAir = (AirKind, Vec<(SmolStr, DVec3, DVec3)>, [f64; 4], Option<i8>, Option<(DVec3, DVec3)>, Option<SmolStr>);

fn from_feature(f: &FeatureR, xf: glam::DAffine3) -> Option<FeatureAir> {
    let FeatureR::Air { kind, ports, bore, rod, volume, pivot, most, state, lever, .. } = f else { return None };
    let ports = ports.iter().map(|(id, at, d)| (id.clone(), xf.transform_point3(*at), (xf.matrix3 * *d).normalize_or_zero())).collect();
    let pivot = pivot.map(|(c, a)| (xf.transform_point3(c), (xf.matrix3 * a).normalize_or_zero()));
    Some((*kind, ports, [*bore, *rod, *volume, *most], *state, pivot, lever.clone()))
}

/// The model's pneumatic parts and tubes (`store` gives a fitted cylinder's own data).
pub fn find(refs: &PartRefs, store: &PartDataStore) -> AirParts {
    let mut out = AirParts::default();
    // Fitted cylinders and pumps: their telescope part's air, on the body piece.
    let shocks = crate::overrides::shocks(refs);
    for (si, s) in shocks.iter().enumerate() {
        let Some(data) = store.data_for(&kb_ldraw::PartName::new(&format!("{}.dat", s.shock.part))) else { continue };
        for f in &data.features {
            let kb_partdata::schema::Feature::Air(a) = f else { continue };
            let raw = kb_partdata::resolve_air(a);
            let Some((kind, ports, [bore, rod, volume, most], state, _, _)) = from_feature(&raw, s.fit.frame) else { continue };
            out.parts.push(AirPart {
                part: s.cylinder,
                kind,
                ports,
                bore,
                rod,
                volume,
                most,
                state,
                pivot: None,
                lever: None,
                shock: Some(si),
            });
        }
    }
    // Every other part with air of its own (a valve drawn in one position also carries its box's:
    // the one held in its position is it).
    for (p, part) in refs.parts.iter().enumerate() {
        let airs: Vec<&FeatureR> = part.data.features.iter().filter(|f| matches!(f, FeatureR::Air { .. })).collect();
        let own = airs.iter().position(|f| matches!(f, FeatureR::Air { state: Some(_), .. })).unwrap_or(0);
        for f in airs.into_iter().skip(own).take(1) {
            let Some((kind, ports, [bore, rod, volume, most], state, pivot, lever)) = from_feature(f, part.xform) else { continue };
            if matches!(kind, AirKind::Cylinder | AirKind::Pump) {
                // An unfitted cylinder or pump moves no air: it is one part.
                continue;
            }
            let pivot = pivot.map(|(point, dir)| Line3 { point, dir });
            // Its lever: that part, nearest the pivot.
            let lever = match (&lever, pivot) {
                (Some(name), Some(line)) => refs
                    .parts
                    .iter()
                    .enumerate()
                    .filter(|(q, o)| {
                        *q != p
                            && part_name(refs, *q as u32).is_some_and(|n| n.eq_ignore_ascii_case(name))
                            && o.xform.translation.distance(line.point) < 15.0
                    })
                    .min_by(|a, b| a.1.xform.translation.distance(line.point).total_cmp(&b.1.xform.translation.distance(line.point)))
                    .map(|(q, _)| q as u32),
                _ => None,
            };
            out.parts.push(AirPart { part: p as u32, kind, ports, bore, rod, volume, most, state, pivot, lever, shock: None });
        }
    }
    // Tubes: CURVE helpers of the tube family.
    let ids = crate::overrides::ids(refs.scene);
    for h in crate::overrides::placed_helpers(refs.scene, kb_editor::curve::WORD) {
        let Some(curve) = kb_editor::curve::Curve::parse(&h.intent) else { continue };
        if curve.family != TUBE_FAMILY && curve.family != PLAIN_TUBE_FAMILY {
            continue;
        }
        let ends: Option<Vec<(Option<u32>, DVec3)>> = curve
            .ends
            .iter()
            .map(|e| match &e.on {
                Some(id) => {
                    let part = refs.in_copy(&ids, id, h.within)?;
                    Some((Some(part), refs.parts[part as usize].xform.transform_point3(e.at)))
                }
                // A free end: where it is in the file, as that copy of it is placed.
                None => match h.within {
                    None => Some((None, e.at)),
                    Some(k) => Some((None, refs.scene.placements.get(k as usize)?.xform.transform_point3(e.at))),
                },
            })
            .collect();
        let Some(ends) = ends.and_then(|e| <[_; 2]>::try_from(e).ok()) else { continue };
        let length = match curve.size {
            kb_editor::curve::Size::Length(l) => l,
            _ => ends[0].1.distance(ends[1].1) * 1.2,
        };
        out.tubes.push(Tube { ends, length, file: curve.file.to_string() });
    }
    out
}

fn part_name(refs: &PartRefs, p: u32) -> Option<String> {
    let i = refs.part_of.iter().position(|x| *x == Some(p))?;
    match &refs.scene.instances[i].mesh {
        kb_mesh::MeshKey::Library(n) => Some(n.stem().to_string()),
        _ => None,
    }
}

/// Each valve box's lever turns on its pivot (the box drawn with its lever split off).
pub fn valve_joints(air: &AirParts) -> Vec<(kb_connect::JointOverride, String)> {
    air.parts
        .iter()
        .filter_map(|a| {
            let (Some(lever), Some(line)) = (a.lever, a.pivot) else { return None };
            Some((
                kb_connect::JointOverride { a: a.part, b: lever, kind: kb_connect::ForcedJoint::Turn(Some(line)) },
                "valve lever".to_string(),
            ))
        })
        .collect()
}

/// The port a tube end at `at` on graph part `part` (`None`: any) sits on: (air part, port),
/// nearest.
fn port_at(air: &AirParts, part: Option<u32>, at: DVec3) -> Option<(usize, usize)> {
    air.parts
        .iter()
        .enumerate()
        .filter(|(_, a)| part.is_none_or(|p| a.part == p))
        .flat_map(|(ai, a)| a.ports.iter().enumerate().map(move |(pi, p)| (ai, pi, p.1.distance(at))))
        .filter(|&(_, _, d)| d <= ON_PORT)
        .min_by(|a, b| a.2.total_cmp(&b.2))
        .map(|(ai, pi, _)| (ai, pi))
}

/// The mechanism's air network from the model's parts and tubes (each fitted cylinder and pump
/// gets a spring carrying its push), and a message for each tube end on no port. Valve levers get
/// their throw as a limit.
pub fn build(
    air: &AirParts,
    shocks: &[PlacedShock],
    conn: &crate::conn_view::ConnView,
    mech: &mut Mechanism,
) -> (Option<AirNet>, Vec<String>) {
    let mut warnings = Vec::new();
    if air.tubes.is_empty() {
        return (None, warnings);
    }
    let cl = &conn.graph.cluster_of;
    // Ports: one index per (air part, port).
    let mut index = Vec::new();
    let mut first = Vec::new();
    for a in &air.parts {
        first.push(index.len());
        index.extend((0..a.ports.len()).map(|_| ()));
    }
    let ports = index.len();
    let pid = |ai: usize, name: &str| air.parts[ai].ports.iter().position(|p| p.0 == name).map(|pi| first[ai] + pi);
    let mut net = AirNet { ports, tubed: vec![false; ports], ..Default::default() };
    // Tubes: their ends' ports joined, their own air.
    for t in &air.tubes {
        let ends: Vec<Option<usize>> = t.ends.iter().map(|&(part, at)| port_at(air, part, at).map(|(ai, pi)| first[ai] + pi)).collect();
        match (ends[0], ends[1]) {
            (Some(a), Some(b)) => {
                net.tubed[a] = true;
                net.tubed[b] = true;
                net.joins.push((a, b));
                net.nodes.push(Node {
                    port: Some(a),
                    volume: Volume::Fixed(std::f64::consts::PI * TUBE_BORE * TUBE_BORE * t.length),
                    air: 0.0,
                    pressure: 1.0,
                    part: t.ends[0].0.or(t.ends[1].0).unwrap_or(0),
                    what: "tube".into(),
                    key: t.file.clone(),
                });
            }
            _ => warnings.push(format!("CURVE {}: a tube end is on no port (within {ON_PORT} LDU of a nipple)", t.file)),
        }
    }
    let to_m2 = |a: f64| a * kb_mech::dynamics::LDU_M * kb_mech::dynamics::LDU_M;
    for (ai, a) in air.parts.iter().enumerate() {
        let area = std::f64::consts::PI * a.bore * a.bore;
        let annulus = std::f64::consts::PI * (a.bore * a.bore - a.rod * a.rod).max(0.0);
        match a.kind {
            AirKind::Cylinder | AirKind::Pump => {
                let Some(s) = a.shock.and_then(|si| shocks.get(si)) else { continue };
                let (cyl, rod) = (cl[s.cylinder as usize], cl[s.rod as usize]);
                let spring = mech.springs.len();
                mech.springs.push(kb_mech::Spring {
                    a: cyl,
                    b: rod,
                    pa: s.fit.a,
                    pb: s.fit.b,
                    rest: s.shock.max,
                    rate: Some((0.0, PUSH_DAMPING)),
                    anchors: vec![s.cylinder, s.rod],
                    ..Default::default()
                });
                let stroke = s.shock.max - s.shock.min;
                let chamber = |area: f64, grows: bool| Volume::Chamber {
                    spring,
                    area,
                    from: if grows { s.shock.min } else { s.shock.max },
                    grows,
                    stroke,
                    dead: area * DEAD,
                };
                if a.kind == AirKind::Cylinder {
                    let mut sides = Vec::new();
                    if let Some(p) = pid(ai, "extend") {
                        sides.push((net.nodes.len(), to_m2(area)));
                        net.nodes.push(Node {
                            port: Some(p),
                            volume: chamber(area, true),
                            air: 0.0,
                            pressure: 1.0,
                            part: s.cylinder,
                            what: "cylinder (out)".into(),
                            key: String::new(),
                        });
                    }
                    if let Some(p) = pid(ai, "retract") {
                        sides.push((net.nodes.len(), -to_m2(annulus)));
                        net.nodes.push(Node {
                            port: Some(p),
                            volume: chamber(annulus, false),
                            air: 0.0,
                            pressure: 1.0,
                            part: s.cylinder,
                            what: "cylinder (in)".into(),
                            key: String::new(),
                        });
                    }
                    net.pushes.push(Push { spring, sides });
                } else if let Some(out) = pid(ai, "out") {
                    let node = net.nodes.len();
                    net.nodes.push(Node {
                        port: None,
                        volume: chamber(area, true),
                        air: 0.0,
                        pressure: 1.0,
                        part: s.cylinder,
                        what: "pump".into(),
                        key: String::new(),
                    });
                    net.pushes.push(Push { spring, sides: vec![(node, to_m2(area))] });
                    net.pumps.push(Pump { node, out, most: a.most, spring, limit: None });
                }
            }
            AirKind::Tank | AirKind::Junction => {
                let ps: Vec<usize> = (0..a.ports.len()).map(|pi| first[ai] + pi).collect();
                for w in ps.windows(2) {
                    net.joins.push((w[0], w[1]));
                }
                if let Some(&p) = ps.first() {
                    let v = if a.kind == AirKind::Tank { a.volume } else { JUNCTION };
                    net.nodes.push(Node {
                        port: Some(p),
                        volume: Volume::Fixed(v),
                        air: 0.0,
                        pressure: 1.0,
                        part: a.part,
                        what: if a.kind == AirKind::Tank { "tank".into() } else { "T-piece".into() },
                        key: String::new(),
                    });
                }
            }
            AirKind::Valve => {
                let (Some(inlet), Some(pa), Some(pb)) = (pid(ai, "in"), pid(ai, "a"), pid(ai, "b")) else { continue };
                let setting = match (a.lever, a.pivot) {
                    (Some(lever), Some(line)) => {
                        let (bx, lv) = (cl[a.part as usize], cl[lever as usize]);
                        // The lever's joint (or the box's, the other way round).
                        let (child, flip) = if mech.bodies[lv as usize].parent == Some(bx) { (lv, 1.0) } else { (bx, -1.0) };
                        match (mech.bodies[child as usize].coord, mech.bodies[child as usize].axis) {
                            (Some(k), Some(axis)) => {
                                let sign = flip * axis.dir.dot(line.dir).signum();
                                let t = LEVER_THROW.to_radians();
                                mech.set_coord_limit(k, Some((-t, t)), kb_mech::LimitSource::Data);
                                Setting::Lever { coord: k, sign }
                            }
                            _ => Setting::Held(a.state.unwrap_or(0)),
                        }
                    }
                    _ => Setting::Held(a.state.unwrap_or(0)),
                };
                net.valves.push(Valve { inlet, a: pa, b: pb, setting, part: a.part });
                net.nodes.push(Node {
                    port: Some(inlet),
                    volume: Volume::Fixed(JUNCTION),
                    air: 0.0,
                    pressure: 1.0,
                    part: a.part,
                    what: "valve".into(),
                    key: String::new(),
                });
            }
        }
    }
    // Everything starts at the air's pressure.
    for n in 0..net.nodes.len() {
        net.nodes[n].air = net.volume(mech, n);
    }
    (Some(net), warnings)
}

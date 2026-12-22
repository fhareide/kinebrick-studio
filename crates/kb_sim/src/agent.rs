//! What agents read of a model (`docs/plans/agent-tools.md`): its parts and its check, as JSON,
//! naming parts by [`crate::handles`]. The window's live link answers with these; they need no
//! renderer, so tests run them on a model loaded headless.
//!
//! Text from the model (part names, ids) is returned as values: it is data, not instructions.

use crate::handles::Handles;
use crate::model::Model;
use kb_ldraw::{Library, Line};
use kb_partdata::{ConnKind, Gender, SecKind};
use serde_json::{Value, json};

/// The most parts one answer lists.
pub const MAX_PARTS: usize = 500;
/// Parts named for each group (an island, a body) before "and N more".
const NAMED: usize = 12;

/// Which parts [`parts`] lists.
#[derive(Debug, Clone, Default)]
pub struct PartsQuery {
    /// Words matched against the handle, part file and title (all must match, any case).
    pub text: Option<String>,
    /// Only these handles.
    pub handles: Vec<String>,
    /// Add each part's connectors.
    pub connectors: bool,
    pub limit: usize,
}

fn r1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0 + 0.0
}

fn v3(v: glam::DVec3) -> [f64; 3] {
    [r1(v.x), r1(v.y), r1(v.z)]
}

fn dir3(v: glam::DVec3) -> [f64; 3] {
    let r = |x: f64| (x * 1000.0).round() / 1000.0 + 0.0;
    [r(v.x), r(v.y), r(v.z)]
}

/// The part file a scene instance's line places.
pub fn part_file(m: &Model, inst: usize) -> Option<String> {
    let (d, f, l) = m.loaded.scene.instances.get(inst)?.origin;
    let doc = m.loaded.scene.docs.get(d as usize)?;
    match &doc.files.get(f as usize)?.lines.get(l as usize)?.line {
        Line::Ref { file, .. } => Some(file.as_str().to_string()),
        _ => None,
    }
}

/// Each once, in order.
fn unique(it: impl Iterator<Item = String>) -> Vec<String> {
    let mut out: Vec<String> = Vec::new();
    for x in it {
        if !out.contains(&x) {
            out.push(x);
        }
    }
    out
}

/// Parts that cut into each other where they are built ([`Model::overlaps`]), by handle: a pin or
/// axle in a hole the wrong way first, then the deepest. `part` is the one the app shows as glass
/// (the smaller, or the pin).
pub fn overlaps(m: &Model, h: &Handles, found: &[crate::interference::Overlap]) -> Vec<Value> {
    let mut found: Vec<&crate::interference::Overlap> = found.iter().collect();
    found.sort_by(|x, y| y.unseated.cmp(&x.unseated).then(y.depth.total_cmp(&x.depth)));
    let file = |p: u32| m.conn.as_ref().and_then(|c| c.inst_of.get(p as usize)).and_then(|&i| part_file(m, i as usize));
    found
        .into_iter()
        .filter_map(|o| {
            let mut v = json!({
                "part": h.of_part(m, o.a)?,
                "part_file": file(o.a),
                "into": h.of_part(m, o.b)?,
                "into_file": file(o.b),
                "depth": (o.depth * 10.0).round() / 10.0,
            });
            if o.collar {
                v["collar_in_hole"] = json!(true);
            } else if o.unseated {
                v["wrong_way_in_hole"] = json!(true);
            }
            Some(v)
        })
        .collect()
}

/// Handles of `parts` (graph parts), the first [`NAMED`] of them, and how many there are.
pub fn named(m: &Model, h: &Handles, parts: impl IntoIterator<Item = u32>) -> Value {
    let mut all: Vec<&str> = parts.into_iter().filter_map(|p| h.of_part(m, p)).collect();
    all.dedup();
    let n = all.len();
    all.truncate(NAMED);
    json!({"parts": all, "count": n})
}

/// A connector as snapping sees it (what `add_part` names by number): the part's own pins, holes
/// and studs in order, then the stud sockets under it. `conn`: the part's own connector, when it
/// is one.
pub fn port(p: &kb_editor::snap::Port, conn: Option<&kb_partdata::Conn>, xf: &glam::DAffine3, index: usize) -> Value {
    use kb_editor::snap::PortKind;
    if let Some(k) = conn {
        return connector(k, xf, index);
    }
    let kind = match p.kind {
        PortKind::AntiStud => "stud socket (underneath)",
        PortKind::Stud => "stud",
        _ => "connector",
    };
    json!({"connector": index, "kind": kind, "at": v3(xf.transform_point3(p.origin)), "dir": dir3((xf.matrix3 * p.axis).normalize_or_zero())})
}

/// Every connector of a part for snapping, numbered as `add_part` takes them.
pub fn ports_json(data: &kb_partdata::ResolvedPart, bounds: Option<(glam::DVec3, glam::DVec3)>, xf: &glam::DAffine3) -> Vec<Value> {
    // `snap::ports` lists the part's own connectors first, less ball joints, then sockets.
    let own: Vec<&kb_partdata::Conn> = data.conns.iter().filter(|c| !matches!(c.kind, ConnKind::Ball { .. })).collect();
    kb_editor::snap::ports(data, bounds).iter().enumerate().map(|(k, p)| port(p, own.get(k).copied(), xf, k)).collect()
}

fn connector(k: &kb_partdata::Conn, xf: &glam::DAffine3, index: usize) -> Value {
    let kind = match &k.kind {
        ConnKind::Cyl { gender, sections, friction, .. } => {
            let axle = sections.iter().any(|s| s.kind == SecKind::Axle);
            let round = sections.iter().any(|s| s.kind == SecKind::Round);
            let shape = match (axle, round) {
                (true, true) => "axle and round",
                (true, false) => "axle",
                _ => "round",
            };
            let what = match gender {
                Gender::Male => format!("{shape} pin or axle"),
                Gender::Female => format!("{shape} hole"),
            };
            if *friction { format!("{what}, friction") } else { what }
        }
        ConnKind::Stud { .. } => "stud".into(),
        ConnKind::Ball { gender: Gender::Male, .. } => "ball".into(),
        ConnKind::Ball { .. } => "ball socket".into(),
    };
    let mut c = json!({
        "connector": index,
        "kind": kind,
        "at": v3(xf.transform_point3(k.origin)),
        "dir": dir3((xf.matrix3 * k.axis).normalize_or_zero()),
    });
    if k.length() > 0.0 {
        c["length"] = json!(r1(k.length()));
    }
    if k.spins {
        c["motor_output"] = json!(true);
    }
    c
}

/// The model's parts, by handle: part file, title, colour, position, the body it moves with
/// (numbered for this answer only), and with `connectors` its connectors in model space (LDU,
/// LDraw axes: −Y is up).
pub fn parts(m: &Model, lib: Option<&Library>, q: &PartsQuery) -> Result<Value, String> {
    let h = Handles::new(m);
    let words: Vec<String> = q.text.iter().flat_map(|t| t.split_whitespace()).map(str::to_lowercase).collect();
    let mut want: Option<Vec<usize>> = None;
    if !q.handles.is_empty() {
        let mut v = Vec::new();
        for handle in &q.handles {
            v.extend(h.resolve(handle)?);
        }
        want = Some(v);
    }
    let limit = if q.limit == 0 { MAX_PARTS } else { q.limit.min(MAX_PARTS) };
    let scene = &m.loaded.scene;
    let conn = m.conn.as_ref();
    let mut seen = std::collections::HashSet::new();
    let (mut out, mut matched) = (Vec::new(), 0usize);
    for (i, inst) in scene.instances.iter().enumerate() {
        let Some(handle) = h.get(i) else { continue };
        if want.as_ref().is_some_and(|w| !w.contains(&i)) || !seen.insert(handle.to_string()) {
            continue;
        }
        let file = part_file(m, i).unwrap_or_default();
        let mut title =
            lib.and_then(|l| l.entry(&kb_ldraw::PartName::new(&file))).map(|e| e.description.as_str().to_string()).unwrap_or_default();
        // A helper's piece (`b1.0`): bent in place, so its file is its own and its origin is not
        // where it is.
        if title.is_empty()
            && let Some((helper, _)) = kb_editor::helpers::piece_id(handle.split('@').next().unwrap_or(handle))
        {
            title = format!("made by helper {helper}");
        }
        if !words.is_empty() {
            let hay = format!("{handle} {file} {title}").to_lowercase();
            if !words.iter().all(|w| hay.contains(w.as_str())) {
                continue;
            }
        }
        matched += 1;
        if out.len() >= limit {
            continue;
        }
        let mut p = json!({
            "part": handle,
            "file": file,
            "title": title,
            "colour": inst.color.0,
            "at": v3(instance_centre(m, i)),
        });
        if let Some((lo, hi)) = instance_box(m, i) {
            p["box"] = json!({"min": v3(lo), "max": v3(hi)});
        }
        // Its line's own position and rotation (LDraw's a to i, by rows), as `add_part` takes
        // them. A helper's bent piece has neither: its shape is drawn in place.
        if kb_editor::helpers::piece_id(handle.split('@').next().unwrap_or(handle)).is_none() {
            let (x, y, z) = (inst.xform.matrix3.x_axis, inst.xform.matrix3.y_axis, inst.xform.matrix3.z_axis);
            let r = |v: f64| (v * 1e6).round() / 1e6 + 0.0;
            p["origin"] = json!(v3(inst.xform.translation));
            p["rotation"] = json!([r(x.x), r(y.x), r(z.x), r(x.y), r(y.y), r(z.y), r(x.z), r(y.z), r(z.z)]);
        }
        if let Some(b) = m.body_of_instance(i) {
            p["body"] = json!(b);
        }
        if q.connectors
            && let Some(c) = conn
            && let Some(Some(gp)) = c.part_of.get(i)
        {
            let pi = &c.parts[*gp as usize];
            let key = m.loaded.instance_key.get(i).copied().unwrap_or(u32::MAX);
            p["connectors"] = json!(ports_json(&pi.data, m.key_bounds.get(key as usize).copied().flatten(), &pi.xform));
        }
        out.push(p);
    }
    let mut v = json!({"parts": out, "matched": matched});
    if matched > out.len() {
        v["note"] = json!(format!("{} more match; narrow the text or raise the limit (at most {MAX_PARTS})", matched - out.len()));
    }
    if conn.is_none() {
        v["note_connectivity"] = json!("connectivity is not built yet: no bodies or connectors");
    }
    Ok(v)
}

/// Where a scene instance is: the middle of its mesh's box, placed (its origin when the mesh is
/// not in yet). A helper's bent piece has its origin at the model's.
pub fn instance_centre(m: &Model, i: usize) -> glam::DVec3 {
    let inst = &m.loaded.scene.instances[i];
    let key = m.loaded.instance_key.get(i).copied().unwrap_or(u32::MAX);
    match m.key_bounds.get(key as usize).copied().flatten() {
        Some((lo, hi)) => inst.xform.transform_point3((lo + hi) * 0.5),
        None => inst.xform.translation,
    }
}

/// Instance `i`'s box in model space (its own box turned as it is), when its mesh is known.
pub fn instance_box(m: &Model, i: usize) -> Option<(glam::DVec3, glam::DVec3)> {
    let inst = &m.loaded.scene.instances[i];
    let key = m.loaded.instance_key.get(i).copied().unwrap_or(u32::MAX);
    let (a, b) = m.key_bounds.get(key as usize).copied().flatten()?;
    let mut lo = glam::DVec3::splat(f64::INFINITY);
    let mut hi = glam::DVec3::splat(f64::NEG_INFINITY);
    for k in 0..8 {
        let c =
            glam::DVec3::new(if k & 1 == 0 { a.x } else { b.x }, if k & 2 == 0 { a.y } else { b.y }, if k & 4 == 0 { a.z } else { b.z });
        let w = inst.xform.transform_point3(c);
        lo = lo.min(w);
        hi = hi.max(w);
    }
    Some((lo, hi))
}

/// What a helper's word makes.
fn helper_kind(word: &str, intent: &[String]) -> String {
    let family = intent.iter().find_map(|l| l.split_whitespace().find_map(|w| w.strip_prefix("family="))).unwrap_or("");
    match word.to_ascii_uppercase().as_str() {
        "FLEX" => "chain or tread".into(),
        "BAND" => "rubber band".into(),
        "STRING" => "string".into(),
        "SPRING" => "shock absorber or linear actuator".into(),
        "CURVE" if family.contains("tube") => "pneumatic tube".into(),
        "CURVE" if family.contains("axle") => "flexible axle".into(),
        "CURVE" if family.contains("hose") => "hose".into(),
        "CURVE" if !family.is_empty() => format!("cable or curve ({family})"),
        "CURVE" => "flexible part".into(),
        other => other.to_ascii_lowercase(),
    }
}

/// The ids of the model's helpers.
pub fn helper_ids(m: &Model) -> Vec<String> {
    let doc = m.editor.doc();
    let mut out = Vec::new();
    for d in 0..doc.docs().len() as u32 {
        for f in 0..doc.docs()[d as usize].files.len() as u32 {
            out.extend(kb_editor::helpers::blocks(doc, d, f).into_iter().filter_map(|b| b.id.map(|i| i.to_string())));
        }
    }
    out
}

/// The model's helpers: id, what it makes, the parts it is fitted to, and how many pieces it has.
fn helpers(m: &Model, h: &Handles) -> Vec<Value> {
    let doc = m.editor.doc();
    let ids = crate::overrides::ids(&m.loaded.scene);
    let mut out = Vec::new();
    for d in 0..doc.docs().len() as u32 {
        for f in 0..doc.docs()[d as usize].files.len() as u32 {
            for b in kb_editor::helpers::blocks(doc, d, f) {
                let Some(id) = &b.id else { continue };
                let intent = b.intent(doc);
                // Anchors: any `key=value` whose value is a part's id.
                let mut on: Vec<String> = Vec::new();
                for line in &intent {
                    for w in line.split_whitespace() {
                        if let Some((_, v)) = w.split_once('=')
                            && let Some(&origin) = ids.get(v)
                            && let Some(i) = m.loaded.scene.instances.iter().position(|x| x.origin == origin)
                            && let Some(name) = h.get(i)
                            && !on.iter().any(|o| o == name)
                        {
                            on.push(name.to_string());
                        }
                    }
                }
                out.push(json!({
                    "helper": id.as_str(),
                    "kind": helper_kind(&b.word, &intent),
                    "on": on,
                    "pieces": b.part_lines(doc).len(),
                }));
            }
        }
    }
    out
}

pub fn proposal(c: &crate::connect_to::Proposal) -> Value {
    use crate::connect_to::Proposal;
    use kb_connect::ForcedJoint;
    match c {
        Proposal::Joint(j) => json!({"joint": match j {
            ForcedJoint::Rigid => "rigid",
            ForcedJoint::Turn(_) => "turn",
            ForcedJoint::Slide(_) => "slide",
            ForcedJoint::TurnSlide(_) => "turnslide",
            ForcedJoint::Slot(_) => "slot",
            ForcedJoint::None => "none",
        }}),
        Proposal::Remove => json!({"joint": "as found"}),
        Proposal::Mesh(..) => json!({"mesh": true}),
        Proposal::SlideOn(l) => json!({"joint": "slide", "along": [l.dir.x, l.dir.y, l.dir.z]}),
    }
}

pub fn joint_kind(k: &kb_connect::JointKind) -> Value {
    use kb_connect::JointKind;
    match k {
        JointKind::Rigid => json!({"kind": "rigid"}),
        JointKind::Revolute { axis, friction, slides } => json!({
            "kind": if *slides { "turnslide" } else { "turn" },
            "axis": {"at": v3(axis.point), "dir": dir3(axis.dir)},
            "friction": friction,
        }),
        JointKind::Prismatic { axis } => json!({"kind": "slide", "axis": {"at": v3(axis.point), "dir": dir3(axis.dir)}}),
        #[allow(unreachable_patterns)]
        other => json!({"kind": format!("{other:?}").to_lowercase()}),
    }
}

/// The model as it stands: problems with their parts and ready fixes, what moves (joints other
/// than rigid, and every joint set by hand), gear meshes, motors, and each moving group's state.
/// Every part by handle. It does not simulate.
pub fn check(m: &Model) -> Result<Value, String> {
    let h = Handles::new(m);
    let name = |p: u32| h.of_part(m, p).map(str::to_string);
    let problems: Vec<Value> = m
        .problems
        .iter()
        .enumerate()
        .map(|(i, p)| {
            let fixes: Vec<Value> = p
                .fixes
                .iter()
                .enumerate()
                .map(|(k, f)| {
                    let mut v = proposal(&f.change);
                    v["fix"] = json!(k);
                    v["label"] = json!(f.label);
                    v["a"] = json!(name(f.a));
                    v["b"] = json!(name(f.b));
                    v
                })
                .collect();
            json!({
                "problem": i,
                "severity": format!("{:?}", p.severity).to_lowercase(),
                "title": p.title,
                "detail": p.detail,
                "parts": unique(p.culprits.iter().filter_map(|&c| name(c))),
                "around": unique(p.context.iter().filter_map(|&c| name(c))),
                "fixes": fixes,
            })
        })
        .collect();
    let mut v = json!({
        "parts": m.loaded.scene.instances.len(),
        "missing_parts": m.loaded.scene.missing,
        "files_with_unsaved_changes": m.edited().len(),
        "problems": problems,
        "override_warnings": m.override_warnings,
    });
    let Some(c) = m.conn.as_ref() else {
        v["note"] = json!("connectivity is not built yet");
        return Ok(v);
    };
    let g = &c.graph;
    let joints: Vec<Value> = g
        .joints
        .iter()
        .filter(|j| !matches!(j.kind, kb_connect::JointKind::Rigid) || !matches!(j.source, kb_connect::JointSource::Inferred))
        .map(|j| {
            let mut v = joint_kind(&j.kind);
            v["a"] = json!(name(j.a));
            v["b"] = json!(name(j.b));
            v["set_by_hand"] = json!(c.joint_by_hand(j));
            v
        })
        .collect();
    let meshes: Vec<Value> = g
        .meshes
        .iter()
        .map(|g| {
            json!({
                "a": name(g.a.0), "b": name(g.b.0),
                "kind": format!("{:?}", g.kind).to_lowercase(),
                "ratio": (g.ratio * 1000.0).round() / 1000.0,
                "set_by_hand": g.forced && !matches!(g.kind, kb_connect::MeshKind::Clutch),
                "tooth_phase_error": g.phase_error.map(|e| (e * 100.0).round() / 100.0),
                "tooth_on_tooth": g.phase_error.is_some_and(|e| e > 0.25),
            })
        })
        .collect();
    // What the model switches off by hand: meshes and joints the geometry would give.
    let ov0 = &c.overrides;
    v["switched_off_by_hand"] = json!({
        "gear_meshes": ov0.meshes.iter().filter(|o| !o.on).map(|o| json!({"a": name(o.a.0), "b": name(o.b.0)})).collect::<Vec<_>>(),
        "joints": ov0.joints.iter().filter(|j| j.kind == kb_connect::ForcedJoint::None).map(|j| json!({"a": name(j.a), "b": name(j.b)})).collect::<Vec<_>>(),
    });
    v["helpers"] = json!(helpers(m, &h));
    v["moving_joints"] = json!(joints);
    v["gear_meshes"] = json!(meshes);
    // The parts without connector data, by handle: they join nothing.
    let mut without: Vec<&str> =
        (0..m.loaded.scene.instances.len()).filter(|&i| c.part_of.get(i).is_some_and(|p| p.is_none())).filter_map(|i| h.get(i)).collect();
    without.dedup();
    let n = without.len();
    without.truncate(NAMED * 4);
    v["coverage"] = json!({
        "parts_with_connector_data": c.coverage.0,
        "parts": c.coverage.1,
        "without_connector_data": without,
        "without_count": n,
    });
    let ov = &c.overrides;
    v["simulation"] = json!({
        "gravity": ov.gravity.is_some(),
        "contacts": ov.contacts_live,
        "gear_teeth_catch_pawls": ov.teeth,
        "interference_check": ov.interference,
        "floor": ov.floor,
        "real_motors": m.real.is_some(),
    });
    let weighed = |always: bool| -> Vec<&str> {
        let mut w: Vec<&str> = ov.weights.iter().filter(|&&(_, a)| a == always).filter_map(|&(p, _)| h.of_part(m, p)).collect();
        w.dedup();
        w.truncate(NAMED);
        w
    };
    let (always, never) = (weighed(true), weighed(false));
    if !always.is_empty() || !never.is_empty() {
        v["weight"] = json!({"always": always, "never": never});
    }
    if !ov.rest.is_empty() {
        v["resting"] = json!(ov.rest.iter().filter_map(|&p| h.of_part(m, p)).take(NAMED).collect::<Vec<_>>());
    }
    let (setup, _) = crate::balls::model_setup(&m.loaded.scene);
    if let Some(s) = setup {
        let inputs: Vec<_> =
            s.sources.iter().map(|q| json!({"at": q.at, "batch": q.batch.unwrap_or(1), "every_s": (crate::ball_run::Feed::of(q).every * 100.0).round() / 100.0, "rate": q.rate, "count": q.count, "spread": q.spread})).collect();
        let exits: Vec<_> = s
            .sinks
            .iter()
            .map(|z| {
                let size: [f64; 3] = [0, 1, 2].map(|k| z.hi[k] - z.lo[k]);
                json!({"at": z.center(), "size": size})
            })
            .collect();
        v["ball_run"] = json!({"inputs": inputs, "exits": exits});
    }
    if let (Some(l), _) = crate::level::parse(&m.loaded.scene) {
        let r = &l.rules;
        let locked = m.loaded.scene.instances.len() - l.player_parts(&m.loaded.scene).len();
        v["level"] = json!({
            "name": l.name, "hint": l.hint, "balls": l.balls, "time": l.time,
            "parts": r.parts, "counts": r.counts, "budget": r.budget, "motors": r.motors,
            "locked_parts": locked,
        });
    }
    let Some(mech) = m.mech.as_ref() else {
        v["note"] = json!("the mechanism is not built yet");
        return Ok(v);
    };
    v["motors"] = mech
        .motors
        .iter()
        .map(|mo| json!({"part": name(mo.part), "model": mo.model, "rpm": r1(mo.rpm), "drives": named(m, &h, mech.bodies[mo.output as usize].parts.iter().copied())}))
        .collect();
    v["motors_driving_nothing"] = json!(mech.unconnected_motors.len());
    // The groups as the timeline drives them: a mechanism just rebuilt (after an edit) gets its
    // drivers only when it plays, so read them off a copy with the timeline applied.
    let driven_copy = (!m.playing).then(|| {
        let mut d = mech.clone();
        let t = d.t;
        m.timeline.apply(&mut d, None, t);
        d.solve_velocities();
        d
    });
    let mech = driven_copy.as_ref().unwrap_or(mech);
    v["groups"] = mech
        .islands
        .iter()
        .enumerate()
        .map(|(k, isl)| {
            let parts =
                mech.bodies.iter().filter(|b| b.coord.is_some_and(|c| isl.coords.contains(&c))).flat_map(|b| b.parts.iter().copied());
            json!({
                "group": k,
                "state": format!("{:?}", isl.state).to_lowercase(),
                "free_motions": isl.free_dof,
                "driven": isl.driven,
                "gear_couplings": isl.couplings.len(),
                "linkage_loops": isl.closures.len(),
                "moving": named(m, &h, parts),
            })
        })
        .collect();
    v["bodies"] = json!(mech.bodies.len());
    v["timeline"] = timeline(m, mech, &name);
    // Springs and bands that pull, and gears a spring presses into mesh while it plays.
    v["springs"] = mech
        .springs
        .iter()
        .map(|sp| {
            let anchors: Vec<u32> = if sp.anchors.is_empty() {
                [sp.a, sp.b].iter().filter_map(|&b| mech.bodies.get(b as usize).and_then(|b| b.parts.first().copied())).collect()
            } else {
                sp.anchors.clone()
            };
            json!({
                "between": anchors.iter().filter_map(|&p| name(p)).collect::<Vec<_>>(),
                "kind": if sp.slack { "pulls only (a band)" } else { "spring" },
                "rest_length_ldu": r1(sp.rest),
            })
        })
        .collect();
    v["pressed_gears"] = mech
        .presses
        .iter()
        .enumerate()
        .map(|(k, pr)| {
            json!({
                "a": name(pr.gears[0].0),
                "b": name(pr.gears[1].0),
                "in_mesh_now": mech.press_engaged(k),
                "mesh_distance_ldu": r1(pr.dist),
                "distance_now_ldu": r1(pr.dist + mech.press_gap(k)),
            })
        })
        .collect();
    Ok(v)
}

/// The timeline's tracks: what each drives and how fast (a motor in % of its rated speed, a
/// part in rpm or LDU/s), and whether the timeline's keys are in use.
fn timeline(m: &Model, mech: &kb_mech::Mechanism, name: &dyn Fn(u32) -> Option<String>) -> Value {
    use crate::timeline::Target;
    let tl = &m.timeline;
    let tracks: Vec<Value> = tl
        .tracks
        .iter()
        .map(|tr| {
            let (part, what, scale) = match tr.target {
                Target::Motor(i) => (mech.motors.get(i).and_then(|mo| name(mo.part)), "motor, % of rated speed", 100.0),
                Target::FreeMotor(k) => (
                    mech.unconnected_motors.get(k).and_then(|mo| name(mo.part)),
                    "motor with nothing in its output, % of rated speed",
                    100.0,
                ),
                Target::Part { part, body } => {
                    let turns = mech.bodies.get(body as usize).is_some_and(|b| b.coord.is_some() && b.axis.is_some());
                    (name(part), if turns { "part, rpm" } else { "part, LDU/s" }, 1.0)
                }
                Target::Pump { part, .. } => (name(part), "pump, strokes a minute", 1.0),
            };
            let mut t = json!({"part": part, "drives": what, "on": tr.on});
            if tl.keyed {
                t["keys"] = tr.keys.iter().map(|k| json!({"t": r1(k.t), "speed": r1(k.v * tr.rate * scale), "ramp": k.ramp})).collect();
            } else {
                t["speed"] = json!(r1(tr.own_speed() * tr.rate * scale));
            }
            t
        })
        .collect();
    json!({
        "keys_in_use": tl.keyed,
        "length_seconds": r1(tl.length),
        "looped": tl.looped,
        "tracks": tracks,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::handles::Handles;

    const MPD: &str = "0 FILE main.ldr\n\
        1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n\
        1 7 0 -24 0 1 0 0 0 1 0 0 0 1 3003.dat\n\
        1 7 100 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\n\
        1 7 200 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\n\
        0 NOFILE\n\
        0 FILE sub.ldr\n\
        0 !KINEBRICK ID p1\n\
        1 1 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n\
        1 2 0 -24 0 1 0 0 0 1 0 0 0 1 3004.dat\n\
        0 NOFILE\n";

    fn file_of(m: &Model, h: &Handles, handle: &str) -> Vec<String> {
        h.resolve(handle).unwrap().into_iter().map(|i| part_file(m, i).unwrap()).collect()
    }

    /// Handles name the same part through a removal elsewhere and an undo, and copies of a
    /// repeated submodel get `@k`. `cargo test -p kb_sim --release handles_last -- --ignored`.
    #[test]
    #[ignore = "needs the LDraw library"]
    fn handles_last() {
        let lib = crate::paths::open_library(None).unwrap();
        let store = crate::load_store();
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("model.mpd");
        std::fs::write(&path, MPD).unwrap();
        let args = crate::RunArgs { model: Some(path), ..Default::default() };
        let (mut m, _cache) = crate::export::load_posed(&lib, &args).unwrap();
        let h = Handles::new(&m);
        let all: Vec<&str> = (0..m.loaded.scene.instances.len()).filter_map(|i| h.get(i)).collect();
        assert_eq!(all.len(), 6, "{all:?}");
        assert!(all.contains(&"p1@1") && all.contains(&"p1@2"), "{all:?}");
        assert_eq!(file_of(&m, &h, "p1"), ["3001.dat", "3001.dat"]);
        assert_eq!(h.resolve("p1@2").unwrap().len(), 1);
        let brick = all.iter().find(|s| s.starts_with('L') && file_of(&m, &h, s) == ["3001.dat"]).unwrap().to_string();
        let top = all.iter().find(|s| file_of(&m, &h, s) == ["3003.dat"]).unwrap().to_string();
        let plate = all.iter().find(|s| s.ends_with("@2") && s.starts_with('L')).unwrap().to_string();
        assert_eq!(file_of(&m, &h, &plate), ["3004.dat"]);

        // Remove the 3001 in the main model: the others keep their handles.
        let at = crate::handles::line_of(&m, &brick).unwrap();
        m.run_edit(&lib, "remove", |tx| tx.remove(at, 1).map(|_| ())).unwrap();
        m.rescene(&lib, &store);
        let h = Handles::new(&m);
        assert_eq!(file_of(&m, &h, &top), ["3003.dat"]);
        assert_eq!(file_of(&m, &h, &plate), ["3004.dat"]);
        assert!(h.resolve(&brick).unwrap_err().contains("no part"));

        // Undo brings it back under the same handle.
        m.editor.undo().unwrap();
        m.rescene(&lib, &store);
        let h = Handles::new(&m);
        assert_eq!(file_of(&m, &h, &brick), ["3001.dat"]);
        assert_eq!(file_of(&m, &h, &top), ["3003.dat"]);

        let listed = parts(&m, Some(&lib), &PartsQuery { text: Some("3004".into()), ..Default::default() }).unwrap();
        assert_eq!(listed["matched"], 2, "{listed}");
    }
}

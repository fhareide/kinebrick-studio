//! Why a part does what it does, for agents: what the Selection pane's **What affects this part**
//! and **Show body** say, and between two parts what **Connect to…** sees. Read only.

use crate::App;
use kb_connect::{BodyLink, Hold, JointKind};
use kb_mech::{BodyId, IslandState, Mechanism};
use kb_sim::conn_view::ConnView;
use kb_sim::explain;
use kb_sim::handles::Handles;
use serde_json::{Value, json};

/// The most links listed on one route.
const ROUTE: usize = 24;
/// The most parts of a body listed.
const BODY_PARTS: usize = 30;

fn r1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0 + 0.0
}

fn r3(x: f64) -> f64 {
    (x * 1000.0).round() / 1000.0 + 0.0
}

/// A joint's kind in words, as the panes say it.
fn kind_words(k: &JointKind) -> &'static str {
    match k {
        JointKind::Rigid => "rigid",
        JointKind::Revolute { slides: true, .. } => "turns and slides",
        JointKind::Revolute { friction: true, .. } => "turns stiffly (a friction pin)",
        JointKind::Revolute { .. } => "turns",
        JointKind::Prismatic { .. } => "slides",
    }
}

fn state_words(s: IslandState) -> &'static str {
    match s {
        IslandState::Idle => "idle: nothing drives it",
        IslandState::Moving => "moving",
        IslandState::Locked => "locked: its gears leave it no freedom",
        IslandState::Jammed => "jammed: what drives it can't move it",
        IslandState::Bound => "bound: its loop doesn't close as it moves",
        IslandState::AtLimit => "at a limit",
    }
}

/// The parts of the model, named for an agent.
struct Names<'a> {
    m: &'a kb_sim::model::Model,
    h: Handles,
}

impl Names<'_> {
    fn of(&self, p: u32) -> String {
        self.h.of_part(self.m, p).map_or_else(|| format!("part #{p}"), str::to_string)
    }

    /// A body by its first part.
    fn of_body(&self, mech: &Mechanism, b: BodyId) -> String {
        mech.bodies.get(b as usize).and_then(|x| x.parts.first()).map_or_else(|| format!("body #{b}"), |&p| self.of(p))
    }

    fn body(&self, mech: &Mechanism, b: BodyId) -> Value {
        let parts = mech.bodies.get(b as usize).map(|x| x.parts.as_slice()).unwrap_or_default();
        let mut v = kb_sim::agent::named(self.m, &self.h, parts.iter().copied().take(BODY_PARTS));
        v["count"] = json!(parts.len());
        v
    }
}

/// One link of a body's tree, for an agent.
fn link_json(c: &ConnView, tree: &kb_connect::BodyTree, l: &BodyLink, n: &Names) -> Value {
    let mut v = json!({"a": n.of(l.a), "b": n.of(l.b)});
    match &l.hold {
        Hold::Joint(j) => {
            let j = &c.graph.joints[*j as usize];
            v["hold"] = json!("rigid joint");
            v["found"] = json!(crate::links::why_joint(c, j));
            v["set_by_hand"] = json!(c.joint_by_hand(j));
            // Cutting this one link alone frees the part: nothing else holds them together.
            v["only_link"] = json!(!tree.held_elsewhere(l));
        }
        Hold::Locked { joints } => {
            v["hold"] = json!("locked");
            v["found"] = json!(
                "joints on lines that disagree hold them, such as two pins through two beams; each still turns or slides, and freeing one can free the pair"
            );
            let via: Vec<Value> = joints
                .iter()
                .filter_map(|&j| c.graph.joints.get(j as usize))
                .map(|j| json!({"a": n.of(j.a), "b": n.of(j.b), "kind": kind_words(&j.kind)}))
                .collect();
            v["joints"] = json!(via);
        }
        Hold::Frame => {
            v["hold"] = json!("named as the frame");
            v["set_by_hand"] = json!(true);
        }
    }
    v
}

/// The joints between body `b` and body `up` (graph parts each side).
fn joints_between(c: &ConnView, b: BodyId, up: BodyId) -> Vec<&kb_connect::Joint> {
    let cl = &c.graph.cluster_of;
    c.graph
        .joints
        .iter()
        .filter(|j| {
            let (x, y) = (cl[j.a as usize], cl[j.b as usize]);
            (x == b && y == up) || (x == up && y == b)
        })
        .collect()
}

/// The problems that name any of `parts`.
fn problems_of(m: &kb_sim::model::Model, parts: &[u32]) -> Vec<Value> {
    m.problems
        .iter()
        .enumerate()
        .filter(|(_, p)| p.culprits.iter().chain(&p.context).any(|q| parts.contains(q)))
        .map(|(i, p)| json!({"problem": i, "title": p.title, "fixes": p.fixes.len()}))
        .collect()
}

/// The most parts one run explains.
pub(crate) const MAX_EXPLAINED: usize = 6;

/// What the end of a run says: the driven parts stuck now and what holds each, and for the parts
/// asked about, what holds and pushes them where they stopped and what they rest on.
pub(crate) fn run_why(m: &kb_sim::model::Model, explain: &[String], r: &mut Value) {
    let (Some(c), Some(mech)) = (m.conn.as_ref(), m.mech.as_deref()) else { return };
    let n = Names { m, h: Handles::new(m) };
    let name = |q: u32| n.of(q);
    let ov = &c.overrides;
    let stuck: Vec<Value> = m
        .stuck
        .stuck(mech)
        .iter()
        .take(8)
        .map(|s| {
            let holds: Vec<Value> = s.holds.iter().take(4).map(|&(a, b)| json!({"part": n.of(a), "against": n.of(b)})).collect();
            json!({
                "body": n.body(mech, s.body),
                "held_by": holds,
                "fix": "if a pair in held_by should pass each other, set_stop with it and on: false; if it is built too close, move a part (seat_part, move_parts)",
            })
        })
        .collect();
    if !stuck.is_empty() {
        r["stuck"] = json!(stuck);
    }
    let mut why = Vec::new();
    for handle in explain {
        let Ok(p) = kb_sim::agent_edit::part(m, &n.h, handle) else { continue };
        let b = c.graph.cluster_of[p as usize];
        if b == mech.ground {
            why.push(json!({"part": handle, "note": "part of the frame: it stands still"}));
            continue;
        }
        let (holds, mut pushes) = explain::why(mech, b, &name);
        // Moved by its group's drive, through gears or links, rather than a motor of its own.
        if !pushes.iter().any(|p| p.kind == explain::PushKind::Motor) {
            let drives = explain::drives(&m.loaded.scene, c, mech, &m.timeline, b);
            if let Some(d) = drives.iter().find(|d| matches!(d, explain::Drive::Chain { .. })) {
                pushes.insert(
                    0,
                    explain::Push { text: d.text(&name), at: glam::DVec3::ZERO, dir: glam::DVec3::ZERO, kind: explain::PushKind::Motor },
                );
            }
        }
        let rests: Vec<Value> = explain::supports(&m.low, &m.loaded, c, mech, b, Some(&mech.poses))
            .iter()
            .take(6)
            .map(|s| {
                let mut v = json!({"part": n.of(s.part), "on": n.of(s.on)});
                if let Some(off) = s.off {
                    v["passes_through"] = json!(off.text(&name));
                }
                v
            })
            .collect();
        let mut v = json!({
            "part": handle,
            "held_by": holds.iter().map(|h| h.text.clone()).collect::<Vec<_>>(),
            "pushed_by": pushes.iter().map(|p| p.text.clone()).collect::<Vec<_>>(),
        });
        if !rests.is_empty() {
            v["rests_on"] = json!(rests);
        }
        if ov.gravity.is_some() && !mech.weighs(b) {
            v["weight"] = json!(explain::auto_weight(mech, b).1);
        }
        why.push(v);
    }
    if !why.is_empty() {
        r["why"] = json!(why);
    }
}

impl App {
    fn explain_ready(&self) -> Result<(&crate::view::ModelView, &ConnView, &Mechanism), String> {
        let m = self.model.as_ref().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        let c = m.model.conn.as_ref().ok_or("connectivity is not built yet")?;
        let mech = m.model.mech.as_deref().ok_or("the mechanism is not built yet")?;
        Ok((m, c, mech))
    }

    /// Why part `handle` moves as it does, or doesn't.
    pub(crate) fn live_explain_part(&self, handle: &str) -> Result<Value, String> {
        let (m, c, mech) = self.explain_ready()?;
        let n = Names { m: &m.model, h: Handles::new(&m.model) };
        let p = kb_sim::agent_edit::part(&m.model, &n.h, handle)?;
        let b = c.graph.cluster_of[p as usize];
        let body = mech.bodies.get(b as usize).ok_or("the part has no body")?;
        let scene = &m.model.loaded.scene;
        let name = |q: u32| n.of(q);
        let mut v = json!({"part": handle, "body": n.body(mech, b)});
        let frame = b == mech.ground;
        v["is_frame"] = json!(frame);

        // How it hangs together: from the part to its body's root, link by link.
        let tree = c.graph.body_tree(p);
        let route: Vec<Value> = tree.path(p).iter().take(ROUTE).map(|l| link_json(c, &tree, l, &n)).collect();
        if body.parts.len() > 1 {
            v["in_its_body"] = json!({"root": n.of(tree.root), "route": route});
        }

        // How the body moves against what carries it, up to the frame. On a linkage loop that
        // turns on the frame itself (a crank), that joint, not the long way round the loop.
        let mut chain = Vec::new();
        let mut at = b;
        if let Some(l) = explain::frame_line(mech, b).filter(|_| body.parent != Some(mech.ground)) {
            let how = if body.slide_coord.is_some() { "turns and slides" } else { "turns" };
            let mut step = json!({"body": n.body(mech, b), "how": how, "on": n.body(mech, mech.ground),
                                  "axis": {"at": [r1(l.point.x), r1(l.point.y), r1(l.point.z)], "dir": [r3(l.dir.x), r3(l.dir.y), r3(l.dir.z)]}});
            let js: Vec<Value> = joints_between(c, b, mech.ground)
                .iter()
                .take(6)
                .map(|j| json!({"a": n.of(j.a), "b": n.of(j.b), "kind": kind_words(&j.kind), "found": crate::links::why_joint(c, j)}))
                .collect();
            if !js.is_empty() {
                step["joints"] = json!(js);
            }
            if let Some(up) = body.parent {
                step["loop"] = json!(format!("on a linkage loop: also joined to the frame through {}", n.of_body(mech, up)));
            }
            chain.push(step);
            at = mech.ground;
        }
        while let Some(up) = mech.bodies[at as usize].parent {
            let x = &mech.bodies[at as usize];
            let how = if x.coord.is_some() && x.slide_coord.is_some() {
                "turns and slides"
            } else if x.coord.is_some() && x.axis.is_some() {
                "turns"
            } else if x.coord.is_some() {
                "slides"
            } else {
                "is held still"
            };
            let mut step = json!({"body": n.body(mech, at), "how": how, "on": n.body(mech, up)});
            if let Some(a) = x.axis {
                step["axis"] = json!({"at": [r1(a.point.x), r1(a.point.y), r1(a.point.z)], "dir": [r3(a.dir.x), r3(a.dir.y), r3(a.dir.z)]});
            }
            let js: Vec<Value> = joints_between(c, at, up)
                .iter()
                .take(6)
                .map(|j| {
                    json!({"a": n.of(j.a), "b": n.of(j.b), "kind": kind_words(&j.kind), "found": crate::links::why_joint(c, j),
                           "set_by_hand": c.joint_by_hand(j)})
                })
                .collect();
            if !js.is_empty() {
                step["joints"] = json!(js);
            }
            if x.assumed {
                step["note"] = json!("its axis is assumed: it floats, and is taken to turn about its gear's axis");
            }
            chain.push(step);
            if up == mech.ground || chain.len() >= 8 {
                break;
            }
            at = up;
        }
        if !chain.is_empty() {
            v["carried"] = json!(chain);
        }
        if !frame && body.parent.is_none() {
            v["note"] = json!(if body.grounded {
                "it reaches nothing that holds it: a loose group of its own, standing where it is built"
            } else {
                "it has no parent body"
            });
        }

        v["joints"] = json!(explain::joints(c, mech, b, &name));
        let drives = explain::drives(scene, c, mech, &m.model.timeline, b);
        v["driven_by"] = json!(drives.iter().map(|d| d.text(&name)).collect::<Vec<_>>());
        let state = body.coord.map(|k| mech.islands[mech.island_of[k]].state);
        if let Some(s) = state {
            v["state"] = json!(state_words(s));
        }
        let settings: Vec<Value> =
            explain::settings(scene, c, mech, b, &name).iter().map(|s| json!({"setting": s.text, "where": s.reach.phrase()})).collect();
        if !settings.is_empty() {
            v["settings"] = json!(settings);
        }
        let ov = &c.overrides;
        if ov.gravity.is_some() && !frame {
            let set = ov.weights.iter().rev().find(|(q, _)| body.parts.contains(q)).map(|&(_, on)| on);
            v["weight"] = match set {
                Some(true) => json!("always"),
                Some(false) => json!("never"),
                None => {
                    let (w, why) = explain::auto_weight(mech, b);
                    json!({"auto": w, "why": why})
                }
            };
        }
        let probs = problems_of(&m.model, &body.parts);
        if !probs.is_empty() {
            v["problems"] = json!(probs);
        }

        // The answer in a sentence.
        let moves = body.coord.is_some() || body.slide_coord.is_some();
        let verdict = if frame {
            if mech.floor.is_some() {
                "It is part of the frame, which rolls on the floor on its wheels.".to_string()
            } else {
                "It is part of the frame: it stands still. To move, it needs a joint that turns or slides between it and the frame (in_its_body says what fuses it)."
                    .to_string()
            }
        } else if body.parent.is_none() {
            "It is joined to nothing that reaches the frame: a loose group. set_rest lets it lie on what is under it.".to_string()
        } else if !moves {
            let up = body.parent.unwrap_or(mech.ground);
            let free: Vec<&kb_connect::Joint> =
                joints_between(c, b, up).into_iter().filter(|j| !matches!(j.kind, JointKind::Rigid)).collect();
            if free.len() > 1 {
                let pairs: Vec<String> = free.iter().take(4).map(|j| format!("{}–{}", n.of(j.a), n.of(j.b))).collect();
                format!(
                    "Each joint to what carries it turns or slides ({}), but they are on lines that disagree, so together they hold it still. To move, keep one: set_joint none on the others, or rebuild them on one line.",
                    pairs.join(", ")
                )
            } else if free.len() == 1 {
                "Its one joint to what carries it could turn or slide, but another link holds it still (see joints).".to_string()
            } else {
                "Its body is held still on what carries it: nothing between them turns or slides.".to_string()
            }
        } else {
            match state {
                Some(IslandState::Jammed) => "It could move, but what drives it can't move it: jammed (see problems).".into(),
                Some(IslandState::Locked) => "It could move, but its gears leave it no freedom: locked (see problems).".into(),
                Some(IslandState::Bound) => "It could move, but its linkage binds (see problems).".into(),
                Some(IslandState::AtLimit) => "It is driven into a limit or a part, and holds there.".into(),
                _ if drives.is_empty() => {
                    "It is free to move, but nothing drives it: no motor, track, gear chain, spring or weight reaches it.".into()
                }
                _ => format!("It moves: {}.", drives[0].text(&name)),
            }
        };
        v["verdict"] = json!(verdict);
        Ok(v)
    }

    /// What joins parts `a` and `b`, or why nothing does, and what the geometry suggests.
    pub(crate) fn live_explain_link(&self, a: &str, b: &str) -> Result<Value, String> {
        let (m, c, mech) = self.explain_ready()?;
        let n = Names { m: &m.model, h: Handles::new(&m.model) };
        let (pa, pb) = (kb_sim::agent_edit::part(&m.model, &n.h, a)?, kb_sim::agent_edit::part(&m.model, &n.h, b)?);
        if pa == pb {
            return Err("name two different parts".into());
        }
        let cl = &c.graph.cluster_of;
        let (ba, bb) = (cl[pa as usize], cl[pb as usize]);
        let pair = |x: u32, y: u32| (x, y) == (pa, pb) || (x, y) == (pb, pa);
        let mut v = json!({"a": a, "b": b, "one_body": ba == bb});
        if let Some(j) = c.graph.joints.iter().find(|j| pair(j.a, j.b)) {
            let mut jv = kb_sim::agent::joint_kind(&j.kind);
            jv["found"] = json!(crate::links::why_joint(c, j));
            jv["set_by_hand"] = json!(c.joint_by_hand(j));
            v["joint"] = jv;
        }
        if let Some(g) = c.graph.meshes.iter().find(|g| pair(g.a.0, g.b.0)) {
            v["mesh"] = json!({
                "kind": format!("{:?}", g.kind).to_lowercase(),
                "ratio": r3(g.ratio),
                "set_by_hand": g.forced && !matches!(g.kind, kb_connect::MeshKind::Clutch),
                "tooth_on_tooth": g.phase_error.is_some_and(|e| e > 0.25),
            });
        }
        let ov = &c.overrides;
        if ov.meshes.iter().any(|o| pair(o.a.0, o.b.0) && !o.on) {
            v["mesh_switched_off"] = json!("set_mesh off: their gears don't mesh");
        }
        if let Some(j) = kb_sim::connect_to::joint_override(ov, pa, pb)
            && j.kind == kb_connect::ForcedJoint::None
        {
            v["switched_off_by_hand"] = json!("set_joint none: they are not connected");
        }
        let name = |q: u32| n.of(q);
        v["contact"] = match explain::contact_off(ov, pa, pb) {
            None if ov.contacts_live || ov.contacts.iter().any(|&q| pair(q.0, q.1)) => {
                json!("they stop against each other where they meet")
            }
            None => json!("they pass through each other"),
            Some(off) => json!(format!("they pass through each other: {}", off.text(&name))),
        };
        if ba == bb {
            // The route between them inside the body: up from each to where the routes meet.
            let tree = c.graph.body_tree(pa);
            let up_a = tree.path(pa);
            let up_b = tree.path(pb);
            let meet = |l: &&BodyLink| up_b.iter().any(|k| k.a == l.a);
            let mut route: Vec<Value> = up_a.iter().take_while(|l| !meet(l)).take(ROUTE).map(|l| link_json(c, &tree, l, &n)).collect();
            let from_a: Vec<u32> = up_a.iter().map(|l| l.a).collect();
            let mut back: Vec<Value> =
                up_b.iter().take_while(|l| !from_a.contains(&l.a)).take(ROUTE).map(|l| link_json(c, &tree, l, &n)).collect();
            back.reverse();
            route.extend(back);
            v["route"] = json!(route);
            v["verdict"] = json!(format!(
                "{a} and {b} are one body: they move as one. To let them move against each other, every route between them has to turn or slide somewhere: `route` lists one, and a link with only_link true frees them when it turns (set_joint)."
            ));
        } else {
            v["body_a"] = n.body(mech, ba);
            v["body_b"] = n.body(mech, bb);
            let parent = |x: BodyId| mech.bodies.get(x as usize).and_then(|y| y.parent);
            if parent(ba) == Some(bb) || parent(bb) == Some(ba) {
                v["carries"] =
                    json!(if parent(ba) == Some(bb) { format!("{b}'s body carries {a}'s") } else { format!("{a}'s body carries {b}'s") });
            }
            let joined = v.get("joint").is_some() || v.get("mesh").is_some();
            if !joined && let Some((prop, basis, text)) = kb_sim::connect_to::propose(c, pa, pb) {
                let mut s = kb_sim::agent::proposal(&prop);
                s["why"] = json!(text);
                s["basis"] = json!(format!("{basis:?}").to_lowercase());
                v["suggest"] = s;
            }
            v["verdict"] = json!(match (v.get("joint"), v.get("mesh")) {
                (Some(_), _) => "Joined directly: `joint` says how.".to_string(),
                (None, Some(_)) => "Their gears mesh: `mesh` says how.".to_string(),
                _ => "Nothing joins them directly. `suggest` is what the geometry gives (set_joint or set_mesh makes it); a near miss is closed better by seat_part.".to_string(),
            });
        }
        Ok(v)
    }
}

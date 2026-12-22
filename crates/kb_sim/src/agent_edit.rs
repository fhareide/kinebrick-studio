//! What agents change in a model (`docs/plans/agent-tools.md`, phase 4): a [`Change`] read from
//! JSON becomes the override set or timeline the app's own buttons would make, with an undo label
//! (`Agent: …`). Applying it is the window's job: one undo step, then connectivity and the
//! mechanism rebuild. Parts are named by [`crate::handles`].

use crate::conn_view::ConnView;
use crate::handles::Handles;
use crate::model::Model;
use crate::timeline::{Key, Target, Timeline, Track};
use glam::{DAffine3, DMat3, DVec3};
use kb_connect::{ForcedJoint, LimitOverride, Line3, MeshOverride, Overrides, RatioOverride};
use kb_editor::snap::{Moving, SnapPart, SnapWorld};
use kb_ldraw::{ColorCode, Library, PartName};
use kb_partdata::{ConnKind, FeatureR};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// A line in model space, LDU: a point on it and its direction.
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Axis {
    pub at: [f64; 3],
    pub dir: [f64; 3],
}

impl Axis {
    fn line(self) -> Result<Line3, String> {
        let dir = DVec3::from(self.dir);
        if dir.length() < 1e-9 {
            return Err("an axis needs a direction (dir) that is not zero".into());
        }
        Ok(Line3 { point: DVec3::from(self.at), dir: dir.normalize() })
    }
}

/// One timeline key: from `t` seconds the track runs at `speed` (reached gradually from the key
/// before with `ramp`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct SpeedKey {
    pub t: f64,
    pub speed: f64,
    #[serde(default)]
    pub ramp: bool,
}

/// Where a new part goes: connector `new_connector` of the new part (as `part_connectors` lists
/// them; left out, whichever fits best) on connector `connector` of `part` (as `live_parts` lists
/// them), turned `roll` quarter turns about the connection; `choice` picks among the poses that
/// fit, best first; `slide` moves the chosen pose that far along `part`'s connector (LDU, along
/// its direction): a gear or bush along an axle.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct On {
    pub part: String,
    pub connector: usize,
    pub new_connector: Option<usize>,
    #[serde(default)]
    pub roll: i32,
    #[serde(default)]
    pub choice: usize,
    #[serde(default)]
    pub slide: f64,
}

/// One end of a loop being closed: `part` turns about its connector `pivot` (the hole it turns
/// on) until its connector `reach` meets the other end's; `with` turn along with it.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct LoopEnd {
    pub part: String,
    pub pivot: usize,
    pub reach: usize,
    #[serde(default)]
    pub with: Vec<String>,
}

/// A turn about a line: through `at` (left out: the first part's middle) along `dir`, by
/// `degrees` (right-handed about `dir`).
#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct Turn {
    pub dir: [f64; 3],
    pub at: Option<[f64; 3]>,
    pub degrees: f64,
}

/// The most copies one duplicate makes.
pub const MAX_COPIES: usize = 64;

/// Where balls come in (`BALLSOURCE`): a point (LDU), how many at once (`batch`) every how many
/// seconds (`every`) or balls a second (`rate`), how many in all, and how far apart they start (LDU).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BallInput {
    pub at: [f64; 3],
    #[serde(default)]
    pub rate: Option<f64>,
    #[serde(default)]
    pub count: Option<usize>,
    #[serde(default)]
    pub batch: Option<usize>,
    #[serde(default)]
    pub every: Option<f64>,
    #[serde(default)]
    pub spread: Option<f64>,
}

/// Where balls leave (`BALLSINK`): a box centred `at`, `size` across (LDU).
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct BallExit {
    pub at: [f64; 3],
    pub size: [f64; 3],
}

/// A level's goal and rules.
#[derive(Debug, Clone, Default, Serialize, Deserialize, PartialEq)]
#[serde(default)]
pub struct LevelSpec {
    pub name: String,
    pub hint: String,
    /// Balls that must reach an exit (default 1).
    pub balls: Option<usize>,
    /// Seconds from the start of the ball run (default 60).
    pub time: Option<f64>,
    /// The part files the player may use, each `file` or `file:count`; empty: any.
    pub parts: Vec<String>,
    pub budget: Option<usize>,
    pub motors: Option<usize>,
    pub lock: Option<bool>,
    pub remove: bool,
}

/// Main-file `!KINEBRICK` lines rewritten: those whose first word is in `drop` go, `lines` (the
/// text after `!KINEBRICK`) come in above the first part, and `lock` puts every part line in one
/// `LOCKED` block.
#[derive(Debug, Clone)]
pub struct MetaLines {
    pub drop: Vec<&'static str>,
    pub lines: Vec<String>,
    pub lock: bool,
}

/// What an agent asks to change.
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
#[serde(tag = "change", rename_all = "snake_case")]
pub enum Change {
    /// A problem's ready fix, by its numbers in the latest check.
    ApplyFix { problem: usize, fix: usize },
    /// The joint between two parts: `rigid`, `turn`, `slide`, `turnslide`, `slot`, `none` (not
    /// connected), or `auto` (back to what was found).
    SetJoint { a: String, b: String, kind: String, axis: Option<Axis> },
    /// Two gears: `on` (they mesh), `off` (they don't), `auto` (as found).
    SetMesh { a: String, b: String, mesh: String },
    /// `b` turns `ratio` times as fast as `a` (negative: the other way); `None` removes it.
    SetRatio { a: String, b: String, ratio: Option<f64>, a_axis: Option<Axis>, b_axis: Option<Axis> },
    /// How far `b` turns (degrees) or slides (LDU) on `a`, from where it is built; both `None`
    /// removes the limit.
    SetLimit { a: String, b: String, min: Option<f64>, max: Option<f64>, motion: Option<String> },
    /// `part` slides along `guides` (`direction`: `x`, `y`, `z` of the first guide, or a vector;
    /// guessed when left out) and stops against every other part.
    SlideAlong { part: String, guides: Vec<String>, direction: Option<serde_json::Value> },
    /// The part whose body stands still; `None` lets the app choose again.
    SetFrame { part: Option<String> },
    /// `part` stops against every part it would pass into.
    SetCollide { part: String, on: bool },
    /// The model's simulation switches; those left out stay as they are. `floor`: the model
    /// stands on its wheels on a flat floor (it needs wheels).
    SetSimulation {
        gravity: Option<bool>,
        contacts: Option<bool>,
        gear_teeth_catch_pawls: Option<bool>,
        interference_check: Option<bool>,
        #[serde(default)]
        floor: Option<bool>,
    },
    /// With gravity on, the bodies of `parts` have weight `always`, `never`, or `auto` (once
    /// something moves them).
    SetWeight { parts: Vec<String>, weight: String },
    /// The loose group `part` is in rests on what is under it (`on`), or stays where it is built.
    SetRest { part: String, on: bool },
    /// Where a ball run's balls come in and where they leave, saved in the model's main file
    /// (`BALLSOURCE` and `BALLSINK` lines) in place of those it had; both empty takes them out.
    SetBallRun { inputs: Vec<BallInput>, exits: Vec<BallExit> },
    /// The model as a level (`LEVEL` and `RULE` lines, in place of those it had): a goal, limits
    /// on the player's parts, and `lock` (`true`: every part in it now is scenery the player
    /// cannot move; `false`: none is). `remove` makes it an ordinary model again.
    SetLevel(LevelSpec),
    /// `a` and `b` stop against each other where they meet (`on`), or pass through each other
    /// again.
    SetStop { a: String, b: String, on: bool },
    /// Takes a helper (a chain, band, string, hose, shock) out, by its id (`f1`, `b1`).
    RemoveHelper { helper: String },
    /// Turns one gear (or several along the train) on its axle so the teeth of a mesh sitting tooth
    /// on tooth interleave, as **Turn to mesh** does. Moves parts.
    TurnToMesh { a: String, b: String },
    /// A library part, in an LDraw colour (a code or a name), on a connector or at a point (LDU)
    /// with an optional LDraw rotation (a b c d e f g h i).
    AddPart { part: String, colour: serde_json::Value, on: Option<On>, at: Option<[f64; 3]>, rotation: Option<[f64; 9]> },
    /// Moves parts by an offset (LDU).
    MoveParts { parts: Vec<String>, by: [f64; 3] },
    /// Turns parts about a line: through `at` (default the first part's centre) along `dir`.
    TurnParts { parts: Vec<String>, dir: [f64; 3], at: Option<[f64; 3]>, degrees: f64 },
    /// Removes parts.
    RemoveParts { parts: Vec<String> },
    /// Gives parts an LDraw colour (a code or a name).
    SetColour { parts: Vec<String>, colour: serde_json::Value },
    /// `copies` copies of parts, each moved `by` (LDU) and turned `turn` from the one before (a
    /// row, or a ring about a line). A part in a submodel copies the whole submodel, as the
    /// builder's own selection takes it.
    DuplicateParts { parts: Vec<String>, by: Option<[f64; 3]>, turn: Option<Turn>, copies: usize },
    /// Parts swapped for library part `with`, each where it is and turned as it is, in `colour`
    /// (a code or a name) or else its own.
    ReplaceParts { parts: Vec<String>, with: String, colour: Option<serde_json::Value> },
    /// Moves a part of the model so one of its connectors (`on.new_connector`, numbered as
    /// live_parts lists them) sits on connector `on.connector` of `on.part`, as add_part places
    /// a new one; `with` move along with it. Closes the gaps that leave parts unjoined.
    SeatPart { part: String, on: On, with: Vec<String> },
    /// Turns two parts each about its own pivot (parallel lines) until their `reach` connectors
    /// meet on one line, closing a linkage loop at whatever angle that takes: a rod and a rocker.
    /// `choice` 0 or 1: the two ways the loop closes (the one turning them least first).
    CloseLoop { a: LoopEnd, b: LoopEnd, choice: usize },
    /// The timeline track of a motor (speed in % of its rated speed) or of a turning or sliding
    /// part (rpm, or LDU/s). `keys` change speed over time; `on: false` keeps the track but stops
    /// it; `remove` takes a part's track away.
    SetMotor { part: String, speed: Option<f64>, keys: Vec<SpeedKey>, on: Option<bool>, remove: bool },
}

/// What applying a change writes.
#[derive(Debug, Clone)]
pub enum Plan {
    Connections(Box<Overrides>),
    Timeline(Timeline),
    /// Scene instances, each turned (or moved) by its own transform in model space.
    Transform(Vec<(usize, glam::DAffine3)>),
    /// New part lines (model space) at the end of the main model.
    Add(Vec<String>),
    Remove(BTreeSet<kb_editor::At>),
    /// A helper's block and the files only it used, by its id.
    RemoveHelper(String),
    Colour(BTreeSet<kb_editor::At>, ColorCode),
    /// Part lines given another part file, each in its colour.
    Replace(Vec<(kb_editor::At, ColorCode)>, PartName),
    Meta(MetaLines),
}

/// What a change may need beyond the model: the library, connector data and meshes (a new part's
/// bounds give its stud sockets).
#[derive(Clone, Copy)]
pub struct Libs<'a> {
    pub lib: &'a Library,
    pub store: &'a kb_partdata::PartDataStore,
    pub cache: &'a kb_mesh::MeshCache,
    /// The model's collision world, when it is built: a new part's poses that cut into other
    /// parts go last.
    pub collide: Option<&'a crate::interference::Interference>,
}

impl std::fmt::Debug for Libs<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Libs")
    }
}

/// A library part's connectors, numbered as `add_part` takes them, in the part's own frame, with
/// its title and size.
pub fn part_connectors(libs: Libs, file: &str) -> Result<serde_json::Value, String> {
    let (name, sp) = library_part(libs, file)?;
    let title = libs.lib.entry(&name).map(|e| e.description.as_str().to_string()).unwrap_or_default();
    let ports = crate::agent::ports_json(&sp.data, sp.bounds, &DAffine3::IDENTITY);
    let mut v = serde_json::json!({"part": name.as_str(), "title": title, "connectors": ports});
    if let Some((lo, hi)) = sp.bounds {
        v["box"] = serde_json::json!({"min": v3r(lo), "max": v3r(hi)});
    }
    if ports.is_empty() {
        v["note"] = serde_json::json!("no connector data: it can only go `at` a point");
    }
    Ok(v)
}

/// A change made ready: what to write, the undo label, and a line for the agent.
#[derive(Debug, Clone)]
pub struct Ready {
    pub plan: Plan,
    pub label: String,
    pub did: String,
    /// More for the agent (the poses a new part could take).
    pub extra: serde_json::Value,
}

/// The graph part a handle names. A handle naming several copies of a repeated submodel is
/// refused with the handles of the copies.
pub fn part(m: &Model, h: &Handles, handle: &str) -> Result<u32, String> {
    let insts = h.resolve(handle)?;
    if insts.len() > 1 {
        let copies: Vec<&str> = insts.iter().filter_map(|&i| h.get(i)).take(4).collect();
        return Err(format!("{handle} names {} copies of a repeated submodel; name one copy: {}", insts.len(), copies.join(", ")));
    }
    let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
    c.part_of.get(insts[0]).copied().flatten().ok_or_else(|| {
        format!("{handle} has no connector data: it joins nothing, so no link can name it (a helper's piece belongs to its helper)")
    })
}

/// The line a part's first gear turns about, and its teeth.
fn gear(c: &ConnView, p: u32) -> Option<(u32, Line3, u32)> {
    let part = c.parts.get(p as usize)?;
    part.data.features.iter().enumerate().find_map(|(f, x)| match x {
        FeatureR::Gear { center, axis, teeth, .. } => Some((
            f as u32,
            Line3 { point: part.xform.transform_point3(*center), dir: (part.xform.matrix3 * *axis).normalize_or_zero() },
            *teeth,
        )),
        _ => None,
    })
}

/// Lines either part could turn or slide about (pins, holes, axles, gears), those both parts
/// have first. As the Connections pane offers them.
fn candidate_axes(c: &ConnView, a: u32, b: u32) -> Vec<Line3> {
    let lines_of = |p: u32| -> Vec<Line3> {
        let part = &c.parts[p as usize];
        let world = |o: DVec3, d: DVec3| Line3 { point: part.xform.transform_point3(o), dir: (part.xform.matrix3 * d).normalize() };
        let mut v: Vec<Line3> =
            part.data.conns.iter().filter(|k| matches!(k.kind, ConnKind::Cyl { .. })).map(|k| world(k.origin, k.axis)).collect();
        v.extend(part.data.features.iter().filter_map(|f| match f {
            FeatureR::Gear { center, axis, .. } => Some(world(*center, *axis)),
            _ => None,
        }));
        v
    };
    let (la, lb) = (lines_of(a), lines_of(b));
    let mut out: Vec<(Line3, bool)> = Vec::new();
    for l in la.iter().chain(&lb) {
        if out.iter().any(|(o, _)| o.same_as(l, 0.5)) {
            continue;
        }
        let shared = la.iter().any(|x| x.same_as(l, 0.5)) && lb.iter().any(|x| x.same_as(l, 0.5));
        out.push((*l, shared));
    }
    out.sort_by_key(|(_, shared)| !shared);
    out.into_iter().map(|(l, _)| l).collect()
}

fn same_pair(x: (u32, u32), a: u32, b: u32) -> bool {
    x == (a, b) || x == (b, a)
}

/// Rounded for a label.
fn num(x: f64) -> String {
    let r = (x * 100.0).round() / 100.0 + 0.0;
    if r.fract() == 0.0 { format!("{r:.0}") } else { format!("{r}") }
}

/// `change` made ready on the model as it stands. Refuses what it cannot do, saying why.
pub fn prepare(m: &Model, libs: Libs, change: &Change) -> Result<Ready, String> {
    let h = Handles::new(m);
    if let Some(r) = parts_change(m, libs, &h, change) {
        return r;
    }
    let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
    let ov = &c.overrides;
    let p = |s: &str| part(m, &h, s);
    let conn = |ov: Overrides, label: String, did: String| {
        Ok(Ready { plan: Plan::Connections(Box::new(ov)), label: format!("Agent: {label}"), did, extra: serde_json::Value::Null })
    };
    match change {
        Change::ApplyFix { problem, fix } => {
            let pr = m.problems.get(*problem).ok_or_else(|| {
                format!("there is no problem {problem} now ({} listed); check again, the numbers change after each edit", m.problems.len())
            })?;
            let f = pr.fixes.get(*fix).ok_or_else(|| format!("problem {problem} ({}) has {} fixes", pr.title, pr.fixes.len()))?;
            let out = crate::connect_to::with_proposal(ov, f.a, f.b, f.change);
            conn(out, format!("fix {}", pr.title.to_lowercase()), format!("applied the fix: {}", f.label))
        }
        Change::SetJoint { a, b, kind, axis } => {
            let (pa, pb) = (p(a)?, p(b)?);
            if pa == pb {
                return Err(format!("{a} and {b} are the same part"));
            }
            let found = c.graph.joints.iter().find(|j| same_pair((j.a, j.b), pa, pb));
            let line = || -> Result<Line3, String> {
                if let Some(ax) = axis {
                    return ax.line();
                }
                let now = found.and_then(|j| match j.kind {
                    kb_connect::JointKind::Revolute { axis, .. } | kb_connect::JointKind::Prismatic { axis } => Some(axis),
                    _ => None,
                });
                now.or_else(|| candidate_axes(c, pa, pb).first().copied())
                    .ok_or_else(|| format!("neither {a} nor {b} has a pin, hole or gear to turn about: give an axis (at, dir)"))
            };
            let forced = match kind.as_str() {
                "rigid" => Some(ForcedJoint::Rigid),
                "turn" => Some(ForcedJoint::Turn(Some(line()?))),
                "slide" => Some(ForcedJoint::Slide(Some(line()?))),
                "turnslide" => Some(ForcedJoint::TurnSlide(Some(line()?))),
                "slot" => Some(ForcedJoint::Slot(Some(line()?))),
                "none" => Some(ForcedJoint::None),
                "auto" => {
                    if crate::connect_to::joint_override(ov, pa, pb).is_none() {
                        return Err(format!("the joint between {a} and {b} is already as found"));
                    }
                    None
                }
                k => return Err(format!("unknown joint kind {k:?}: rigid, turn, slide, turnslide, slot, none or auto")),
            };
            let out = crate::connect_to::with_joint(ov, pa, pb, forced);
            let what = if kind == "auto" { "back to what was found".to_string() } else { kind.clone() };
            conn(out, format!("{kind} joint {a}–{b}"), format!("joint {a}–{b}: {what}"))
        }
        Change::SetMesh { a, b, mesh } => {
            let (pa, pb) = (p(a)?, p(b)?);
            let mut out = ov.clone();
            out.meshes.retain(|o| !same_pair((o.a.0, o.b.0), pa, pb));
            match mesh.as_str() {
                "on" => {
                    let (Some((fa, _, _)), Some((fb, _, _))) = (gear(c, pa), gear(c, pb)) else {
                        return Err(format!("{a} and {b} must both be gears"));
                    };
                    out.meshes.push(MeshOverride { a: (pa, fa), b: (pb, fb), on: true });
                }
                "off" => {
                    let found = c.graph.meshes.iter().find(|g| same_pair((g.a.0, g.b.0), pa, pb));
                    let (fa, fb) = match found {
                        Some(g) if g.a.0 == pa => (g.a, g.b),
                        Some(g) => (g.b, g.a),
                        None => return Err(format!("{a} and {b} do not mesh now")),
                    };
                    out.meshes.push(MeshOverride { a: fa, b: fb, on: false });
                }
                "auto" if out.meshes.len() == ov.meshes.len() => return Err(format!("the mesh between {a} and {b} is already as found")),
                "auto" => {}
                k => return Err(format!("unknown mesh {k:?}: on, off or auto")),
            }
            conn(out, format!("mesh {a}–{b} {mesh}"), format!("gears {a} and {b}: mesh {mesh}"))
        }
        Change::SetRatio { a, b, ratio, a_axis, b_axis } => {
            let (pa, pb) = (p(a)?, p(b)?);
            let mut out = ov.clone();
            out.ratios.retain(|r| !same_pair((r.a, r.b), pa, pb));
            let Some(ratio) = ratio else {
                if out.ratios.len() == ov.ratios.len() {
                    return Err(format!("there is no fixed ratio between {a} and {b}"));
                }
                return conn(out, format!("remove ratio {a}–{b}"), format!("removed the fixed ratio between {a} and {b}"));
            };
            if !ratio.is_finite() || *ratio == 0.0 {
                return Err("the ratio must be a number other than 0".into());
            }
            let axis_of = |q: u32, given: &Option<Axis>, name: &str| -> Result<Line3, String> {
                if let Some(ax) = given {
                    return ax.line();
                }
                gear(c, q)
                    .map(|(_, l, _)| l)
                    .or_else(|| kb_connect::round_part(&c.parts[q as usize]).map(|(l, _, _)| l))
                    .ok_or_else(|| format!("{name} has no gear or round rim to turn about: give its axis"))
            };
            out.ratios.push(RatioOverride {
                a: pa,
                b: pb,
                a_axis: axis_of(pa, a_axis, a)?,
                b_axis: axis_of(pb, b_axis, b)?,
                ratio: *ratio,
            });
            conn(out, format!("ratio {a}–{b}"), format!("{b} turns {} times as fast as {a}", num(*ratio)))
        }
        Change::SetLimit { a, b, min, max, motion } => {
            let (pa, pb) = (p(a)?, p(b)?);
            let mut out = ov.clone();
            out.limits.retain(|l| !same_pair((l.a, l.b), pa, pb));
            let (min, max) = match (min, max) {
                (None, None) => {
                    if out.limits.len() == ov.limits.len() {
                        return Err(format!("there is no limit between {a} and {b}"));
                    }
                    return conn(out, format!("remove limit {a}–{b}"), format!("removed the limit between {a} and {b}"));
                }
                (lo, hi) => (lo.unwrap_or(f64::NEG_INFINITY), hi.unwrap_or(f64::INFINITY)),
            };
            if min > max {
                return Err("min must not be more than max".into());
            }
            let slide = match motion.as_deref() {
                None => None,
                Some("turn") => Some(false),
                Some("slide") => Some(true),
                Some(k) => return Err(format!("unknown motion {k:?}: turn or slide")),
            };
            // An open end is far enough not to stop anything.
            let (min, max) = (min.max(-1e6), max.min(1e6));
            out.limits.push(LimitOverride { a: pa, b: pb, min, max, slide });
            conn(out, format!("limit {a}–{b}"), format!("{b} on {a} stops at {} and {}", num(min), num(max)))
        }
        Change::SlideAlong { part: s, guides, direction } => {
            let pp = p(s)?;
            if guides.is_empty() {
                return Err("name at least one guide".into());
            }
            let gs = guides.iter().map(|g| p(g)).collect::<Result<Vec<u32>, String>>()?;
            let dirs = crate::slide_along::directions(c, &gs);
            let dir = match direction {
                None => dirs[crate::slide_along::guess(c, pp, &gs)],
                Some(serde_json::Value::String(w)) => match w.to_ascii_lowercase().as_str() {
                    "x" => dirs[0],
                    "y" => dirs[1],
                    "z" => dirs[2],
                    _ => return Err(format!("unknown direction {w:?}: x, y or z of the first guide, or [x, y, z]")),
                },
                Some(v) => {
                    let d: [f64; 3] =
                        serde_json::from_value(v.clone()).map_err(|_| "direction: x, y, z or a vector [x, y, z]".to_string())?;
                    let d = DVec3::from(d);
                    if d.length() < 1e-9 {
                        return Err("the direction must not be zero".into());
                    }
                    d
                }
            };
            let out = crate::slide_along::overrides(c, ov, pp, &gs, dir, None);
            let r = |x: f64| (x * 1000.0).round() / 1000.0 + 0.0;
            conn(
                out,
                format!("{s} slides along {}", guides.join(", ")),
                format!(
                    "{s} slides along {} in direction [{}, {}, {}], stopping against other parts",
                    guides.join(", "),
                    r(dir.x),
                    r(dir.y),
                    r(dir.z)
                ),
            )
        }
        Change::SetFrame { part: s } => match s {
            Some(s) => {
                let pp = p(s)?;
                conn(
                    Overrides { ground: vec![pp], ..ov.clone() },
                    format!("frame {s}"),
                    format!("{s}'s body is the frame now; no links changed"),
                )
            }
            None if ov.ground.is_empty() => Err("the app already chooses the frame".into()),
            None => conn(Overrides { ground: Vec::new(), ..ov.clone() }, "reset frame".into(), "the app chooses the frame again".into()),
        },
        Change::SetCollide { part: s, on } => {
            let pp = p(s)?;
            let mut out = ov.clone();
            out.collide.retain(|&q| q != pp);
            if *on {
                out.collide.push(pp);
            }
            if out.collide == ov.collide {
                return Err(format!("{s} already {}", if *on { "stops against other parts" } else { "passes through them" }));
            }
            conn(
                out,
                format!("collide {s} {}", if *on { "on" } else { "off" }),
                format!("{s} {} other parts", if *on { "stops against" } else { "no longer stops against" }),
            )
        }
        Change::SetStop { a, b, on } => {
            let (pa, pb) = (p(a)?, p(b)?);
            let cl = &c.graph.cluster_of;
            let (ba, bb) = (cl[pa as usize], cl[pb as usize]);
            if ba == bb {
                return Err(format!("{a} and {b} move as one: a stop is between two parts that move against each other"));
            }
            let same_bodies = |(x, y): (u32, u32)| same_pair((cl[x as usize], cl[y as usize]), ba, bb);
            let had = ov.contacts.iter().any(|&q| same_bodies(q));
            let mut out = ov.clone();
            if *on {
                if had {
                    return Err(format!("{a} and {b} already stop each other"));
                }
                out.contacts.push((pa, pb));
                out.contacts_off.retain(|&q| !same_bodies(q));
                conn(out, format!("stop {a}–{b}"), format!("{a} and {b} stop against each other where they meet"))
            } else if had {
                out.contacts.retain(|&q| !same_bodies(q));
                conn(out, format!("remove stop {a}–{b}"), format!("{a} and {b} pass through each other again"))
            } else {
                // No named stop: the live contacts hold them; this pair is let through.
                if !ov.contacts_live {
                    return Err(format!("there is no stop between {a} and {b}, and the live contacts are off"));
                }
                if ov.contacts_off.iter().any(|&q| same_pair(q, pa, pb)) {
                    return Err(format!("{a} and {b} already pass through each other"));
                }
                out.contacts_off.push((pa, pb));
                conn(
                    out,
                    format!("pass through {a}–{b}"),
                    format!("{a} and {b} pass through each other; the live contacts stay on for every other pair"),
                )
            }
        }
        Change::RemoveHelper { helper } => {
            let id = helper.trim();
            let known: Vec<String> = crate::agent::helper_ids(m);
            if !known.iter().any(|k| k == id) {
                return Err(format!(
                    "there is no helper {id}: live_check lists them under `helpers`{}",
                    if known.is_empty() { String::new() } else { format!(" ({})", known.join(", ")) }
                ));
            }
            Ok(Ready {
                plan: Plan::RemoveHelper(id.to_string()),
                label: format!("Agent: remove helper {id}"),
                did: format!("removed helper {id} and its pieces"),
                extra: serde_json::Value::Null,
            })
        }
        Change::SetSimulation { gravity, contacts, gear_teeth_catch_pawls, interference_check, floor } => {
            let mut out = ov.clone();
            if let Some(f) = floor {
                if *f && kb_connect::floor(&c.parts, &c.graph).is_none() {
                    return Err("the floor needs wheels to stand on: the model has none".into());
                }
                out.floor = *f;
            }
            // As the switches: one turned on brings what it needs, one turned off takes what
            // needs it. What was asked for by name must hold after all of them.
            if let Some(g) = gravity {
                out.set_gravity(*g);
            }
            if let Some(v) = contacts {
                out.set_contacts_live(*v);
            }
            if let Some(v) = gear_teeth_catch_pawls {
                out.set_teeth(*v);
            }
            if let Some(v) = interference_check {
                out.interference = *v;
            }
            if gravity.is_some_and(|g| g != out.gravity.is_some()) {
                return Err("contacts need gravity on".into());
            }
            if contacts.is_some_and(|v| v != out.contacts_live) {
                return Err("gear teeth catch pawls needs contacts on".into());
            }
            let on = |b: bool| if b { "on" } else { "off" };
            let did = format!(
                "gravity {}, contacts {}, gear teeth catch pawls {}, interference check {}, floor {}",
                on(out.gravity.is_some()),
                on(out.contacts_live),
                on(out.teeth),
                on(out.interference),
                on(out.floor)
            );
            conn(out, "simulation switches".into(), did)
        }
        Change::SetWeight { parts, weight } => {
            let w = match weight.to_ascii_lowercase().as_str() {
                "auto" => None,
                "always" => Some(true),
                "never" => Some(false),
                k => return Err(format!("unknown weight {k:?}: auto, always or never")),
            };
            if parts.is_empty() {
                return Err("name the parts to weigh".into());
            }
            let mech = m.mech.as_ref().ok_or("the mechanism is not built yet")?;
            let mut firsts = Vec::new();
            for s in parts {
                let pp = p(s)?;
                if c.graph.cluster_of[pp as usize] == mech.ground {
                    return Err(format!("{s} is in the frame, which stands still: it has no weight to set"));
                }
                firsts.push(pp);
            }
            // A part in a submodel placed several times: its line is set, so every copy is.
            let every = crate::explain::spread(&m.loaded.scene, c, &firsts).parts;
            let mut bodies: Vec<u32> = every.iter().chain(&firsts).map(|&q| c.graph.cluster_of[q as usize]).collect();
            bodies.sort_unstable();
            bodies.dedup();
            let mut out = ov.clone();
            out.weights.retain(|&(q, _)| !c.graph.cluster_of.get(q as usize).is_some_and(|b| bodies.contains(b)));
            if let Some(on) = w {
                out.weights.extend(every.iter().map(|&q| (q, on)));
            }
            if out.weights == ov.weights {
                return Err(format!("{} already {}", parts.join(", "), weight_words(w)));
            }
            let mut did = format!("{} {} ({} bodies)", parts.join(", "), weight_words(w), bodies.len());
            if ov.gravity.is_none() {
                did.push_str("; gravity is off, so it shows once set_simulation turns gravity on");
            }
            conn(out, format!("weight {} {}", parts.join(", "), weight.to_ascii_lowercase()), did)
        }
        Change::SetRest { part: s, on } => {
            let pp = p(s)?;
            let mech = m.mech.as_ref().ok_or("the mechanism is not built yet")?;
            let body = c.graph.cluster_of[pp as usize];
            let root = |mut b: u32| {
                while let Some(up) = mech.bodies[b as usize].parent {
                    if mech.rest.groups.iter().any(|g| g.root == b) {
                        break;
                    }
                    b = up;
                }
                b
            };
            let r = root(body);
            let resting = mech.rest.groups.iter().any(|g| g.root == r);
            if *on == resting {
                return Err(format!(
                    "{s}'s group {}",
                    if resting { "already rests on what is under it" } else { "already stays where it is built" }
                ));
            }
            let mut out = ov.clone();
            if *on {
                if body == mech.ground || r == root(mech.ground) {
                    return Err(format!(
                        "{s} is joined to the frame: only a loose group, joined to nothing that reaches the frame, can rest on what is under it"
                    ));
                }
                out.rest.push(pp);
                conn(out, format!("rest {s}"), format!("{s}'s group has weight and lies on what is under it; play to see it settle"))
            } else {
                out.rest.retain(|&q| root(c.graph.cluster_of[q as usize]) != r);
                conn(out, format!("rest {s} off"), format!("{s}'s group stays where it is built again"))
            }
        }
        Change::SetBallRun { inputs, exits } => ball_run(inputs, exits),
        Change::SetLevel(spec) => level(m, libs, spec),
        Change::SetMotor { part: s, speed, keys, on, remove } => motor(m, &h, s, *speed, keys, *on, *remove),
        Change::AddPart { .. }
        | Change::MoveParts { .. }
        | Change::TurnParts { .. }
        | Change::RemoveParts { .. }
        | Change::SetColour { .. }
        | Change::DuplicateParts { .. }
        | Change::ReplaceParts { .. }
        | Change::SeatPart { .. }
        | Change::CloseLoop { .. } => {
            unreachable!("handled by parts_change")
        }
        Change::TurnToMesh { a, b } => {
            let (pa, pb) = (p(a)?, p(b)?);
            let mesh =
                c.graph.meshes.iter().find(|g| same_pair((g.a.0, g.b.0), pa, pb)).ok_or_else(|| format!("{a} and {b} do not mesh now"))?;
            if !mesh.phase_error.is_some_and(|e| e > 0.25) {
                return Err(format!("the teeth of {a} and {b} already interleave"));
            }
            let turns = kb_connect::mesh_turns(&c.graph, &kb_connect::world_gears(&c.parts), mesh.a, mesh.b);
            if turns.is_empty() {
                return Err("no gear here can turn on its own axle (each is held off its axis): the builder turns one half a tooth".into());
            }
            let about = |l: Line3, t: f64| {
                glam::DAffine3::from_translation(l.point)
                    * glam::DAffine3::from_axis_angle(l.dir, t)
                    * glam::DAffine3::from_translation(-l.point)
            };
            let names: Vec<String> = turns.iter().filter_map(|&(g, _, _)| h.of_part(m, g).map(str::to_string)).collect();
            let did = match &turns[..] {
                [(_, _, t)] => format!("turned {} by {:.1} degrees on its axle", names.join(", "), t.to_degrees().abs()),
                t => format!("turned {} gears on their axles ({}), each less than a tooth", t.len(), names.join(", ")),
            };
            let plan = turns.iter().filter_map(|&(g, l, t)| Some((*c.inst_of.get(g as usize)? as usize, about(l, t)))).collect();
            Ok(Ready { plan: Plan::Transform(plan), label: format!("Agent: turn to mesh {a}–{b}"), did, extra: serde_json::Value::Null })
        }
    }
}

fn weight_words(w: Option<bool>) -> &'static str {
    match w {
        None => "get weight once something moves them",
        Some(true) => "always have weight",
        Some(false) => "never have weight",
    }
}

fn finite(v: &[f64]) -> bool {
    v.iter().all(|x| x.is_finite())
}

fn xyz(v: [f64; 3]) -> String {
    format!("{},{},{}", num(v[0]), num(v[1]), num(v[2]))
}

/// The `BALLSOURCE` and `BALLSINK` lines for a ball run.
fn ball_run(inputs: &[BallInput], exits: &[BallExit]) -> Result<Ready, String> {
    let mut lines = Vec::new();
    for i in inputs {
        if !finite(&i.at) || !finite(&[i.rate.unwrap_or(1.0), i.every.unwrap_or(1.0), i.spread.unwrap_or(0.0)]) {
            return Err("an input's numbers must be finite".into());
        }
        if i.rate.is_some_and(|r| r <= 0.0) {
            return Err("an input's rate is balls a second, above 0".into());
        }
        if i.every.is_some_and(|e| e <= 0.0) {
            return Err("an input's every is seconds between drops, above 0".into());
        }
        if i.rate.is_some() && i.every.is_some() {
            return Err("give an input rate (balls a second) or every (seconds between drops), not both".into());
        }
        if i.count == Some(0) || i.batch == Some(0) {
            return Err("an input's count and batch are whole numbers above 0".into());
        }
        if i.spread.is_some_and(|s| s < 0.0) {
            return Err("an input's spread must not be negative".into());
        }
        let mut l = format!("BALLSOURCE at={}", xyz(i.at));
        if let Some(n) = i.batch {
            l.push_str(&format!(" batch={n}"));
        }
        if let Some(e) = i.every {
            l.push_str(&format!(" every={}", num(e)));
        }
        if let Some(r) = i.rate {
            l.push_str(&format!(" rate={}", num(r)));
        }
        if let Some(n) = i.count {
            l.push_str(&format!(" count={n}"));
        }
        if let Some(s) = i.spread {
            l.push_str(&format!(" spread={}", num(s)));
        }
        lines.push(l);
    }
    for e in exits {
        if !finite(&e.at) || !finite(&e.size) || e.size.iter().any(|&s| s <= 0.0) {
            return Err("an exit's size is three lengths above 0 (LDU)".into());
        }
        lines.push(format!("BALLSINK at={} size={}", xyz(e.at), xyz(e.size)));
    }
    let (label, did) = if lines.is_empty() {
        ("ball run removed".to_string(), "took the ball run's inputs and exits out of the model".to_string())
    } else {
        (
            "ball run".to_string(),
            format!(
                "the model's ball run has {} input{} and {} exit{}; drop_balls and the builder's ball run use them",
                inputs.len(),
                if inputs.len() == 1 { "" } else { "s" },
                exits.len(),
                if exits.len() == 1 { "" } else { "s" }
            ),
        )
    };
    Ok(Ready {
        plan: Plan::Meta(MetaLines { drop: vec!["BALLSOURCE", "BALLSINK"], lines, lock: false }),
        label: format!("Agent: {label}"),
        did,
        extra: serde_json::Value::Null,
    })
}

/// The `LEVEL`, `RULE` and `LOCKED` lines for a level.
fn level(m: &Model, libs: Libs, s: &LevelSpec) -> Result<Ready, String> {
    let had = crate::level::parse(&m.loaded.scene).0;
    if s.remove {
        if had.is_none() {
            return Err("the model is not a level".into());
        }
        return Ok(Ready {
            plan: Plan::Meta(MetaLines { drop: vec!["LEVEL", "RULE", "LOCKED"], lines: Vec::new(), lock: false }),
            label: "Agent: not a level".into(),
            did: "the model is an ordinary model again: no goal, rules or locked parts (its ball run stays)".into(),
            extra: serde_json::Value::Null,
        });
    }
    if s.name.contains('"') || s.hint.contains('"') {
        return Err("a level's name and hint must not hold \"".into());
    }
    if s.balls == Some(0) {
        return Err("balls is a whole number above 0".into());
    }
    if s.time.is_some_and(|t| !t.is_finite() || t <= 0.0) {
        return Err("time is seconds above 0".into());
    }
    let mut l = String::from("LEVEL");
    if !s.name.trim().is_empty() {
        l.push_str(&format!(" name=\"{}\"", s.name.trim()));
    }
    let balls = s.balls.unwrap_or(1);
    let time = s.time.unwrap_or(crate::level::DEFAULT_TIME);
    l.push_str(&format!(" balls={balls} time={}", num(time)));
    if !s.hint.trim().is_empty() {
        l.push_str(&format!(" hint=\"{}\"", s.hint.trim()));
    }
    let mut lines = vec![l];
    let mut rule = Vec::new();
    if !s.parts.is_empty() {
        let mut items = Vec::new();
        for item in &s.parts {
            let (file, n) = match item.rsplit_once(':') {
                Some((f, n)) => (f, Some(n.trim().parse::<usize>().map_err(|_| format!("{item}: a part's count is a whole number")))),
                None => (item.as_str(), None),
            };
            let (name, _) = library_part(libs, file)?;
            let name = name.as_str().to_ascii_lowercase();
            items.push(match n {
                Some(n) => format!("{name}:{}", n?),
                None => name,
            });
        }
        rule.push(format!("parts={}", items.join(",")));
    }
    if let Some(b) = s.budget {
        rule.push(format!("budget={b}"));
    }
    if let Some(n) = s.motors {
        rule.push(format!("motors={n}"));
    }
    if !rule.is_empty() {
        lines.push(format!("RULE {}", rule.join(" ")));
    }
    let mut drop = vec!["LEVEL", "RULE"];
    if s.lock.is_some() {
        drop.push("LOCKED");
    }
    let mut did = format!("the model is a level: {balls} ball{} in an exit within {} s", if balls == 1 { "" } else { "s" }, num(time));
    match s.lock {
        Some(true) => did.push_str("; every part in it now is locked scenery, and the player's parts go outside it"),
        Some(false) => did.push_str("; no part is locked"),
        None => {}
    }
    let (setup, _) = crate::balls::model_setup(&m.loaded.scene);
    if !setup.is_some_and(|b| !b.sources.is_empty() && !b.sinks.is_empty()) {
        did.push_str("; it needs a ball run too (set_ball_run: an input and an exit)");
    }
    Ok(Ready {
        plan: Plan::Meta(MetaLines { drop, lines, lock: s.lock == Some(true) }),
        label: format!("Agent: level{}", if s.name.trim().is_empty() { String::new() } else { format!(" {}", s.name.trim()) }),
        did,
        extra: serde_json::Value::Null,
    })
}

/// An LDraw colour from a code (`4`, `"4"`) or a name (`Red`, `light bluish grey`).
pub fn colour(lib: &Library, v: &serde_json::Value) -> Result<ColorCode, String> {
    if let Some(n) = v.as_u64().or_else(|| v.as_str().and_then(|s| s.trim().parse().ok())) {
        return Ok(ColorCode(n as u32));
    }
    let want = v.as_str().ok_or("a colour is an LDraw code or a name")?;
    let norm = |s: &str| s.chars().filter(|c| c.is_ascii_alphanumeric()).collect::<String>().to_ascii_lowercase();
    lib.colours()
        .iter()
        .find(|c| norm(&c.name) == norm(want))
        .map(|c| ColorCode(c.code))
        .ok_or_else(|| format!("no LDraw colour is called {want:?}: give its code or LDConfig name (Red, Light_Bluish_Grey)"))
}

/// The instances `handles` name, one per line (a line of a repeated submodel moves every copy),
/// refusing helpers' pieces.
fn lines_of(m: &Model, h: &Handles, handles: &[String]) -> Result<Vec<usize>, String> {
    if handles.is_empty() {
        return Err("name at least one part".into());
    }
    let mut out: Vec<usize> = Vec::new();
    for s in handles {
        if let Some((helper, _)) = kb_editor::helpers::piece_id(s.split('@').next().unwrap_or(s)) {
            return Err(format!("{s} is a piece of helper {helper}: the helper makes it; move or remove the parts it is fitted to"));
        }
        for i in h.resolve(s)? {
            let o = m.loaded.scene.instances[i].origin;
            if !out.iter().any(|&k| m.loaded.scene.instances[k].origin == o) {
                out.push(i);
            }
        }
    }
    Ok(out)
}

/// The model's parts for snapping onto, by scene instance (their connector data from
/// connectivity).
pub fn snap_world(m: &Model) -> Result<SnapWorld, String> {
    snap_world_without(m, &[])
}

/// The same, without graph parts `skip` (the parts being moved).
fn snap_world_without(m: &Model, skip: &[u32]) -> Result<SnapWorld, String> {
    let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
    let parts: Vec<Option<SnapPart>> = (0..m.loaded.scene.instances.len())
        .map(|i| {
            let gp = c.part_of.get(i).copied().flatten().filter(|p| !skip.contains(p))?;
            let key = m.loaded.instance_key.get(i).copied()?;
            Some(SnapPart {
                xform: m.loaded.scene.instances[i].xform,
                data: c.parts[gp as usize].data.clone(),
                bounds: m.key_bounds.get(key as usize).copied().flatten(),
            })
        })
        .collect();
    Ok(SnapWorld::build(&parts))
}

/// A library part for snapping, in its own frame.
pub fn library_part(libs: Libs, file: &str) -> Result<(PartName, SnapPart), String> {
    let name = PartName::new(file.trim());
    if libs.lib.entry(&name).is_none() {
        return Err(format!("no part file {file} in the library: search_parts finds them"));
    }
    let data = libs.store.resolve(libs.lib, &name);
    let bounds = libs
        .cache
        .get(libs.lib, &name, &kb_mesh::BakeSettings::default())
        .map(|mesh| (DVec3::from(mesh.bounds_min.map(f64::from)), DVec3::from(mesh.bounds_max.map(f64::from))));
    Ok((name.clone(), SnapPart { xform: DAffine3::IDENTITY, data, bounds }))
}

fn v3r(v: DVec3) -> [f64; 3] {
    let r = |x: f64| (x * 10.0).round() / 10.0 + 0.0;
    [r(v.x), r(v.y), r(v.z)]
}

/// Adding, moving, turning, removing and colouring parts; `None` for other changes.
fn parts_change(m: &Model, libs: Libs, h: &Handles, change: &Change) -> Option<Result<Ready, String>> {
    let ready =
        |plan: Plan, label: String, did: String, extra: serde_json::Value| Ok(Ready { plan, label: format!("Agent: {label}"), did, extra });
    let at = |l: &[usize]| -> BTreeSet<kb_editor::At> { l.iter().map(|&i| m.loaded.scene.instances[i].origin).collect() };
    Some(match change {
        Change::MoveParts { parts, by } => (|| {
            let insts = lines_of(m, h, parts)?;
            let d = DVec3::from(*by);
            if !d.is_finite() || d.length() < 1e-9 {
                return Err("move by a distance other than 0".into());
            }
            let t = DAffine3::from_translation(d);
            ready(
                Plan::Transform(insts.iter().map(|&i| (i, t)).collect()),
                format!("move {}", parts.join(", ")),
                format!("moved {} by [{}, {}, {}] LDU", parts.join(", "), num(d.x), num(d.y), num(d.z)),
                serde_json::Value::Null,
            )
        })(),
        Change::TurnParts { parts, dir, at: about, degrees } => (|| {
            let insts = lines_of(m, h, parts)?;
            let d = DVec3::from(*dir);
            if d.length() < 1e-9 {
                return Err("dir must not be zero".into());
            }
            let p = about.map_or_else(|| crate::agent::instance_centre(m, insts[0]), DVec3::from);
            let t = DAffine3::from_translation(p)
                * DAffine3::from_axis_angle(d.normalize(), degrees.to_radians())
                * DAffine3::from_translation(-p);
            ready(
                Plan::Transform(insts.iter().map(|&i| (i, t)).collect()),
                format!("turn {}", parts.join(", ")),
                format!("turned {} by {} degrees about a line through {:?}", parts.join(", "), num(*degrees), v3r(p)),
                serde_json::Value::Null,
            )
        })(),
        Change::RemoveParts { parts } => (|| {
            let insts = lines_of(m, h, parts)?;
            ready(
                Plan::Remove(at(&insts)),
                format!("remove {}", parts.join(", ")),
                format!("removed {}", parts.join(", ")),
                serde_json::Value::Null,
            )
        })(),
        Change::SetColour { parts, colour: c } => (|| {
            let insts = lines_of(m, h, parts)?;
            let code = colour(libs.lib, c)?;
            ready(
                Plan::Colour(at(&insts), code),
                format!("colour {}", parts.join(", ")),
                format!("gave {} colour {}", parts.join(", "), code.0),
                serde_json::Value::Null,
            )
        })(),
        Change::DuplicateParts { parts, by, turn, copies } => (|| {
            let insts = lines_of(m, h, parts)?;
            if !(1..=MAX_COPIES).contains(copies) {
                return Err(format!("copies must be from 1 to {MAX_COPIES}"));
            }
            let mut step = DAffine3::IDENTITY;
            if let Some(t) = turn {
                let d = DVec3::from(t.dir);
                if !d.is_finite() || d.length() < 1e-9 {
                    return Err("turn.dir must not be zero".into());
                }
                let p = t.at.map_or_else(|| crate::agent::instance_centre(m, insts[0]), DVec3::from);
                step = DAffine3::from_translation(p)
                    * DAffine3::from_axis_angle(d.normalize(), t.degrees.to_radians())
                    * DAffine3::from_translation(-p);
            }
            if let Some(b) = by {
                step = DAffine3::from_translation(DVec3::from(*b)) * step;
            }
            if !step.is_finite() || step.abs_diff_eq(DAffine3::IDENTITY, 1e-6) {
                return Err("give `by` or `turn`: copies right on top of the parts would cut into them".into());
            }
            // The lines of the main model the parts are in: a submodel's placement brings it whole.
            let lines = kb_editor::ops::unit_lines_in(&m.loaded.scene, insts.iter().copied(), None);
            let doc = m.editor.doc();
            let mut out = Vec::new();
            let mut x = DAffine3::IDENTITY;
            for _ in 0..*copies {
                x = step * x;
                for &at in &lines {
                    let Some(t) = doc.text(at) else { continue };
                    if let kb_ldraw::Line::Ref { xform, .. } = kb_ldraw::parse_line(t.trim(), 0, &mut Vec::new()) {
                        out.push(kb_mesh::edit::restyle(t.trim(), &(x * xform)).ok_or("a part line could not be copied")?);
                    }
                }
            }
            if out.is_empty() {
                return Err("nothing to copy: name parts of the model".into());
            }
            let each = out.len() / copies;
            ready(
                Plan::Add(out),
                format!("duplicate {}", parts.join(", ")),
                format!("made {copies} cop{} of {} ({each} line(s) each)", if *copies == 1 { "y" } else { "ies" }, parts.join(", ")),
                serde_json::Value::Null,
            )
        })(),
        Change::SeatPart { part, on, with } => (|| {
            let insts = h.resolve(part)?;
            let [inst] = insts[..] else {
                return Err(format!("{part} names several copies: name one, as {part}@1"));
            };
            if kb_editor::helpers::piece_id(part.split('@').next().unwrap_or(part)).is_some() {
                return Err(format!("{part} is a piece of a helper: seat the parts it is fitted to"));
            }
            let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
            let gp = c.part_of.get(inst).copied().flatten().ok_or_else(|| format!("{part} has no connector data: it cannot be seated"))?;
            if h.resolve(&on.part)?.contains(&inst) {
                return Err("a part is seated on another part".into());
            }
            let file = crate::agent::part_file(m, inst).ok_or("the part's file is not known")?;
            let name = PartName::new(&file);
            let sp = SnapPart { xform: DAffine3::IDENTITY, data: c.parts[gp as usize].data.clone(), bounds: c.parts[gp as usize].bounds };
            let moving = Moving::new(vec![sp]);
            let mut along = lines_of(m, h, std::slice::from_ref(part))?;
            if !with.is_empty() {
                for i in lines_of(m, h, with)? {
                    if !along.iter().any(|&k| m.loaded.scene.instances[k].origin == m.loaded.scene.instances[i].origin) {
                        along.push(i);
                    }
                }
            }
            let skip: Vec<u32> = along.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
            let fit = fit_on(m, libs, h, &moving, &name, on, &skip)?;
            let delta = fit.pose * m.loaded.scene.instances[inst].xform.inverse();
            let moved = delta.translation.length();
            let turned = delta.matrix3.to_cols_array().iter().zip(DMat3::IDENTITY.to_cols_array()).any(|(a, b)| (a - b).abs() > 1e-6);
            if moved < 0.01 && !turned {
                return Err(format!("{part} already sits there"));
            }
            let mut extra = fit.extra;
            extra["moved_ldu"] = serde_json::json!((moved * 10.0).round() / 10.0);
            extra["turned"] = serde_json::json!(turned);
            ready(
                Plan::Transform(along.iter().map(|&i| (i, delta)).collect()),
                format!("seat {part} on {}", on.part),
                format!(
                    "moved {part}{} so its connector {} sits on connector {} of {}, {} connector(s) engaged; choice {} of {}",
                    if with.is_empty() { String::new() } else { format!(" and {}", with.join(", ")) },
                    fit.handle,
                    on.connector,
                    on.part,
                    fit.matches,
                    on.choice,
                    fit.count
                ),
                extra,
            )
        })(),
        Change::CloseLoop { a, b, choice } => {
            close_loop(m, h, a, b, *choice).and_then(|(plan, label, did, extra)| ready(plan, label, did, extra))
        }
        Change::ReplaceParts { parts, with, colour: c } => (|| {
            let insts = lines_of(m, h, parts)?;
            let (name, _) = library_part(libs, with)?;
            let code = c.as_ref().map(|c| colour(libs.lib, c)).transpose()?;
            let doc = m.editor.doc();
            let mut swaps = Vec::new();
            for at in at(&insts) {
                if let Some(kb_ldraw::Line::Ref { color, .. }) = doc.entry(at).map(|e| &e.line) {
                    swaps.push((at, code.unwrap_or(*color)));
                }
            }
            if swaps.is_empty() {
                return Err("none of them is a part line of this model".into());
            }
            ready(
                Plan::Replace(swaps, name),
                format!("replace {} with {with}", parts.join(", ")),
                format!("replaced {} with {with}, where each was", parts.join(", ")),
                serde_json::Value::Null,
            )
        })(),
        Change::AddPart { part, colour: c, on, at: point, rotation } => (|| {
            let code = colour(libs.lib, c)?;
            let (name, sp) = library_part(libs, part)?;
            let line = |x: DAffine3| kb_ldraw::format_line(&kb_ldraw::Line::Ref { color: code, xform: x, file: name.clone() });
            match (on, point) {
                (Some(_), Some(_)) => Err("give `on` or `at`, not both".into()),
                (None, None) => Err("say where: `on` a connector of a part, or `at` a point".into()),
                (None, Some(p)) => {
                    let r = match rotation {
                        Some([a, b, c, d, e, f, g, hh, i]) => DMat3::from_cols_array(&[*a, *d, *g, *b, *e, *hh, *c, *f, *i]),
                        None => DMat3::IDENTITY,
                    };
                    if (r.determinant() - 1.0).abs() > 1e-3 {
                        return Err("rotation must be a rotation (determinant 1, no scale or mirror)".into());
                    }
                    let x = DAffine3 { matrix3: r, translation: DVec3::from(*p) };
                    ready(
                        Plan::Add(vec![line(x)]),
                        format!("add {part}"),
                        format!("added {part} at {:?}", v3r(x.translation)),
                        serde_json::Value::Null,
                    )
                }
                (Some(on), None) => {
                    let moving = Moving::new(vec![sp]);
                    let fit = fit_on(m, libs, h, &moving, &name, on, &[])?;
                    ready(
                        Plan::Add(vec![line(fit.pose)]),
                        format!("add {part}"),
                        format!(
                            "added {part}: its connector {} on connector {} of {}, {} connector(s) engaged; choice {} of {}",
                            fit.handle, on.connector, on.part, fit.matches, on.choice, fit.count
                        ),
                        fit.extra,
                    )
                }
            }
        })(),
        _ => return None,
    })
}

/// Where a part fits on another's connector: the chosen pose, and every choice for the agent.
struct Fit {
    pose: DAffine3,
    handle: usize,
    matches: u32,
    count: usize,
    extra: serde_json::Value,
}

/// The poses `moving` (part file `name`, in its own frame) takes with one of its connectors on
/// connector `on.connector` of `on.part`, clear ones first, and the one `on.choice` picks. `skip`:
/// graph parts not counted as cut into (the part itself, what moves with it).
fn fit_on(m: &Model, libs: Libs, h: &Handles, moving: &Moving, name: &PartName, on: &On, skip: &[u32]) -> Result<Fit, String> {
    let part = name.as_str();
    let world = snap_world_without(m, skip)?;
    let insts = h.resolve(&on.part)?;
    let [inst] = insts[..] else {
        return Err(format!("{} names several copies: name one, as {}@1", on.part, on.part));
    };
    let target = world
        .port_of(inst as u32, on.connector)
        .ok_or_else(|| format!("{} has no connector {} (live_parts with connectors lists them)", on.part, on.connector))?;
    let mut found = Vec::new();
    let handles: Vec<usize> = match on.new_connector {
        Some(k) if k >= moving.port_count() => {
            return Err(format!("{part} has {} connectors (part_connectors lists them)", moving.port_count()));
        }
        Some(k) => vec![k],
        None => (0..moving.port_count()).collect(),
    };
    for k in handles {
        for c in kb_editor::snap::mate(&world, moving, k, target, on.roll) {
            if !found.iter().any(|f: &kb_editor::snap::Candidate| {
                f.pose.translation.distance(c.pose.translation) < 0.05 && f.pose.matrix3.abs_diff_eq(c.pose.matrix3, 1e-4)
            }) {
                found.push(c);
            }
        }
    }
    found.sort_by(|a, b| b.score.total_cmp(&a.score));
    // One choice per place and direction: turns about the connection are `roll`.
    let mut places: Vec<kb_editor::snap::Candidate> = Vec::new();
    for c in found {
        let dir = |x: &kb_editor::snap::Candidate| x.pose.matrix3 * moving.port(x.handle).map_or(DVec3::Z, |p| p.axis);
        if !places.iter().any(|f| f.pose.translation.distance(c.pose.translation) < 0.05 && dir(f).dot(dir(&c)) > 0.9999) {
            places.push(c);
        }
    }
    let mut found = places;
    // What each pose cuts into, other than the part it goes on.
    let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
    let target_part = c.part_of.get(inst).copied().flatten();
    let proxy = libs.collide.and_then(|_| {
        let low = kb_mesh::BakeSettings { lod: kb_mesh::Lod::Low, ..Default::default() };
        let mesh = libs.cache.get(libs.lib, name, &low)?;
        crate::interference::LowMesh::from_mesh(&mesh).proxy_at_rest()
    });
    let hits = |pose: &DAffine3| -> Vec<String> {
        let (Some(ix), Some(proxy)) = (libs.collide, proxy.as_ref()) else { return Vec::new() };
        let mut out: Vec<u32> = Vec::new();
        while out.len() < 4 {
            let skipped = |item: u32| {
                let p = ix.item_part.get(item as usize).copied();
                p.is_none() || p == target_part || p.is_some_and(|p| out.contains(&p) || skip.contains(&p))
            };
            let Some(item) = ix.world.first_hit(proxy, pose, &skipped) else { break };
            out.push(ix.item_part[item as usize]);
        }
        out.iter().filter_map(|&p| h.of_part(m, p).map(str::to_string)).collect()
    };
    // The parts each pose joins: a pin through a rocker and a rod joins both.
    let joins = |pose: &DAffine3| -> Vec<String> {
        kb_editor::snap::engaged_parts(&world, moving, pose)
            .into_iter()
            .filter_map(|i| c.part_of.get(i as usize).copied().flatten())
            .filter_map(|p| h.of_part(m, p).map(str::to_string))
            .collect()
    };
    let mut found: Vec<(kb_editor::snap::Candidate, Vec<String>, Vec<String>)> = found
        .drain(..)
        .map(|c| {
            let hit = hits(&c.pose);
            let joined = joins(&c.pose);
            (c, hit, joined)
        })
        .collect();
    // Clear ones first; then the ones joining the most parts; then the best fit.
    found.sort_by(|a, b| {
        a.1.is_empty().cmp(&b.1.is_empty()).reverse().then(b.2.len().cmp(&a.2.len())).then(b.0.score.total_cmp(&a.0.score))
    });
    if found.is_empty() {
        return Err(format!("no connector of {part} fits connector {} of {} (a pin needs a hole, a stud a socket)", on.connector, on.part));
    }
    let (pick, pick_hits, _) =
        found.get(on.choice).ok_or_else(|| format!("there are {} ways it fits: choice 0 to {}", found.len(), found.len() - 1))?;
    // Where each pose puts the part: its box, and how far it reaches along the connector it goes
    // on (from that connector's `at`, along its `dir`: the connector itself runs 0 to `length`).
    let tp = world.port(target).ok_or("the connector is gone")?;
    let placed = |pose: &DAffine3| -> serde_json::Value {
        let Some((lo, hi, from, to)) = pose_extent(moving, pose, tp.origin, tp.axis) else { return serde_json::Value::Null };
        serde_json::json!({"box": {"min": v3r(lo), "max": v3r(hi)}, "reach": [r1(from), r1(to)]})
    };
    let choices: Vec<serde_json::Value> = found
        .iter()
        .take(20)
        .enumerate()
        .map(|(k, (c, hit, joined))| {
            let mut v = serde_json::json!({
                "choice": k,
                "new_connector": c.handle,
                "connectors_engaged": c.matches,
                "joins": joined,
                "at": v3r(c.pose.translation),
                "dir": v3r(c.pose.matrix3 * moving.port(c.handle).map_or(DVec3::Z, |p| p.axis)),
            });
            if let serde_json::Value::Object(p) = placed(&c.pose) {
                v.as_object_mut().expect("an object").extend(p);
            }
            if !hit.is_empty() {
                v["cuts_into"] = serde_json::json!(hit);
            }
            v
        })
        .collect();
    let target_v = serde_json::json!({"at": v3r(tp.origin), "dir": v3r(tp.axis), "length": r1(tp.length())});
    let mut extra = serde_json::json!({"choices": choices, "choices_count": found.len(), "chosen": on.choice, "target": target_v});
    let mut pose = pick.pose;
    let mut hits_now = pick_hits.clone();
    if on.slide != 0.0 {
        if !on.slide.is_finite() || on.slide.abs() > 2000.0 {
            return Err("slide must be a distance in LDU, under 2000".into());
        }
        pose = DAffine3::from_translation(tp.axis * on.slide) * pose;
        hits_now = hits(&pose);
        extra["slid_ldu"] = serde_json::json!(r1(on.slide));
    }
    if let serde_json::Value::Object(p) = placed(&pose) {
        extra["placed"] = serde_json::Value::Object(p);
    }
    if libs.collide.is_none() {
        extra["note"] = serde_json::json!("overlaps were not checked: the collision world could not be built yet");
    } else if !hits_now.is_empty() {
        extra["warning"] = serde_json::json!(format!("it cuts into {}: pick a choice without cuts_into, or undo", hits_now.join(", ")));
    }
    Ok(Fit { pose, handle: pick.handle, matches: pick.matches, count: found.len(), extra })
}

fn r1(x: f64) -> f64 {
    (x * 10.0).round() / 10.0 + 0.0
}

/// The turns about two parallel pivots (points `pa`, `pb` on lines along `n`) that bring points
/// `ra` and `rb` together, in the plane across `n`: (degrees for a, for b, where they meet), the
/// way turning them least first. Err says how far they miss.
pub fn loop_turns(n: DVec3, pa: DVec3, ra: DVec3, pb: DVec3, rb: DVec3) -> Result<Vec<(f64, f64, DVec3)>, String> {
    let n = n.normalize();
    let u = n.any_orthonormal_vector();
    let v = n.cross(u);
    let flat = |p: DVec3| glam::DVec2::new(p.dot(u), p.dot(v));
    let (pa2, ra2, pb2, rb2) = (flat(pa), flat(ra), flat(pb), flat(rb));
    let (la, lb) = ((ra2 - pa2).length(), (rb2 - pb2).length());
    if la < 0.5 || lb < 0.5 {
        return Err("a reach connector sits on its own pivot: name a hole away from it".into());
    }
    let d = (pb2 - pa2).length();
    if d < 0.5 {
        return Err("the two pivots are on one line: the loop needs them apart".into());
    }
    if d > la + lb + 0.05 {
        return Err(format!(
            "they can't meet: the pivots are {} LDU apart and the two reach {} + {} = {}, {} LDU short. A longer part, or a hole further out",
            r1(d),
            r1(la),
            r1(lb),
            r1(la + lb),
            r1(d - la - lb)
        ));
    }
    if d < (la - lb).abs() - 0.05 {
        return Err(format!(
            "they can't meet: one reaches {} and the other {} round pivots only {} LDU apart, so one circles inside the other. A shorter part, or a hole nearer its pivot",
            r1(la.max(lb)),
            r1(la.min(lb)),
            r1(d)
        ));
    }
    let along = (pb2 - pa2) / d;
    let x = ((la * la - lb * lb + d * d) / (2.0 * d)).clamp(-la, la);
    let hgt = (la * la - x * x).max(0.0).sqrt();
    let base = pa2 + along * x;
    let across = glam::DVec2::new(-along.y, along.x);
    let angle = |from: glam::DVec2, to: glam::DVec2| from.perp_dot(to).atan2(from.dot(to)).to_degrees();
    let mut out: Vec<(f64, f64, DVec3)> = Vec::new();
    for s in [1.0, -1.0] {
        let m = base + across * (hgt * s);
        let (ta, tb) = (angle(ra2 - pa2, m - pa2), angle(rb2 - pb2, m - pb2));
        let at = u * m.x + v * m.y + n * ra.dot(n);
        if !out.iter().any(|o| (o.0 - ta).abs() < 1e-6 && (o.1 - tb).abs() < 1e-6) {
            out.push((ta, tb, at));
        }
    }
    out.sort_by(|p, q| (p.0.abs() + p.1.abs()).total_cmp(&(q.0.abs() + q.1.abs())));
    Ok(out)
}

/// [`Change::CloseLoop`]: the plan, its label, what it did and the answer's extra fields.
fn close_loop(
    m: &Model,
    h: &Handles,
    a: &LoopEnd,
    b: &LoopEnd,
    choice: usize,
) -> Result<(Plan, String, String, serde_json::Value), String> {
    let world = snap_world(m)?;
    let end = |e: &LoopEnd| -> Result<(kb_editor::snap::Port, kb_editor::snap::Port), String> {
        let insts = h.resolve(&e.part)?;
        let [inst] = insts[..] else {
            return Err(format!("{} names several copies: name one, as {}@1", e.part, e.part));
        };
        let port = |k: usize| {
            world
                .port_of(inst as u32, k)
                .and_then(|t| world.port(t).cloned())
                .ok_or_else(|| format!("{} has no connector {k} (live_parts with connectors lists them)", e.part))
        };
        Ok((port(e.pivot)?, port(e.reach)?))
    };
    let ((pva, rca), (pvb, rcb)) = (end(a)?, end(b)?);
    let n = pva.axis.normalize_or_zero();
    if n.length() < 0.5 || n.dot(pvb.axis.normalize_or_zero()).abs() < 0.9998 {
        return Err(format!("{}'s pivot and {}'s pivot are not parallel: a loop closes here only in one plane", a.part, b.part));
    }
    let ways = loop_turns(n, pva.middle(), rca.middle(), pvb.middle(), rcb.middle())?;
    let (ta, tb, at) = *ways.get(choice).ok_or_else(|| format!("it closes {} way(s): choice 0 to {}", ways.len(), ways.len() - 1))?;
    let mut ia = lines_of(m, h, std::slice::from_ref(&a.part))?;
    if !a.with.is_empty() {
        ia.extend(lines_of(m, h, &a.with)?);
    }
    let mut ib = lines_of(m, h, std::slice::from_ref(&b.part))?;
    if !b.with.is_empty() {
        ib.extend(lines_of(m, h, &b.with)?);
    }
    let origin = |i: usize| m.loaded.scene.instances[i].origin;
    if ia.iter().any(|&i| ib.iter().any(|&k| origin(i) == origin(k))) {
        return Err("a part can't turn with both ends: name each part once".into());
    }
    let about = |p: DVec3, deg: f64| {
        DAffine3::from_translation(p) * DAffine3::from_axis_angle(n, deg.to_radians()) * DAffine3::from_translation(-p)
    };
    let (xa, xb) = (about(pva.middle(), ta), about(pvb.middle(), tb));
    let mut moves: Vec<(usize, DAffine3)> = ia.iter().map(|&i| (i, xa)).collect();
    moves.extend(ib.iter().map(|&i| (i, xb)));
    // Along the pivots: where each reach connector sits, so a pin through both can be placed.
    let span = |p: &kb_editor::snap::Port| {
        let (s, e) = p.segment();
        let (s, e) = (s.dot(n), e.dot(n));
        [r1(s.min(e)), r1(s.max(e))]
    };
    let (sa, sb) = (span(&rca), span(&rcb));
    let overlap = sa[1].min(sb[1]) - sa[0].max(sb[0]);
    let mut extra = serde_json::json!({
        "turned_a_degrees": r1(ta),
        "turned_b_degrees": r1(tb),
        "meet": v3r(at),
        "along_pivots": {"dir": v3r(n), "a_reach": sa, "b_reach": sb},
        "ways": ways.len(),
        "chosen": choice,
    });
    if overlap > 1.0 {
        extra["warning"] = serde_json::json!(format!(
            "the two reach connectors share {} LDU along the pivots: the parts sit at one height and cut into each other; move one along its pivot",
            r1(overlap)
        ));
    } else if overlap < -1.0 {
        extra["note"] = serde_json::json!(format!("{} LDU apart along the pivots: a longer pin bridges them", r1(-overlap)));
    } else {
        extra["next"] = serde_json::json!("put a pin through both reach connectors (add_part on either), then live_check");
    }
    Ok((
        Plan::Transform(moves),
        format!("close loop {}–{}", a.part, b.part),
        format!(
            "turned {} by {} degrees and {} by {} degrees: connector {} of {} meets connector {} of {} at {:?}",
            a.part,
            num(ta),
            b.part,
            num(tb),
            a.reach,
            a.part,
            b.reach,
            b.part,
            v3r(at)
        ),
        extra,
    ))
}

/// The moving set's box at `pose` (model space), and how far its turned box reaches along the
/// line through `origin` along `axis`: from, to.
fn pose_extent(moving: &Moving, pose: &DAffine3, origin: DVec3, axis: DVec3) -> Option<(DVec3, DVec3, f64, f64)> {
    let mut lo = DVec3::splat(f64::INFINITY);
    let mut hi = DVec3::splat(f64::NEG_INFINITY);
    let (mut from, mut to) = (f64::INFINITY, f64::NEG_INFINITY);
    for p in &moving.parts {
        let Some((a, b)) = p.bounds else { continue };
        let x = *pose * p.xform;
        for i in 0..8 {
            let c = DVec3::new(if i & 1 == 0 { a.x } else { b.x }, if i & 2 == 0 { a.y } else { b.y }, if i & 4 == 0 { a.z } else { b.z });
            let w = x.transform_point3(c);
            lo = lo.min(w);
            hi = hi.max(w);
            let s = (w - origin).dot(axis);
            from = from.min(s);
            to = to.max(s);
        }
    }
    lo.is_finite().then_some((lo, hi, from, to))
}

/// [`Change::SetMotor`].
fn motor(m: &Model, h: &Handles, s: &str, speed: Option<f64>, keys: &[SpeedKey], on: Option<bool>, remove: bool) -> Result<Ready, String> {
    let mech = m.mech.as_ref().ok_or("the mechanism is not built yet")?;
    let pp = part(m, h, s)?;
    let c = m.conn.as_ref().ok_or("connectivity is not built yet")?;
    // A handle on a crank drives the crank.
    let body = crate::drag::handle_arm(mech, &c.parts, c.graph.cluster_of[pp as usize]);
    let free = mech.unconnected_motors.iter().position(|mo| mo.part == pp).map(Target::FreeMotor);
    let target = match mech.motors.iter().position(|mo| mo.part == pp).map(Target::Motor).or(free) {
        Some(t) => t,
        None => {
            let b = mech.bodies.get(body as usize).ok_or("no body")?;
            if body == mech.ground || (b.coord.is_none() && b.slide_coord.is_none()) {
                return Err(format!("{s} does not turn or slide (a motor that drives nothing has no track), so a track cannot drive it"));
            }
            crate::timeline::target_for_body(mech, body).ok_or_else(|| format!("{s} cannot be driven"))?
        }
    };
    let motor = matches!(target, Target::Motor(_) | Target::FreeMotor(_));
    let mut tl = m.timeline.clone();
    let at = tl.tracks.iter().position(|tr| tr.target == target);
    if remove {
        let i = at.ok_or_else(|| format!("{s} has no track"))?;
        if motor {
            return Err(format!("{s} is a motor: its track stays; set on: false to stop it"));
        }
        tl.tracks.remove(i);
        return Ok(Ready {
            plan: Plan::Timeline(tl),
            label: format!("Agent: remove track {s}"),
            did: format!("removed {s}'s track"),
            extra: serde_json::Value::Null,
        });
    }
    // A motor's speed is a fraction of its rated speed in the timeline; the agent gives %.
    let scale = if motor { 0.01 } else { 1.0 };
    let i = match at {
        Some(i) => i,
        None => {
            tl.tracks.push(Track::new(target, target.own_speed()));
            tl.tracks.len() - 1
        }
    };
    let tr = &mut tl.tracks[i];
    if let Some(on) = on {
        tr.on = on;
    }
    let unit = if motor {
        "% of rated speed"
    } else if matches!(target, Target::Pump { .. }) {
        " strokes a minute"
    } else if mech.bodies[body as usize].coord.is_some() {
        " rpm"
    } else {
        " LDU/s"
    };
    let mut did = Vec::new();
    if !keys.is_empty() {
        if keys[0].t != 0.0 {
            return Err("the first key must be at t = 0".into());
        }
        if keys.windows(2).any(|w| w[1].t <= w[0].t) {
            return Err("keys must be in order of time, each later than the one before".into());
        }
        tr.keys = keys.iter().map(|k| Key { t: k.t, v: k.speed * scale, ramp: k.ramp }).collect();
        tr.rate = 1.0;
        tl.keyed = true;
        let end = keys.last().map_or(0.0, |k| k.t);
        if end >= tl.length {
            tl.length = (end + 1.0).ceil();
        }
        did.push(format!("{} keys, the timeline in use ({} s{})", keys.len(), num(tl.length), if tl.looped { ", looped" } else { "" }));
    } else if let Some(v) = speed {
        let v = v * scale;
        if tl.keyed {
            tr.keys = vec![Key { t: 0.0, v, ramp: false }];
            tr.rate = 1.0;
        } else {
            tr.rate = v / tr.own_speed();
        }
        did.push(format!("{}{unit}", num(v / scale)));
    }
    if on.is_none() && keys.is_empty() && speed.is_none() && at.is_some() {
        return Err("give a speed, keys, on or remove".into());
    }
    let tr = &tl.tracks[i];
    did.insert(0, if tr.on { format!("{s}'s track on") } else { format!("{s}'s track off") });
    Ok(Ready { plan: Plan::Timeline(tl), label: format!("Agent: track {s}"), did: did.join(", "), extra: serde_json::Value::Null })
}

/// Lines of `after` not in `before` (by their JSON text), and the other way.
fn diff(before: &serde_json::Value, after: &serde_json::Value) -> (Vec<serde_json::Value>, Vec<serde_json::Value>) {
    let list = |v: &serde_json::Value| v.as_array().cloned().unwrap_or_default();
    let (b, a) = (list(before), list(after));
    let gone = b.iter().filter(|x| !a.contains(x)).cloned().collect();
    let new = a.iter().filter(|x| !b.contains(x)).cloned().collect();
    (new, gone)
}

/// A problem without its number (which shifts) or its fixes' numbers.
fn problem_key(p: &serde_json::Value) -> serde_json::Value {
    serde_json::json!({"title": p["title"], "detail": p["detail"], "parts": p["parts"]})
}

/// What changed between two [`crate::agent::check`]s: problems that appeared or went away, joints
/// and meshes found or lost, and the groups' states.
pub fn changes(before: &serde_json::Value, after: &serde_json::Value) -> serde_json::Value {
    let keys = |v: &serde_json::Value| {
        serde_json::Value::Array(v["problems"].as_array().map(|ps| ps.iter().map(problem_key).collect()).unwrap_or_default())
    };
    let (new_problems, gone_problems) = diff(&keys(before), &keys(after));
    // The problems as listed now, with their numbers and fixes.
    let new_problems: Vec<serde_json::Value> = after["problems"]
        .as_array()
        .map(|ps| ps.iter().filter(|p| new_problems.contains(&problem_key(p))).cloned().collect())
        .unwrap_or_default();
    let (new_joints, gone_joints) = diff(&before["moving_joints"], &after["moving_joints"]);
    let (new_meshes, gone_meshes) = diff(&before["gear_meshes"], &after["gear_meshes"]);
    let states = |v: &serde_json::Value| {
        let mut n = std::collections::BTreeMap::<String, usize>::new();
        for g in v["groups"].as_array().into_iter().flatten() {
            *n.entry(g["state"].as_str().unwrap_or("?").to_string()).or_default() += 1;
        }
        n
    };
    let (new_warnings, _) = diff(&before["override_warnings"], &after["override_warnings"]);
    serde_json::json!({
        "problems_new": new_problems,
        "problems_gone": gone_problems,
        "problems_now": after["problems"].as_array().map_or(0, Vec::len),
        "moving_joints_new": new_joints,
        "moving_joints_gone": gone_joints,
        "gear_meshes_new": new_meshes,
        "gear_meshes_gone": gone_meshes,
        "groups_before": states(before),
        "groups_now": states(after),
        "override_warnings_new": new_warnings,
    })
}

/// `v` with every handle `renames` names (old → new) written as its new one.
pub fn rename(v: &mut serde_json::Value, renames: &[(String, String)]) {
    match v {
        serde_json::Value::String(s) => {
            if let Some((_, n)) = renames.iter().find(|(o, _)| o == s) {
                *s = n.clone();
            }
        }
        serde_json::Value::Array(a) => a.iter_mut().for_each(|x| rename(x, renames)),
        serde_json::Value::Object(o) => o.values_mut().for_each(|x| rename(x, renames)),
        _ => {}
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    /// A crank-rocker: a 2-hole crank pin at [20, 0] on a pivot at the origin, a 5-hole rocker
    /// pivoted 120 LDU along Z built pointing along X, and a 7-hole rod from the crank pin built
    /// pointing along -Z. Both turns bring the rod's end onto the rocker's end; a loop too short
    /// to close says by how much.
    #[test]
    fn a_loop_closes_by_turning_both_ends() {
        let n = DVec3::NEG_Y;
        let (pa, ra) = (DVec3::new(0.0, 0.0, -120.0), DVec3::new(80.0, 0.0, -120.0));
        let (pb, rb) = (DVec3::new(20.0, -20.0, 0.0), DVec3::new(20.0, -20.0, -120.0));
        let ways = loop_turns(n, pa, ra, pb, rb).unwrap();
        assert_eq!(ways.len(), 2);
        for (ta, tb, at) in &ways {
            let turn = |p: DVec3, r: DVec3, deg: f64| {
                (DAffine3::from_translation(p) * DAffine3::from_axis_angle(n, deg.to_radians()) * DAffine3::from_translation(-p))
                    .transform_point3(r)
            };
            let (a, b) = (turn(pa, ra, *ta), turn(pb, rb, *tb));
            assert!((a.x - b.x).abs() < 1e-6 && (a.z - b.z).abs() < 1e-6, "{a} {b}");
            assert!((a.x - at.x).abs() < 1e-6 && (a.z - at.z).abs() < 1e-6, "{a} {at}");
            assert!((a.distance(pa) - 80.0).abs() < 1e-6 && (b.distance(pb) - 120.0).abs() < 1e-6);
        }
        // The first way turns them least: the rocker near where it was built.
        assert!(ways[0].0.abs() + ways[0].1.abs() <= ways[1].0.abs() + ways[1].1.abs());
        let short = loop_turns(n, pa, DVec3::new(20.0, 0.0, -120.0), pb, DVec3::new(20.0, -20.0, -40.0)).unwrap_err();
        assert!(short.contains("short"), "{short}");
    }

    /// A problem that went away is listed once, by what it says; a part that got an id is
    /// compared under its new handle, so its joint is neither gone nor new.
    #[test]
    fn changes_compare_under_new_handles() {
        let mut before = json!({
            "problems": [{"problem": 0, "title": "Gear train jammed", "detail": "d", "parts": ["L4", "p2"], "fixes": []}],
            "moving_joints": [{"a": "p1", "b": "L4", "kind": "turn"}],
            "gear_meshes": [],
            "groups": [{"state": "jammed"}],
            "override_warnings": [],
        });
        let after = json!({
            "problems": [],
            "moving_joints": [{"a": "p1", "b": "p3", "kind": "turn"}],
            "gear_meshes": [],
            "groups": [{"state": "moving"}],
            "override_warnings": [],
        });
        rename(&mut before, &[("L4".into(), "p3".into())]);
        let c = changes(&before, &after);
        assert_eq!(c["moving_joints_new"], json!([]), "{c}");
        assert_eq!(c["moving_joints_gone"], json!([]), "{c}");
        assert_eq!(c["problems_gone"], json!([{"title": "Gear train jammed", "detail": "d", "parts": ["p3", "p2"]}]), "{c}");
        assert_eq!(c["groups_now"], json!({"moving": 1}), "{c}");
    }

    #[test]
    fn changes_read_from_json() {
        let c: Change = serde_json::from_value(json!({"change": "set_joint", "a": "p1", "b": "p2", "kind": "turn", "axis": null})).unwrap();
        assert!(matches!(c, Change::SetJoint { ref kind, .. } if kind == "turn"));
    }
}

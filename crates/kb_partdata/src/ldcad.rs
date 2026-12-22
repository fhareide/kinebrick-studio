//! LDCad's shadow library (<https://github.com/RolandMelkert/LDCadShadowLibrary>, CC BY-SA 4.0):
//! files named like LDraw library files, holding `0 !LDCAD SNAP_*` lines that describe their
//! connectors (<https://www.melkert.net/LDCad/tech/meta>). A shadow is a patch: LDCad appends it
//! to the file of the same name before parsing, so a primitive's shadow reaches every part using
//! the primitive unless one clears it, and a part without a shadow of its own is not a gap. Our
//! walk through a part's references does the same. They are read into our schema, one
//! [`PartData`] per file, and kept as a second store beside ours ([`PartDataStore::with_ldcad`]).
//! A copy is kept in `data/ldcad-shadow` (`cargo xtask update-shadow`). A part with a hand fix
//! (its own file in `data/parts`) uses ours, plus LDCad's that ours neither covers nor overlaps
//! ([`PartDataStore::ldcad_extras`]); otherwise a part uses LDCad's whenever LDCad has any, from
//! a file for the part or through what it references ([`PartDataStore::ldcad_for`]), chain and
//! tread links aside (`data/flex.ron` joins those). Only the rest use connectors worked out from their geometry, and the app warns about those
//! ([`PartDataStore::is_automatic`]). Hand fixes LDCad lacks can be given back
//! ([`crate::giveback`]).
//!
//! The mapping:
//!
//! - `SNAP_CYL`: a cylinder. LDCad's sections run along the shape's −Y (its `ori`) from `pos`,
//!   or centred on it (`center`); ours run along `axis` from `pos`. Section shapes `R` (round),
//!   `A` (axle), `S` (square, taken as round), `_L`/`L_` (a flexible radius over a length, taken
//!   as a round section). Caps `one` close the start of a male and the end of a female, `A` the
//!   start, `B` the end, `two` both. A single short male round section of radius 6 is a stud; a
//!   single short female one of radius 6 an anti-stud, and no connector of its own: the file is
//!   marked as declaring some (`PartData::anti_studs`, so a tile counts as covered). Every female
//!   cylinder's open round radius-6 end, short or long, is kept as a place that takes a stud
//!   (`PartData::stud_sockets`). `grid` (per-axis `C` to centre) is expanded into one connector
//!   per cell, along the shape's X and Z. `scale=YOnly` is our `AxisOnly`.
//! - `SNAP_CLP`: a clip, a female round section (friction).
//! - `SNAP_SPH`, and `SNAP_GEN` with a `sph` bounding: a ball or socket.
//! - `SNAP_GEN` with a `cyl r len` bounding in a `rim*` group: a rim's seat (M) or a tyre's bore
//!   (F), a keyed cylinder of radius `r` running `len` from `pos` along local −Y like `SNAP_CYL`.
//!   Grouped, so a tyre is held, rigidly, by a rim of its group ([`is_rim_group`]).
//! - `SNAP_INCL`: the referenced file's own connectors (LDCad includes are not recursive), placed
//!   by `pos`/`ori`/`grid`.
//! - `SNAP_CLEAR`: our `clear` (all, or by id; ids compared without case).
//! - `SNAP_CYL` with a `group` (it only matches its own group): hinge bricks (3830/3831),
//!   turntables, click hinges, driving rings, actuators and the rest, as their own connectors,
//!   except electric plugs ([`LEFT_OUT_GROUPS`]). The joint comes from LDCad's own lines (see
//!   [`group_joint`]): `S` and `A` sections are keyed, so only round in round turns, about the
//!   connector's axis; a group with `slide=true` on any of its lines ([`SLIDING_GROUPS`]) slides.
//! - Left out, and counted: `SNAP_FGR` (hinge fingers), other `SNAP_GEN` shapes, and electric
//!   plugs.

use crate::schema::{Clear, Connector, Gender, PartData, ScalePolicy, SecKind, Section, Shape, StudSocket};
use glam::{DMat3, DVec3};
use kb_ldraw::PartName;
use smol_str::SmolStr;
use std::collections::{BTreeMap, HashMap};
use std::path::{Path, PathBuf};

/// One `!LDCAD` command: its name and parameters (keys lower-cased).
#[derive(Debug, Clone, PartialEq)]
struct Meta {
    cmd: String,
    params: HashMap<String, String>,
}

/// The `!LDCAD` commands of a file.
fn metas(text: &str) -> Vec<Meta> {
    let mut out = Vec::new();
    for line in text.lines() {
        let t = line.trim();
        let Some(rest) = t.strip_prefix("0 !LDCAD ") else { continue };
        let (cmd, mut args) = rest.split_once(' ').unwrap_or((rest, ""));
        let mut params = HashMap::new();
        while let Some(open) = args.find('[') {
            let Some(close) = args[open..].find(']') else { break };
            let inner = &args[open + 1..open + close];
            if let Some((k, v)) = inner.split_once('=') {
                params.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
            }
            args = &args[open + close + 1..];
        }
        out.push(Meta { cmd: cmd.trim().to_ascii_uppercase(), params });
    }
    out
}

fn numbers(s: &str) -> Vec<f64> {
    s.split_whitespace().filter_map(|t| t.parse().ok()).collect()
}

fn vec3(s: Option<&String>) -> DVec3 {
    match s.map(|s| numbers(s)) {
        Some(v) if v.len() == 3 => DVec3::new(v[0], v[1], v[2]),
        _ => DVec3::ZERO,
    }
}

/// `ori`: nine numbers, row by row (as an LDraw line's matrix).
fn ori(s: Option<&String>) -> DMat3 {
    match s.map(|s| numbers(s)) {
        Some(v) if v.len() == 9 => DMat3::from_cols_array(&[v[0], v[3], v[6], v[1], v[4], v[7], v[2], v[5], v[8]]),
        _ => DMat3::IDENTITY,
    }
}

fn truthy(s: Option<&String>) -> bool {
    s.is_some_and(|v| v.eq_ignore_ascii_case("true"))
}

/// The grid's cells as offsets in the shape's frame: `[C] x [C] z xStep zStep` (X and Z), or
/// `[C] x [C] y [C] z xStep yStep zStep` (all three); `C` before a count centres it.
fn grid(s: Option<&String>) -> Vec<DVec3> {
    let Some(s) = s else { return vec![DVec3::ZERO] };
    let toks: Vec<&str> = s.split_whitespace().collect();
    // Three counts when there are six numbers.
    let numbers = toks.iter().filter(|t| !t.eq_ignore_ascii_case("c")).count();
    let axes: &[usize] = if numbers >= 6 { &[0, 1, 2] } else { &[0, 2] };
    let mut i = 0;
    let mut counts = Vec::new();
    for _ in axes {
        let centred = toks.get(i).is_some_and(|t| t.eq_ignore_ascii_case("c"));
        if centred {
            i += 1;
        }
        let Some(n) = toks.get(i).and_then(|t| t.parse::<u32>().ok()) else { return vec![DVec3::ZERO] };
        i += 1;
        counts.push((n.max(1), centred));
    }
    let steps: Vec<f64> = toks[i..].iter().filter_map(|t| t.parse().ok()).collect();
    let mut out = vec![DVec3::ZERO];
    for (k, &axis) in axes.iter().enumerate() {
        let (n, centred) = counts[k];
        let step = steps.get(k).copied().unwrap_or(0.0);
        let start = if centred { -(f64::from(n) - 1.0) * step * 0.5 } else { 0.0 };
        out = out
            .iter()
            .flat_map(|p| {
                (0..n).map(move |j| {
                    let mut q = *p;
                    q[axis] += start + f64::from(j) * step;
                    q
                })
            })
            .collect();
    }
    out
}

/// LDCad's sections. `keyed_square`: an `S` section is keyed like an axle (in a group, where the
/// group fixes the fit) rather than taken as round.
fn sections(s: &str, keyed_square: bool) -> Vec<Section> {
    let toks: Vec<&str> = s.split_whitespace().collect();
    let mut out = Vec::new();
    for t in toks.chunks(3) {
        let [shape, r, l] = t else { continue };
        let (Ok(radius), Ok(length)) = (r.parse(), l.parse()) else { continue };
        let keyed = shape.eq_ignore_ascii_case("a") || (keyed_square && shape.eq_ignore_ascii_case("s"));
        let kind = if keyed { SecKind::Axle } else { SecKind::Round };
        out.push(Section { kind, radius, length });
    }
    out
}

/// Connector groups left out (lower case): electric plugs and sockets, which hold a cable rather
/// than a moving part. Every other group is modelled, a new one included.
pub const LEFT_OUT_GROUPS: [&str; 1] = ["elec"];

/// Connector groups that slide along their axis (lower case): those with `slide=true` on any of
/// their lines in the shadow library (a test keeps this list in step with `data/ldcad-shadow`).
pub const SLIDING_GROUPS: [&str; 12] = [
    "cranearmw16",
    "cranearmw20",
    "drivingring1",
    "drivingring2",
    "hnghook",
    "ladder4207",
    "linact1",
    "linact2",
    "pneucyl",
    "techengine",
    "techgearrack",
    "wpaxhole",
];

/// How a grouped pair moves, from its group and the sections that meet (the rule for every LDCad
/// group, hinge bricks like 3830/3831 among them): round in round turns about the connector's
/// axis, a keyed section (`S` or `A`) does not; a sliding group slides as well.
/// Returns (turns, slides).
pub fn group_joint(group: &str, male: SecKind, female: SecKind) -> (bool, bool) {
    let turns = male == SecKind::Round && female == SecKind::Round;
    (turns, SLIDING_GROUPS.contains(&group))
}

/// A tyre-on-rim group (lower case, `rim8_6`): its `SNAP_GEN` cylinders are a rim's seat and a
/// tyre's bore.
pub fn is_rim_group(group: &str) -> bool {
    group.starts_with("rim")
}

/// Train track ends (LDCad's `traintrk`, 9V and plastic alike). Our data gives each end a peg
/// and a hole (`data/parts/s/2867as05.ron`); they join end to end, flat and upright. The peg sits
/// off the track's middle line, so a straight's two pegs are not on one line (cylinders on one
/// line merge into one running one way, which would lose which way an end faces).
pub fn is_track_group(group: &str) -> bool {
    group == "traintrk"
}

/// A train wheel's tread (`data/parts/s/2879s01.ron`): a round section on the wheel's axis where
/// it rests on the rail, its axis pointing to the flange (the inside of the track). It joins
/// nothing: snapping sets wheels with treads on rails onto the track's centre line.
pub fn is_rail_wheel_group(group: &str) -> bool {
    group == "railwheel"
}

/// Groups only our data has (LDCad's track snaps are `SNAP_GEN`s we leave out, and it has no
/// rail wheels): kept beside LDCad's connectors where a part takes LDCad's.
pub fn is_ours_only_group(group: &str) -> bool {
    is_track_group(group) || is_rail_wheel_group(group)
}

/// Placed connectors in the file's frame (before any `SNAP_INCL` placement).
#[derive(Debug, Clone)]
struct Placed {
    id: SmolStr,
    origin: DVec3,
    axis: DVec3,
    shape: Shape,
    scale: ScalePolicy,
    group: Option<SmolStr>,
}

impl Placed {
    fn moved(&self, rot: DMat3, off: DVec3) -> Placed {
        Placed { origin: rot * self.origin + off, axis: (rot * self.axis).normalize_or(DVec3::Y), ..self.clone() }
    }

    fn connector(&self, n: usize) -> Connector {
        let id = if self.id.is_empty() { SmolStr::new(format!("ldcad{n}")) } else { self.id.clone() };
        Connector {
            id,
            pos: self.origin.to_array(),
            axis: self.axis.to_array(),
            shape: self.shape.clone(),
            grid: None,
            scale: self.scale,
            gender_by_winding: false,
            group: self.group.clone(),
        }
    }
}

/// What a file says: its connectors, what it clears, what it includes, and what was left out.
#[derive(Debug, Default)]
struct FileInfo {
    placed: Vec<Placed>,
    clear: Clear,
    /// `SNAP_INCL`: (file, rotation, the cells' offsets).
    includes: Vec<(PartName, DMat3, Vec<DVec3>)>,
    /// It declares anti-studs.
    anti_studs: bool,
    /// Its sockets a stud wide.
    sockets: Vec<Placed>,
}

impl FileInfo {
    /// A place a stud goes into: its open end and the direction into the part.
    fn socket(&mut self, id: SmolStr, at: DVec3, axis: DVec3) {
        self.anti_studs = true;
        let shape = Shape::Stud { height: 0.0 };
        self.sockets.push(Placed { id, origin: at, axis, shape, scale: ScalePolicy::None, group: None });
    }
}

/// The open ends of a female cylinder that are a stud wide, with the direction into each.
fn openings(secs: &[Section], caps: (bool, bool), start: DVec3, down: DVec3) -> Vec<(DVec3, DVec3)> {
    let stud = |s: Option<&Section>| s.is_some_and(|s| s.kind == SecKind::Round && (s.radius - 6.0).abs() < 0.01);
    let length: f64 = secs.iter().map(|s| s.length).sum();
    let mut out = Vec::new();
    if !caps.0 && stud(secs.first()) {
        out.push((start, down));
    }
    if !caps.1 && stud(secs.last()) {
        out.push((start + down * length, -down));
    }
    out
}

/// Reads one file's `!LDCAD` lines. `skipped` counts what has no place in our schema.
fn read(text: &str, skipped: &mut BTreeMap<String, usize>) -> FileInfo {
    let mut info = FileInfo::default();
    let mut skip = |what: &str| *skipped.entry(what.to_string()).or_default() += 1;
    for m in metas(text) {
        let p = &m.params;
        let id = SmolStr::new(p.get("id").map_or(String::new(), |s| s.to_ascii_lowercase()));
        // Every group but the left-out ones; other connector kinds ignore the group as before.
        let grouped = p.contains_key("group");
        let group = p.get("group").map(|g| SmolStr::new(g.to_ascii_lowercase())).filter(|g| !LEFT_OUT_GROUPS.contains(&g.as_str()));
        let pos = vec3(p.get("pos"));
        let rot = ori(p.get("ori"));
        let cells = grid(p.get("grid"));
        let female = p.get("gender").is_some_and(|g| g.eq_ignore_ascii_case("f"));
        let gender = if female { Gender::Female } else { Gender::Male };
        let down = (rot * DVec3::NEG_Y).normalize_or(DVec3::NEG_Y);
        let scale = if p.get("scale").is_some_and(|s| s.eq_ignore_ascii_case("yonly")) { ScalePolicy::AxisOnly } else { ScalePolicy::None };
        let place = |shape: Shape, length: f64, info: &mut FileInfo| {
            let start = if truthy(p.get("center")) { pos - down * (length * 0.5) } else { pos };
            for c in &cells {
                info.placed.push(Placed {
                    id: id.clone(),
                    origin: start + rot * *c,
                    axis: down,
                    shape: shape.clone(),
                    scale,
                    group: group.clone(),
                });
            }
        };
        match m.cmd.as_str() {
            "SNAP_CYL" => {
                let secs = sections(p.get("secs").map_or("", String::as_str), group.is_some());
                if secs.is_empty() {
                    skip("SNAP_CYL without sections");
                    continue;
                }
                if grouped && group.is_none() {
                    skip("SNAP_CYL with an electric group");
                    continue;
                }
                if group.is_some() {
                    let length: f64 = secs.iter().map(|s| s.length).sum();
                    place(Shape::Cyl { gender, sections: secs, caps: (false, false), friction: false }, length, &mut info);
                    continue;
                }
                let length: f64 = secs.iter().map(|s| s.length).sum();
                let short_r6 = secs.len() == 1 && (secs[0].radius - 6.0).abs() < 0.01 && length <= 4.5 && secs[0].kind == SecKind::Round;
                let caps = match p.get("caps").map(|s| s.to_ascii_lowercase()).as_deref() {
                    Some("none") => (false, false),
                    Some("two") => (true, true),
                    Some("a") => (true, false),
                    Some("b") => (false, true),
                    _ => (!female, female),
                };
                if female {
                    let start = if truthy(p.get("center")) { pos - down * (length * 0.5) } else { pos };
                    for (at, axis) in openings(&secs, caps, start, down) {
                        for c in &cells {
                            info.socket(id.clone(), at + rot * *c, axis);
                        }
                    }
                }
                if short_r6 && female {
                    info.anti_studs = true;
                    continue;
                }
                if short_r6 && !female {
                    place(Shape::Stud { height: length }, length, &mut info);
                    continue;
                }
                // A stud drawn as the end of a male cylinder, beyond a collar or body (r ≥ 7):
                // a half pin with a stud (4274), a round plate (6141). It becomes a stud of its
                // own, and the rest a cylinder.
                let is_stud =
                    |s: Option<&Section>| s.is_some_and(|s| s.kind == SecKind::Round && (s.radius - 6.0).abs() < 0.01 && s.length <= 4.5);
                let is_collar = |s: Option<&Section>| s.is_some_and(|s| s.radius >= 7.0);
                let n = secs.len();
                let at_end = !female && n > 1 && is_stud(secs.last()) && is_collar(secs.get(n - 2));
                let at_start = !female && !at_end && n > 1 && is_stud(secs.first()) && is_collar(secs.get(1));
                if at_end || at_start {
                    let start = if truthy(p.get("center")) { pos - down * (length * 0.5) } else { pos };
                    let mut rest = secs.clone();
                    let (stud, base, axis, rest_start, rest_caps) = if at_end {
                        let s = rest.pop().expect("n > 1");
                        (s, start + down * (length - s.length), down, start, (caps.0, false))
                    } else {
                        let s = rest.remove(0);
                        (s, start + down * s.length, -down, start + down * s.length, (false, caps.1))
                    };
                    for c in &cells {
                        let off = rot * *c;
                        info.placed.push(Placed {
                            id: id.clone(),
                            origin: base + off,
                            axis,
                            shape: Shape::Stud { height: stud.length },
                            scale,
                            group: None,
                        });
                        let shape = Shape::Cyl { gender, sections: rest.clone(), caps: rest_caps, friction: false };
                        info.placed.push(Placed { id: id.clone(), origin: rest_start + off, axis: down, shape, scale, group: None });
                    }
                    continue;
                }
                place(Shape::Cyl { gender, sections: secs, caps, friction: false }, length, &mut info);
            }
            "SNAP_CLP" => {
                let radius = p.get("radius").and_then(|s| s.trim().parse().ok()).unwrap_or(4.0);
                let length = p.get("length").and_then(|s| s.trim().parse().ok()).unwrap_or(8.0);
                let secs = vec![Section { kind: SecKind::Round, radius, length }];
                place(Shape::Cyl { gender: Gender::Female, sections: secs, caps: (false, false), friction: true }, length, &mut info);
            }
            "SNAP_SPH" => {
                let radius = p.get("radius").and_then(|s| s.trim().parse().ok()).unwrap_or(8.0);
                place(Shape::Ball { gender, radius }, 0.0, &mut info);
            }
            "SNAP_GEN" => match p.get("bounding").map(|b| b.split_whitespace().collect::<Vec<_>>()) {
                Some(b) if b.first().is_some_and(|t| t.eq_ignore_ascii_case("sph")) => {
                    let radius = b.get(1).and_then(|r| r.parse().ok()).unwrap_or(8.0);
                    place(Shape::Ball { gender, radius }, 0.0, &mut info);
                }
                // A tyre's bore (F) and its rim's seat (M): a keyed cylinder of the bounding's
                // radius and length in the rim's group, so a tyre is held by a rim of its group.
                Some(b) if b.first().is_some_and(|t| t.eq_ignore_ascii_case("cyl")) && group.as_deref().is_some_and(is_rim_group) => {
                    let num = |i: usize| b.get(i).and_then(|r| r.parse::<f64>().ok()).filter(|v| *v > 0.0);
                    let (Some(radius), Some(length)) = (num(1), num(2)) else {
                        skip("SNAP_GEN (rim without a size)");
                        continue;
                    };
                    let secs = vec![Section { kind: SecKind::Axle, radius, length }];
                    place(Shape::Cyl { gender, sections: secs, caps: (false, false), friction: false }, length, &mut info);
                }
                _ => skip("SNAP_GEN (not a ball or rim)"),
            },
            "SNAP_INCL" => match p.get("ref") {
                Some(r) => {
                    let cells: Vec<DVec3> = cells.iter().map(|c| pos + rot * *c).collect();
                    info.includes.push((PartName::new(r.trim()), rot, cells));
                }
                None => skip("SNAP_INCL without a ref"),
            },
            "SNAP_CLEAR" => {
                info.clear = match (std::mem::take(&mut info.clear), id.is_empty()) {
                    (_, true) | (Clear::All, _) => Clear::All,
                    (Clear::Ids(mut v), false) => {
                        v.push(id);
                        Clear::Ids(v)
                    }
                    (Clear::Nothing, false) => Clear::Ids(vec![id]),
                };
            }
            "SNAP_FGR" => skip("SNAP_FGR (hinge fingers)"),
            "MIRROR_INFO" | "HINTS" | "PATH_POINT" | "PATH_SKIN" | "PATH_CAP" | "PATH_ANCHOR" | "PATH_NOSHOW" | "PATH_LENGTH" => {}
            other => skip(other),
        }
    }
    info
}

/// The shadow library read into our schema.
#[derive(Debug, Default)]
pub struct Shadow {
    pub files: HashMap<PartName, PartData>,
    /// What was left out, by kind, with how many.
    pub skipped: BTreeMap<String, usize>,
    pub errors: Vec<(PathBuf, String)>,
}

/// Converts files given as (library name, text): includes are expanded from the other files.
pub fn convert(files: impl IntoIterator<Item = (PartName, String)>) -> Shadow {
    let mut skipped = BTreeMap::new();
    let infos: HashMap<PartName, FileInfo> = files.into_iter().map(|(n, t)| (n, read(&t, &mut skipped))).collect();
    let mut out = HashMap::new();
    for (name, info) in &infos {
        let mut placed = info.placed.clone();
        let mut anti_studs = info.anti_studs;
        let mut sockets = info.sockets.clone();
        for (r, rot, cells) in &info.includes {
            match infos.get(r) {
                Some(inc) => {
                    anti_studs |= inc.anti_studs;
                    for c in cells {
                        placed.extend(inc.placed.iter().map(|p| p.moved(*rot, *c)));
                        sockets.extend(inc.sockets.iter().map(|p| p.moved(*rot, *c)));
                    }
                }
                None => *skipped.entry("SNAP_INCL of a file with no shadow".to_string()).or_default() += 1,
            }
        }
        if placed.is_empty() && !anti_studs && info.clear == Clear::Nothing {
            continue;
        }
        let connectors = placed.iter().enumerate().map(|(i, p)| p.connector(i)).collect();
        let stud_sockets =
            sockets.iter().map(|p| StudSocket { id: p.id.clone(), pos: p.origin.to_array(), axis: p.axis.to_array() }).collect();
        let provenance = Some("ldcad-shadow".into());
        out.insert(
            name.clone(),
            PartData { clear: info.clear.clone(), connectors, anti_studs, stud_sockets, provenance, ..PartData::new() },
        );
    }
    Shadow { files: out, skipped, errors: Vec::new() }
}

/// Reads a shadow library folder (its `p/` and `parts/`, sub-folders included: `parts/s/`).
pub fn load_dir(dir: &Path) -> Shadow {
    let mut files = Vec::new();
    let mut errors = Vec::new();
    for sub in ["p", "parts"] {
        let root = dir.join(sub);
        let mut stack = vec![root.clone()];
        while let Some(d) = stack.pop() {
            let Ok(rd) = std::fs::read_dir(&d) else { continue };
            for e in rd.flatten() {
                let p = e.path();
                if p.is_dir() {
                    stack.push(p);
                } else if p.extension().is_some_and(|x| x.eq_ignore_ascii_case("dat")) {
                    let rel = p.strip_prefix(&root).unwrap_or(&p).to_string_lossy().replace('\\', "/");
                    match std::fs::read(&p) {
                        Ok(b) => files.push((PartName::new(&rel), String::from_utf8_lossy(&b).into_owned())),
                        Err(e) => errors.push((p, e.to_string())),
                    }
                }
            }
        }
    }
    let mut s = convert(files);
    s.errors = errors;
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    fn one(text: &str) -> PartData {
        let s = convert([(PartName::new("x.dat"), text.to_string())]);
        s.files.get(&PartName::new("x.dat")).cloned().unwrap_or_default()
    }

    #[test]
    fn a_three_axis_grid_spreads_over_y_too() {
        // 92694, the small linear actuator's body: `x 2, y C 2, z 1` with steps 20, 50 and 0, turned
        // so its X runs along Z and its Y along X: the fork's holes at x = ±25, z = 0 and 20.
        let d = one(
            "0 !LDCAD SNAP_CYL [gender=F] [caps=none] [secs=R 8 2   R 6 6   R 8 2] [center=true] [ori=0 1 0 0 0 1 1 0 0] [grid=2 C 2 1 20 50 0]\n",
        );
        // Each 10 deep along −X from its outer face (centred on the cell): the prongs at
        // x = −30..−20 and 20..30.
        let mut at: Vec<[f64; 3]> = d.connectors.iter().map(|c| c.pos).collect();
        at.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(at, vec![[-20.0, 0.0, 0.0], [-20.0, 0.0, 20.0], [30.0, 0.0, 0.0], [30.0, 0.0, 20.0]]);
        assert!(d.connectors.iter().all(|c| c.axis == [-1.0, 0.0, 0.0]));
        // The two-axis form is unchanged.
        // `C 2 C 2 1 40 30 0` (61905) is three counts too.
        let d = one("0 !LDCAD SNAP_CYL [gender=F] [caps=none] [secs=R 6 20] [grid=C 2 C 2 1 40 30 0]\n");
        let mut at: Vec<[f64; 3]> = d.connectors.iter().map(|c| c.pos).collect();
        at.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(at, vec![[-20.0, -15.0, 0.0], [-20.0, 15.0, 0.0], [20.0, -15.0, 0.0], [20.0, 15.0, 0.0]]);
    }

    #[test]
    fn a_technic_plate_two_by_six() {
        // 32001: anti-studs (left out) and five centred holes along X, centred on y = 2.
        let d = one("0 !LDCAD SNAP_CYL [gender=F] [caps=one] [secs=R 6 4] [pos=0 8 0] [grid=C 6 C 2 20 20]\n\
             0 !LDCAD SNAP_CYL [gender=F] [caps=none] [secs=R 6 8   R 8 4] [center=true] [slide=true] [pos=0 2 0] [grid=C 5 1 20 0]\n");
        assert_eq!(d.connectors.len(), 5);
        let xs: Vec<f64> = d.connectors.iter().map(|c| c.pos[0]).collect();
        assert_eq!(xs, vec![-40.0, -20.0, 0.0, 20.0, 40.0]);
        // Along −Y from y = 2 + 6 (centred, 12 long): y 8 → −4.
        let c = &d.connectors[0];
        assert_eq!(c.axis, [0.0, -1.0, 0.0]);
        assert_eq!(c.pos[1], 8.0);
        let Shape::Cyl { gender, sections, caps, .. } = &c.shape else { panic!() };
        assert_eq!(*gender, Gender::Female);
        assert_eq!(*caps, (false, false));
        assert_eq!(sections.iter().map(|s| (s.radius, s.length)).collect::<Vec<_>>(), vec![(6.0, 8.0), (8.0, 4.0)]);
    }

    #[test]
    fn studs_balls_clips_and_rotated_holes() {
        let d = one("0 !LDCAD SNAP_CYL [ID=studC] [gender=M] [caps=one] [secs=R 6 4]\n\
             0 !LDCAD SNAP_GEN [gender=F] [bounding=sph 8] [pos=0 0 20]\n\
             0 !LDCAD SNAP_CLP [radius=4] [length=8] [pos=0 10 0]\n\
             0 !LDCAD SNAP_CYL [gender=F] [caps=none] [secs=R 8 2   R 6 16   R 8 2] [slide=true] [pos=0 0 10] [ori=1 0 0 0 0 -1 0 1 0]\n\
             0 !LDCAD SNAP_FGR [group=lck] [seq=4 4]\n");
        assert_eq!(d.connectors.len(), 4);
        assert!(matches!(d.connectors[0].shape, Shape::Stud { height } if height == 4.0));
        assert_eq!(d.connectors[0].id, "studc");
        assert!(matches!(d.connectors[1].shape, Shape::Ball { gender: Gender::Female, radius } if radius == 8.0));
        assert!(matches!(d.connectors[2].shape, Shape::Cyl { gender: Gender::Female, friction: true, .. }));
        // ori (rows 1 0 0 / 0 0 −1 / 0 1 0) has its Y column (0, 0, 1): local −Y is −Z.
        assert_eq!(d.connectors[3].axis, [0.0, 0.0, -1.0]);
    }

    #[test]
    fn groups_are_kept_but_electric_plugs() {
        // 18947 (a driving ring), 3830 (a hinge brick top), a mast's square socket, and an
        // electric plug: all but the plug are modelled, each in its own group.
        let d = one(
            "0 !LDCAD SNAP_CYL [group=drivingRing2] [gender=F] [caps=none] [secs=A 10 25   _L 9 6   A 10 25] [center=true] [slide=true]
             0 !LDCAD SNAP_CYL [group=hgBrA] [gender=M] [caps=none] [secs=R 6 14   _L 6.5 2] [pos=0 8 0] [ori=1 0 0 0 -1 0 0 0 -1]
             0 !LDCAD SNAP_CYL [group=mast] [gender=F] [caps=one] [secs=S 16 10] [pos=0 -30 0]
             0 !LDCAD SNAP_CYL [group=elec] [gender=M] [caps=none] [secs=R 2 8]
",
        );
        let groups: Vec<_> = d.connectors.iter().map(|c| c.group.as_deref().unwrap_or("-")).collect();
        assert_eq!(groups, ["drivingring2", "hgbra", "mast"]);
        assert!(matches!(d.connectors[0].shape, Shape::Cyl { gender: Gender::Female, caps: (false, false), .. }));
        // The hinge runs up (+Y) from y = 8, round: it turns.
        let c = &d.connectors[1];
        assert_eq!((c.pos, c.axis), ([0.0, 8.0, 0.0], [0.0, 1.0, 0.0]));
        let Shape::Cyl { gender: Gender::Male, sections, .. } = &c.shape else { panic!() };
        assert!(sections.iter().all(|s| s.kind == SecKind::Round));
        // A square section in a group is keyed.
        let Shape::Cyl { sections, .. } = &d.connectors[2].shape else { panic!() };
        assert_eq!(sections[0].kind, SecKind::Axle);
        assert_eq!(group_joint("hgbra", SecKind::Round, SecKind::Round), (true, false));
        assert_eq!(group_joint("mast", SecKind::Axle, SecKind::Axle), (false, false));
        assert_eq!(group_joint("drivingring2", SecKind::Axle, SecKind::Axle), (false, true));
    }

    #[test]
    fn a_rim_seat_and_a_tyre_bore_are_keyed_cylinders_in_the_rim_group() {
        // 4624 (rim) and 3641 (tyre) as LDCad has them; a drawer's box stays left out.
        let d = one("0 !LDCAD SNAP_GEN [group=rim8_6] [gender=M] [bounding=cyl 10 3.5] [ori=1 0 0 0 0 -1 0 1 0]\n\
             0 !LDCAD SNAP_GEN [group=rim8_6] [gender=F] [bounding=cyl 8 3] [pos=0 0 1]\n\
             0 !LDCAD SNAP_GEN [group=drawer] [gender=F] [bounding=box 36 20 38]\n\
             0 !LDCAD SNAP_GEN [group=rimX] [gender=F] [bounding=cyl 8]\n");
        assert_eq!(d.connectors.len(), 2);
        let c = &d.connectors[0];
        assert_eq!(c.group.as_deref(), Some("rim8_6"));
        assert_eq!((c.pos, c.axis), ([0.0, 0.0, 0.0], [0.0, 0.0, -1.0]));
        let Shape::Cyl { gender: Gender::Male, sections, caps: (false, false), .. } = &c.shape else { panic!() };
        assert_eq!(sections.iter().map(|s| (s.kind, s.radius, s.length)).collect::<Vec<_>>(), vec![(SecKind::Axle, 10.0, 3.5)]);
        assert!(matches!(&d.connectors[1].shape, Shape::Cyl { gender: Gender::Female, .. }));
        assert_eq!(d.connectors[1].pos, [0.0, 0.0, 1.0]);
        // Keyed: a tyre turns with its rim.
        assert_eq!(group_joint("rim8_6", SecKind::Axle, SecKind::Axle), (false, false));
    }

    #[test]
    fn the_sliding_groups_are_those_the_shadow_library_lets_slide() {
        // Every group with `slide=true` on a line is listed, and no other: a library update that
        // adds one fails here instead of making a slider rigid.
        let dir = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../data/ldcad-shadow");
        let mut sliding = std::collections::BTreeSet::new();
        let mut stack = vec![dir];
        while let Some(d) = stack.pop() {
            let Ok(entries) = std::fs::read_dir(&d) else { continue };
            for e in entries.flatten() {
                let path = e.path();
                if path.is_dir() {
                    stack.push(path);
                    continue;
                }
                let Ok(text) = std::fs::read_to_string(&path) else { continue };
                for m in metas(&text) {
                    let (Some(g), true) = (m.params.get("group"), truthy(m.params.get("slide"))) else { continue };
                    if m.cmd == "SNAP_CYL" && !LEFT_OUT_GROUPS.contains(&g.to_ascii_lowercase().as_str()) {
                        sliding.insert(g.to_ascii_lowercase());
                    }
                }
            }
        }
        let listed: std::collections::BTreeSet<String> = SLIDING_GROUPS.iter().map(|s| s.to_string()).collect();
        assert_eq!(sliding, listed);
    }

    #[test]
    fn studs_at_the_end_of_a_pin_or_body_split_off() {
        // 4274: pin, collar, then the stud (y 0 → −22, the stud from −18 to −22).
        let d = one("0 !LDCAD SNAP_CYL [gender=M] [caps=none] [secs=R 6 16   R 8 2   R 6 4] [pos=0 0 0]\n\
             0 !LDCAD SNAP_CYL [gender=M] [caps=none] [secs=R 6 4   R 10 3] [pos=0 0 40]\n");
        let studs: Vec<_> = d.connectors.iter().filter(|c| matches!(c.shape, Shape::Stud { .. })).collect();
        assert_eq!(studs.len(), 2);
        assert_eq!((studs[0].pos, studs[0].axis), ([0.0, -18.0, 0.0], [0.0, -1.0, 0.0]));
        // A leading stud points back along +Y, its base where the body starts.
        assert_eq!((studs[1].pos, studs[1].axis), ([0.0, -4.0, 40.0], [0.0, 1.0, 0.0]));
        let Shape::Cyl { sections, .. } = &d.connectors[1].shape else { panic!() };
        assert_eq!(sections.len(), 2, "the pin and its collar stay a cylinder");
    }

    #[test]
    fn includes_are_placed_and_clears_kept() {
        let s = convert([
            (
                PartName::new("connhole.dat"),
                "0 !LDCAD SNAP_CYL [id=connhole] [gender=F] [caps=none] [secs=R 8 2   R 6 16   R 8 2] [center=true]\n".to_string(),
            ),
            (
                PartName::new("beam.dat"),
                "0 !LDCAD SNAP_CLEAR [id=axleHole]\n0 !LDCAD SNAP_INCL [ref=connhole.dat] [pos=0 0 -40] [grid=3 1 20 0]\n".to_string(),
            ),
        ]);
        let b = &s.files[&PartName::new("beam.dat")];
        assert_eq!(b.connectors.len(), 3);
        assert_eq!(b.connectors.iter().map(|c| c.pos[0]).collect::<Vec<_>>(), vec![0.0, 20.0, 40.0]);
        assert_eq!(b.connectors[0].pos[2], -40.0);
        assert_eq!(b.clear, Clear::Ids(vec!["axlehole".into()]));
    }

    /// Every train track end (the shared end subparts) has its peg and hole laid out alike, so
    /// any end joins any other: the peg out of the end on the side of out × Y, the hole into it
    /// on the other, both in the track group.
    #[test]
    fn track_ends_are_laid_out_alike() {
        let files = [
            (include_str!("../../../data/parts/s/2867as05.ron"), 1.0),
            (include_str!("../../../data/parts/s/53400s02.ron"), -1.0),
            (include_str!("../../../data/parts/s/53401s02.ron"), -1.0),
            (include_str!("../../../data/parts/s/2865s04.ron"), -1.0),
        ];
        for (text, out) in files {
            let d: PartData = ron::from_str(text).unwrap();
            assert_eq!(d.connectors.len(), 2);
            for c in &d.connectors {
                assert!(c.group.as_deref().is_some_and(is_track_group));
                let Shape::Cyl { gender, .. } = &c.shape else { panic!("{}: not a cylinder", c.id) };
                // out × Y for out = ±X is ±Z.
                let (side, axis) = if *gender == Gender::Male { (out, out) } else { (-out, -out) };
                assert_eq!(c.pos, [0.0, 0.0, 20.0 * side], "{}", c.id);
                assert_eq!(c.axis, [axis, 0.0, 0.0], "{}", c.id);
            }
        }
    }

    /// The bogie train wheel's tread: a rail wheel on the wheel's axis (local Z), its middle
    /// near the wheel's centre plane, the radius it rests on the rail by.
    #[test]
    fn the_train_wheel_has_a_tread() {
        let d: PartData = ron::from_str(include_str!("../../../data/parts/s/2879s01.ron")).unwrap();
        let [c] = &d.connectors[..] else { panic!("one tread") };
        assert!(c.group.as_deref().is_some_and(is_rail_wheel_group) && is_ours_only_group("railwheel"));
        assert_eq!((c.pos[0], c.pos[1], c.axis), (0.0, 0.0, [0.0, 0.0, 1.0]));
        let Shape::Cyl { sections, .. } = &c.shape else { panic!("a cylinder") };
        assert!((sections[0].radius - 20.75).abs() < 1e-9);
    }

    /// The RC train wheel 55423 runs on its rubber ring, flange on +Z like the bogie wheel's.
    #[test]
    fn the_rc_train_wheel_has_a_tread() {
        let d: PartData = ron::from_str(include_str!("../../../data/parts/u9242.ron")).unwrap();
        let [c] = &d.connectors[..] else { panic!("one tread") };
        assert!(c.group.as_deref().is_some_and(is_rail_wheel_group));
        assert_eq!((c.pos[0], c.pos[1], c.axis), (0.0, 0.0, [0.0, 0.0, 1.0]));
        let Shape::Cyl { sections, .. } = &c.shape else { panic!("a cylinder") };
        assert!((sections[0].radius - 22.875).abs() < 1e-9);
    }
}

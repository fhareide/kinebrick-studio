//! `0 !KINEBRICK` commands in the loaded model that change the mechanism (S13). So far: part ids
//! (`ID`), joint limits (`LIMIT`) and contact stops (`CONTACT`).

use crate::conn_view::ConnView;
use kb_ldraw::{Line, Meta};
use kb_mech::{LimitSource, Mechanism};
use kb_mesh::Scene;
use std::collections::HashMap;

/// `key=value` arguments of a `!KINEBRICK` command.
fn args(words: &[&str]) -> HashMap<String, String> {
    words.iter().filter_map(|w| w.split_once('=')).map(|(k, v)| (k.to_ascii_lowercase(), v.trim_matches('"').to_string())).collect()
}

/// Applies the model's `LIMIT` overrides ([`kb_connect::Overrides::limits`]) to `mech`, then its
/// springs, actuators and physics. Returns a message for each one that could not be applied.
pub fn apply(scene: &Scene, conn: &ConnView, mech: &mut Mechanism) -> Vec<String> {
    let mut warnings = Vec::new();
    // Slip clutches slip at their rating with Real motors.
    mech.clutch_torque = crate::clutch::slip_torque();
    // Play in the joints that close loops: by the kind of joint, or as the model sets it.
    let table = kb_partdata::play::PlayTable::built_in();
    let body = |p: u32| conn.graph.cluster_of.get(p as usize).copied();
    let plays: Vec<(u32, u32, f64)> = conn.overrides.plays.iter().filter_map(|&(a, b, ldu)| Some((body(a)?, body(b)?, ldu))).collect();
    for &(a, b, _) in &plays {
        if !mech.closures.iter().any(|c| (c.a, c.b) == (a, b) || (c.a, c.b) == (b, a)) {
            warnings.push("PLAY: no loop is closed between those parts".to_string());
        }
    }
    mech.set_play(|c| {
        plays.iter().find(|&&(a, b, _)| (c.a, c.b) == (a, b) || (c.a, c.b) == (b, a)).map_or_else(
            || match c.kind {
                kb_mech::ClosureKind::Revolute | kb_mech::ClosureKind::Ball => table.pin.ldu,
                kb_mech::ClosureKind::Cylindrical => table.axle.ldu,
                kb_mech::ClosureKind::Slide => table.slide.ldu,
                kb_mech::ClosureKind::Cardan { .. } => table.ujoint.ldu,
                kb_mech::ClosureKind::Channel { .. } => table.channel.ldu,
            },
            |&(_, _, ldu)| ldu,
        )
    });
    for l in conn.overrides.limits.clone() {
        let (a, b) = (conn.graph.cluster_of[l.a as usize], conn.graph.cluster_of[l.b as usize]);
        // The joint between them must be a tree joint: the child's coordinate is the limited value.
        // Or one turns on a pin that turns in the other, all on one line: the two turns together.
        let grand = |x: u32| mech.bodies[x as usize].parent.and_then(|p| mech.bodies[p as usize].parent);
        let child = if mech.bodies[a as usize].parent == Some(b) {
            a
        } else if mech.bodies[b as usize].parent == Some(a) {
            b
        } else if let Some((k1, k2, sign)) =
            [(a, b), (b, a)].into_iter().find(|&(x, y)| grand(x) == Some(y)).and_then(|(x, _)| mech.coaxial_with_parent(x))
        {
            // Measured about the arm's own axis, as a limit on a direct joint is: the pin's may
            // point the other way (the turn is pin + sign · arm about the pin's).
            let scale = std::f64::consts::PI / 180.0;
            let (lo, hi) = if sign > 0 { (l.min, l.max) } else { (-l.max, -l.min) };
            mech.set_coaxial_limit(k1, k2, sign, Some((lo * scale, hi * scale)), LimitSource::Override);
            continue;
        } else {
            warnings.push("LIMIT: those parts are not joined directly (or only through a loop joint)".to_string());
            continue;
        };
        let body = &mech.bodies[child as usize];
        let want_slide = l.slide.unwrap_or(body.axis.is_none());
        let coord =
            if want_slide { body.slide_coord.or(if body.slide.is_some() { body.coord } else { None }) } else { body.axis.and(body.coord) };
        let Some(k) = coord else {
            warnings.push(format!("LIMIT: that joint has no {} to limit", if want_slide { "slide" } else { "rotation" }));
            continue;
        };
        // Angles are given in degrees, slides in LDU, both relative to the pose in the file.
        let scale = if want_slide { 1.0 } else { std::f64::consts::PI / 180.0 };
        mech.set_coord_limit(k, Some((l.min * scale, l.max * scale)), LimitSource::Override);
    }
    // Each shock's spring pulls its pin holes back to their rest distance.
    let refs = PartRefs { scene, part_of: &conn.part_of, parts: &conn.parts };
    // A damper alone (or a pump without its spring) slides free.
    let placed = shocks(&refs);
    mech.springs = placed
        .iter()
        .filter(|s| s.shock.springs())
        .map(|s| kb_mech::Spring {
            a: conn.graph.cluster_of[s.cylinder as usize],
            b: conn.graph.cluster_of[s.rod as usize],
            pa: s.fit.a,
            pb: s.fit.b,
            rest: s.shock.rest,
            min: s.shock.min,
            ..Default::default()
        })
        .collect();
    // Rubber bands that are not belts pull their anchors together.
    mech.springs.extend(band_springs(&conn.graph, &conn.bands));
    // Strings: held to their length, wound by drums, hanging loads swinging on them.
    warnings.extend(apply_strings(&refs, conn, mech));
    // Each actuator's input turns its piston out by its screw.
    for s in &placed {
        let (Some(input), Some((_, lead))) = (s.input, &s.shock.screw) else { continue };
        let (Some(lo), Some(hi)) = (s.shock.slide_at(s.shock.min), s.shock.slide_at(s.shock.max)) else { continue };
        let cl = &conn.graph.cluster_of;
        let line = s.axis;
        mech.add_screw(kb_mech::screw::ScrewCoupling {
            body: cl[s.cylinder as usize],
            input: cl[input as usize],
            rod: cl[s.rod as usize],
            line,
            lead: *lead,
            travel: (lo - s.fit.slide, hi - s.fit.slide),
        });
    }
    // The parts' weight, the joints' friction and the springs' rate: real physics.
    let (physics, gravity_warnings) = physics(scene, conn, mech);
    mech.spring_physics = physics;
    warnings.extend(gravity_warnings);
    // Bodies set to always or never have weight.
    mech.weight = vec![None; mech.bodies.len()];
    for &(p, on) in &conn.overrides.weights {
        if let Some(&b) = conn.graph.cluster_of.get(p as usize)
            && let Some(w) = mech.weight.get_mut(b as usize)
        {
            *w = Some(on);
        }
    }
    // With gravity, a joint nothing else ties moves with what it hangs from: one island (a beam
    // on a pin that turns too would otherwise get its weight twice, once through each joint).
    mech.rebuild_islands();
    // Each shock's rod slides within its stroke (from where it is fitted).
    for s in &placed {
        let (cyl, rod) = (conn.graph.cluster_of[s.cylinder as usize], conn.graph.cluster_of[s.rod as usize]);
        let (child, sign) = if mech.bodies[rod as usize].parent == Some(cyl) {
            (rod, 1.0)
        } else if mech.bodies[cyl as usize].parent == Some(rod) {
            (cyl, -1.0)
        } else {
            continue;
        };
        let body = &mech.bodies[child as usize];
        let (Some(k), Some(dir)) = (body.coord, body.slide) else { continue };
        let (Some(lo), Some(hi)) = (s.shock.slide_at(s.shock.min), s.shock.slide_at(s.shock.max)) else { continue };
        let u = (s.fit.frame.matrix3 * s.shock.slide).normalize_or_zero();
        let sign = sign * dir.dot(u).signum();
        let (lo, hi) = (lo - s.fit.slide, hi - s.fit.slide);
        let range = if sign > 0.0 { (lo, hi) } else { (-hi, -lo) };
        mech.set_coord_limit(k, Some(range), LimitSource::Override);
    }
    // Pneumatics: the air network over the tubes and parts (after the strokes: a pump's slide
    // limit closes at its most).
    let (net, air_warnings) = crate::air::build(&conn.air, &placed, conn, mech);
    warnings.extend(air_warnings);
    narrow(conn, mech);
    if let Some(net) = net {
        mech.rebuild_islands();
        mech.set_air(net);
    }
    warnings
}

/// The model's `LIMIT` lines once more, over the limits set after them (a shock's stroke, a
/// drum's string fully unwound, a pump's): each end the tighter of the two, so a `LIMIT` line
/// narrows what the parts allow and never widens it.
fn narrow(conn: &ConnView, mech: &mut Mechanism) {
    for l in &conn.overrides.limits {
        let (a, b) = (conn.graph.cluster_of[l.a as usize], conn.graph.cluster_of[l.b as usize]);
        let child = if mech.bodies[a as usize].parent == Some(b) {
            a
        } else if mech.bodies[b as usize].parent == Some(a) {
            b
        } else {
            continue;
        };
        let body = &mech.bodies[child as usize];
        let want_slide = l.slide.unwrap_or(body.axis.is_none());
        let coord =
            if want_slide { body.slide_coord.or(if body.slide.is_some() { body.coord } else { None }) } else { body.axis.and(body.coord) };
        let Some(k) = coord else { continue };
        let scale = if want_slide { 1.0 } else { std::f64::consts::PI / 180.0 };
        let (lo, hi) = (l.min * scale, l.max * scale);
        let Some((cur_lo, cur_hi, src)) = mech.limits.iter().find(|x| x.on == kb_mech::LimitOn::Coord(k)).map(|x| (x.lo, x.hi, x.source))
        else {
            continue;
        };
        if src == (LimitSource::Override, LimitSource::Override) && (cur_lo, cur_hi) == (lo, hi) {
            continue;
        }
        let (new_lo, lo_src) = if lo >= cur_lo { (lo, LimitSource::Override) } else { (cur_lo, src.0) };
        let (new_hi, hi_src) = if hi <= cur_hi { (hi, LimitSource::Override) } else { (cur_hi, src.1) };
        mech.set_coord_limit_from(k, Some((new_lo, new_hi.max(new_lo))), (lo_src, hi_src));
    }
}

/// Plastic rubbing on plastic (ABS on ABS): a plain pin's friction in its hole.
const RUB: f64 = 0.3;
/// A pin's or axle's radius (m): 4.8 mm across.
const PIN_RADIUS_M: f64 = 0.0024;
/// The least a band presses what it is hooked round with (N), slack or not.
const BAND_GRIP: f64 = 0.5;

/// The model's real physics: the parts' masses under gravity (down as the model's `GRAVITY`
/// line says, +Y without one, none with `GRAVITY off`), each turning joint's friction (a friction
/// pin's breakaway torque, else a bushing's), and the shocks' rate from the torque table. `None`
/// without masses. Also a message for each `GRAVITY` line that could not be read.
fn physics(_scene: &Scene, conn: &ConnView, mech: &Mechanism) -> (Option<kb_mech::dynamics::SpringPhysics>, Vec<String>) {
    let warnings = Vec::new();
    // (A model on a floor stands on it by its weight: down is +Y, the floor's own, whatever a
    // `GRAVITY` line says.)
    // (So does a group that rests on the model.)
    let down = if mech.floor.is_some() || !mech.vehicles.is_empty() || !mech.rest.groups.is_empty() {
        Some(glam::DVec3::Y)
    } else {
        conn.overrides.gravity
    };
    let gravity = down.map_or(glam::DVec3::ZERO, |d| d * kb_mech::dynamics::GRAVITY.length());
    if conn.masses.is_empty() {
        return (None, warnings);
    }
    let table = crate::real_motors::data().as_ref().ok().map(|d| &d.torque);
    let (stiffness, damping) = table.and_then(|t| t.shock.as_ref()).map_or((0.0, 0.0), |r| (r.k_n_per_mm * 1000.0, r.c_ns_per_m));
    let pin = table.map_or(0.005, |t| t.friction_joint_ncm.value / 100.0);
    let masses = crate::real_motors::masses(&conn.masses, mech);
    // What each body carries: its own mass and everything riding on it (kg).
    let mut carried: Vec<f64> = masses.iter().map(|m| m.mass_kg).collect();
    for &b in mech.tree_order().iter().rev() {
        if let Some(p) = mech.bodies[b as usize].parent {
            carried[p as usize] += carried[b as usize];
        }
    }
    // Each turning coordinate's joint: a friction pin or axle anywhere between its body and its
    // parent holds up to its breakaway torque; a plain pin or axle rubs in its hole by the weight
    // it carries (μ·m·g at the pin's radius).
    let mut coulomb = vec![0.0; mech.q.len()];
    for (b, body) in mech.bodies.iter().enumerate() {
        let (Some(k), Some(_), Some(parent)) = (body.coord, body.axis, body.parent) else { continue };
        // (A floor's root joint is no joint: nothing rubs in it.)
        if mech.floor_root(k) {
            continue;
        }
        let friction = body.parts.iter().any(|&p| {
            conn.graph.joints_of(p).any(|j| {
                let q = if j.a == p { j.b } else { j.a };
                conn.graph.cluster_of[q as usize] == parent && matches!(j.kind, kb_connect::JointKind::Revolute { friction: true, .. })
            })
        });
        coulomb[k] = if friction { pin } else { RUB * PIN_RADIUS_M * carried[b] * gravity.length() };
    }
    // A band spring presses the bush or axle it is hooked round against its hole: that rubbing
    // holds it (nothing turns it, and it would otherwise lag behind the lever it rides on and
    // spin): μ·T·r, with T the band's pull where it is built (at least BAND_GRIP).
    for (si, sp) in mech.springs.iter().enumerate().filter(|(_, sp)| sp.slack) {
        let k_n = sp.rate.map_or(0.0, |r| r.0);
        let pull = (k_n * sp.stretch(mech.spring_length(si)) * kb_mech::dynamics::LDU_M).max(BAND_GRIP);
        for (b, _) in sp.points() {
            let body = &mech.bodies[b as usize];
            if let (Some(k), Some(_)) = (body.coord, body.axis) {
                coulomb[k] = coulomb[k].max(RUB * PIN_RADIUS_M * pull);
            }
        }
    }
    let physics = kb_mech::dynamics::SpringPhysics { masses, stiffness, damping, gravity, coulomb };
    (Some(physics), warnings)
}

/// The model's down (m/s², model axes) from its `0 !KINEBRICK GRAVITY on` (+Y) or
/// `GRAVITY dir=x,y,z` line (none without one, or with `GRAVITY off`), and a message for a line
/// that could not be read.
pub fn gravity(scene: &Scene) -> (glam::DVec3, Vec<String>) {
    let mut out = glam::DVec3::ZERO;
    let mut warnings = Vec::new();
    for doc in &scene.docs {
        for file in &doc.files {
            for e in &file.lines {
                let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
                let words: Vec<&str> = text.split_whitespace().collect();
                if !words.first().is_some_and(|w| w.eq_ignore_ascii_case("GRAVITY")) {
                    continue;
                }
                if words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("off")) {
                    out = glam::DVec3::ZERO;
                    continue;
                }
                let a = args(&words[1..]);
                if !a.contains_key("dir") && words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("on")) {
                    out = kb_mech::dynamics::GRAVITY;
                    continue;
                }
                let dir: Option<Vec<f64>> = a.get("dir").map(|d| d.split(',').filter_map(|v| v.trim().parse().ok()).collect());
                match dir {
                    Some(v) if v.len() == 3 && glam::DVec3::new(v[0], v[1], v[2]).length() > 1e-9 => {
                        out = glam::DVec3::new(v[0], v[1], v[2]).normalize() * kb_mech::dynamics::GRAVITY.length();
                    }
                    _ => warnings.push(format!("GRAVITY needs on, off or dir=x,y,z: `{text}`")),
                }
            }
        }
    }
    (out, warnings)
}

/// The graph part pairs the model's `0 !KINEBRICK CONTACT a=<ids> b=<ids>` lines name: parts that
/// stop each other in the solver instead of passing through (S05, *contact stops*). Each side is
/// one id or several separated by commas, and every id of `a` pairs with every id of `b`; copies
/// of repeated submodels pair as connection overrides do. Also a message for each line or pair
/// that could not be used.
pub fn contacts(_scene: &Scene, conn: &ConnView) -> (Vec<(u32, u32)>, Vec<String>) {
    let warnings = Vec::new();
    let mut out: Vec<(u32, u32)> = conn.overrides.contacts.iter().map(|&(a, b)| (a.min(b), a.max(b))).collect();
    // `COLLIDE` parts stop against every part of another body.
    let cluster = &conn.graph.cluster_of;
    for &p in &conn.overrides.collide {
        for q in 0..conn.parts.len() as u32 {
            if q != p && cluster.get(q as usize) != cluster.get(p as usize) {
                out.push((p.min(q), p.max(q)));
            }
        }
    }
    out.sort_unstable();
    out.dedup();
    (out, warnings)
}

/// The model's `0 !KINEBRICK POWER` lines (S13, plan p6-dynamics), and the id of each motor part in
/// `motor_parts` (graph parts) that an `ID` line names, for the lines that name a motor.
pub fn power(scene: &Scene, conn: &ConnView, motor_parts: &[u32]) -> (Vec<kb_electric::PowerLine>, Vec<Option<String>>) {
    let ids = ids(scene);
    let refs = PartRefs { scene, part_of: &conn.part_of, parts: &conn.parts };
    let mut lines = Vec::new();
    for doc in &scene.docs {
        for file in &doc.files {
            for e in &file.lines {
                if let Line::Meta(Meta::Kinebrick(text)) = &e.line
                    && let Some(l) = kb_electric::PowerLine::parse(text)
                {
                    lines.push(l);
                }
            }
        }
    }
    // A motor wired to a controller runs on its unit: one supply per controller (numbered after
    // the model's), its motors sharing its output.
    if let Ok(d) = crate::real_motors::data() {
        for (k, (_, c, net)) in crate::controls::wiring(scene, &d.power).into_iter().enumerate() {
            for id in net {
                let motor = refs.copies(&ids, &id).unwrap_or_default().iter().any(|p| motor_parts.contains(p));
                if motor && !lines.iter().any(|l| l.part.as_deref() == Some(id.as_str())) {
                    lines.push(kb_electric::PowerLine {
                        part: Some(id),
                        unit: c.unit.to_string(),
                        supply: 1000 + k as u32,
                        output: Some(0),
                    });
                }
            }
        }
    }
    let mut named = vec![None; motor_parts.len()];
    for l in &lines {
        let Some(id) = &l.part else { continue };
        for p in refs.copies(&ids, id).unwrap_or_default() {
            if let Some(i) = motor_parts.iter().position(|&m| m == p) {
                named[i] = Some(id.clone());
            }
        }
    }
    (lines, named)
}

// Connection overrides (plan joint-editor J1): `JOINT`, `MESH`, `RATIO`, `GROUND` and `COLLIDE` lines, read
// into `kb_connect::Overrides` before the graph is built, and written back from them.

/// A line's place: (document, file, line).
pub type Origin = (u32, u32, u32);

/// Every `ID` in the scene: id → the part line it names.
pub fn ids(scene: &Scene) -> HashMap<String, Origin> {
    let mut out = HashMap::new();
    for (di, doc) in scene.docs.iter().enumerate() {
        for (fi, file) in doc.files.iter().enumerate() {
            let mut pending: Option<String> = None;
            // The open helper's id, whether in its generated block, and its parts so far: each
            // generated part answers to `<helper id>.<n>` ([`kb_editor::helpers::piece_id`]).
            let mut helper: Option<String> = None;
            let (mut generated, mut piece) = (false, 0usize);
            for (li, e) in file.lines.iter().enumerate() {
                match &e.line {
                    Line::Meta(Meta::Kinebrick(text)) => {
                        let words: Vec<&str> = text.split_whitespace().collect();
                        if words.first().is_some_and(|w| w.eq_ignore_ascii_case("ID")) {
                            pending = words.get(1).map(|s| s.to_string());
                        }
                        let gen_word = words.first().is_some_and(|w| w.eq_ignore_ascii_case("GENERATED"));
                        match words.get(1).map(|w| w.to_ascii_uppercase()).as_deref() {
                            Some("BEGIN") if gen_word => (generated, piece) = (true, 0),
                            Some("END") if gen_word => generated = false,
                            Some("BEGIN") => helper = words.iter().find_map(|w| w.strip_prefix("id=")).map(str::to_string),
                            Some("END") => helper = None,
                            _ => {}
                        }
                    }
                    Line::Ref { .. } => {
                        if let Some(id) = pending.take() {
                            out.insert(id, (di as u32, fi as u32, li as u32));
                        }
                        if generated && let Some(h) = &helper {
                            out.insert(format!("{h}.{piece}"), (di as u32, fi as u32, li as u32));
                            piece += 1;
                        }
                    }
                    _ => {}
                }
            }
        }
    }
    out
}

/// The scene instance of line `origin` in the copy of its file placed by `within` (`None`: the
/// model itself); else, for a helper's anchor in a submodel its file places, the instance
/// inside that copy (any, for the model itself), the first one first.
pub fn instance_in(scene: &Scene, origin: Origin, within: Option<u32>) -> Option<usize> {
    let mine = |i: &kb_mesh::SceneInstance| i.origin == origin;
    if let Some(k) = scene.instances.iter().position(|i| mine(i) && i.parent == within) {
        return Some(k);
    }
    let inside = |mut at: Option<u32>| {
        let Some(w) = within else { return true };
        while let Some(k) = at {
            if k == w {
                return true;
            }
            at = scene.placements.get(k as usize).and_then(|p| p.parent);
        }
        false
    };
    scene.instances.iter().position(|i| mine(i) && inside(i.parent))
}

impl std::fmt::Debug for PartRefs<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PartRefs").finish_non_exhaustive()
    }
}

/// Graph parts and their placements, for resolving override lines.
pub struct PartRefs<'a> {
    pub scene: &'a Scene,
    /// Graph part of each scene instance.
    pub part_of: &'a [Option<u32>],
    pub parts: &'a [kb_connect::PartInst],
}

impl PartRefs<'_> {
    /// The graph parts an id names: one per placed copy of its line (a line in a submodel used
    /// several times is placed once per use), the first piece of a split assembly in each copy, in
    /// placement order.
    pub(crate) fn copies(&self, ids: &HashMap<String, Origin>, id: &str) -> Result<Vec<u32>, String> {
        Ok(self.placed(ids, id)?.into_iter().map(|(p, _)| p).collect())
    }

    /// Like [`PartRefs::copies`], with each copy's chain of submodel placements (outermost first).
    pub(crate) fn placed(&self, ids: &HashMap<String, Origin>, id: &str) -> Result<Vec<(u32, Vec<u32>)>, String> {
        let origin = ids.get(id).ok_or_else(|| format!("no part line has the id {id}"))?;
        let chain = |mut at: Option<u32>| {
            let mut c = Vec::new();
            while let Some(k) = at {
                c.push(k);
                at = self.scene.placements.get(k as usize).and_then(|pl| pl.parent);
            }
            c.reverse();
            c
        };
        let mut seen = Vec::new();
        let mut out = Vec::new();
        for (i, inst) in self.scene.instances.iter().enumerate().filter(|(_, inst)| inst.origin == *origin) {
            // Later pieces of the same copy share its placement.
            if seen.contains(&inst.parent) {
                continue;
            }
            if let Some(p) = self.part_of.get(i).copied().flatten() {
                seen.push(inst.parent);
                out.push((p, chain(inst.parent)));
            }
        }
        if out.is_empty() { Err(format!("{id} has no part data")) } else { Ok(out) }
    }

    /// The first copy of an id's part (for an axis on a part outside the pair).
    pub(crate) fn part(&self, ids: &HashMap<String, Origin>, id: &str) -> Result<u32, String> {
        Ok(self.copies(ids, id)?[0])
    }

    /// The pairs two ids name. Copies go together when one sits inside the other's submodel (or
    /// both in the same one): one's chain of placements starts with the other's. Otherwise (lines
    /// in sibling submodels, or one outside a repeated submodel) each copy of the less repeated side
    /// goes with the nearest copy of the other: two connected parts are together.
    fn pairs(&self, ids: &HashMap<String, Origin>, a: &str, b: &str) -> Result<Vec<(u32, u32)>, String> {
        self.pairs_with(ids, a, b, false)
    }

    /// [`Self::pairs`]; with `every_b`, each copy of `b` is paired (with the copy of `a` in its
    /// chain, else the nearest), however few copies of `a` there are: a track cam's ramp acts
    /// on every cart that passes it.
    fn pairs_with(&self, ids: &HashMap<String, Origin>, a: &str, b: &str, every_b: bool) -> Result<Vec<(u32, u32)>, String> {
        let (ca, cb) = (self.placed(ids, a)?, self.placed(ids, b)?);
        let nested = |x: &[u32], y: &[u32]| x.starts_with(y) || y.starts_with(x);
        let by_chain: Vec<(u32, u32)> =
            ca.iter().flat_map(|(p, x)| cb.iter().filter(move |(_, y)| nested(x, y)).map(move |(q, _)| (*p, *q))).collect();
        // Every copy of the more often placed side found its partner that way.
        if by_chain.len() == ca.len().max(cb.len()) {
            return Ok(by_chain);
        }
        let at = |p: u32| self.parts[p as usize].xform.translation;
        let nearest = |p: u32, among: &[(u32, Vec<u32>)]| {
            among.iter().map(|(q, _)| *q).min_by(|&x, &y| at(p).distance(at(x)).total_cmp(&at(p).distance(at(y))))
        };
        Ok(if ca.len() <= cb.len() && !every_b {
            ca.iter().filter_map(|(p, _)| Some((*p, nearest(*p, &cb)?))).collect()
        } else {
            cb.iter().filter_map(|(q, _)| Some((nearest(*q, &ca)?, *q))).collect()
        })
    }

    /// The graph part of an id's line in the copy of its file placed by `within` (`None`: the
    /// model itself), for a helper's anchors, which share its file; else the id's first copy.
    pub(crate) fn in_copy(&self, ids: &HashMap<String, Origin>, id: &str, within: Option<u32>) -> Option<u32> {
        if let Some(p) = ids.get(id).and_then(|&origin| self.at(origin, within)) {
            return Some(p);
        }
        // In a submodel the helper's file places (a tube's end on a part of an arm): the copy
        // inside that copy, else the first.
        let placed = self.placed(ids, id).ok()?;
        let inside = within.and_then(|w| placed.iter().find(|(_, chain)| chain.contains(&w)));
        inside.or(placed.first()).map(|(p, _)| *p)
    }

    /// The graph part of line `origin` in the copy placed by `within`.
    fn at(&self, origin: Origin, within: Option<u32>) -> Option<u32> {
        let i = self.scene.instances.iter().position(|inst| inst.origin == origin && inst.parent == within)?;
        self.part_of.get(i).copied().flatten()
    }

    /// `K` (a feature index) or nothing (the part's first gear).
    fn feature(&self, p: u32, f: Option<&str>, id: &str) -> Result<u32, String> {
        Ok(match f {
            Some(f) => f.parse().map_err(|_| format!("bad feature `{id}:{f}`"))?,
            // The part's first gear; a part with none (a wheel driving by friction) is the whole part.
            None => self.parts[p as usize]
                .data
                .features
                .iter()
                .position(|f| matches!(f, kb_partdata::FeatureR::Gear { .. }))
                .map_or(kb_connect::NO_FEATURE, |f| f as u32),
        })
    }

    /// `pN:cK` (connector K of part N, its line) or `x,y,z,dx,dy,dz` in part `own`'s frame. A part
    /// of the pair being read is that pair's copy (`pair`: (id, part) for each side).
    fn axis(&self, ids: &HashMap<String, Origin>, s: &str, own: u32, pair: [(&str, u32); 2]) -> Result<kb_connect::Line3, String> {
        if let Some((id, c)) = s.split_once(':') {
            let p = match pair.iter().find(|(i, _)| *i == id) {
                Some(&(_, p)) => p,
                None => self.part(ids, id)?,
            };
            let k: usize = c.trim_start_matches(['c', 'C']).parse().map_err(|_| format!("bad axis `{s}`"))?;
            let part = &self.parts[p as usize];
            let conn = part.data.conns.get(k).ok_or_else(|| format!("{id} has no connector {k}"))?;
            return Ok(kb_connect::Line3 {
                point: part.xform.transform_point3(conn.origin),
                dir: (part.xform.matrix3 * conn.axis).normalize(),
            });
        }
        let v: Vec<f64> = s.split(',').filter_map(|x| x.trim().parse().ok()).collect();
        let [x, y, z, dx, dy, dz] = v[..] else { return Err(format!("axis `{s}` needs pN:cK or x,y,z,dx,dy,dz")) };
        let xf = self.parts[own as usize].xform;
        let dir = (xf.matrix3 * glam::DVec3::new(dx, dy, dz)).normalize_or_zero();
        if dir == glam::DVec3::ZERO {
            return Err(format!("axis `{s}` has no direction"));
        }
        Ok(kb_connect::Line3 { point: xf.transform_point3(glam::DVec3::new(x, y, z)), dir })
    }
}

/// The text of each override read, by list (the line after `0 !KINEBRICK `), to quote in messages.
#[derive(Debug, Clone, Default)]
pub struct OverrideTexts {
    pub joints: Vec<String>,
    pub meshes: Vec<String>,
    pub ratios: Vec<String>,
    /// Lines that could not be read (kept when the set is written again).
    pub unread: Vec<String>,
}

impl OverrideTexts {
    /// A problem the graph reported about one of these overrides, as a message.
    pub fn message(&self, (what, why): &kb_connect::OverrideProblem) -> String {
        let text = match *what {
            kb_connect::OverrideRef::Joint(i) => self.joints.get(i),
            kb_connect::OverrideRef::Mesh(i) => self.meshes.get(i),
            kb_connect::OverrideRef::Ratio(i) => self.ratios.get(i),
        };
        format!("{why}: `{}`", text.map_or("", String::as_str))
    }
}

/// One placed copy of a rubber band (plan build-helpers B4): the helper, and each anchor's graph
/// part, world groove axis and signed groove radius (to the band's centreline; negative where the
/// band runs against the pulley's outside). `None` for an anchor not found.
#[derive(Debug, Clone)]
pub struct PlacedBand {
    pub band: kb_editor::band::Band,
    pub anchors: Vec<Option<(u32, kb_connect::Line3, f64)>>,
    /// Its path's length round its grooves as the model stands (LDU), if it lays out.
    pub path: Option<f64>,
    /// A band twisted between two pulleys that aren't parallel: each pulley's axis (world), the
    /// way the belt turns them together.
    pub twist: Option<[glam::DVec3; 2]>,
}

/// Every placed copy of every `BAND` helper.
pub fn placed_bands(refs: &PartRefs) -> Vec<PlacedBand> {
    use kb_connect::Line3;
    let ids = ids(refs.scene);
    let mut out = Vec::new();
    for h in placed_helpers(refs.scene, kb_editor::band::WORD) {
        let Some(band) = kb_editor::band::Band::parse(&h.intent) else { continue };
        let anchors = band
            .pulleys
            .iter()
            .map(|p| {
                let part = refs.in_copy(&ids, &p.id, h.within)?;
                let xf = refs.parts[part as usize].xform;
                let dir = (xf.matrix3 * p.axis).normalize_or_zero();
                let sigma = if p.side == kb_editor::chain::Side::In { 1.0 } else { -1.0 };
                Some((part, Line3 { point: xf.transform_point3(p.at), dir }, sigma * (p.r + band.thickness)))
            })
            .collect::<Vec<_>>();
        let poses: Option<Vec<glam::DAffine3>> = anchors.iter().map(|a| a.map(|(part, _, _)| refs.parts[part as usize].xform)).collect();
        let layout = poses.and_then(|p| band.layout(&p).ok());
        let path = layout.as_ref().map(|l| l.stretch * band.length);
        let twist = layout.filter(|l| l.twisted).and_then(|l| Some([*l.axes.first()?, *l.axes.get(1)?]));
        out.push(PlacedBand { band, anchors, path, twist });
    }
    out
}

/// What a band's anchor turns in, when it turns freely about its groove (plan
/// `mechanism-coverage.md` phase 5): the body its own body turns against about that line (a
/// pulley's axle in the frame). `None` for an anchor fixed to its body, and on the frame.
pub fn anchor_mount(graph: &kb_connect::ConnectivityGraph, part: u32, line: kb_connect::Line3) -> Option<kb_connect::ClusterId> {
    let &c = graph.cluster_of.get(part as usize)?;
    if graph.ground.or_else(|| graph.largest_cluster()) == Some(c) {
        return None;
    }
    let on_line = |axis: kb_connect::Line3| {
        let off = line.point - axis.point;
        axis.dir.dot(line.dir).abs() > 0.999 && (off - axis.dir * off.dot(axis.dir)).length() < 1.0
    };
    graph.relations.iter().find_map(|&(x, y, kind)| {
        let other = if x == c {
            y
        } else if y == c {
            x
        } else {
            return None;
        };
        matches!(kind, kb_connect::JointKind::Revolute { axis, .. } if on_line(axis)).then_some(other)
    })
}

/// What a band does: as its `mode=` says, else a belt when two or more of its anchors turn freely
/// in one body (pulleys on axles in a frame, which keep their distance), else a spring (its
/// anchors move apart: hooked on a lever).
pub fn band_mode(graph: &kb_connect::ConnectivityGraph, b: &PlacedBand) -> kb_editor::band::BandMode {
    use kb_editor::band::BandMode;
    b.band.mode.unwrap_or_else(|| {
        let mounts: Vec<kb_connect::ClusterId> =
            b.anchors.iter().flatten().filter_map(|&(part, line, _)| anchor_mount(graph, part, line)).collect();
        let shared = mounts.iter().any(|m| mounts.iter().filter(|&n| n == m).count() >= 2);
        if shared { BandMode::Belt } else { BandMode::Spring }
    })
}

/// The couplings belts make: each turns its pulleys together at the groove ratio, about axes
/// along the band's normal (a pulley the band runs against turns the other way). Only the anchors
/// that turn freely are coupled (all of them for a band set to `mode=belt`), to the first of
/// them. With their text, for messages.
pub fn band_couplings(graph: &kb_connect::ConnectivityGraph, bands: &[PlacedBand]) -> Vec<(kb_connect::RatioOverride, String)> {
    use kb_connect::{Line3, RatioOverride};
    let mut out = Vec::new();
    for b in bands {
        if band_mode(graph, b) != kb_editor::band::BandMode::Belt {
            continue;
        }
        let forced = b.band.mode.is_some();
        let mut free = b.anchors.iter().flatten().filter(|&&(part, line, _)| forced || anchor_mount(graph, part, line).is_some());
        // Twisted: each pulley about its own axis, turned the way the belt runs over it.
        if let Some(axes) = b.twist {
            let all: Vec<_> = b.anchors.iter().flatten().copied().collect();
            let free_too = |k: usize| forced || all.get(k).is_some_and(|&(part, line, _)| anchor_mount(graph, part, line).is_some());
            if let ([(a, a_line, ra), (p, line, rb)], true) = (all.as_slice(), free_too(0) && free_too(1)) {
                out.push((
                    RatioOverride {
                        a: *a,
                        b: *p,
                        a_axis: Line3 { dir: axes[0], ..*a_line },
                        b_axis: Line3 { dir: axes[1], ..*line },
                        ratio: ra.abs() / rb.abs(),
                    },
                    format!("BAND {}", b.band.file),
                ));
            }
            continue;
        }
        let Some(&(a, a_line, ra)) = free.next() else { continue };
        for &(p, line, rb) in free {
            // Both axes one way round (the first pulley's): the belt runs at one speed.
            let line = if line.dir.dot(a_line.dir) < 0.0 { Line3 { dir: -line.dir, ..line } } else { line };
            out.push((RatioOverride { a, b: p, a_axis: a_line, b_axis: line, ratio: ra / rb }, format!("BAND {}", b.band.file)));
        }
    }
    out
}

/// How close a hanging load may come to its pulley's axis (LDU, beyond the groove).
const HOOK_CLEARANCE: f64 = 12.0;

/// The strings (plan `mechanism-coverage.md` phase 6) as the mechanism's ropes: each `STRING`
/// helper's points on their bodies, held to its length. With gravity, a tied end whose part is
/// joined to nothing hangs from the pulley next to it (swinging about its axis, sliding along the
/// string), and a loose pulley block between two strands slides along gravity. A drum winds the
/// string in or pays it out, and stops when it is fully unwound; pulleys turn with the string.
/// Returns a message for each string that could not be used.
fn apply_strings(refs: &PartRefs, conn: &ConnView, mech: &mut Mechanism) -> Vec<String> {
    use kb_editor::string::{PointKind, StringHelper};
    let mut warnings = Vec::new();
    let ids = ids(refs.scene);
    let gravity = conn.overrides.gravity;
    for h in placed_helpers(refs.scene, kb_editor::string::WORD) {
        let Some(st) = StringHelper::parse(&h.intent) else { continue };
        let Some(parts) = st.points.iter().map(|p| refs.in_copy(&ids, &p.id, h.within)).collect::<Option<Vec<u32>>>() else {
            warnings.push(format!("STRING {}: a part it runs over is gone", st.file));
            continue;
        };
        let poses: Vec<glam::DAffine3> = parts.iter().map(|&p| refs.parts[p as usize].xform).collect();
        let layout = match st.layout(&poses) {
            Ok(l) => l,
            Err(e) => {
                warnings.push(format!("STRING {}: {e}", st.file));
                continue;
            }
        };
        let cl = &conn.graph.cluster_of;
        let bodies: Vec<kb_mech::BodyId> = parts.iter().map(|&p| cl[p as usize]).collect();
        let axes: Vec<glam::DVec3> = st.points.iter().zip(&poses).map(|(p, x)| (x.matrix3 * p.axis).normalize_or_zero()).collect();
        let root = |m: &Mechanism, mut b: kb_mech::BodyId| {
            while let Some(p) = m.bodies[b as usize].parent {
                b = p;
            }
            b
        };
        let loose = |m: &Mechanism, b: kb_mech::BodyId| {
            let r = root(m, b);
            let free = !m.bodies[r as usize].grounded || m.frames.contains(&r);
            (r != m.ground && free && m.bodies[r as usize].parent.is_none()).then_some(r)
        };
        // What a pulley stands in: its body's parent when it turns on its own axis.
        let mount = |m: &Mechanism, b: kb_mech::BodyId| {
            let body = &m.bodies[b as usize];
            if body.axis.is_some() && body.coord.is_some() { body.parent.unwrap_or(b) } else { b }
        };
        let n = st.points.len();
        if let Some(down) = gravity {
            for i in 0..n {
                let Some(load) = loose(mech, bodies[i]) else { continue };
                let end = i == 0 || i + 1 == n;
                let result = if end && st.points[i].kind == PointKind::End {
                    let j = if i == 0 { 1 } else { n - 2 };
                    if loose(mech, bodies[j]) == Some(load) || st.points[j].kind == PointKind::End {
                        continue;
                    }
                    let line = kb_connect::Line3 { point: layout.centres[j], dir: axes[j] };
                    let off = (layout.centres[i] - layout.centres[j]).reject_from(axes[j]);
                    let out = off.normalize_or(down);
                    mech.hang(load, mount(mech, bodies[j]), line, out, off.length(), st.points[j].r + HOOK_CLEARANCE)
                } else if !end {
                    let k = i - 1;
                    if loose(mech, bodies[k]) == Some(load) {
                        continue;
                    }
                    mech.hang_sliding(load, mount(mech, bodies[k]), down.normalize_or_zero())
                } else {
                    continue;
                };
                if let Err(e) = result {
                    warnings.push(format!("STRING {}: its load can't hang: {e}", st.file));
                }
            }
        }
        // Its length: taut where a drum holds the rest, else its own (slack sags).
        let centre = layout.centre_length();
        let wound0 = st.length - layout.length;
        let mut length = centre;
        if st.wound() {
            if wound0 < 0.0 {
                warnings.push(format!("STRING {}: {:.0} LDU too short to reach its drum; taken as just reaching", st.file, -wound0));
            }
        } else if wound0 < 0.0 {
            warnings.push(format!("STRING {}: {:.0} LDU too short for its path; taken as just reaching", st.file, -wound0));
        } else {
            length = centre + wound0;
        }
        let mut drums = Vec::new();
        for (i, p) in st.points.iter().enumerate() {
            if p.kind != PointKind::Drum || (i != 0 && i + 1 != n) {
                continue;
            }
            let body = &mech.bodies[bodies[i] as usize];
            let (Some(axis), Some(k)) = (body.axis, body.coord) else { continue };
            // The rim where the string leaves it, moving per radian of the drum.
            let (contact, dir) = if i == 0 {
                (layout.path[0], -(layout.centres[1] - layout.centres[0]).normalize_or_zero())
            } else {
                (*layout.path.last().unwrap_or(&layout.centres[i]), (layout.centres[i] - layout.centres[i - 1]).normalize_or_zero())
            };
            let rate = axis.dir.cross(contact - layout.centres[i]).dot(dir);
            if rate.abs() < 1e-9 {
                continue;
            }
            drums.push((i, k, rate));
            // Fully unwound: what is wound now plus rate·q stays at least 0.
            let w = wound0.max(0.0);
            let bound = -w / rate;
            let range = if rate > 0.0 { (bound, f64::INFINITY) } else { (f64::NEG_INFINITY, bound) };
            mech.set_coord_limit(k, Some(range), kb_mech::LimitSource::String);
        }
        let rolls = (1..n.saturating_sub(1))
            .filter(|&i| st.points[i].kind == PointKind::Pulley)
            .filter_map(|i| {
                let body = &mech.bodies[bodies[i] as usize];
                let (Some(axis), Some(k)) = (body.axis, body.coord) else { return None };
                Some((i, k, st.points[i].r, axis.dir))
            })
            .collect();
        mech.add_rope(kb_mech::rope::Rope {
            points: bodies.iter().copied().zip(layout.centres.iter().copied()).collect(),
            length,
            drums,
            rolls,
            anchors: parts,
            file: st.file.to_string(),
            within: h.within,
        });
    }
    warnings
}

/// Young's modulus of a rubber band (Pa): natural rubber, an estimate (plan
/// `mechanism-coverage.md` phase 5).
const RUBBER_E: f64 = 1.5e6;
/// A band's damping over its stiffness (s): rubber loses a little each stretch.
const RUBBER_DAMPING: f64 = 0.01;

/// The springs bands make: a band that is not a belt pulls its anchors together. Its length is
/// measured round its anchors in order round their middle (the straight runs between groove
/// centres, plus what it wraps round the grooves, taken as it is in the file), and it pulls only while longer
/// than its own length, with stiffness `E·A/L` for its round section. Past its stretch limit it
/// is overstretched.
pub fn band_springs(graph: &kb_connect::ConnectivityGraph, bands: &[PlacedBand]) -> Vec<kb_mech::Spring> {
    let mut out = Vec::new();
    for b in bands {
        if band_mode(graph, b) != kb_editor::band::BandMode::Spring {
            continue;
        }
        let Some(anchors) = b.anchors.iter().copied().collect::<Option<Vec<_>>>() else { continue };
        if anchors.len() < 2 {
            continue;
        }
        let Some(path) = b.path else { continue };
        // Anchors in order round their middle, in the band's plane.
        let n = anchors[0].1.dir;
        let mid = anchors.iter().map(|a| a.1.point).sum::<glam::DVec3>() / anchors.len() as f64;
        let x = (anchors[0].1.point - mid).reject_from(n).normalize_or(n.any_orthonormal_vector());
        let y = n.cross(x);
        let mut order: Vec<usize> = (0..anchors.len()).collect();
        order.sort_by(|&i, &j| {
            let ang = |k: usize| {
                let d = anchors[k].1.point - mid;
                d.dot(y).atan2(d.dot(x))
            };
            ang(i).total_cmp(&ang(j))
        });
        let centres: Vec<glam::DVec3> = order.iter().map(|&k| anchors[k].1.point).collect();
        let polygon: f64 = (0..centres.len()).map(|k| centres[k].distance(centres[(k + 1) % centres.len()])).sum();
        // What it wraps round its grooves, kept as it is now: the path less the straight runs
        // between groove centres.
        let wrap = path - polygon;
        let to_m = kb_mech::dynamics::LDU_M;
        let area = std::f64::consts::PI * (b.band.thickness * to_m).powi(2);
        let k = RUBBER_E * area / (b.band.length * to_m);
        let cl = &graph.cluster_of;
        let first = order[0];
        let (body0, p0) = (cl[anchors[first].0 as usize], anchors[first].1.point);
        out.push(kb_mech::Spring {
            a: body0,
            b: body0,
            pa: p0,
            pb: p0,
            rest: b.band.length - wrap,
            min: 0.0,
            via: order[1..].iter().map(|&k| (cl[anchors[k].0 as usize], anchors[k].1.point)).collect(),
            rate: Some((k, k * RUBBER_DAMPING)),
            slack: true,
            limit: b.band.length * b.band.stretch - wrap,
            anchors: order.iter().map(|&k| anchors[k].0).collect(),
            push: 0.0,
        });
    }
    out
}

/// The couplings flexible axles make (plan build-helpers B5): a `CURVE` axle keyed in both its
/// holes turns their parts 1:1, each about its hole's axis. The shaft spins one way along its
/// length: out of the first hole, into the second. Hoses and axles in a round hole make none.
pub fn curve_couplings(refs: &PartRefs, flex: Option<&kb_partdata::flex::FlexCatalogue>) -> Vec<(kb_connect::RatioOverride, String)> {
    use kb_connect::{Line3, RatioOverride};
    let ids = ids(refs.scene);
    let mut out = Vec::new();
    let Some(cat) = flex else { return out };
    for h in placed_helpers(refs.scene, kb_editor::curve::WORD) {
        let Some(curve) = kb_editor::curve::Curve::parse(&h.intent) else { continue };
        let Some(fam) = cat.get(&curve.family).and_then(|f| f.path.as_ref()) else { continue };
        if !curve.couples(fam) {
            continue;
        }
        let placed: Option<Vec<(u32, Line3)>> = curve
            .ends
            .iter()
            .map(|e| {
                let part = refs.in_copy(&ids, e.on.as_ref()?, h.within)?;
                let xf = refs.parts[part as usize].xform;
                Some((part, Line3 { point: xf.transform_point3(e.at), dir: (xf.matrix3 * e.axis).normalize_or_zero() }))
            })
            .collect();
        let Some([(a, a_axis), (b, b_axis)]) = placed.and_then(|p| <[_; 2]>::try_from(p).ok()) else { continue };
        let b_axis = Line3 { dir: -b_axis.dir, ..b_axis };
        out.push((RatioOverride { a, b, a_axis, b_axis, ratio: 1.0 }, format!("CURVE {}", curve.file)));
    }
    out
}

/// Where a flexible axle helper's round tip passes on into a round hole: the part its end sits in
/// turns there, on the tip (as an axle made in LDCad does, [`crate::flex_axles::tip_joint`]).
pub fn curve_tip_joints(refs: &PartRefs, flex: Option<&kb_partdata::flex::FlexCatalogue>) -> Vec<(kb_connect::JointOverride, String)> {
    let ids = ids(refs.scene);
    let mut out = Vec::new();
    let Some(cat) = flex else { return out };
    for h in placed_helpers(refs.scene, kb_editor::curve::WORD) {
        let Some(curve) = kb_editor::curve::Curve::parse(&h.intent) else { continue };
        let Some(fam) = cat.get(&curve.family).and_then(|f| f.path.as_ref()) else { continue };
        if !fam.transmits {
            continue;
        }
        for e in &curve.ends {
            let Some(part) = e.on.as_ref().and_then(|on| refs.in_copy(&ids, on, h.within)) else { continue };
            let xf = refs.parts[part as usize].xform;
            let (at, inward) = (xf.transform_point3(e.at), (xf.matrix3 * e.axis).normalize_or_zero());
            if let Some(j) = crate::flex_axles::tip_joint(refs.parts, at, inward, part) {
                out.push((j, format!("CURVE {}", curve.file)));
            }
        }
    }
    out
}

/// What the parts riding a flexible axle helper make ([`crate::flex_riders`]): each turns 1:1
/// with the axle, about the axle's line where it sits, on the part holding the axle (the one a
/// round end or round tip turns in). The axle's turn is taken from its end keyed in a part, else
/// from its first rider.
pub fn curve_rider_couplings(refs: &PartRefs, flex: Option<&kb_partdata::flex::FlexCatalogue>) -> crate::flex_axles::Couplings {
    use glam::{DAffine3, DVec3};
    use kb_connect::{ForcedJoint, JointOverride, Line3, RatioOverride};
    use kb_editor::curve::Hole;
    use std::collections::HashSet;
    let ids = ids(refs.scene);
    let (mut ratios, mut joints) = (Vec::new(), Vec::new());
    let Some(cat) = flex else { return (ratios, joints) };
    for h in placed_helpers(refs.scene, kb_editor::curve::WORD) {
        let Some(curve) = kb_editor::curve::Curve::parse(&h.intent) else { continue };
        let Some(fam) = cat.get(&curve.family).and_then(|f| f.path.as_ref()).filter(|f| f.transmits) else { continue };
        // Laid out in model space: its anchors as placed, the rest moved with the file holding it.
        let file_x = h.within.and_then(|w| refs.scene.placements.get(w as usize)).map_or(DAffine3::IDENTITY, |p| p.xform);
        let anchors: Option<Vec<u32>> = curve.anchors().iter().map(|id| refs.in_copy(&ids, id, h.within)).collect();
        let Some(anchors) = anchors else { continue };
        let poses: Vec<DAffine3> = anchors.iter().map(|&p| refs.parts[p as usize].xform).collect();
        let Ok(path) = curve.moved(file_x).layout(fam, &poses) else { continue };
        let text = format!("CURVE {}", curve.file);
        // Its riders, along it.
        let held: HashSet<u32> = anchors.iter().copied().collect();
        let riders: Vec<(u32, Line3)> = refs
            .parts
            .iter()
            .enumerate()
            .filter(|(k, _)| !held.contains(&(*k as u32)))
            .filter_map(|(k, p)| {
                let s = crate::flex_riders::seat_on(&path, fam, &p.data, p.bounds, &p.xform)?;
                let f = crate::flex_riders::rider_frame(&path, s);
                Some((k as u32, Line3 { point: f.translation, dir: f.matrix3.x_axis }))
            })
            .collect();
        if riders.is_empty() {
            continue;
        }
        // Each end: its part, where it is and the way along the axle from it.
        let ends: Vec<(u32, Hole, DVec3, DVec3)> = curve
            .ends
            .iter()
            .filter_map(|e| {
                let part = refs.in_copy(&ids, e.on.as_ref()?, h.within)?;
                let xf = refs.parts[part as usize].xform;
                Some((part, e.hole, xf.transform_point3(e.at), (xf.matrix3 * e.axis).normalize_or_zero()))
            })
            .collect();
        // The turn: an end keyed in a part (the second's way along the axle is against its own).
        let keyed = curve.ends.iter().enumerate().find_map(|(k, e)| {
            let part = refs.in_copy(&ids, e.on.as_ref()?, h.within).filter(|_| e.hole == Hole::Axle)?;
            let xf = refs.parts[part as usize].xform;
            let dir = (xf.matrix3 * e.axis).normalize_or_zero();
            Some((part, Line3 { point: xf.transform_point3(e.at), dir: if k == 0 { dir } else { -dir } }))
        });
        let (driver, rest) = match keyed {
            Some(d) => (d, &riders[..]),
            None => (riders[0], &riders[1..]),
        };
        for &(b, b_axis) in rest {
            ratios.push((RatioOverride { a: driver.0, b, a_axis: driver.1, b_axis, ratio: 1.0 }, text.clone()));
        }
        // What holds the axle: the part a round end sits in, else the one a keyed end's round tip
        // turns in.
        let bearing = ends.iter().find(|e| e.1 == Hole::Round).map(|e| e.0).or_else(|| {
            ends.iter().find_map(|&(part, _, at, inward)| crate::flex_axles::tip_joint(refs.parts, at, inward, part).map(|j| j.a))
        });
        if let Some(a) = bearing {
            for &(b, line) in &riders {
                joints.push((JointOverride { a, b, kind: ForcedJoint::Turn(Some(line)) }, text.clone()));
            }
        }
    }
    (ratios, joints)
}

/// The files `CURVE` helpers write their shapes to.
pub fn curve_files(scene: &Scene) -> Vec<String> {
    placed_helpers(scene, kb_editor::curve::WORD)
        .iter()
        .filter_map(|h| kb_editor::curve::Curve::parse(&h.intent))
        .map(|c| c.file.to_string())
        .collect()
}

/// One placed copy of a helper: a submodel used twice holds it twice.
#[derive(Debug, Clone)]
pub struct PlacedHelper {
    /// Its intent lines.
    pub intent: Vec<String>,
    /// Its generated part lines, in order.
    pub lines: Vec<Origin>,
    /// The placement of the file holding it (`None`: the model itself).
    pub within: Option<u32>,
}

/// Each placed `<WORD> BEGIN … END` helper in the model.
pub fn placed_helpers(scene: &Scene, word: &str) -> Vec<PlacedHelper> {
    let mut out = Vec::new();
    for ((d, f), intent, lines) in helper_blocks(scene, word) {
        let copies = scene.placements.iter().enumerate().filter(|(_, p)| p.file == (d, f)).map(|(k, _)| Some(k as u32));
        let within: Vec<Option<u32>> = if (d, f) == (0, 0) { vec![None] } else { copies.collect() };
        out.extend(within.into_iter().map(|within| PlacedHelper { intent: intent.clone(), lines: lines.clone(), within }));
    }
    out
}

/// A helper in a file: the file, its intent lines and its generated part lines, in order.
type HelperBlock = ((u32, u32), Vec<String>, Vec<Origin>);

/// Each `<WORD> BEGIN … END` helper in the model's files.
fn helper_blocks(scene: &Scene, word: &str) -> Vec<HelperBlock> {
    let mut out = Vec::new();
    for (di, doc) in scene.docs.iter().enumerate() {
        for (fi, file) in doc.files.iter().enumerate() {
            let mut open: Option<(Vec<String>, Vec<Origin>)> = None;
            let mut generated = false;
            for (li, e) in file.lines.iter().enumerate() {
                let text = match &e.line {
                    Line::Meta(Meta::Kinebrick(text)) => text,
                    Line::Ref { .. } => {
                        if let Some((_, lines)) = &mut open
                            && generated
                        {
                            lines.push((di as u32, fi as u32, li as u32));
                        }
                        continue;
                    }
                    _ => continue,
                };
                let mut words = text.split_whitespace();
                let first = words.next().unwrap_or("");
                let rest: Vec<&str> = words.collect();
                let verb = rest.first().map(|w| w.to_ascii_uppercase());
                if first.eq_ignore_ascii_case(kb_editor::helpers::GENERATED) {
                    generated = verb.as_deref() == Some("BEGIN");
                    continue;
                }
                if !first.eq_ignore_ascii_case(word) {
                    continue;
                }
                match verb.as_deref() {
                    Some("BEGIN") => open = Some((Vec::new(), Vec::new())),
                    Some("END") => out.extend(open.take().map(|(intent, lines)| ((di as u32, fi as u32), intent, lines))),
                    _ => {
                        if let Some((lines, _)) = &mut open {
                            lines.push(rest.join(" "));
                        }
                    }
                }
            }
        }
    }
    out
}

impl std::fmt::Debug for PlacedShock {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("PlacedShock").finish_non_exhaustive()
    }
}

/// A shock absorber helper (plan build-helpers B2) as placed: its intent, where it is fitted,
/// and the graph parts of its cylinder (the first piece on end A) and rod (the first on end B).
pub struct PlacedShock {
    pub shock: kb_editor::shock::Shock,
    pub fit: kb_editor::shock::ShockFit,
    pub cylinder: u32,
    pub rod: u32,
    /// The graph parts its ends sit on (in [`kb_editor::shock::Shock::ends`] order): one for a
    /// hand pump with its knob free.
    pub pins: Vec<u32>,
    /// A linear actuator's input piece (its screw's), turning on the actuator's axis.
    pub input: Option<u32>,
    /// Its other pieces that go with end A (a cylinder's cap) or end B, and which.
    pub riders: Vec<(u32, bool)>,
    /// The line its piston slides along (and its input turns about), where its pieces are: from
    /// the body piece as placed, so a shock moved off its fit still turns and slides about itself.
    pub axis: kb_connect::Line3,
}

/// The model's shocks whose pieces and pins are all there.
pub fn shocks(refs: &PartRefs) -> Vec<PlacedShock> {
    use kb_editor::shock::{Follows, Shock};
    let ids = ids(refs.scene);
    let mut out = Vec::new();
    for h in placed_helpers(refs.scene, kb_editor::shock::WORD) {
        let Some(shock) = Shock::parse(&h.intent) else { continue };
        let piece = |f: fn(&Follows) -> bool| {
            shock.pieces.iter().position(|p| f(&p.follows)).and_then(|k| h.lines.get(k).copied()).and_then(|at| refs.at(at, h.within))
        };
        let (Some(cylinder), Some(rod)) = (piece(|f| *f == Follows::A), piece(|f| *f == Follows::B)) else { continue };
        let pins: Option<Vec<u32>> = shock.ends.iter().map(|e| refs.in_copy(&ids, &e.id, h.within)).collect();
        let Some(pins) = pins.filter(|p| matches!(p.len(), 1 | 2)) else { continue };
        let poses: Vec<glam::DAffine3> = pins.iter().map(|&p| refs.parts[p as usize].xform).collect();
        let Ok(fit) = shock.fit(&poses) else { continue };
        let input = shock.screw.as_ref().and_then(|(piece, _)| {
            let k = shock.pieces.iter().position(|p| p.part.eq_ignore_ascii_case(piece) && p.follows == Follows::A)?;
            refs.at(*h.lines.get(k)?, h.within)
        });
        // The shock's frame as its body piece is placed.
        let body = shock.pieces.iter().find(|p| p.follows == Follows::A);
        let frame =
            body.map_or(fit.frame, |p| refs.parts[cylinder as usize].xform * glam::DAffine3::from_mat3_translation(p.turn, p.at).inverse());
        let axis = kb_connect::Line3 { point: frame.transform_point3(shock.b), dir: (frame.matrix3 * shock.slide).normalize_or_zero() };
        let riders = shock
            .pieces
            .iter()
            .enumerate()
            .filter_map(|(k, p)| {
                let b = match p.follows {
                    Follows::A => false,
                    Follows::B => true,
                    Follows::Stretch(_) => return None,
                };
                let part = refs.at(*h.lines.get(k)?, h.within)?;
                (part != cylinder && part != rod && Some(part) != input).then_some((part, b))
            })
            .collect();
        out.push(PlacedShock { shock, fit, cylinder, rod, pins, input, riders, axis });
    }
    out
}

/// The lines of the shocks' stretched pieces (their springs), with the placement each copy is in:
/// posed between the shock's pins, not parts of the mechanism.
pub fn shock_springs(scene: &Scene) -> std::collections::HashSet<(Origin, Option<u32>)> {
    use kb_editor::shock::{Follows, Shock};
    let mut out = std::collections::HashSet::new();
    for h in placed_helpers(scene, kb_editor::shock::WORD) {
        let Some(shock) = Shock::parse(&h.intent) else { continue };
        for (k, p) in shock.pieces.iter().enumerate() {
            if let (Follows::Stretch(_), Some(&at)) = (p.follows, h.lines.get(k)) {
                out.insert((at, h.within));
            }
        }
    }
    out
}

/// The slide each shock's rod makes in its cylinder, along the line between its pins (the rod is
/// keyed in the cylinder, which an axle in an axle hole alone would make rigid). From the helpers'
/// intent each time connectivity is built; never written back as `JOINT` lines.
pub fn shock_joints(refs: &PartRefs) -> Vec<(kb_connect::JointOverride, String)> {
    let mut out = Vec::new();
    for s in shocks(refs) {
        // Along the rod: the holes may be beside it (11L Soft, 18L, the large actuators).
        let line = s.axis;
        let text = format!("SPRING {}", s.shock.part);
        out.push((kb_connect::JointOverride { a: s.cylinder, b: s.rod, kind: kb_connect::ForcedJoint::Slide(Some(line)) }, text.clone()));
        // An actuator's input turns on its axis in the body, and only the screw joins it to the
        // piston.
        if let Some(input) = s.input {
            out.push((
                kb_connect::JointOverride { a: s.cylinder, b: input, kind: kb_connect::ForcedJoint::Turn(Some(line)) },
                text.clone(),
            ));
            out.push((kb_connect::JointOverride { a: input, b: s.rod, kind: kb_connect::ForcedJoint::None }, text.clone()));
        }
        // Its other pieces (a cylinder's cap) are fixed to the end they go with.
        for &(p, b) in &s.riders {
            let with = if b { s.rod } else { s.cylinder };
            out.push((kb_connect::JointOverride { a: with, b: p, kind: kb_connect::ForcedJoint::Rigid }, text.clone()));
        }
    }
    out
}

/// Reads the connection overrides in the model. Returns them, their texts, and a message for each
/// line that could not be read.
pub fn connections(refs: &PartRefs) -> (kb_connect::Overrides, OverrideTexts, Vec<String>) {
    use kb_connect::{ForcedJoint, JointOverride, MeshOverride, Overrides, RatioOverride};
    let ids = ids(refs.scene);
    let mut ov = Overrides::default();
    let mut texts = OverrideTexts::default();
    let mut warnings = Vec::new();
    for doc in &refs.scene.docs {
        for file in &doc.files {
            for e in &file.lines {
                let Line::Meta(Meta::Kinebrick(text)) = &e.line else { continue };
                let words: Vec<&str> = text.split_whitespace().collect();
                let Some(cmd) = words.first().map(|w| w.to_ascii_uppercase()) else { continue };
                if !kb_mesh::edit::CONNECTION_COMMANDS.contains(&cmd.as_str()) {
                    continue;
                }
                let a = args(&words[1..]);
                let get = |k: &str| a.get(k).map(String::as_str).ok_or_else(|| format!("needs {k}="));
                let mut read = || -> Result<(), String> {
                    match cmd.as_str() {
                        // Each override applies to every placed copy of its lines.
                        "JOINT" => {
                            let (ia, ib) = (get("a")?, get("b")?);
                            let slide_free = a.get("slide").is_some_and(|s| s.eq_ignore_ascii_case("free"));
                            let kind_word = get("kind")?.to_ascii_lowercase();
                            for (pa, pb) in refs.pairs(&ids, ia, ib)? {
                                let axis = a.get("axis").map(|s| refs.axis(&ids, s, pa, [(ia, pa), (ib, pb)])).transpose()?;
                                let kind = match kind_word.as_str() {
                                    "rigid" => ForcedJoint::Rigid,
                                    "turn" | "revolute" if slide_free => ForcedJoint::TurnSlide(axis),
                                    "turn" | "revolute" => ForcedJoint::Turn(axis),
                                    "slide" | "prismatic" => ForcedJoint::Slide(axis),
                                    "turnslide" | "cylindrical" => ForcedJoint::TurnSlide(axis),
                                    "slot" => ForcedJoint::Slot(axis),
                                    "none" | "free" => ForcedJoint::None,
                                    k => return Err(format!("unknown kind {k}")),
                                };
                                ov.joints.push(JointOverride { a: pa, b: pb, kind });
                                texts.joints.push(text.to_string());
                            }
                        }
                        "MESH" => {
                            let on = a
                                .get("on")
                                .or(a.get("enable"))
                                .is_none_or(|v| matches!(v.to_ascii_lowercase().as_str(), "true" | "yes" | "1"));
                            let split =
                                |s: &'_ str| s.split_once(':').map_or((s.to_string(), None), |(x, y)| (x.to_string(), Some(y.to_string())));
                            let ((ia, fa), (ib, fb)) = (split(get("a")?), split(get("b")?));
                            for (pa, pb) in refs.pairs(&ids, &ia, &ib)? {
                                let (ka, kb) = (refs.feature(pa, fa.as_deref(), &ia)?, refs.feature(pb, fb.as_deref(), &ib)?);
                                ov.meshes.push(MeshOverride { a: (pa, ka), b: (pb, kb), on });
                                texts.meshes.push(text.to_string());
                            }
                        }
                        "RATIO" => {
                            let (ia, ib) = (get("a")?, get("b")?);
                            let ratio: f64 = get("ratio")?.parse().map_err(|_| "bad ratio".to_string())?;
                            for (pa, pb) in refs.pairs(&ids, ia, ib)? {
                                let pair = [(ia, pa), (ib, pb)];
                                let (a_axis, b_axis) =
                                    (refs.axis(&ids, get("a_axis")?, pa, pair)?, refs.axis(&ids, get("b_axis")?, pb, pair)?);
                                ov.ratios.push(RatioOverride { a: pa, b: pb, a_axis, b_axis, ratio });
                                texts.ratios.push(text.to_string());
                            }
                        }
                        // A cam to measure, or (`off`) one switched off; `track`: a track cam;
                        // `chain`: a chain cam.
                        "CAM" => {
                            let flag = |f: &str| words.iter().skip(1).any(|w| w.eq_ignore_ascii_case(f));
                            let (off, track, chain) = (flag("off"), flag("track"), flag("chain"));
                            for pair in refs.pairs_with(&ids, get("a")?, get("b")?, track)? {
                                if off {
                                    ov.cams_off.push(pair);
                                } else {
                                    ov.cams.push(pair);
                                    if track {
                                        ov.track_cams.push(pair);
                                    }
                                    if chain {
                                        ov.chain_cams.push(pair);
                                    }
                                }
                            }
                        }
                        // Simulation switches, off unless the model turns them on.
                        "CONTACTS" | "TEETH" | "INTERFERENCE" | "FLOOR" => {
                            let on = !words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("off"));
                            match cmd.as_str() {
                                "CONTACTS" => ov.contacts_live = on,
                                "TEETH" => ov.teeth = on,
                                // The model stands on a floor (plan `sim-engine.md`, SE9).
                                "FLOOR" => ov.floor = on,
                                _ => ov.interference = on,
                            }
                        }
                        // A path drawn on the floor: `PATH points=x,z;x,z;… [closed]`.
                        "PATH" => {
                            let mut pts = Vec::new();
                            for xz in get("points")?.split(';').filter(|s| !s.is_empty()) {
                                match xz.split(',').map(|v| v.trim().parse::<f64>()).collect::<Result<Vec<_>, _>>().as_deref() {
                                    Ok([x, z]) => pts.push([*x, *z]),
                                    _ => return Err(format!("bad point {xz}: needs x,z")),
                                }
                            }
                            if pts.len() < 2 {
                                return Err("a path needs two points or more".into());
                            }
                            ov.path = pts;
                            ov.path_closed = words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("closed"));
                        }
                        // Parts that stop each other, or (`off`) a live contact switched off. Each
                        // side may list several ids, every one of `a` paired with every one of `b`.
                        "CONTACT" => {
                            let off = words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("off"));
                            for x in get("a")?.split(',').filter(|s| !s.is_empty()) {
                                for y in get("b")?.split(',').filter(|s| !s.is_empty()) {
                                    let pairs = refs.pairs(&ids, x, y)?;
                                    if off { ov.contacts_off.extend(pairs) } else { ov.contacts.extend(pairs) }
                                }
                            }
                        }
                        "GRAVITY" => {
                            if words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("off")) {
                                ov.gravity = None;
                            } else if !a.contains_key("dir") {
                                ov.gravity = Some(glam::DVec3::Y);
                            } else {
                                let v: Vec<f64> = get("dir")?.split(',').filter_map(|x| x.trim().parse().ok()).collect();
                                match v[..] {
                                    [x, y, z] if glam::DVec3::new(x, y, z).length() > 1e-9 => {
                                        ov.gravity = Some(glam::DVec3::new(x, y, z).normalize());
                                    }
                                    _ => return Err("needs on, off or dir=x,y,z".into()),
                                }
                            }
                        }
                        // A part that always or never has weight.
                        "WEIGHT" => {
                            let has = |w: &str| words.iter().skip(1).any(|x| x.eq_ignore_ascii_case(w));
                            let on = match (has("always"), has("never")) {
                                (true, false) => true,
                                (false, true) => false,
                                _ => return Err("needs always or never".into()),
                            };
                            let id = a.get("part").map(String::as_str).ok_or("needs part=")?;
                            ov.weights.extend(refs.copies(&ids, id)?.into_iter().map(|p| (p, on)));
                        }
                        // A part left out of the live contacts.
                        "NOCONTACTS" => {
                            let id = a.get("part").map(String::as_str).ok_or("needs part=")?;
                            ov.no_contacts.extend(refs.copies(&ids, id)?);
                        }
                        // A slip clutch locked: it never slips.
                        "CLUTCH" => {
                            if !words.iter().skip(1).any(|w| w.eq_ignore_ascii_case("locked")) {
                                return Err("needs locked".into());
                            }
                            ov.clutches_locked.extend(refs.copies(&ids, get("a")?)?);
                        }
                        "PLAY" => {
                            let Some(ldu) = a.get("ldu").and_then(|v| v.parse::<f64>().ok()).filter(|v| *v >= 0.0 && v.is_finite()) else {
                                return Err("needs ldu= (0 or more)".into());
                            };
                            for (pa, pb) in refs.pairs(&ids, get("a")?, get("b")?)? {
                                ov.plays.push((pa, pb, ldu));
                            }
                        }
                        "LIMIT" => {
                            let num = |k: &str| a.get(k).and_then(|v| v.parse::<f64>().ok());
                            let (Some(min), Some(max)) = (num("min"), num("max")) else {
                                return Err("needs min= and max=".into());
                            };
                            if min > max {
                                return Err("min is more than max".into());
                            }
                            let slide = a.get("kind").map(|k| k.eq_ignore_ascii_case("slide"));
                            for (pa, pb) in refs.pairs(&ids, get("a")?, get("b")?)? {
                                ov.limits.push(kb_connect::LimitOverride { a: pa, b: pb, min, max, slide });
                            }
                        }
                        _ => {
                            let id = a
                                .get("part")
                                .map(String::as_str)
                                .or(words.get(1).copied().filter(|w| !w.contains('=')))
                                .ok_or("needs a part id")?;
                            let parts = refs.copies(&ids, id)?;
                            match cmd.as_str() {
                                "COLLIDE" => ov.collide.extend(parts),
                                // A loose group that rests on the model (plan `sim-engine.md`, SE10).
                                "REST" => ov.rest.extend(parts),
                                _ => ov.ground.extend(parts),
                            }
                        }
                    }
                    Ok(())
                };
                if let Err(e) = read() {
                    warnings.push(format!("{e}: `{text}`"));
                    texts.unread.push(text.to_string());
                }
            }
        }
    }
    // Two lines that land on one pair (copies of a repeated submodel paired with the nearest copy):
    // the later line wins, so a pair has one override.
    let mut seen = std::collections::HashSet::new();
    let keep: Vec<bool> = ov.joints.iter().rev().map(|j| seen.insert((j.a.min(j.b), j.a.max(j.b)))).collect();
    let mut keep = keep.into_iter().rev();
    let mut keep_text = keep.clone();
    ov.joints.retain(|_| keep.next().unwrap_or(true));
    texts.joints.retain(|_| keep_text.next().unwrap_or(true));
    let mut seen = std::collections::HashSet::new();
    let keep: Vec<bool> = ov.meshes.iter().rev().map(|m| seen.insert((m.a.min(m.b), m.a.max(m.b)))).collect();
    let mut keep = keep.into_iter().rev();
    let mut keep_text = keep.clone();
    ov.meshes.retain(|_| keep.next().unwrap_or(true));
    texts.meshes.retain(|_| keep_text.next().unwrap_or(true));
    (ov, texts, warnings)
}

/// The text of a line for an axis: `pN:cK` when it runs along a connector of part `a` or `b`,
/// else six numbers in part `a`'s frame.
fn axis_text(line: &kb_connect::Line3, a: (u32, &str), b: (u32, &str), parts: &[kb_connect::PartInst]) -> String {
    for (p, id) in [a, b] {
        let part = &parts[p as usize];
        for (k, c) in part.data.conns.iter().enumerate() {
            let l = kb_connect::Line3 { point: part.xform.transform_point3(c.origin), dir: (part.xform.matrix3 * c.axis).normalize() };
            if l.same_as(line, 0.5) {
                return format!("{id}:c{k}");
            }
        }
    }
    let inv = parts[a.0 as usize].xform.inverse();
    let (p, d) = (inv.transform_point3(line.point), (inv.matrix3 * line.dir).normalize());
    [p.x, p.y, p.z, d.x, d.y, d.z].map(kb_ldraw::fmt_num).join(",")
}

/// [`connection_lines`]: the lines, the ids to add, and the pairs left out.
pub type ConnectionLines = (Vec<String>, std::collections::BTreeMap<Origin, String>, Vec<(u32, u32)>);

/// The override lines (each the text after `0 !KINEBRICK `) for `ov`, naming parts by their ids; parts
/// without one get a new id. Returns the lines, the ids to add (part line → id), and the joint and
/// mesh pairs left out because their line would read back as another copy's pair.
pub fn connection_lines(refs: &PartRefs, inst_of: &[u32], ov: &kb_connect::Overrides) -> ConnectionLines {
    use kb_connect::ForcedJoint;
    let existing = ids(refs.scene);
    let by_origin: HashMap<Origin, String> = existing.iter().map(|(k, v)| (*v, k.clone())).collect();
    let mut new_ids = std::collections::BTreeMap::new();
    let mut next = 1;
    let mut name = |p: u32| -> String {
        let origin = refs.scene.instances[inst_of[p as usize] as usize].origin;
        if let Some(id) = by_origin.get(&origin).or(new_ids.get(&origin)) {
            return id.clone();
        }
        while existing.contains_key(&format!("p{next}")) {
            next += 1;
        }
        let id = format!("p{next}");
        next += 1;
        new_ids.insert(origin, id.clone());
        id
    };
    // Each joint and mesh override as ids first: whether its line reads back as its own pair is
    // only known once every new id is named.
    let joint_ids: Vec<(String, String)> = ov.joints.iter().map(|j| (name(j.a), name(j.b))).collect();
    let mesh_ids: Vec<(String, String)> = ov.meshes.iter().map(|m| (name(m.a.0), name(m.b.0))).collect();
    let ratio_ids: Vec<(String, String)> = ov.ratios.iter().map(|r| (name(r.a), name(r.b))).collect();
    let ground_ids: Vec<String> = ov.ground.iter().map(|&g| name(g)).collect();
    let collide_ids: Vec<String> = ov.collide.iter().map(|&g| name(g)).collect();
    let rest_ids: Vec<String> = ov.rest.iter().map(|&g| name(g)).collect();
    let cam_ids: Vec<(String, String)> = ov.cams_off.iter().map(|&(a, b)| (name(a), name(b))).collect();
    let cam_on_ids: Vec<(String, String)> = ov.cams.iter().map(|&(a, b)| (name(a), name(b))).collect();
    let mut contact_ids: Vec<(String, String, bool)> = ov.contacts.iter().map(|&(a, b)| (name(a), name(b), false)).collect();
    contact_ids.extend(ov.contacts_off.iter().map(|&(a, b)| (name(a), name(b), true)));
    let limit_ids: Vec<(String, String)> = ov.limits.iter().map(|l| (name(l.a), name(l.b))).collect();
    let play_ids: Vec<(String, String, f64)> = ov.plays.iter().map(|&(a, b, ldu)| (name(a), name(b), ldu)).collect();
    let clutch_ids: Vec<String> = ov.clutches_locked.iter().map(|&p| name(p)).collect();
    let weight_ids: Vec<(String, bool)> = ov.weights.iter().map(|&(p, on)| (name(p), on)).collect();
    let no_contact_ids: Vec<String> = ov.no_contacts.iter().map(|&p| name(p)).collect();
    let mut all_ids = existing.clone();
    all_ids.extend(new_ids.iter().map(|(o, id)| (id.clone(), *o)));
    let reads_back = |(a, b): &(String, String), pair: (u32, u32)| refs.pairs(&all_ids, a, b).is_ok_and(|v| v.contains(&pair));
    let mut unsaved = Vec::new();
    let mut lines = Vec::new();
    for (j, ab) in ov.joints.iter().zip(&joint_ids) {
        // A link to one copy of a repeated submodel's line that reads back as another copy's (the
        // nearest one) can't be written.
        if !reads_back(ab, (j.a, j.b)) {
            unsaved.push((j.a, j.b));
            continue;
        }
        let (a, b) = ab.clone();
        let axis = |kind: &str, l: Option<kb_connect::Line3>| match l {
            Some(l) => format!("kind={kind} axis={}", axis_text(&l, (j.a, &a), (j.b, &b), refs.parts)),
            None => format!("kind={kind}"),
        };
        let kind = match j.kind {
            ForcedJoint::Rigid => "kind=rigid".to_string(),
            ForcedJoint::Turn(l) => axis("turn", l),
            ForcedJoint::Slide(l) => axis("slide", l),
            ForcedJoint::TurnSlide(l) => axis("turnslide", l),
            ForcedJoint::Slot(l) => axis("slot", l),
            ForcedJoint::None => "kind=none".to_string(),
        };
        lines.push(format!("JOINT a={a} b={b} {kind}"));
    }
    for (m, ab) in ov.meshes.iter().zip(&mesh_ids) {
        if !reads_back(ab, (m.a.0, m.b.0)) {
            unsaved.push((m.a.0, m.b.0));
            continue;
        }
        let (a, b) = ab;
        // A side with no feature (a wheel driving by friction) is the part alone.
        let side = |id: &str, f: u32| if f == kb_connect::NO_FEATURE { id.to_string() } else { format!("{id}:{f}") };
        lines.push(format!("MESH a={} b={} on={}", side(a, m.a.1), side(b, m.b.1), m.on));
    }
    for (r, (a, b)) in ov.ratios.iter().zip(&ratio_ids) {
        let (aa, ba) = (axis_text(&r.a_axis, (r.a, a), (r.b, b), refs.parts), axis_text(&r.b_axis, (r.b, b), (r.a, a), refs.parts));
        lines.push(format!("RATIO a={a} b={b} ratio={} a_axis={aa} b_axis={ba}", kb_ldraw::fmt_num(r.ratio)));
    }
    for g in &ground_ids {
        lines.push(format!("GROUND {g}"));
    }
    for g in &collide_ids {
        lines.push(format!("COLLIDE {g}"));
    }
    for g in &rest_ids {
        lines.push(format!("REST {g}"));
    }
    for (a, b) in &cam_ids {
        lines.push(format!("CAM a={a} b={b} off"));
    }
    for (a, b, off) in &contact_ids {
        lines.push(if *off { format!("CONTACT a={a} b={b} off") } else { format!("CONTACT a={a} b={b}") });
    }
    match ov.gravity {
        Some(g) if g.distance(glam::DVec3::Y) < 1e-9 => lines.push("GRAVITY on".to_string()),
        Some(g) => lines.push(format!("GRAVITY dir={},{},{}", kb_ldraw::fmt_num(g.x), kb_ldraw::fmt_num(g.y), kb_ldraw::fmt_num(g.z))),
        None => {}
    }
    // A cam switched off is its `off` line alone: one line for a pair, and off is what holds.
    for (&(pa, pb), (a, b)) in ov.cams.iter().zip(&cam_on_ids) {
        if !ov.cams_off.iter().any(|&x| x == (pa, pb) || x == (pb, pa)) {
            let track = if ov.track_cams.contains(&(pa, pb)) {
                " track"
            } else if ov.chain_cams.contains(&(pa, pb)) {
                " chain"
            } else {
                ""
            };
            // (A ramp paired with each copy of a cart is one line.)
            let line = format!("CAM a={a} b={b}{track}");
            if !lines.contains(&line) {
                lines.push(line);
            }
        }
    }
    for (on, word) in [(ov.contacts_live, "CONTACTS"), (ov.teeth, "TEETH"), (ov.interference, "INTERFERENCE")] {
        if on {
            lines.push(format!("{word} on"));
        }
    }
    if ov.floor {
        lines.push("FLOOR".to_string());
    }
    if !ov.path.is_empty() {
        let pts: Vec<String> = ov.path.iter().map(|[x, z]| format!("{},{}", kb_ldraw::fmt_num(*x), kb_ldraw::fmt_num(*z))).collect();
        lines.push(format!("PATH points={}{}", pts.join(";"), if ov.path_closed { " closed" } else { "" }));
    }
    for (l, (a, b)) in ov.limits.iter().zip(&limit_ids) {
        let kind = match l.slide {
            Some(true) => " kind=slide",
            Some(false) => " kind=angle",
            None => "",
        };
        lines.push(format!("LIMIT a={a} b={b} min={} max={}{kind}", kb_ldraw::fmt_num(l.min), kb_ldraw::fmt_num(l.max)));
    }
    for (a, b, ldu) in &play_ids {
        lines.push(format!("PLAY a={a} b={b} ldu={}", kb_ldraw::fmt_num(*ldu)));
    }
    for a in &clutch_ids {
        lines.push(format!("CLUTCH a={a} locked"));
    }
    for (a, on) in &weight_ids {
        lines.push(format!("WEIGHT part={a} {}", if *on { "always" } else { "never" }));
    }
    for a in &no_contact_ids {
        lines.push(format!("NOCONTACTS part={a}"));
    }
    // Overrides on the copies of a repeated submodel write one line (reading applies it to every
    // copy again). Two that differ on one line's pair: the later edit wins.
    let mut seen = std::collections::HashSet::new();
    lines.reverse();
    lines.retain(|l| seen.insert(line_key(l)));
    lines.reverse();
    let (_, read, _) = connections(refs);
    (keep_unknown(main_connection_lines(refs.scene), lines, &read.unread), new_ids, unsaved)
}

/// What one override line is about: its command and parts (either order), not what it sets.
fn line_key(line: &str) -> String {
    let words: Vec<&str> = line.split_whitespace().collect();
    match words.first().copied() {
        Some(cmd @ ("JOINT" | "MESH" | "RATIO" | "CAM" | "CONTACT" | "LIMIT" | "PLAY")) => {
            let get = |k: &str| words.iter().find_map(|w| w.strip_prefix(k)).unwrap_or("");
            let (a, b) = (get("a="), get("b="));
            format!("{cmd} {} {}", a.min(b), a.max(b))
        }
        _ => line.to_string(),
    }
}

/// The keys each connection override has (S13 §3). Any other key is a newer version's.
const KNOWN_KEYS: [(&str, &[&str]); 19] = [
    ("REST", &["part"]),
    ("FLOOR", &[]),
    ("PATH", &["points"]),
    ("JOINT", &["a", "b", "kind", "axis", "slide"]),
    ("MESH", &["a", "b", "on", "enable"]),
    ("RATIO", &["a", "b", "ratio", "a_axis", "b_axis"]),
    ("GROUND", &["part"]),
    ("COLLIDE", &["part"]),
    ("CAM", &["a", "b"]),
    ("CONTACT", &["a", "b"]),
    ("LIMIT", &["a", "b", "min", "max", "kind"]),
    ("GRAVITY", &["dir"]),
    ("CLUTCH", &["a"]),
    ("CONTACTS", &[]),
    ("TEETH", &[]),
    ("INTERFERENCE", &[]),
    ("WEIGHT", &["part"]),
    ("NOCONTACTS", &["part"]),
    ("PLAY", &["a", "b", "ldu"]),
];

/// The connection override lines of the main file (each the text after `0 !KINEBRICK `): the set
/// [`connection_lines`] replaces.
fn main_connection_lines(scene: &kb_mesh::Scene) -> Vec<String> {
    let Some(file) = scene.docs.first().and_then(|d| d.main()) else { return Vec::new() };
    file.lines
        .iter()
        .filter(|e| kb_mesh::edit::is_connection(&e.line))
        .filter_map(|e| match &e.line {
            Line::Meta(Meta::Kinebrick(t)) => Some(t.to_string()),
            _ => None,
        })
        .collect()
}

/// What a connection override is about: its command and its parts (`a` and `b` either way round,
/// or the grounded part).
fn identity(text: &str) -> Option<(String, Vec<String>)> {
    let words: Vec<&str> = text.split_whitespace().collect();
    let cmd = words.first()?.to_ascii_uppercase();
    let a = args(&words[1..]);
    let mut parts: Vec<String> = if cmd == "GROUND" || cmd == "COLLIDE" || cmd == "REST" {
        vec![a.get("part").cloned().or_else(|| words.get(1).filter(|w| !w.contains('=')).map(|w| (*w).to_string()))?]
    } else if cmd == "CLUTCH" {
        vec![a.get("a")?.clone()]
    } else if cmd == "WEIGHT" || cmd == "NOCONTACTS" {
        vec![a.get("part")?.clone()]
    } else {
        vec![a.get("a")?.clone(), a.get("b")?.clone()]
    };
    parts.sort();
    Some((cmd, parts))
}

/// `new` (a rewritten override set) keeping what the old set had that this build does not
/// understand, so a file from a newer version loses nothing when its overrides are edited here:
/// keys it does not know, on the line for the same parts, and the lines it could not read
/// (`unread`), unchanged at the end.
fn keep_unknown(old: Vec<String>, mut new: Vec<String>, unread: &[String]) -> Vec<String> {
    for line in &mut new {
        let Some(id) = identity(line) else { continue };
        let Some(before) = old.iter().find(|o| identity(o).as_ref() == Some(&id)) else { continue };
        let known = KNOWN_KEYS.iter().find(|(c, _)| *c == id.0).map_or(&[][..], |(_, k)| *k);
        let words: Vec<&str> = before.split_whitespace().skip(1).collect();
        for w in words {
            let Some((k, _)) = w.split_once('=') else { continue };
            let k = k.to_ascii_lowercase();
            if !known.contains(&k.as_str()) && !args(&line.split_whitespace().collect::<Vec<_>>()).contains_key(&k) {
                line.push(' ');
                line.push_str(w);
            }
        }
    }
    let kept: Vec<String> = old.into_iter().filter(|o| unread.contains(o) && !new.contains(o)).collect();
    new.extend(kept);
    new
}

#[cfg(test)]
mod tests {
    use super::{args, keep_unknown, line_key, placed_helpers};
    use glam::DAffine3;
    use kb_mesh::{Placement, Scene};
    use std::sync::Arc;

    #[test]
    fn a_helper_in_a_repeated_submodel_is_placed_once_per_copy() {
        let text = "0 FILE main.ldr\r\n0 !KINEBRICK BAND BEGIN id=b1\r\n0 !KINEBRICK BAND pulley=p1\r\n0 !KINEBRICK BAND END\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 w.ldr\r\n1 16 9 0 0 1 0 0 0 1 0 0 0 1 w.ldr\r\n0 NOFILE\r\n0 FILE w.ldr\r\n0 !KINEBRICK BAND BEGIN id=b2\r\n0 !KINEBRICK BAND pulley=p2\r\n0 !KINEBRICK GENERATED BEGIN\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK BAND END\r\n0 NOFILE\r\n";
        let doc = kb_ldraw::parse_document(text.as_bytes()).0;
        let place = |l| Placement { origin: (0, 0, l), file: (0, 1), parent: None, xform: DAffine3::IDENTITY };
        let scene = Scene { docs: vec![Arc::new(doc)], placements: vec![place(4), place(5)], ..Default::default() };
        let placed = placed_helpers(&scene, kb_editor::band::WORD);
        let at: Vec<(Option<u32>, &str)> = placed.iter().map(|h| (h.within, h.intent[0].as_str())).collect();
        assert_eq!(at, vec![(None, "pulley=p1"), (Some(0), "pulley=p2"), (Some(1), "pulley=p2")]);
        assert_eq!(placed[1].lines, vec![(0, 1, 4)]);
    }

    #[test]
    fn a_rewritten_set_keeps_what_a_newer_version_wrote() {
        let old = vec![
            "JOINT a=p1 b=p2 kind=turn axis=p1:c0 stiffness=3".to_string(),
            "MESH a=p5:0 b=p6:0 on=false backlash=0.2".to_string(),
            "GROUND p3 note=\"base\"".to_string(),
            "JOINT a=p7 b=p8 kind=wobble".to_string(),
            "RATIO a=p1 b=p9 ratio=2 a_axis=p1:c0 b_axis=p9:c0".to_string(),
        ];
        // The parts the other way round, the axis taken off (a known key stays off), the ratio
        // removed (gone for good), and the line this build could not read kept as it was.
        let new = vec!["JOINT a=p2 b=p1 kind=rigid".to_string(), "MESH a=p5:0 b=p6:0 on=false".to_string(), "GROUND p3".to_string()];
        let out = keep_unknown(old.clone(), new, &[old[3].clone()]);
        assert_eq!(
            out,
            [
                "JOINT a=p2 b=p1 kind=rigid stiffness=3",
                "MESH a=p5:0 b=p6:0 on=false backlash=0.2",
                "GROUND p3 note=\"base\"",
                "JOINT a=p7 b=p8 kind=wobble",
            ]
        );
    }

    #[test]
    fn a_model_has_gravity_only_when_it_says_so() {
        let down = |lines: &str| {
            let text = format!("0 FILE main.ldr\r\n{lines}1 16 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n");
            let doc = kb_ldraw::parse_document(text.as_bytes()).0;
            super::gravity(&Scene { docs: vec![Arc::new(doc)], ..Default::default() }).0
        };
        let g = kb_mech::dynamics::GRAVITY;
        assert_eq!(down(""), glam::DVec3::ZERO, "off in a new model");
        assert_eq!(down("0 !KINEBRICK GRAVITY on\r\n"), g);
        assert_eq!(down("0 !KINEBRICK GRAVITY off\r\n"), glam::DVec3::ZERO);
        assert!((down("0 !KINEBRICK GRAVITY dir=0,0,2\r\n") - glam::DVec3::Z * g.length()).length() < 1e-9);
    }

    #[test]
    fn parses_key_values() {
        let a = args(&["a=p4", "b=p9", "min=-45", "MAX=45", "kind=\"angle\""]);
        assert_eq!(a["a"], "p4");
        assert_eq!(a["min"], "-45");
        assert_eq!(a["max"], "45");
        assert_eq!(a["kind"], "angle");
    }

    #[test]
    fn lines_about_one_pair_share_a_key_whatever_they_set() {
        assert_eq!(line_key("JOINT a=p1 b=p2 kind=none"), line_key("JOINT a=p2 b=p1 kind=rigid axis=p1:c0"));
        assert_ne!(line_key("JOINT a=p1 b=p2 kind=none"), line_key("JOINT a=p1 b=p3 kind=none"));
        assert_eq!(line_key("MESH a=p5:0 b=p6:1 on=false"), line_key("MESH a=p6:1 b=p5:0 on=true"));
        assert_ne!(line_key("MESH a=p5:0 b=p6:1 on=false"), line_key("JOINT a=p5 b=p6 kind=none"));
        assert_eq!(line_key("RATIO a=p1 b=p2 ratio=2 a_axis=p1:c0 b_axis=p2:c0"), "RATIO p1 p2");
        assert_ne!(line_key("GROUND p1"), line_key("GROUND p2"));
    }
}

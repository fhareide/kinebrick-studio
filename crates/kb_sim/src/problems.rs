//! Finds what stops a model from running, as focusable problems: the parts to blame (shown red)
//! and the parts needed to understand it (shown normally, everything else fades).

use crate::conn_view::ConnView;
use glam::DVec3;
use kb_connect::JointKind;
use kb_mech::{BodyId, IslandState, Mechanism};
use kb_partdata::{ConnKind, Gender, SecKind};

/// The title of the problem for a linkage that cannot move (the focus banner offers "Drive anyway").
pub const LINKAGE_BINDS: &str = "Linkage binds";
/// Title of the warning for an axle whose stop sits inside a part.
pub const STOP_INSIDE: &str = "Stop inside a part";
/// Title of the note for a loop that runs open within its joints' play.
pub const STRAINED_LOOP: &str = "Loop strained";

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Severity {
    /// The model cannot run as built.
    Blocker,
    /// It runs, but something is off (parts passing through each other).
    Warning,
    /// Worth knowing (a swing gear that drives one way only).
    Info,
}

#[derive(Debug, Clone)]
pub struct Problem {
    pub severity: Severity,
    pub title: String,
    pub detail: String,
    /// Graph part indices to highlight red.
    pub culprits: Vec<u32>,
    /// Graph part indices shown normally around the culprits.
    pub context: Vec<u32>,
    /// Connection changes that would fix it, if the app knows them (plan joint-editor J4): one,
    /// or for a group of problems summed up in one row, one per problem.
    pub fixes: Vec<Fix>,
    /// Parts held against each other by a contact (graph parts): a stop that may be only a near
    /// miss in the build, so the app offers to let them pass through.
    pub touching: Vec<(u32, u32)>,
    /// Near misses connected for the simulation that this row stands for (indices into
    /// [`ConnView::auto_connected`]): **Apply** writes their moves to the file.
    pub snaps: Vec<usize>,
}

/// The near misses connected for the simulation ([`ConnView::auto_connected`]), as warnings: the
/// first few each on a row, the rest summed up in one.
fn auto_connected(conn: &ConnView) -> Vec<Problem> {
    const OWN_ROWS: usize = 4;
    let all = &conn.auto_connected;
    let parts =
        |insts: &mut dyn Iterator<Item = usize>| -> Vec<u32> { insts.filter_map(|i| conn.part_of.get(i).copied().flatten()).collect() };
    let row = |rows: Vec<usize>, title: String, detail: String| Problem {
        severity: Severity::Warning,
        title,
        detail,
        culprits: parts(&mut rows.iter().flat_map(|&k| all[k].insts())),
        context: parts(&mut rows.iter().flat_map(|&k| all[k].onto.iter().copied())),
        fixes: Vec::new(),
        touching: Vec::new(),
        snaps: rows,
    };
    // Axles whose stop sits inside a part come last in the list, each on its own row.
    let near = all.iter().take_while(|p| !p.stop).count();
    let stops = (near..all.len()).map(|k| {
        let p = &all[k];
        let detail = format!(
            "The stop at the end of the axle sits inside the part: a stop rests against the face of an axle hole, or flush in the recess of a beam's hole. {}. Apply moves the axle in the file; Leave apart keeps it where it is.",
            p.detail
        );
        row(vec![k], format!("{STOP_INSIDE}: {}", p.title), detail)
    });
    let stops: Vec<Problem> = stops.collect();
    let all = &all[..near];
    let own = if all.len() <= OWN_ROWS + 1 { all.len() } else { OWN_ROWS };
    let mut out: Vec<Problem> = (0..own)
        .map(|k| {
            let p = &all[k];
            let detail = format!(
                "{}. The parts are a little off in the file, so the simulation runs with them moved into place; the file and the view are unchanged. {}. Apply makes the move in the file; Leave apart keeps them unconnected.",
                p.misses.join("; "),
                p.detail
            );
            row(vec![k], format!("Connected for the simulation: {}", p.title), detail)
        })
        .collect();
    if own < all.len() {
        let rest: Vec<usize> = (own..all.len()).collect();
        let count: usize = rest.iter().map(|&k| all[k].count).sum();
        let title = format!("Connected for the simulation: {count} more small moves");
        let detail = format!(
            "{count} more bodies are a little off in the file (up to {:.1} LDU), and the simulation runs with them moved into place; the file and the view are unchanged. Apply makes the moves in the file; Leave apart keeps them unconnected.",
            rest.iter().map(|&k| all[k].size()).fold(0.0, f64::max)
        );
        out.push(row(rest, title, detail));
    }
    out.extend(stops);
    out
}

/// A suggested fix: a connection between parts `a` and `b`, as *Connect to…* would make it.
#[derive(Debug, Clone)]
pub struct Fix {
    /// What it does, for the button's hover ("rigid to the 3L beam: they touch").
    pub label: String,
    pub a: u32,
    pub b: u32,
    pub change: crate::connect_to::Proposal,
}

/// Chains and treads that can't run because a link is fixed: to the frame, to one of the loop's
/// wheels, or to another link (a locked hinge). Edited joints that do it (rigid overrides saved by
/// earlier suggested fixes that glued links to what they touched) get a fix removing them: a
/// rigid override from a link to another link, to a wheel, to a part made rigid with two links,
/// or to a part that is joined to something other than links (a frame beam, an axle).
/// Attachments (a telescope on one link) stay.
fn held_chains(mech: &Mechanism, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Vec<Problem> {
    let g = &conn.graph;
    let all_links: Vec<u32> = g.conveyors.iter().flat_map(|c| c.links.iter().copied()).collect();
    let all_wheels: Vec<u32> = g.conveyors.iter().flat_map(|c| c.wheels.iter().filter_map(|w| w.part)).collect();
    let is_link = |p: u32| all_links.contains(&p);
    // Links each part is made rigid with by edited joints: one part rigid with two links locks
    // the hinge between them.
    let rigid_links = |o: u32| {
        let mut ls: Vec<u32> = conn
            .overrides
            .joints
            .iter()
            .filter(|j| j.kind == kb_connect::ForcedJoint::Rigid && (j.a == o || j.b == o))
            .map(|j| if j.a == o { j.b } else { j.a })
            .filter(|&q| is_link(q))
            .collect();
        ls.sort_unstable();
        ls.dedup();
        ls.len()
    };
    let glue_partner = |o: u32| {
        is_link(o) || all_wheels.contains(&o) || rigid_links(o) >= 2 || g.joints_of(o).any(|j| !is_link(if j.a == o { j.b } else { j.a }))
    };
    let mut out = Vec::new();
    for c in g.conveyors.iter().filter(|c| c.closed) {
        let wheel_bodies: Vec<u32> = c.wheels.iter().filter_map(|w| w.part).map(|p| g.cluster_of[p as usize]).collect();
        let fixed: Vec<u32> = c
            .links
            .iter()
            .copied()
            .filter(|&l| {
                let b = g.cluster_of[l as usize];
                b == mech.ground || wheel_bodies.contains(&b)
            })
            .collect();
        let locked = c.problems.iter().any(|p| matches!(p, kb_connect::ConveyorProblem::LocksHinge { .. }));
        if fixed.is_empty() && !locked {
            continue;
        }
        let glued: Vec<(u32, u32)> = conn
            .overrides
            .joints
            .iter()
            .filter(|j| j.kind == kb_connect::ForcedJoint::Rigid)
            .filter_map(|j| {
                let (l, o) = if c.links.contains(&j.a) {
                    (j.a, j.b)
                } else if c.links.contains(&j.b) {
                    (j.b, j.a)
                } else {
                    return None;
                };
                glue_partner(o).then_some((l, o))
            })
            .collect();
        let mut culprits: Vec<u32> = fixed.clone();
        culprits.extend(glued.iter().flat_map(|&(l, o)| [l, o]));
        culprits.sort_unstable();
        culprits.dedup();
        let what = if fixed.is_empty() {
            "two of its links are rigid with each other (a hinge that can't bend)".to_string()
        } else {
            format!("{} of its links {} fixed to the frame or to a wheel", fixed.len(), if fixed.len() == 1 { "is" } else { "are" })
        };
        let detail = if glued.is_empty() {
            format!("The loop of {} can't run: {what}, so it holds everything it is coupled to.", name(c.links[0]))
        } else {
            let list: Vec<String> = glued.iter().take(4).map(|&(l, o)| format!("{} to {}", name(l), name(o))).collect();
            format!(
                "The loop of {} can't run: {what}, by {} edited joint{} saved in the model ({}{}), probably from suggested fixes of an earlier version that glued links to what they touched. Apply removes them.",
                name(c.links[0]),
                glued.len(),
                if glued.len() == 1 { "" } else { "s" },
                list.join("; "),
                if glued.len() > 4 { "; …" } else { "" }
            )
        };
        out.push(Problem {
            severity: Severity::Blocker,
            title: "Chain held still".into(),
            detail,
            culprits,
            context: c.links.clone(),
            fixes: glued
                .iter()
                .map(|&(l, o)| Fix {
                    label: format!("remove the edited joint: {} rigid to {}", name(l), name(o)),
                    a: l,
                    b: o,
                    change: crate::connect_to::Proposal::Remove,
                })
                .collect(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    out
}

/// Parts of every body in a gear-train island.
fn island_parts(mech: &Mechanism, island: usize) -> Vec<u32> {
    let isl = &mech.islands[island];
    isl.coords.iter().flat_map(|&k| mech.bodies[mech.coord_body[k] as usize].parts.iter().copied()).collect()
}

fn gear_parts(mech: &Mechanism, conn: &ConnView, couplings: &[usize]) -> Vec<u32> {
    let mut out = Vec::new();
    for &ci in couplings {
        let m = &conn.graph.meshes[mech.couplings[ci].mesh];
        for p in [m.a.0, m.b.0] {
            if !out.contains(&p) {
                out.push(p);
            }
        }
    }
    out
}

/// The parts behind a set of conflicting constraints, and a sentence describing them.
/// Why a binding island with gears on its moving links stops: the driven shaft's speed relative
/// to the rest passes through zero there (a 40-tooth gear driving a gear on a crank through an
/// idler on a swinging arm stands still twice a turn while the crank keeps going), so a steady
/// drive on it cannot carry the train past. Names the other shafts turning in the frame to drive
/// instead. `None` when no driver or no gear on a moving link is in the island.
fn geared_dead_point(mech: &Mechanism, conn: &ConnView, island: usize, name: &dyn Fn(u32) -> String) -> Option<String> {
    let isl = &mech.islands[island];
    let in_island = |b: BodyId| mech.bodies[b as usize].coord.is_some_and(|k| isl.coords.contains(&k));
    let driven: Vec<BodyId> = mech.drivers.iter().map(|d| d.body).filter(|&b| in_island(b)).collect();
    let on_links = isl.couplings.iter().any(|&ci| mech.couplings[ci].carrier.is_some_and(in_island));
    if driven.is_empty() || !on_links {
        return None;
    }
    // Each body's gear in this train (else its first part), by name.
    let gear_of = |b: BodyId| {
        isl.couplings
            .iter()
            .find_map(|&ci| {
                let (c, m) = (&mech.couplings[ci], &conn.graph.meshes[mech.couplings[ci].mesh]);
                if c.a == b {
                    Some(m.a.0)
                } else if c.b == b {
                    Some(m.b.0)
                } else {
                    None
                }
            })
            .unwrap_or(mech.bodies[b as usize].parts[0])
    };
    // Shafts turning in the frame that carry a gear of this train.
    let mut others: Vec<String> = Vec::new();
    for &ci in &isl.couplings {
        let c = &mech.couplings[ci];
        for b in [c.a, c.b] {
            let body = &mech.bodies[b as usize];
            let in_frame = body.parent == Some(mech.ground) && body.axis.is_some();
            if in_frame && !driven.contains(&b) && in_island(b) {
                let n = name(gear_of(b));
                if !others.contains(&n) {
                    others.push(n);
                }
            }
        }
    }
    let what = name(gear_of(driven[0]));
    let instead = match others.len() {
        0 => "Drive another shaft of this train instead.".to_string(),
        _ => format!("Try driving the shaft of {} instead.", others.join(" or ")),
    };
    Some(format!(
        "The drive reached a dead point. The gears here ride on moving links, so the speed of {what} relative to the rest varies as they swing, and at this position it passes through zero: {what} would have to stop or turn back while the linkage keeps going, and a steady drive on it cannot carry the linkage past. {instead}"
    ))
}

fn conflict_parts(mech: &Mechanism, conn: &ConnView, island: usize, name: &dyn Fn(u32) -> String) -> Option<(Vec<u32>, String)> {
    let origins = mech.conflicting_constraints(island);
    if origins.is_empty() {
        return None;
    }
    let mut parts = Vec::new();
    let mut what = Vec::new();
    for o in &origins {
        match *o {
            kb_mech::Origin::Coupling(ci) => {
                let m = &conn.graph.meshes[mech.couplings[ci].mesh];
                parts.extend([m.a.0, m.b.0]);
                what.push(format!("{} with {}", name(m.a.0), name(m.b.0)));
            }
            kb_mech::Origin::Closure(ci) => {
                let kb_mech::Closure { a, b, line, .. } = mech.closures[ci];
                // The parts of both bodies close to the joint (pins, the bar ends).
                let pose_a = mech.poses[a as usize];
                let joint = pose_a.transform_point3(line.point);
                let near_joint = |body: u32| {
                    mech.bodies[body as usize].parts.iter().copied().filter(move |&p| {
                        let x = (mech.poses[body as usize] * conn.parts[p as usize].xform).translation;
                        x.distance(joint) < 45.0
                    })
                };
                let before = parts.len();
                parts.extend(near_joint(a).chain(near_joint(b)));
                if parts.len() == before {
                    parts.extend(mech.bodies[a as usize].parts.iter().take(2));
                }
                what.push(format!(
                    "the joint between {} and {}",
                    name(mech.bodies[a as usize].parts[0]),
                    name(mech.bodies[b as usize].parts[0])
                ));
            }
            kb_mech::Origin::Rack(ri) => {
                let r = &conn.graph.racks[mech.racks[ri].mesh];
                parts.push(r.gear.0);
                parts.extend(r.racks.iter().map(|&(p, _)| p));
                what.push(format!("{} on {}", name(r.gear.0), name(r.racks[0].0)));
            }
            kb_mech::Origin::Driver(_) => what.push("the driving motor".into()),
            kb_mech::Origin::Swing(si) => {
                let s = &mech.swings[si];
                let planet = s.planet_gear.0;
                parts.push(planet);
                parts.extend(mech.bodies[s.arm as usize].parts.iter().copied());
                let engaged = match s.state {
                    kb_mech::SwingState::Engaged(d) => s.targets[usize::from(d > 0)].as_ref().map(|t| t.gear.0),
                    _ => None,
                };
                match engaged {
                    Some(t) => {
                        parts.push(t);
                        what.push(format!("the swing gear {} driving {}", name(planet), name(t)));
                    }
                    None => what.push(format!("the swing arm of {}", name(planet))),
                }
            }
            kb_mech::Origin::Sliding(si) => {
                let s = &mech.sliding[si];
                parts.extend([s.a.0, s.b.0]);
                what.push(format!("{} slid into mesh with {}", name(s.a.0), name(s.b.0)));
            }
            kb_mech::Origin::Shift(ri) => {
                let r = &mech.shifts[ri];
                parts.push(r.part);
                if let kb_mech::ShiftState::Engaged(k) = r.state
                    && let Some(side) = &r.sides[k]
                {
                    parts.push(side.part);
                    what.push(format!("{} locking {} to its axle", name(r.part), name(side.part)));
                }
            }
        }
    }
    parts.sort_unstable();
    parts.dedup();
    Some((parts, format!("These {} constraints cannot all hold: {}.", origins.len(), what.join("; "))))
}

/// Parts whose world position is within `r` of `p`.
fn near(conn: &ConnView, p: DVec3, r: f64) -> Vec<u32> {
    (0..conn.parts.len() as u32).filter(|&i| conn.parts[i as usize].xform.translation.distance(p) < r).collect()
}

/// For each island: whether a motor or an ideal driver turns it (a motor turns its output
/// against its housing, so whichever of the two carries the joint). A locked train elsewhere is
/// not a problem: nothing asks it to move. With no motor or driver at all, every train counts.
pub fn driven_islands(mech: &Mechanism) -> Vec<bool> {
    let sources: Vec<BodyId> = mech.motors.iter().flat_map(|m| [m.output, m.housing]).chain(mech.drivers.iter().map(|d| d.body)).collect();
    (0..mech.islands.len())
        .map(|ii| sources.is_empty() || sources.iter().any(|&b| mech.bodies[b as usize].coord.is_some_and(|k| mech.island_of[k] == ii)))
        .collect()
}

pub fn find(mech: &Mechanism, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Vec<Problem> {
    let mut out = Vec::new();

    // Motors that drive nothing.
    for um in &mech.unconnected_motors {
        let mut culprits = vec![um.part];
        let mut in_output = Vec::new();
        let mut first_in_output: Option<u32> = None;
        let mut nearest: Option<(f64, u32)> = None;
        for (qi, q) in conn.parts.iter().enumerate() {
            let qi = qi as u32;
            if qi == um.part {
                continue;
            }
            for c in &q.data.conns {
                let ConnKind::Cyl { gender, sections, .. } = &c.kind else { continue };
                let a = q.xform.transform_point3(c.origin);
                let d = (q.xform.matrix3 * c.axis).normalize();
                if d.dot(um.axis).abs() < 0.999 {
                    continue;
                }
                let off = (um.output - a).reject_from(d).length();
                let t = (um.output - a).dot(d);
                let len = c.length();
                if off < 3.0 && t > -8.0 && t < len + 8.0 {
                    if !culprits.contains(&qi) {
                        culprits.push(qi);
                        in_output.push(name(qi));
                        first_in_output.get_or_insert(qi);
                    }
                } else if *gender == Gender::Male
                    && sections.iter().any(|s| s.kind == SecKind::Axle)
                    && off < 45.0
                    && t > -40.0
                    && t < len + 40.0
                    && nearest.is_none_or(|(o, _)| off < o)
                {
                    nearest = Some((off, qi));
                }
            }
        }
        // A motor standing on its own is no fault: it runs, and its own output turns. One with
        // something in or near its output that it can't turn is meant to drive it.
        let alone = in_output.is_empty() && nearest.is_none();
        let what = if alone {
            "Nothing is in its output: it runs from the Play tab like any motor, and only its own output turns.".to_string()
        } else if in_output.is_empty() {
            "Nothing is in its output.".to_string()
        } else {
            format!("Its output holds {}, which can't turn an axle hole.", in_output.join(", "))
        };
        let hint = match nearest {
            Some((off, qi)) => {
                culprits.push(qi);
                format!(
                    " The nearest axle on a parallel axis is {} {:.1} studs away: move the motor or the axle so one goes into the output.",
                    name(qi),
                    off / 20.0
                )
            }
            None => String::new(),
        };
        out.push(Problem {
            severity: if alone { Severity::Info } else { Severity::Blocker },
            title: format!("Motor {} turns nothing", name(um.part)),
            detail: format!("{what}{hint}"),
            culprits,
            context: near(conn, um.output, 100.0),
            // A part in the output that doesn't fit it: let it turn in the motor about the output
            // axis (an axle merely nearby needs moving, which no connection change does). Not when
            // it is already part of the motor's own body through other parts: turning in the motor
            // would change nothing.
            fixes: first_in_output
                .filter(|&q| conn.graph.cluster_of[q as usize] != conn.graph.cluster_of[um.part as usize])
                .map(|q| Fix {
                    label: format!("Make {} turn in the motor's output", name(q)),
                    a: um.part,
                    b: q,
                    change: crate::connect_to::Proposal::Joint(kb_connect::ForcedJoint::Turn(Some(kb_connect::Line3 {
                        point: um.output,
                        dir: um.axis,
                    }))),
                })
                .into_iter()
                .collect(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }

    let driven = driven_islands(mech);
    for (ii, isl) in mech.islands.iter().enumerate() {
        if isl.couplings.is_empty() {
            continue;
        }
        let train = island_parts(mech, ii);
        match isl.state {
            IslandState::Locked if !driven[ii] => {}
            IslandState::Locked => {
                let (culprits, detail) = if let Some(cycle) = &isl.conflict {
                    (
                        gear_parts(mech, conn, cycle),
                        format!("{} gear meshes form a loop whose ratios disagree, so none of them can turn.", cycle.len()),
                    )
                } else {
                    // A gear held by a body that cannot move (usually locked to the frame).
                    let mut culprits = Vec::new();
                    let mut detail = String::from("The gear couplings leave no freedom to turn.");
                    for &ci in &isl.couplings {
                        let c = &mech.couplings[ci];
                        let m = &conn.graph.meshes[c.mesh];
                        for (part, body) in [(m.a.0, c.a), (m.b.0, c.b)] {
                            if mech.bodies[body as usize].coord.is_some() {
                                continue;
                            }
                            culprits.push(part);
                            // What locks it: its axle and the part holding the axle.
                            let mut why = Vec::new();
                            for j in conn.graph.joints_of(part).filter(|j| j.kind == JointKind::Rigid) {
                                let axle = if j.a == part { j.b } else { j.a };
                                culprits.push(axle);
                                for k in conn.graph.joints_of(axle).filter(|k| k.kind == JointKind::Rigid) {
                                    let holder = if k.a == axle { k.b } else { k.a };
                                    if holder != part && why.len() < 3 {
                                        culprits.push(holder);
                                        why.push(format!("{} is locked in {}", name(axle), name(holder)));
                                    }
                                }
                            }
                            detail = if why.is_empty() {
                                format!("{} can't turn, so the gears it meshes with can't either.", name(part))
                            } else {
                                format!(
                                    "{} is fixed to the frame ({}), so the gears it meshes with can't turn.",
                                    name(part),
                                    why.join("; ")
                                )
                            };
                        }
                    }
                    if culprits.is_empty() {
                        culprits = gear_parts(mech, conn, &isl.couplings);
                    }
                    (culprits, detail)
                };
                let mut context = train;
                context.extend(culprits.iter().copied());
                out.push(Problem {
                    severity: Severity::Blocker,
                    title: "Gear train can't turn".into(),
                    detail,
                    culprits,
                    context,
                    fixes: Vec::new(),
                    touching: Vec::new(),
                    snaps: Vec::new(),
                });
            }
            IslandState::Jammed => {
                let (culprits, why) =
                    conflict_parts(mech, conn, ii, name).unwrap_or_else(|| (gear_parts(mech, conn, &isl.couplings), String::new()));
                out.push(Problem {
                    severity: Severity::Blocker,
                    title: "Gear train jammed".into(),
                    detail: format!(
                        "The drivers ask for speeds the gear ratios can't give (two drivers fighting, or a driven gear that is held). {why}"
                    ),
                    culprits,
                    context: train,
                    fixes: Vec::new(),
                    touching: Vec::new(),
                    snaps: Vec::new(),
                });
            }
            IslandState::AtLimit => {
                let mut culprits = Vec::new();
                let mut why = Vec::new();
                for &li in &isl.at_limit {
                    let l = mech.limits[li];
                    let body = &mech.bodies[l.body as usize];
                    culprits.extend(body.parts.iter().copied());
                    let value = mech.limit_value(li);
                    let rotation = matches!(l.on, kb_mech::LimitOn::Coord(k) if body.coord == Some(k) && body.axis.is_some())
                        || matches!(l.on, kb_mech::LimitOn::Cone(..));
                    let at = if rotation { format!("{:+.0}°", value.to_degrees()) } else { format!("{value:+.1} LDU") };
                    let source = if value <= 0.5 * (l.lo + l.hi) { l.source.0 } else { l.source.1 };
                    let reason = match source {
                        kb_mech::LimitSource::Engagement => "further and it would come off the axle (or pin) it runs on".to_string(),
                        kb_mech::LimitSource::Blocked => {
                            "further: it meets the next part on its axle (an axle end, a bush or a beam)".to_string()
                        }
                        kb_mech::LimitSource::Data => "past the end of its stroke".to_string(),
                        kb_mech::LimitSource::Socket => "further over: its ball joint is at the rim of its socket".to_string(),
                        kb_mech::LimitSource::SlotEnd => "further: its pin is at the end of its slot".to_string(),
                        kb_mech::LimitSource::Override => "past the limit set in the model (!KINEBRICK LIMIT)".to_string(),
                        kb_mech::LimitSource::Clutch => "further into the clutch gear: it is fully engaged".to_string(),
                        kb_mech::LimitSource::Collision(Some(q)) => {
                            culprits.push(q);
                            format!("further: it would run into {}", name(q))
                        }
                        kb_mech::LimitSource::Collision(None) => "further: it would run into another part".to_string(),
                        kb_mech::LimitSource::String if matches!(l.on, kb_mech::LimitOn::Rope(_)) => {
                            "further: its string is taut and cannot stretch".to_string()
                        }
                        kb_mech::LimitSource::String if body.swing.is_some() => "higher: it is wound up to its pulley".to_string(),
                        kb_mech::LimitSource::String => "further: its string is fully unwound (its end is tied to it)".to_string(),
                        kb_mech::LimitSource::Teeth(q) => {
                            culprits.push(q);
                            format!("further: its gear is pressed into mesh with {}", name(q))
                        }
                    };
                    let what = body.parts.first().map(|&p| name(p)).unwrap_or_default();
                    why.push(format!(
                        "{what} cannot {} {reason} (at {at} from its position in the file).",
                        if rotation { "turn" } else { "slide" }
                    ));
                }
                // One line per pair of parts (a pair touches at a few points).
                let mut pairs: Vec<(u32, u32)> = isl.at_stop.iter().map(|&si| mech.stops[si].parts).collect();
                pairs.sort_unstable();
                pairs.dedup();
                for &(a, b) in &pairs {
                    culprits.extend([a, b]);
                    why.push(format!("{} is pushed against {} and cannot move on.", name(a), name(b)));
                }
                culprits.sort_unstable();
                culprits.dedup();
                out.push(Problem {
                    severity: Severity::Blocker,
                    title: "Stopped at a limit".into(),
                    detail: why.join(" "),
                    culprits,
                    context: train,
                    fixes: Vec::new(),
                    touching: pairs,
                    snaps: Vec::new(),
                });
            }
            // A train held rigid by its linkage from the start, that nothing drives: like a
            // locked train nothing drives, it is no problem.
            IslandState::Bound if isl.free_dof == 0 && !driven[ii] => {}
            IslandState::Bound => {
                // The joints that close this island's loops, and the bodies on those loops.
                let mut culprits: Vec<u32> = Vec::new();
                for &ci in &isl.closures {
                    let kb_mech::Closure { a, b, .. } = mech.closures[ci];
                    culprits.extend(mech.bodies[a as usize].parts.iter().copied());
                    culprits.extend(mech.bodies[b as usize].parts.iter().copied());
                }
                culprits.sort_unstable();
                culprits.dedup();
                let conflict = conflict_parts(mech, conn, ii, name);
                if let Some((parts, _)) = &conflict {
                    culprits = parts.clone();
                }
                let why = conflict.map(|(_, w)| format!(" {w}")).unwrap_or_default();
                let detail = if isl.free_dof == 0 {
                    format!(
                        "The {} linkage loop(s) here leave no freedom: the bars form a rigid shape, so nothing in this train can turn. Check for an extra pin or a bar of the wrong length.",
                        isl.closures.len()
                    )
                } else if let Some(text) = geared_dead_point(mech, conn, ii, name) {
                    text
                } else {
                    "The linkage reached a position it cannot pass (a dead point, or bars that bind). If a pin should slide in a slot here, set Pin in slot between the two bodies; otherwise check the bar lengths.".to_string()
                };
                let detail = format!("{detail}{why}");
                out.push(Problem {
                    severity: Severity::Blocker,
                    title: LINKAGE_BINDS.into(),
                    detail,
                    culprits,
                    context: train,
                    fixes: Vec::new(),
                    touching: Vec::new(),
                    snaps: Vec::new(),
                });
            }
            _ => {}
        }
    }

    // Swing gears: what each drives, and which way.
    for s in &mech.swings {
        let (sun, planet) = (name(s.sun_gear.0), name(s.planet_gear.0));
        let motor = mech.motors.iter().any(|m| m.output == s.sun);
        let way = |d: i8| {
            let plus = s.sun_sign(mech, d) > 0.0;
            match (motor, plus) {
                (true, true) => "the motor runs forwards".to_string(),
                (true, false) => "the motor runs backwards".to_string(),
                (false, _) => format!("{sun} turns {}", if plus { "+" } else { "−" }),
            }
        };
        let reverser = s.targets.iter().all(Option::is_some);
        for (i, t) in s.targets.iter().enumerate() {
            let Some(t) = t else { continue };
            let d: i8 = if i == 0 { -1 } else { 1 };
            let target = name(t.gear.0);
            let other = match &s.targets[1 - i] {
                Some(o) => format!("swings over to {} instead", name(o.gear.0)),
                None => "swings out and that gear stops (protection against a motor connected backwards)".to_string(),
            };
            let caution = if t.off_mesh.abs() > 1.0 {
                format!(" Caution: modelled {:.1} LDU off mesh; closed by the solver.", t.off_mesh.abs())
            } else {
                String::new()
            };
            let mut culprits = mech.bodies[s.arm as usize].parts.clone();
            for &p in &s.partners {
                culprits.extend(mech.bodies[p as usize].parts.iter().copied());
            }
            culprits.extend([s.planet_gear.0, t.gear.0]);
            let mut context: Vec<u32> =
                [s.sun, s.planet, t.body].iter().flat_map(|&b| mech.bodies[b as usize].parts.iter().copied()).collect();
            context.extend(culprits.iter().copied());
            out.push(Problem {
                severity: Severity::Info,
                title: format!("Swing gear{}: drives {target} when {}", if reverser { " (reverser)" } else { "" }, way(d)),
                detail: format!(
                    "{planet} sits on an arm that pivots on the shaft of the gear driving it, {sun}. When {}, the arm swings it into {target} on another shaft and drives that; the other way the arm {other}.{caution}",
                    way(d)
                ),
                culprits,
                context,
                fixes: Vec::new(),
                touching: Vec::new(),
                snaps: Vec::new(),
            });
        }
    }

    out.extend(held_chains(mech, conn, name));

    // Loops that stayed open within their joints' play (plan `sim-engine.md`, SE6): they run,
    // strained.
    for (ci, strain) in mech.strained() {
        let kb_mech::Closure { a, b, line, play, .. } = mech.closures[ci];
        let joint = mech.poses[a as usize].transform_point3(line.point);
        // The part of each body nearest the joint.
        let nearest = |body: u32| {
            mech.bodies[body as usize].parts.iter().copied().min_by(|&p, &q| {
                let d = |x: u32| (mech.poses[body as usize] * conn.parts[x as usize].xform).translation.distance(joint);
                d(p).total_cmp(&d(q))
            })
        };
        let (Some(pa), Some(pb)) = (nearest(a), nearest(b)) else { continue };
        out.push(Problem {
            severity: Severity::Info,
            title: STRAINED_LOOP.to_string(),
            detail: format!(
                "The joint between {} and {} closes a loop that does not quite fit: it has stayed up to {strain:.2} LDU open, within the {play:.2} LDU of play such a joint has, so the linkage runs. A real one would run here with a little strain. Past its play the linkage binds.",
                name(pa),
                name(pb)
            ),
            culprits: vec![pa, pb],
            context: mech.bodies[a as usize].parts.iter().chain(&mech.bodies[b as usize].parts).copied().collect(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }

    // Gears on axes that move relative to each other while running (S05 §4, *Non-fixed axes*).
    for (ci, c) in mech.couplings.iter().enumerate().filter(|&(ci, _)| mech.coupling_axes_move(ci)) {
        let m = &conn.graph.meshes[c.mesh];
        let context = mech.islands.iter().position(|i| i.couplings.contains(&ci)).map_or_else(Vec::new, |ii| island_parts(mech, ii));
        out.push(Problem {
            severity: Severity::Warning,
            title: "Gear mesh on moving axes: approximate".into(),
            detail: format!(
                "{} and {} turn on axes that move relative to each other (no part holds both still), so this mesh is solved approximately and its gears may slip.",
                name(m.a.0),
                name(m.b.0)
            ),
            culprits: gear_parts(mech, conn, &[ci]),
            context,
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // Gears that rolled off the end of their rack: they turn freely until they are back on it.
    for ri in mech.off_racks() {
        let r = &conn.graph.racks[mech.racks[ri].mesh];
        let context = mech.islands.iter().position(|i| i.racks.contains(&ri)).map_or_else(Vec::new, |ii| island_parts(mech, ii));
        out.push(Problem {
            severity: Severity::Warning,
            title: format!("Off the rack: {}", name(r.gear.0)),
            detail: format!(
                "{} has run past the end of the teeth of {}, so it turns freely here instead of rolling along the rack. A real one would jump or jam.",
                name(r.gear.0),
                name(r.racks[0].0)
            ),
            culprits: std::iter::once(r.gear.0).chain(r.racks.iter().map(|&(p, _)| p)).collect(),
            context,
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // A rack built a little too far from (or into) its gear: they never mesh, so the gear doesn't
    // drive it, with nothing in the model saying why.
    for r in kb_connect::rack_misses(&conn.parts, &conn.graph) {
        let (gear, rack) = (name(r.gear.0), name(r.racks[0].0));
        let (how, way) = if r.off > 0.0 { ("too far from", "towards") } else { ("too close to", "away from") };
        out.push(Problem {
            severity: Severity::Warning,
            title: format!("Rack just misses its gear: {gear}"),
            detail: format!(
                "The teeth of {rack} are {:.1} LDU {how} {gear} to mesh, so the gear and the rack don't drive each other. Move the rack {:.1} LDU {way} the gear's axle.",
                r.off.abs(),
                r.off.abs()
            ),
            culprits: std::iter::once(r.gear.0).chain(r.racks.iter().map(|&(p, _)| p)).collect(),
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // Parts a more specific fix is about (a motor's output) are left to it: a loose group's fix
    // making that part rigid to something would undo it.
    let claimed: Vec<u32> = out.iter().flat_map(|p| &p.fixes).flat_map(|f| [f.a, f.b]).collect();
    out.extend(loose_parts(mech, conn, &claimed, name));
    out.extend(own_frames(mech, conn, name));
    // Parts that swing down under their weight as soon as it plays (a beam built level on a
    // plain pin): worth knowing, so a model built posed is not a surprise.
    for (joint, heavy) in mech.falls_when_played() {
        let parts = |b: u32| mech.bodies[b as usize].parts.clone();
        let Some(&first) = parts(heavy).first() else { continue };
        let mut culprits = parts(heavy);
        if joint != heavy {
            culprits.extend(parts(joint));
        }
        out.push(Problem {
            severity: Severity::Info,
            title: "Falls when played".into(),
            detail: format!(
                "{} swings down under its weight as soon as the model plays: nothing holds it where it is built (its pin's friction is too weak). Build it hanging as it will rest, use a friction pin, or give it a stop.",
                name(first)
            ),
            culprits,
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // Resting groups (plan `sim-engine.md`, SE10): one that left what it rests on, and a mark
    // on a part that is joined to the frame.
    for g in mech.rest.groups.iter().filter(|g| g.stopped) {
        let parts: Vec<u32> = (0..mech.bodies.len() as u32)
            .filter(|&b| {
                let mut r = b;
                while let Some(p) = mech.bodies[r as usize].parent {
                    if r == g.root {
                        break;
                    }
                    r = p;
                }
                r == g.root
            })
            .flat_map(|b| mech.bodies[b as usize].parts.iter().copied())
            .collect();
        out.push(Problem {
            severity: Severity::Warning,
            title: format!("Left what it rests on: {}", name(g.part)),
            detail: "This group rests on the model (Selection, Rest on what is under it), and has moved far from where it is built or tipped over: nothing holds it there but its weight. It is stopped where it got to; Reset puts it back. Resting parts only roll and rub on what is under them: an axle or a rim keeps a group in place.".into(),
            culprits: parts,
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    if !mech.rest.held.is_empty() {
        out.push(Problem {
            severity: Severity::Info,
            title: format!("Set to rest, but joined to the frame: {}", name(mech.rest.held[0])),
            detail: "A part set to rest on what is under it (REST) is joined to the frame: it moves by its joints, and the setting does nothing. Only a loose group can rest.".into(),
            culprits: mech.rest.held.clone(),
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // A model asked to stand on a floor that can't (plan `sim-engine.md`, SE9): only wheels can.
    if conn.overrides.floor && mech.floor.is_none() {
        let skids = &mech.floor_skids;
        let detail = if skids.is_empty() {
            "The model is set to stand on a floor (Mechanism, On the floor), but the frame's assembly has no wheel standing upright: it stays on its stand, its frame fixed.".to_string()
        } else {
            format!(
                "The model is set to stand on a floor (Mechanism, On the floor), but {} {} it besides the wheels: {}{}. Only wheels can stand on the floor for now, so the model stays on its stand, its frame fixed. Lift or remove what drags.",
                skids.len(),
                if skids.len() == 1 { "part touches" } else { "parts touch" },
                skids.iter().take(4).map(|&p| name(p)).collect::<Vec<_>>().join(", "),
                if skids.len() > 4 { ", …" } else { "" }
            )
        };
        out.push(Problem {
            severity: Severity::Warning,
            title: "Stays on its stand".into(),
            detail,
            culprits: skids.clone(),
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // Rubber bands stretched past what they take (plan `mechanism-coverage.md` phase 5).
    for &si in &mech.overstretched {
        let sp = &mech.springs[si];
        let culprits: Vec<u32> = if sp.anchors.is_empty() {
            sp.points().flat_map(|(b, _)| mech.bodies[b as usize].parts.iter().copied()).collect()
        } else {
            sp.anchors.clone()
        };
        out.push(Problem {
            severity: Severity::Warning,
            title: "Band overstretched".into(),
            detail: format!(
                "A rubber band round {} stretched past what it takes: {:.0} LDU round its anchors, {:.0} at most. A real band would snap or pull its pegs off: use a longer band, or move its anchors closer.",
                culprits.iter().take(3).map(|&p| name(p)).collect::<Vec<_>>().join(", "),
                mech.spring_length(si),
                sp.limit,
            ),
            culprits,
            context: Vec::new(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // A loop closed by a near miss connected for the simulation closes a little off.
    if !conn.auto_connected.is_empty() {
        for p in out.iter_mut().filter(|p| p.title == LINKAGE_BINDS) {
            p.detail += " Some near misses are connected for the simulation (the warnings below): if one of them closes this linkage, it closes a little off and may be what binds it. Leave apart on that warning takes it out.";
        }
    }
    out.extend(auto_connected(conn));
    out.sort_by_key(|p| p.severity);
    out
}

/// Pneumatic parts held by their tubes (a tank, a valve), and valves' levers (by their box): not
/// loose, nor a frame of their own to point out.
fn held_by_tubes(conn: &ConnView) -> Vec<u32> {
    let air = &conn.air;
    let mut tubed: Vec<u32> = air
        .tubes
        .iter()
        .flat_map(|t| {
            t.ends.iter().filter_map(|&(p, at)| {
                p.or_else(|| air.parts.iter().find(|a| a.ports.iter().any(|q| q.1.distance(at) < 10.0)).map(|a| a.part))
            })
        })
        .collect();
    let levers: Vec<u32> = air.parts.iter().filter(|a| tubed.contains(&a.part)).filter_map(|a| a.lever).collect();
    tubed.extend(levers);
    tubed
}

/// Separate assemblies standing on frames of their own (a test rig, or a group the model fails
/// to attach): the frame is fixed and the parts joined to it move.
fn own_frames(mech: &Mechanism, conn: &ConnView, name: &dyn Fn(u32) -> String) -> Vec<Problem> {
    let tubed = held_by_tubes(conn);
    let root = |mut b: usize| {
        while let Some(p) = mech.bodies[b].parent {
            b = p as usize;
        }
        b as u32
    };
    mech.frames
        .iter()
        .filter_map(|&f| {
            let frame = mech.bodies[f as usize].parts.clone();
            let first = *frame.first()?;
            let rest: Vec<u32> =
                (0..mech.bodies.len()).filter(|&b| b != f as usize && root(b) == f).flat_map(|b| mech.bodies[b].parts.iter().copied()).collect();
            if frame.iter().chain(&rest).all(|p| tubed.contains(p)) {
                return None;
            }
            let more = frame.len() + rest.len() - 1;
            let what = if more == 0 { name(first) } else { format!("{} and {more} more part{}", name(first), if more == 1 { "" } else { "s" }) };
            Some(Problem {
                severity: Severity::Info,
                title: format!("On its own frame: {what}"),
                detail: format!(
                    "Not attached to the model's frame, so it stands on its own: {} holds still and the parts joined to it move. Attach it if it belongs to the model.",
                    name(first)
                ),
                culprits: frame,
                context: rest,
                fixes: Vec::new(),
                touching: Vec::new(),
                snaps: Vec::new(),
            })
        })
        .collect()
}

/// How much two parts' boxes overlap across a face for it to count as one they meet on (LDU),
/// and how deep into each other they may be there (a stud in its anti-stud is 4).
const FACE: f64 = 4.0;
const SEAT: f64 = 4.5;

/// Loose groups shown at most (the rest are counted in the last one).
const LOOSE_GROUPS: usize = 30;
/// A loose group this big is an assembly of its own, not a stray part.
const ASSEMBLY_PARTS: usize = 8;

/// Groups of parts attached to nothing that reaches the frame, each with the connection to a part
/// it touches as the fix: a shared axis first, then gears in mesh range, then plain contact,
/// preferring parts that do reach the frame.
fn loose_parts(mech: &Mechanism, conn: &ConnView, claimed: &[u32], name: &dyn Fn(u32) -> String) -> Vec<Problem> {
    use crate::connect_to::{Basis, propose};
    let tubed = held_by_tubes(conn);
    // (Track a vehicle on the floor keeps to lies where it is laid: it is meant to be loose.)
    let track = conn.graph.floor.as_ref().map_or(&[][..], |f| &f.track_parts[..]);
    let groups: Vec<Vec<u32>> = crate::report::floating_groups(mech)
        .into_iter()
        .filter(|g| !g.iter().all(|p| tubed.contains(p)) && !g.iter().all(|p| track.contains(p)))
        .collect();
    if groups.is_empty() {
        return Vec::new();
    }
    // World boxes of every part (where it has bounds).
    let boxes: Vec<Option<(DVec3, DVec3)>> = conn
        .parts
        .iter()
        .map(|p| {
            let (lo, hi) = p.bounds?;
            let corners = (0..8).map(|i| {
                p.xform.transform_point3(DVec3::new(
                    if i & 1 == 0 { lo.x } else { hi.x },
                    if i & 2 == 0 { lo.y } else { hi.y },
                    if i & 4 == 0 { lo.z } else { hi.z },
                ))
            });
            Some(corners.fold((DVec3::MAX, DVec3::MIN), |(a, b), x| (a.min(x), b.max(x))))
        })
        .collect();
    let touch = |a: u32, b: u32| match (boxes[a as usize], boxes[b as usize]) {
        (Some((a0, a1)), Some((b0, b1))) => (0..3).all(|k| a0[k] <= b1[k] + 1.0 && b0[k] <= a1[k] + 1.0),
        _ => false,
    };
    // A grid of the boxes (80 LDU cells), so each part is tested only against its neighbours.
    const CELL: f64 = 80.0;
    let cells = |(lo, hi): (DVec3, DVec3)| {
        let (a, b) = ((lo / CELL).floor().as_ivec3(), (hi / CELL).floor().as_ivec3());
        (a.x..=b.x).flat_map(move |x| (a.y..=b.y).flat_map(move |y| (a.z..=b.z).map(move |z| (x, y, z))))
    };
    let mut grid: std::collections::HashMap<(i32, i32, i32), Vec<u32>> = std::collections::HashMap::new();
    for (i, b) in boxes.iter().enumerate() {
        if let Some(b) = b {
            for c in cells(*b) {
                grid.entry(c).or_default().push(i as u32);
            }
        }
    }
    let mut loose = vec![false; conn.parts.len()];
    for g in &groups {
        for &p in g {
            loose[p as usize] = true;
        }
    }
    // Each group's best connection: (basis, partner loose too) lowest, over the group's parts and
    // the parts they touch outside the group.
    let best_fix = |g: &[u32]| -> Option<(Fix, u32, String)> {
        if g.iter().any(|p| claimed.contains(p)) {
            return None;
        }
        // (rank, part in the group, partner, change, why)
        type Candidate = ((Basis, bool), u32, u32, crate::connect_to::Proposal, String);
        let mut best: Option<Candidate> = None;
        for &p in g {
            let Some(b) = boxes[p as usize] else { continue };
            let mut near: Vec<u32> = cells(b).filter_map(|c| grid.get(&c)).flatten().copied().collect();
            near.sort_unstable();
            near.dedup();
            for q in near {
                if g.contains(&q) || !touch(p, q) {
                    continue;
                }
                let Some((change, basis, why)) = propose(conn, p, q) else { continue };
                let rank = (basis, loose[q as usize]);
                if basis != Basis::Apart && best.as_ref().is_none_or(|b| rank < b.0) {
                    best = Some((rank, p, q, change, why));
                }
            }
        }
        best.map(|(_, p, q, change, why)| (Fix { label: format!("Connect {} to {}: {why}", name(p), name(q)), a: p, b: q, change }, q, why))
    };
    // A group boxed in on every side but along one axis (a step of a stepper between its walls,
    // a drawer in its slot) slides that way on the fixed part beside it, rather than being
    // fixed to what it touches: (the fix, how it runs as words).
    // (the axis, a part of the group, the frame part it slides on beside it if any).
    type SlideAxis = (usize, u32, Option<(u32, u32)>);
    let slide_axis = |g: &[u32]| -> Option<SlideAxis> {
        if g.iter().any(|p| claimed.contains(p)) {
            return None;
        }
        // Which ways the group is stopped (axis, 0 toward −, 1 toward +), and the fixed part
        // beside it each way with the face they share (area).
        let mut blocked = [[false; 2]; 3];
        let mut frame_faces: Vec<(f64, u32, u32, usize)> = Vec::new(); // (area, group part, guide, axis)
        for &p in g {
            let Some((a0, a1)) = boxes[p as usize] else { continue };
            let mut near: Vec<u32> = cells((a0, a1)).filter_map(|c| grid.get(&c)).flatten().copied().collect();
            near.sort_unstable();
            near.dedup();
            for q in near {
                if g.contains(&q) || !touch(p, q) {
                    continue;
                }
                let Some((b0, b1)) = boxes[q as usize] else { continue };
                let overlap: [f64; 3] = std::array::from_fn(|k| a1[k].min(b1[k]) - a0[k].max(b0[k]));
                // They meet across the axis they overlap least on, face to face (not at an edge).
                let k = (0..3).min_by(|&x, &y| overlap[x].total_cmp(&overlap[y])).unwrap_or(0);
                let (i, j) = ((k + 1) % 3, (k + 2) % 3);
                if overlap[i] < FACE || overlap[j] < FACE || overlap[k] > SEAT {
                    continue;
                }
                let side = usize::from((b0[k] + b1[k]) > (a0[k] + a1[k]));
                blocked[k][side] = true;
                let area = overlap[i] * overlap[j];
                // The guide stands still: a part of the frame, not a cam it rests on.
                let still = conn.graph.cluster_of.get(q as usize).is_some_and(|&b| b == mech.ground);
                if still {
                    frame_faces.push((area, p, q, k));
                }
            }
        }
        // The one axis it is free along (one way at least) with the other two closed on three
        // sides or more, and a fixed part across one of those to slide on.
        let free: Vec<usize> = (0..3)
            .filter(|&k| {
                let closed = (0..3).filter(|&j| j != k).map(|j| blocked[j].iter().filter(|&&b| b).count()).sum::<usize>();
                (!blocked[k][0] || !blocked[k][1]) && closed >= 3
            })
            .collect();
        let [k] = free[..] else { return None };
        // The guide: the frame part it shares the biggest face with along the way it slides.
        let guide = frame_faces.iter().filter(|f| f.3 != k).max_by(|a, b| a.0.total_cmp(&b.0)).map(|f| (f.1, f.2));
        Some((k, guide.map_or(g[0], |(p, _)| p), guide))
    };
    let fix_for = |k: usize, p: u32, q: u32| -> Option<(Fix, &'static str)> {
        let (lo, hi) = boxes[p as usize]?;
        let dir = [DVec3::X, DVec3::Y, DVec3::Z][k];
        let line = kb_connect::Line3 { point: (lo + hi) * 0.5, dir };
        let way = ["left and right (X)", "up and down", "back and forth (Z)"][k];
        let label = format!("{} slides {way} on {}", name(p), name(q));
        Some((Fix { label, a: p, b: q, change: crate::connect_to::Proposal::SlideOn(line) }, way))
    };
    let centre = |g: &[u32]| -> DVec3 {
        let (s, n) =
            g.iter().filter_map(|&p| boxes[p as usize]).fold((DVec3::ZERO, 0.0), |(s, n), (lo, hi)| (s + (lo + hi) * 0.5, n + 1.0));
        if n > 0.0 { s / n } else { s }
    };
    let mut out = Vec::new();
    // Groups that slide in guides, alike or not: one row, one Apply for them all. A step boxed
    // in by the other steps only (the inner ones of a stepper) slides on the frame part the
    // nearest step sliding the same way slides on.
    let axes: Vec<(usize, SlideAxis)> =
        groups.iter().enumerate().take(LOOSE_GROUPS).filter_map(|(i, g)| slide_axis(g).map(|a| (i, a))).collect();
    let sliding: Vec<(usize, Fix, &str)> = axes
        .iter()
        .filter_map(|&(i, (k, p, guide))| {
            let q = match guide {
                Some((_, q)) => q,
                None => {
                    let c = centre(&groups[i]);
                    axes.iter()
                        .filter_map(|&(j, (kj, _, gj))| gj.filter(|_| kj == k && j != i).map(|(_, q)| (centre(&groups[j]).distance(c), q)))
                        .min_by(|a, b| a.0.total_cmp(&b.0))?
                        .1
                }
            };
            fix_for(k, p, q).map(|(f, w)| (i, f, w))
        })
        .collect();
    if !sliding.is_empty() {
        let n = sliding.len();
        let parts: Vec<u32> = sliding.iter().flat_map(|(i, ..)| groups[*i].iter().copied()).collect();
        let guides: Vec<u32> = sliding.iter().map(|(_, f, _)| f.b).collect();
        let first = &sliding[0];
        let title = if n == 1 { format!("Slides in a guide: {}", name(first.1.a)) } else { format!("{n} loose groups slide in guides") };
        out.push(Problem {
            severity: Severity::Warning,
            title,
            detail: format!(
                "{} not attached to the frame, but held on all sides but one, as {} between walls: {} slide{} along that way on {}. Apply makes {} slide and turns Gravity on, for {} weight to bring {} back (one Undo); then a part that turns and pushes {} is found as a cam. To fix {} in place instead, use Connect to….",
                if n == 1 { "It is" } else { "They are" },
                if n == 1 { "a step or a drawer" } else { "the steps of a stepper or drawers" },
                if n == 1 { "it" } else { "they" },
                if n == 1 { "s" } else { "" },
                if n == 1 { name(first.1.b) } else { "the fixed part beside each".to_string() },
                if n == 1 { "it" } else { "them all" },
                if n == 1 { "its" } else { "their" },
                if n == 1 { "it" } else { "them" },
                if n == 1 { "it" } else { "one" },
                if n == 1 { "it" } else { "them" },
            ),
            culprits: parts,
            context: guides,
            fixes: sliding.iter().map(|(_, f, _)| f.clone()).collect(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    let slides: Vec<usize> = sliding.iter().map(|(i, ..)| *i).collect();
    // Assemblies of their own, not stray parts: the frame is only the biggest of them, and the
    // rest stay where they are, so say so once (a model with no baseplate, modules not tied).
    let big: Vec<&Vec<u32>> =
        groups.iter().enumerate().filter(|(i, g)| g.len() >= ASSEMBLY_PARTS && !slides.contains(i)).map(|(_, g)| g).collect();
    if !big.is_empty() {
        let frame: Vec<u32> = mech.bodies.get(mech.ground as usize).map(|b| b.parts.clone()).unwrap_or_default();
        let held =
            frame.first().map_or_else(|| "the biggest".to_string(), |&p| format!("the one with {} ({} parts)", name(p), frame.len()));
        let others: Vec<String> = big.iter().take(4).map(|g| format!("{} ({} parts)", name(g[0]), g.len())).collect();
        out.push(Problem {
            severity: Severity::Warning,
            title: format!("{} separate assemblies", big.len() + 1),
            detail: format!(
                "The model is in pieces not joined to each other. The simulation holds {held} still as the frame; the others stay where they are and nothing moves them: {}{}. Join them (a baseplate, beams or pins between them), or Connect to… each to the frame.",
                others.join(", "),
                if big.len() > 4 { format!(" and {} more", big.len() - 4) } else { String::new() }
            ),
            culprits: big.iter().map(|g| g[0]).collect(),
            context: frame.first().copied().into_iter().collect(),
            fixes: Vec::new(),
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    for (_, g) in groups.iter().enumerate().take(LOOSE_GROUPS).filter(|(i, _)| !slides.contains(i)) {
        let n = g.len();
        let first = name(g[0]);
        let what = if n == 1 { first.clone() } else { format!("{first} and {} more part{}", n - 1, if n == 2 { "" } else { "s" }) };
        let (fixes, context, hint) = match best_fix(g) {
            Some((fix, q, why)) => (vec![fix], vec![q], format!(" It touches {}: Apply connects them ({why}).", name(q))),
            None => (Vec::new(), Vec::new(), " It touches nothing it could be connected to: use Connect to… on one of its parts.".into()),
        };
        out.push(Problem {
            severity: Severity::Warning,
            title: format!("Loose: {what}"),
            detail: format!("Attached to nothing that reaches the frame, so the simulation leaves it where it is.{hint} A group that only lies on rollers or wheels can be set to rest on them instead (Selection, Rest on what is under it)."),
            culprits: g.clone(),
            context,
            fixes,
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    // The rest in one row, carrying every group's fix.
    if groups.len() > LOOSE_GROUPS {
        let rest = &groups[LOOSE_GROUPS..];
        let parts: usize = rest.iter().map(Vec::len).sum();
        let fixes: Vec<Fix> = rest.iter().filter_map(|g| best_fix(g)).map(|(f, ..)| f).collect();
        out.push(Problem {
            severity: Severity::Info,
            title: format!("{} more loose groups ({parts} parts)", rest.len()),
            detail: format!(
                "{} of them touch a part they can be connected to: Apply connects those all. Each is connected the way Connect to… would.",
                fixes.len()
            ),
            culprits: rest.iter().flatten().copied().collect(),
            context: Vec::new(),
            fixes,
            touching: Vec::new(),
            snaps: Vec::new(),
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::loader::{build_connectivity, load_scene};
    use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource};
    use kb_mesh::MeshCache;
    use kb_partdata::PartDataStore;
    use std::path::Path;

    /// A step (`s1`) between four walls on a base, the walls fixed to the base by `JOINT` lines;
    /// `step` is the step's line, and every part is a unit box scaled to its size.
    fn stepper(step: &str) -> (crate::loader::LoadedScene, ConnView) {
        let dir = tempfile::tempdir().unwrap();
        let lib = dir.path().join("lib");
        std::fs::create_dir_all(lib.join("parts")).unwrap();
        std::fs::write(lib.join("parts/box.dat"), "0 Box\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 1 1 0 1 0\r\n").unwrap();
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(lib), kind: RootKind::Official }] };
        let lib = Library::open(cfg, None).unwrap();
        let store = PartDataStore::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"));
        let walls = ["w1", "w2", "w3", "w4"].map(|w| format!("0 !KINEBRICK JOINT a=base b={w} kind=rigid\r\n")).concat();
        let text = format!(
            "0 Stepper\r\n{walls}\
             0 !KINEBRICK ID base\r\n1 16 -100 0 -100 200 0 0 0 8 0 0 0 200 box.dat\r\n\
             0 !KINEBRICK ID w1\r\n1 16 -40 -48 20 80 0 0 0 48 0 0 0 40 box.dat\r\n\
             0 !KINEBRICK ID w2\r\n1 16 -40 -48 -60 80 0 0 0 48 0 0 0 40 box.dat\r\n\
             0 !KINEBRICK ID w3\r\n1 16 40 -48 -20 40 0 0 0 48 0 0 0 40 box.dat\r\n\
             0 !KINEBRICK ID w4\r\n1 16 -80 -48 -20 40 0 0 0 48 0 0 0 40 box.dat\r\n\
             0 !KINEBRICK ID s1\r\n{step}\r\n"
        );
        let path = dir.path().join("m.ldr");
        std::fs::write(&path, text).unwrap();
        let l = load_scene(&lib, &store, &path).unwrap();
        let conn = build_connectivity(&lib, &MeshCache::new(None), &store, &l.scene);
        (l, conn)
    }

    fn part(l: &crate::loader::LoadedScene, c: &ConnView, id: &str) -> u32 {
        let origin = *crate::overrides::ids(&l.scene).get(id).unwrap();
        let i = l.scene.instances.iter().position(|x| x.origin == origin).unwrap();
        c.part_of[i].unwrap()
    }

    #[test]
    fn a_step_between_walls_slides_up_and_down_on_the_frame() {
        let (l, c) = stepper("1 16 -40 -48 -20 80 0 0 0 24 0 0 0 40 box.dat");
        let mech = Mechanism::build(&c.graph, &c.parts, None);
        let s1 = part(&l, &c, "s1");
        let probs = find(&mech, &c, &|p| format!("#{p}"));
        let slide = probs.iter().find(|p| p.title.starts_with("Slides in a guide")).expect("the step slides");
        let [fix] = &slide.fixes[..] else { panic!("one fix: {:?}", slide.fixes.len()) };
        assert_eq!(fix.a, s1);
        assert_eq!(c.graph.cluster_of[fix.b as usize], mech.ground, "it slides on the frame");
        let crate::connect_to::Proposal::SlideOn(line) = fix.change else { panic!("a slide") };
        assert_eq!(line.dir, DVec3::Y);
        // Not also listed as attached to nothing.
        assert!(!probs.iter().any(|p| p.culprits.contains(&s1) && !std::ptr::eq(p, slide)));
        // Applied, it slides and gravity comes on.
        let ov = crate::connect_to::with_proposal(&c.overrides, fix.a, fix.b, fix.change);
        assert!(ov.gravity.is_some());
        assert!(ov.joints.iter().any(|j| matches!(j.kind, kb_connect::ForcedJoint::Slide(_))));
    }

    #[test]
    fn a_part_free_two_ways_does_not_slide() {
        // Only half as wide: the walls at the sides don't reach it, so it is free along X too.
        let (l, c) = stepper("1 16 -20 -48 -20 40 0 0 0 24 0 0 0 40 box.dat");
        let mech = Mechanism::build(&c.graph, &c.parts, None);
        let s1 = part(&l, &c, "s1");
        let probs = find(&mech, &c, &|p| format!("#{p}"));
        assert!(!probs.iter().any(|p| p.title.contains("slide")), "{:?}", probs.iter().map(|p| &p.title).collect::<Vec<_>>());
        assert!(probs.iter().any(|p| p.culprits.contains(&s1)), "still listed as loose");
    }
}

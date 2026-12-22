//! The mechanism panel in the Selection pane (plan `mechanism-panel.md`): everything the selected
//! part accepts, each in a fold of its own with a tick box in its header. Ticked: it is on.
//! Unticked: off, or not set. The header says what holds now, so a closed fold still reads, and
//! what the part does not accept is listed under the folds with the reason. One part selected:
//! [`one`] (a motor or a controller has its own folds first). Two: what is between them, [`pair`].
//! Under either, and alone with nothing selected, the whole model: its switches and its lists
//! (links, limits, what is simulated, checks), [`model`].

use crate::help::HelpExt;
use crate::kit::{self, Btn, Chip, Dot, Fold, Tick, Tone};
use crate::links::{self, Badge, Link, Target};
use crate::theme::{self, P};
use crate::view::ModelView;
use crate::{UiActions, dock, selection_ui};
use kb_connect::{ForcedJoint, MeshOverride, Overrides};
use kb_mech::Mechanism;
use kb_sim::conn_view::ConnView;
use kb_sim::connect_to::with_joint;
use kb_sim::limits_view::LimitRow;
use kb_sim::timeline::{self, Track};

/// The tag on a fold whose value was set by hand.
const YOURS: Option<&str> = Some("yours");

fn same<T: PartialEq + Copy>(x: (T, T), y: (T, T)) -> bool {
    x == y || x == (y.1, y.0)
}

/// The folds for the one part selected (scene instance `sel`).
pub fn one(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, sel: usize, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    // While the connections are worked out again, the Mechanics section under this says so.
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let Some(p) = c.part_of.get(sel).copied().flatten() else { return };
    let ov = &c.overrides;
    let body = c.graph.cluster_of[p as usize];
    let frame = body == mech.ground;
    let moves = !frame && mech.bodies.get(body as usize).is_some_and(|b| b.coord.is_some());
    // What this part does not accept, and why.
    let mut not: Vec<(&str, &str)> = Vec::new();

    kit::gap(ui);
    kit::section(ui, "Mechanism", None, |_| {}).on_hover_text("Everything this part accepts. Ticked: on. Unticked: off, or not set.");
    ui.spacing_mut().item_spacing.y = theme::space::S;

    motor(ui, m, mech, p, label, act);

    // Joints: what it turns or slides on, and the joints taken away by hand. Then what the rest
    // of its body turns or slides on: a gear's joint is on its axle.
    let all = links::all_links(c, Some(mech), p);
    let mut on_parts = vec![(p, all.clone())];
    if let Some(b) = mech.bodies.get(body as usize).filter(|_| !frame) {
        on_parts.extend(b.parts.iter().filter(|&&x| x != p).map(|&x| (x, links::all_links(c, Some(mech), x))));
    }
    let mut joints = 0;
    for (x, list) in &on_parts {
        let x = *x;
        for l in list {
            let Target::Joint(q) = l.target else { continue };
            let on = l.badge != Badge::Removed;
            // On another part of the body: only what holds the body, not what was taken away there.
            if x != p && (!on || c.graph.cluster_of[q as usize] == body) {
                continue;
            }
            joints += 1;
            joint_fold(ui, m, c, x, x != p, l, q, label, act);
        }
    }
    if joints == 0 {
        not.push(("Joint", "It turns or slides on nothing: it is fixed to the parts it sits on, or connected to none."));
    }

    // Limits: how far its body turns or slides.
    if moves {
        let rows = kb_sim::limits_view::rows(mech, c);
        let mut any = false;
        for r in rows.iter().filter(|r| r.body == body) {
            any = true;
            limit_fold(ui, r, ov, act);
        }
        if !any
            && let Some((child, parent, turn)) = crate::limits_ui::free_joint(m, mech)
            && let (Some(&b), Some(&a)) = (mech.bodies[child as usize].parts.first(), mech.bodies[parent as usize].parts.first())
        {
            let span = if turn { "a quarter turn each way" } else { "20 LDU each way" };
            let f = Fold::new(("limit-free", p), "Limit")
                .topic("selection-pane")
                .summary("Free")
                .tick(Tick::Off, "Tick: a limit to set from there")
                .show(ui, |ui| {
                    kit::hint(
                        ui,
                        None,
                        &format!(
                            "It {} freely. Tick the box for a limit of {span}, then set its ends here or drag them in the view.",
                            if turn { "turns" } else { "slides" }
                        ),
                    );
                });
            if f.ticked == Some(true) {
                act.connections_set = Some(crate::limits_ui::with_new_limit(ov, a, b, turn));
            }
        }
    } else {
        not.push(("Limit", if frame { "The frame stays still." } else { "It has no joint to turn or slide on." }));
    }

    // Gears: each mesh, on or turned off.
    let mut gears = 0;
    for l in &all {
        let Target::Mesh(a, b) = l.target else { continue };
        gears += 1;
        gear_fold(ui, c, p, l.axis, a, b, label, act);
    }
    if gears == 0 {
        not.push(("Gear", "It meshes with no gear."));
    }
    for l in &all {
        // What it is fixed to: a fold each, to untick. Many (a plate on a row of bricks): one fold, listed inside.
        if l.target == Target::Rigid && l.partners.len() <= FIXED_FOLDS {
            for &q in &l.partners {
                fixed_fold(ui, m, c, p, q, &l.partners, label, act);
            }
            continue;
        }
        other_fold(ui, m, c, p, l, label, act);
    }

    // Its body's drive, weight and frame are the body's: clicks taking bodies show them.
    physics(ui, m, mech, p, body, frame, false, &mut not, act);

    // Stops: the parts named to stop against this one's body.
    let mut stops = 0;
    for &(a, b) in &ov.contacts {
        let cl = &c.graph.cluster_of;
        let other = match (cl[a as usize] == body, cl[b as usize] == body) {
            (true, _) => b,
            (_, true) => a,
            _ => continue,
        };
        stops += 1;
        let f = Fold::new(("stop", a, b), "Stop")
            .topic("interference")
            .summary(&format!("Against {}", label(other)))
            .tick(Tick::On, "Untick: they pass through each other again")
            .tag(YOURS)
            .show(ui, |ui| {
                kit::hint(ui, None, "The two stop against each other where they meet, whatever Contacts is set to.");
            });
        mark(ui, &f, crate::joint_ui::Hover { axis: None, partner: c.inst_of[other as usize] as usize }, act);
        if f.ticked == Some(false) {
            let mut out = ov.clone();
            out.contacts.retain(|&x| !same(x, (a, b)));
            act.connections_set = Some(out);
        }
    }
    if stops == 0 {
        not.push(("Stop", "A stop is between two parts: select both (Shift+click) and tick Stop."));
    }

    not_for(ui, "Not for this part", &not);
    ui.spacing_mut().item_spacing.y = theme::space::S;
}

/// Under the folds: what the part or body does not accept, each with its reason on hover.
fn not_for(ui: &mut egui::Ui, title: &str, not: &[(&str, &str)]) {
    if !not.is_empty() {
        ui.add_space(theme::space::S);
        ui.label(egui::RichText::new(title).size(theme::size::SMALL).color(P.text_weak)).on_hover_text("Point at one for the reason");
        let chips: Vec<Chip> = not.iter().map(|&(what, why)| Chip { on: false, ..Chip::status(what, Tone::Plain).tip(why) }).collect();
        kit::chips(ui, "mech-panel-not", &chips);
    }
}

/// The folds for the one body selected (clicks taking bodies): its motors, what drives it, its
/// weight, which of its parts are in the contacts, and whether it is the frame.
pub fn body(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, body: u32, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let parts: Vec<u32> = (0..c.parts.len() as u32).filter(|&q| c.graph.cluster_of[q as usize] == body).collect();
    // The part the folds are set through: the one shown selected when it is in the body.
    let shown = m.selected.and_then(|i| c.part_of.get(i).copied().flatten()).filter(|q| parts.contains(q));
    let Some(p) = shown.or(parts.first().copied()) else { return };
    let frame = body == mech.ground;
    let moves = !frame && mech.bodies.get(body as usize).is_some_and(|b| b.coord.is_some());
    let mut not: Vec<(&str, &str)> = Vec::new();

    kit::gap(ui);
    kit::section(ui, "Mechanism", None, |_| {}).on_hover_text("Everything this body accepts. Ticked: on. Unticked: off, or not set.");
    ui.spacing_mut().item_spacing.y = theme::space::S;

    if !frame {
        make_it_move(ui, m, mech, body, &parts, label, act);
    }
    for &q in parts.iter().filter(|&&q| mech.motors.iter().any(|mo| mo.part == q)) {
        motor(ui, m, mech, q, label, act);
    }
    // A pump in the body runs as a motor through its own part.
    let driven = parts.iter().copied().find(|&q| timeline::pump_of(mech, q).is_some()).unwrap_or(p);
    drive(ui, m, mech, driven, body, moves, frame, &mut not, act);
    physics(ui, m, mech, p, body, frame, true, &mut not, act);
    body_contacts(ui, m, &parts, label, &mut not, act);
    frame_and_rest(ui, m, mech, p, body, &mut not, act);
    not_for(ui, "Not for this body", &not);
    ui.spacing_mut().item_spacing.y = theme::space::S;
}

/// The Motion card, first for a part or body that moves (or could slide): four rows that say how
/// it moves, each with the one button that fixes it. **Rides on** (its joint), **Travel** (how far,
/// each end named by what it runs into, and **Find range** to measure it), **Driven by** and
/// **Returns by** (what brings it back when its drive pushes one way only), then **Try it**.
/// Every other setting is under All settings.
pub fn motion_card(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, body: u32, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    use kb_sim::explain::Drive;
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    if body == mech.ground {
        return;
    }
    let Some(b) = mech.bodies.get(body as usize) else { return };
    let moves = b.coord.is_some();
    let turns = moves && b.axis.is_some();
    let cl = &c.graph.cluster_of;
    let mine = |p: u32| cl.get(p as usize) == Some(&body);
    // What it could slide on, where the checks see it held but for one way.
    let could = m.model.problems.iter().find_map(|p| {
        let f = p.fixes.iter().find(|f| matches!(f.change, kb_sim::connect_to::Proposal::SlideOn(_)) && mine(f.a))?;
        let kb_sim::connect_to::Proposal::SlideOn(line) = f.change else { return None };
        Some((f.clone(), line))
    });
    if !moves && could.is_none() {
        return;
    }
    // A part's name without its number: "3005 Brick 1 x 1" reads "Brick 1 x 1".
    let plain = |p: u32| {
        let s = label(p);
        let s = s.trim_end_matches("...").trim_end_matches('…').trim_end().to_string();
        match s.split_once(' ') {
            Some((num, rest)) if num.starts_with(|ch: char| ch.is_ascii_digit()) => rest.to_string(),
            _ => s,
        }
    };
    // Rides on: its joint to what it moves on.
    let parent = b.parent;
    let on: Vec<u32> = c
        .graph
        .joints
        .iter()
        .filter_map(|j| {
            let other = if mine(j.a) && !mine(j.b) {
                j.b
            } else if mine(j.b) && !mine(j.a) {
                j.a
            } else {
                return None;
            };
            (Some(cl[other as usize]) == parent && j.kind != kb_connect::JointKind::Rigid).then_some(other)
        })
        .fold(Vec::new(), |mut v: Vec<u32>, x| {
            if !v.iter().any(|&y| plain(y) == plain(x)) {
                v.push(x);
            }
            v
        });
    let on_text = match on.as_slice() {
        [] => String::new(),
        [x] => format!("on {}", plain(*x)),
        [x, rest @ ..] => format!("on {} and {} more", plain(*x), rest.len()),
    };

    // Travel: its limit, each end named by what it runs into when Find range measured it.
    let rows = kb_sim::limits_view::rows(mech, c);
    let limit = rows.iter().find(|r| r.body == body && !r.string);
    let found = m.model.ranges_found.iter().find(|f| mine(f.moving));
    let near = |a: f64, b: f64| a.is_finite() && b.is_finite() && (a - b).abs() < 0.2;
    let ends = limit.map(|r| {
        let lo_hit = found.filter(|f| near(f.lo, r.lo)).and_then(|f| f.lo_hit);
        let hi_hit = found.filter(|f| near(f.hi, r.hi)).and_then(|f| f.hi_hit);
        (r, lo_hit, hi_hit)
    });

    // Driven by, and what brings it back.
    let mut drives = kb_sim::explain::drives(&m.model.loaded.scene, c, mech, &m.model.timeline, body);
    // Stopped (in Build, or before Play), nothing is driven yet: what will drive it is the
    // motor or track its gears and links lead to.
    if moves
        && !drives.iter().any(|d| !matches!(d, Drive::Gravity | Drive::Spring))
        && let Some(k) = b.coord
    {
        let island = mech.island_of[k];
        let first = |x: u32| mech.bodies.get(x as usize).and_then(|y| y.parts.first().copied());
        let from = mech
            .motors
            .iter()
            .find(|mo| mech.bodies[mo.output as usize].coord.is_some_and(|c| mech.island_of[c] == island))
            .map(|mo| mo.part)
            .or_else(|| {
                (0..mech.bodies.len() as u32)
                    .find(|&x| {
                        mech.bodies[x as usize].coord.is_some_and(|c| mech.island_of[c] == island)
                            && m.model.timeline.track_of(mech, x).is_some()
                    })
                    .and_then(first)
            });
        if let Some(p) = from.filter(|_| !mech.motors.iter().any(|mo| mo.output == body)) {
            let geared = mech.couplings.iter().any(|cp| cp.a == body || cp.b == body);
            drives.push(Drive::Chain { from: p, gears: geared, via: None });
        }
    }
    let pushed: Vec<&Drive> = drives.iter().filter(|d| !matches!(d, Drive::Gravity | Drive::Spring)).collect();
    // Both ways by its drive: a motor, a track, gears or links, what carries it. A cam
    // pushes one way only: its weight or a spring has to bring it back.
    let both = pushed.iter().any(|d| !matches!(d, Drive::Cam { .. }));
    let gravity = c.overrides.gravity.is_some();
    let weightless = c.overrides.weights.iter().rev().find(|&&(q, _)| mine(q)).is_some_and(|&(_, on)| !on);
    let spring = drives.iter().any(|d| matches!(d, Drive::Spring));
    let weight = gravity && !weightless;

    // How many of the four hold, for the header.
    // An end this near where it is built (LDU, or degrees) means it can hardly move that way.
    let tight = 2.0;
    let travel_ok = ends.is_some_and(|(r, _, _)| r.lo <= -tight && r.hi >= tight);
    let set = [moves, travel_ok, !pushed.is_empty(), both || (!pushed.is_empty() && (weight || spring))].iter().filter(|&&x| x).count();
    kit::gap(ui);
    kit::section(ui, "Motion", Some(&format!("{set} of 4 set")), |_| {})
        .on_hover_text("How it moves, how far, what drives it and what brings it back")
        .help("motion");
    // The card as drawn in the design: rows run edge to edge (an amber band reaches both
    // sides), 6 px above the first and below the last.
    egui::Frame::new()
        .fill(P.card)
        .stroke(egui::Stroke::new(1.0, P.border_weak))
        .corner_radius(theme::radius::CARD)
        .inner_margin(egui::Margin::symmetric(0, 6))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;

            // 1. Rides on.
            if moves {
                let how = if turns {
                    "Turns".to_string()
                } else {
                    match b.slide {
                        Some(d) => format!("Slides {}", way(d)),
                        None => "Moves".to_string(),
                    }
                };
                check(ui, Check::Ok, &how, &on_text, |ui| {
                    if let Some(inst) = m.selected
                        && !turns
                        && ui.add(Btn::ghost("Change").small()).on_hover_text("Pick the parts it slides along, and which way").clicked()
                    {
                        act.links_set = Some(Some(links::slide_along(inst, Vec::new())));
                    }
                });
            } else if let Some((f, line)) = &could {
                check_open(
                    ui,
                    &format!("Could slide {}", way(line.dir)),
                    "",
                    "Held on every side but that way: nothing lets it move yet.",
                    |ui| {
                        if ui
                            .add_enabled(!m.model.conn_busy(), Btn::primary("Make it slide").small())
                            .on_hover_text("It slides that way, Gravity comes on, and what pushes it is looked for (one Undo)")
                            .clicked()
                        {
                            act.connections_set = Some(kb_sim::connect_to::with_proposal(&m.model.connections(), f.a, f.b, f.change));
                            act.connection_note = Some("Slides".to_string());
                        }
                    },
                );
                return;
            }

            // 2. Travel.
            let measuring = m.model.finding_range();
            let num = |v: f64| if v.is_finite() { format!("{v:+.1}").replace('-', "−") } else { "free".into() };
            let find = |ui: &mut egui::Ui, act: &mut UiActions, primary: bool, text: &str| {
                if measuring {
                    ui.add(egui::Spinner::new().size(12.0));
                    ui.label(egui::RichText::new("Measuring…").size(theme::size::LABEL).color(P.text_weak));
                    return;
                }
                let btn = if primary {
                    Btn::primary(text)
                } else if text == "Find range" {
                    Btn::ghost(text)
                } else {
                    Btn::secondary(text)
                };
                if ui
                    .add_enabled(!m.model.conn_busy(), btn.small())
                    .on_hover_text("Move it each way on its joint until it would run into the frame, and set that as its limit (one Undo)")
                    .clicked()
                {
                    act.find_range = Some(body);
                }
            };
            let edit = |ui: &mut egui::Ui, act: &mut UiActions, index: usize| {
                if ui.add(Btn::ghost("Edit ends").small()).on_hover_text("Its ends in the Limits tab, and as handles in the view").clicked()
                {
                    act.limit_pick = Some(Some(index));
                    crate::mechanics_ui::set_tab(ui.ctx(), crate::mechanics_ui::Tab::Limits);
                    act.show_pane = Some(dock::Pane::Mechanics);
                }
            };
            match ends {
                None => check_open(ui, "Travel: free", "", "Nothing limits it: it can run off what it slides on.", |ui| {
                    find(ui, act, true, "Find range")
                }),
                Some((r, lo_hit, hi_hit)) => {
                    // A part that turns and slides (an axle in round holes) may be limited along it.
                    let unit = if r.turn { "°" } else { " LDU" };
                    let main = format!("Travel `{} … {}`{unit}", num(r.lo), num(r.hi));
                    let tail = match (lo_hit, hi_hit) {
                        (Some(a), Some(b)) => format!("{} ↔ {}", plain(a), plain(b)),
                        (Some(a), None) => format!("{} one way", plain(a)),
                        (None, Some(b)) => format!("{} one way", plain(b)),
                        _ => String::new(),
                    };
                    if travel_ok {
                        check(ui, Check::Ok, &main, &tail, |ui| {
                            edit(ui, act, r.index);
                            find(ui, act, false, "Find range");
                        });
                    } else {
                        // Built at (or next to) one end: it can hardly move that way.
                        let (room, hit) = if -r.lo < r.hi { (-r.lo, lo_hit) } else { (r.hi, hi_hit) };
                        let room = room.max(0.0);
                        let what = hit.map_or("its limit".to_string(), plain);
                        let note = format!("Only {room:.1}{unit} before it meets {what}: it is built at one end.");
                        check_open(ui, &main, "", &note, |ui| {
                            find(ui, act, false, "Find range again");
                            edit(ui, act, r.index);
                        });
                    }
                }
            }

            // 3. Driven by.
            let drive_text = |d: &Drive| -> (String, String) {
                match d {
                    Drive::Motor { motor, .. } => (format!("Driven by {}", plain(*motor)), String::new()),
                    Drive::Timeline { on: true } => ("Driven by its track".into(), "on the Timeline".into()),
                    Drive::Timeline { on: false } => ("Driven by its track".into(), "on the Timeline, now off".into()),
                    Drive::Speed(v) => (format!("Driven at {:+.1} rpm", v * 60.0 / std::f64::consts::TAU), String::new()),
                    Drive::Chain { from, gears: true, .. } => (format!("Driven by {}", plain(*from)), "through gears".into()),
                    Drive::Chain { from, via: Some(v), .. } => (format!("Driven by {}", plain(*from)), format!("through {}", plain(*v))),
                    Drive::Chain { from, .. } => (format!("Driven by {}", plain(*from)), "through links".into()),
                    Drive::Carried { by } => (format!("Carried by {}", plain(*by)), String::new()),
                    Drive::Cam { cam } => (format!("Pushed by {}", plain(*cam)), "a cam".into()),
                    Drive::Vehicle => ("Rolls on its wheels".into(), String::new()),
                    Drive::Spring | Drive::Gravity => (String::new(), String::new()),
                }
            };
            let finding = m.model.finding_cams_all();
            match pushed.as_slice() {
                [] => check_open(ui, "Nothing drives it", "", "It only moves when a motor, gears, links or a cam move it.", |ui| {
                    if finding {
                        ui.add(egui::Spinner::new().size(12.0));
                    } else if ui
                        .add(Btn::secondary("Find what pushes it").small())
                        .on_hover_text("Look for a part that turns and pushes it as a cam")
                        .clicked()
                    {
                        act.find_cams = true;
                    }
                }),
                [d, rest @ ..] => {
                    let (main, mut tail) = drive_text(d);
                    if !rest.is_empty() {
                        tail = format!("{tail} and {} more", rest.len()).trim().to_string();
                    }
                    check(ui, Check::Ok, &main, &tail, |_| {});
                }
            }

            // 4. Returns by.
            if pushed.is_empty() {
                check(ui, Check::Off, "Comes back", "once something drives it", |_| {});
            } else if both {
                check(ui, Check::Ok, "Comes back by its drive", "", |_| {});
            } else if weight || spring {
                let by = match (weight, spring) {
                    (true, true) => "Comes back by its weight and a spring",
                    (true, false) => "Comes back by its weight",
                    _ => "Comes back by a spring",
                };
                check(ui, Check::Ok, by, "", |_| {});
            } else {
                let note = if !gravity {
                    "The cam pushes it one way only: nothing brings it back."
                } else {
                    "The cam pushes it one way only, and its weight is set to none."
                };
                check_open(ui, "Nothing brings it back", "", note, |ui| {
                    if !gravity && ui.add(Btn::secondary("Turn Gravity on").small()).on_hover_text("It comes back by its weight").clicked()
                    {
                        let mut ov = m.model.connections();
                        ov.set_gravity(true);
                        act.connections_set = Some(ov);
                        act.connection_note = Some("Gravity on".to_string());
                    }
                });
            }

            egui::Frame::new().inner_margin(egui::Margin { left: 14, right: 14, top: 8, bottom: 4 }).show(ui, |ui| {
                if ui
                    .add_enabled(!m.model.playing, Btn::primary("Try it").small())
                    .on_hover_text("Play the model and watch it move (Esc stops)")
                    .clicked()
                {
                    act.toggle_play = true;
                }
            });
        });
}

/// A Motion card row's state: it holds, it needs one fix, or it waits on another row.
#[derive(Clone, Copy, PartialEq)]
enum Check {
    Ok,
    Warn,
    Off,
}

/// The ✓, ! or – in a circle at the start of a Motion card row: 16 px, its middle on the first
/// line of words.
fn check_icon(ui: &mut egui::Ui, state: Check) {
    let (rect, _) = ui.allocate_exact_size(egui::vec2(16.0, 16.0), egui::Sense::hover());
    let c = rect.center() + egui::vec2(0.0, 1.0);
    let p = ui.painter();
    let (fill, line, mark) = match state {
        Check::Ok => (P.ok_bg, P.ok_line, P.ok),
        Check::Warn => (P.warn_bg, P.warn, P.warn),
        Check::Off => (P.card, P.border, P.text_faint),
    };
    p.circle(c, 7.0, fill, egui::Stroke::new(1.0, line));
    let s = egui::Stroke::new(1.6, mark);
    match state {
        Check::Ok => {
            p.line(vec![c + egui::vec2(-3.0, 0.2), c + egui::vec2(-1.0, 2.2), c + egui::vec2(3.0, -2.2)], s);
        }
        Check::Warn => {
            p.line_segment([c + egui::vec2(0.0, -3.5), c + egui::vec2(0.0, 1.0)], s);
            p.circle_filled(c + egui::vec2(0.0, 3.5), 0.9, mark);
        }
        Check::Off => {
            p.line_segment([c + egui::vec2(-3.0, 0.0), c + egui::vec2(3.0, 0.0)], s);
        }
    }
}

/// The words of a Motion card row: what holds (a part in `backticks` set in mono, as numbers
/// are), then the detail in the faint colour after it, wrapping.
fn check_words(ui: &mut egui::Ui, state: Check, main: &str, tail: &str) {
    let mut job = egui::text::LayoutJob::default();
    let style = ui.style().clone();
    let color = if state == Check::Off { P.text_weak } else { P.text };
    for (i, part) in main.split('`').enumerate() {
        let mut t = egui::RichText::new(part).size(theme::size::BODY).color(color);
        if i % 2 == 1 {
            t = t.family(egui::FontFamily::Monospace).size(theme::size::MONO);
        }
        t.append_to(&mut job, &style, egui::FontSelection::Default, egui::Align::Center);
    }
    if !tail.is_empty() {
        egui::RichText::new(format!(" {tail}")).size(theme::size::BODY).color(P.text_faint).append_to(
            &mut job,
            &style,
            egui::FontSelection::Default,
            egui::Align::Center,
        );
    }
    ui.add(egui::Label::new(job).wrap());
}

/// A Motion card row that holds (or waits): 8 px above and below, 14 at the sides, the icon and
/// its words 10 px apart. Its buttons show while the pointer is on the row.
fn check(ui: &mut egui::Ui, state: Check, main: &str, tail: &str, right: impl FnOnce(&mut egui::Ui)) {
    let id = ui.scope_id().with(("motion-row", main));
    let hot = ui.data(|d| d.get_temp::<bool>(id)).unwrap_or(false);
    let r = egui::Frame::new().inner_margin(egui::Margin::symmetric(14, 8)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Min), |ui| {
            ui.spacing_mut().item_spacing.x = theme::space::M;
            if hot {
                right(ui);
            }
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Min), |ui| {
                ui.spacing_mut().item_spacing.x = 10.0;
                check_icon(ui, state);
                check_words(ui, state, main, tail);
            });
        });
    });
    let now = ui.rect_contains_pointer(r.response.rect);
    if now != hot {
        ui.data_mut(|d| d.insert_temp(id, now));
        ui.ctx().request_repaint();
    }
}

/// A Motion card row that needs a fix: an amber band across the card, lined above and below,
/// with what is wrong, why (12 px, dimmed) and the buttons that fix it, 6 px apart.
fn check_open(ui: &mut egui::Ui, main: &str, tail: &str, note: &str, buttons: impl FnOnce(&mut egui::Ui)) {
    let r = egui::Frame::new().fill(P.warn_bg).inner_margin(egui::Margin::symmetric(14, 8)).show(ui, |ui| {
        ui.set_width(ui.available_width());
        ui.horizontal_top(|ui| {
            ui.spacing_mut().item_spacing.x = 10.0;
            check_icon(ui, Check::Warn);
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.y = 6.0;
                check_words(ui, Check::Warn, main, tail);
                ui.add(egui::Label::new(egui::RichText::new(note).size(theme::size::LABEL).color(P.text_weak)).wrap());
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 6.0;
                    buttons(ui);
                });
            });
        });
    });
    let rect = r.response.rect;
    let line = egui::Stroke::new(1.0, P.warn_line);
    ui.painter().hline(rect.x_range(), rect.top() + 0.5, line);
    ui.painter().hline(rect.x_range(), rect.bottom() - 0.5, line);
}

/// Whether All settings shows (the folds under the Motion card), kept for the session.
pub fn all_settings(ui: &mut egui::Ui, has_card: bool) -> bool {
    if !has_card {
        return true;
    }
    let id = egui::Id::unique("mech-panel-all-settings");
    let mut open = ui.data(|d| d.get_temp::<bool>(id)).unwrap_or(false);
    kit::gap(ui);
    let text = if open { "Hide all settings" } else { "All settings…" };
    if ui
        .add(Btn::ghost(text).small())
        .on_hover_text("Every joint, limit, gear and setting of this part and its body, one fold each")
        .clicked()
    {
        open = !open;
        ui.data_mut(|d| d.insert_temp(id, open));
    }
    open
}

/// Whether body `body` gets the Motion card: it moves, or the checks see it could slide.
pub fn has_motion_card(m: &ModelView, mech: &Mechanism, body: u32) -> bool {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return false };
    if body == mech.ground {
        return false;
    }
    let moves = mech.bodies.get(body as usize).is_some_and(|b| b.coord.is_some());
    moves
        || m.model.problems.iter().any(|p| {
            p.fixes.iter().any(|f| {
                matches!(f.change, kb_sim::connect_to::Proposal::SlideOn(_)) && c.graph.cluster_of.get(f.a as usize) == Some(&body)
            })
        })
}

/// The way a slide runs, as words: up and down, left and right (X), back and forth (Z).
fn way(dir: glam::DVec3) -> &'static str {
    let a = dir.abs();
    if a.y >= a.x && a.y >= a.z {
        "up and down"
    } else if a.x >= a.z {
        "left and right (X)"
    } else {
        "back and forth (Z)"
    }
}

/// Make it move, first for a body that isn't the frame: how it moves (a slide the checks see it
/// held for, as a step between walls, made with one click, for the bodies like it too), what moves
/// it (the cams that push it, found on a click; its weight), and Try it.
fn make_it_move(
    ui: &mut egui::Ui,
    m: &ModelView,
    mech: &Mechanism,
    body: u32,
    parts: &[u32],
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    use kb_sim::connect_to::{Proposal, with_proposal};
    let Some(c) = &m.model.conn else { return };
    // The slide the checks suggest for it, and the others in the same row (bodies like it).
    let slide = m.model.problems.iter().find_map(|p| {
        let f = p.fixes.iter().find(|f| matches!(f.change, Proposal::SlideOn(_)) && parts.contains(&f.a))?;
        let Proposal::SlideOn(line) = f.change else { return None };
        Some((f, &p.fixes, line))
    });
    let b = &mech.bodies[body as usize];
    let moves = b.coord.is_some();
    let turns = moves && b.axis.is_some();
    // Its slide set by hand, and which way it runs.
    let slid = c.overrides.joints.iter().find_map(|j| match j.kind {
        ForcedJoint::Slide(line) if parts.contains(&j.a) || parts.contains(&j.b) => Some(line.map(|l| l.dir)),
        _ => None,
    });
    let mut pushers: Vec<u32> = c.overrides.cams.iter().filter(|(_, f)| parts.contains(f)).map(|&(a, _)| a).collect();
    pushers.sort_unstable();
    pushers.dedup();
    let gravity = c.overrides.gravity.is_some();
    let summary = match (&slide, slid, moves) {
        (Some((.., line)), ..) => format!("Could slide {}", way(line.dir)),
        (None, Some(Some(d)), true) => format!("Slides {}", way(d)),
        (None, Some(None), true) => "Slides".to_string(),
        (None, _, true) if turns => "Turns".to_string(),
        (None, _, true) => "Moves".to_string(),
        _ => "Stays where it is".to_string(),
    };
    let finding = m.model.finding_cams_all();
    Fold::new(("make-it-move", body), "Make it move").topic("make-it-move").summary(&summary).open().show(ui, |ui| {
        let head = |ui: &mut egui::Ui, t: &str| {
            ui.label(egui::RichText::new(t).size(theme::size::SMALL).color(P.text_weak));
        };
        head(ui, "How it moves");
        match &slide {
            Some((f, all, line)) => {
                kit::hint(ui, None, &format!("Held on every side but {}: it can slide that way on {}.", way(line.dir), label(f.b)));
                let alike = all.len();
                ui.horizontal_wrapped(|ui| {
                    let mut chosen: Option<Vec<&kb_sim::problems::Fix>> = None;
                    if ui
                        .add_enabled(!m.model.conn_busy(), Btn::primary("Make it slide").small())
                        .on_hover_text("It slides that way, Gravity comes on, and what pushes it is looked for (one Undo)")
                        .clicked()
                    {
                        chosen = Some(vec![*f]);
                    }
                    if alike > 1
                        && ui
                            .add_enabled(!m.model.conn_busy(), Btn::secondary(&format!("All {alike} like it")).small())
                            .on_hover_text(format!("The {alike} loose groups held the same way all slide (one Undo)"))
                            .clicked()
                    {
                        chosen = Some(all.iter().collect());
                    }
                    if let Some(fixes) = chosen {
                        let n = fixes.len();
                        act.connections_set =
                            Some(fixes.iter().fold(m.model.connections(), |ov, f| with_proposal(&ov, f.a, f.b, f.change)));
                        act.connection_note = Some(if n == 1 { "Slides".to_string() } else { format!("{n} slide") });
                    }
                });
            }
            None if moves => {
                let how = match slid {
                    _ if turns => "It turns on its joint.".to_string(),
                    Some(Some(d)) => format!("It slides {} on its joint.", way(d)),
                    Some(None) => "It slides on its joint.".to_string(),
                    None => "It moves on its joint.".to_string(),
                };
                kit::hint(ui, None, &how);
            }
            None => {
                kit::hint(ui, None, "Nothing lets it move: it is fixed to the frame, or loose. Pick the parts it slides along.");
            }
        }
        if let Some(inst) = m.selected
            && ui.add(Btn::secondary("Slides along…").small()).on_hover_text("Pick the parts it slides along, and which way").clicked()
        {
            act.links_set = Some(Some(links::slide_along(inst, Vec::new())));
        }
        if moves || slide.is_some() {
            kit::gap(ui);
            head(ui, "What moves it");
            if !moves {
                kit::hint(ui, None, "Make it slide first: then what pushes it is looked for.");
            }
            for &q in &pushers {
                kit::hint(ui, None, &format!("Pushed by {} (a cam)", label(q)));
            }
            if finding {
                kit::hint(ui, None, "Looking for what pushes it…");
            } else if pushers.is_empty() {
                if moves {
                    kit::hint(ui, None, "Nothing pushes it yet.");
                }
                if moves
                    && ui
                        .add(Btn::secondary("Find what pushes it").small())
                        .on_hover_text("Look for a part that turns and pushes it as a cam, and save what is found")
                        .clicked()
                {
                    act.find_cams = true;
                }
            }
            // (Make it slide turns gravity on with the slide.)
            if moves && !turns && !gravity {
                kit::hint(ui, None, "Gravity is off: pushed up, it stays up.");
                if ui.add(Btn::secondary("Turn Gravity on").small()).on_hover_text("It comes back down by its weight").clicked() {
                    let mut ov = m.model.connections();
                    ov.set_gravity(true);
                    act.connections_set = Some(ov);
                    act.connection_note = Some("Gravity on".to_string());
                }
            }
            kit::gap(ui);
            if ui
                .add_enabled(moves && !m.model.playing, Btn::primary("Try it").small())
                .on_hover_text("Play the model and watch it move (Esc stops)")
                .clicked()
            {
                act.toggle_play = true;
            }
        }
    });
}

/// A body's Contacts: how many of its parts stop against what they run into, a tick for them
/// all, and inside a tick for each part.
fn body_contacts(
    ui: &mut egui::Ui,
    m: &ModelView,
    parts: &[u32],
    label: &dyn Fn(u32) -> String,
    not: &mut Vec<(&str, &str)>,
    act: &mut UiActions,
) {
    let Some(c) = &m.model.conn else { return };
    let ov = &c.overrides;
    if !ov.contacts_live {
        not.push(("Contacts", "Contacts are off: tick Contacts under The model."));
        return;
    }
    let n = parts.len();
    let on = parts.iter().filter(|q| !ov.no_contacts.contains(q)).count();
    let summary = match on {
        0 => "No part: it passes through".to_string(),
        k if k == n && n == 1 => "Stops against what it runs into".to_string(),
        k if k == n => format!("All {n} parts"),
        k => format!("{k} of {n} parts"),
    };
    let mut set: Option<(Vec<u32>, bool)> = None;
    let f = Fold::new(("body-contacts", parts.first().copied().unwrap_or(0)), "Contacts")
        .topic("gravity")
        .summary(&summary)
        .tick(
            if on == n { Tick::On } else { Tick::Off },
            if on == n {
                "Untick: no part of it stops against anything but its stops"
            } else {
                "Tick: every part of it stops against what it runs into"
            },
        )
        .tag((on < n).then_some("yours"))
        .show(ui, |ui| {
            kit::hint(
                ui,
                None,
                "Each part of the body is in the contacts or left out of them. The tick above sets them all; the ticks here set one part.",
            );
            egui::ScrollArea::vertical().id_salt("body-contacts-parts").max_height(220.0).show(ui, |ui| {
                for &q in parts {
                    let mut v = !ov.no_contacts.contains(&q);
                    if ui.checkbox(&mut v, label(q)).changed() {
                        set = Some((vec![q], v));
                    }
                }
            });
        });
    if let Some(t) = f.ticked {
        set = Some((parts.to_vec(), t));
    }
    if let Some((which, v)) = set {
        act.connections_set = selection_ui::contacts_for(m, &which, v);
        act.connection_note = selection_ui::contact_note_for(m, &which, v);
    }
}

/// Drive: its track on the timeline (a pump: run as a motor).
#[allow(clippy::too_many_arguments)]
fn drive(
    ui: &mut egui::Ui,
    m: &ModelView,
    mech: &Mechanism,
    p: u32,
    body: u32,
    moves: bool,
    frame: bool,
    not: &mut Vec<(&str, &str)>,
    act: &mut UiActions,
) {
    let tl = &m.model.timeline;
    let to_play = |ui: &mut egui::Ui, act: &mut UiActions| {
        if ui
            .add(Btn::ghost("Show on Play").small())
            .on_hover_text("Its knob on the Play pane, and its track on the timeline there")
            .clicked()
        {
            act.show_pane = Some(dock::Pane::Timeline);
        }
    };
    if let Some(pump) = timeline::pump_of(mech, p) {
        let track = tl.tracks.iter().position(|t| matches!(t.target, timeline::Target::Pump { pump: q, .. } if q == pump));
        let can = timeline::pump_target(mech, p);
        let text = match (track, &can) {
            (Some(i), _) => format!("{:.0} strokes a minute", tl.tracks[i].own_speed() * tl.tracks[i].rate.abs()),
            (None, Ok(_)) => "Not driven".to_string(),
            (None, Err(_)) => "Can't run here".to_string(),
        };
        let (tick, tip) = match (track, &can) {
            (Some(_), _) => (Tick::On, "Untick: the pump is worked by the mechanism only"),
            (None, Ok(_)) => (Tick::Off, "Tick: work the pump on its own, like a motor"),
            (None, Err(_)) => (Tick::Locked(false), "This pump can't run as a motor: open the fold for why"),
        };
        let f = Fold::new(("drive-pump", p), "Run as motor").topic("air").summary(&text).tick(tick, tip).show(ui, |ui| {
            match &can {
                Err(why) if track.is_none() => kit::hint(ui, None, &format!("This pump can't run as a motor: {why}.")),
                _ => kit::hint(
                    ui,
                    None,
                    "Works the pump on its own, like a motor: a track on the timeline and a knob on the Play pane, either way pumping.",
                ),
            };
            to_play(ui, act);
        });
        if let Some(on) = f.ticked {
            let part = match (can, track) {
                (Ok(timeline::Target::Pump { part, .. }), _) => Some(part),
                (_, Some(i)) => match tl.tracks[i].target {
                    timeline::Target::Pump { part, .. } => Some(part),
                    _ => None,
                },
                _ => None,
            };
            if let Some(part) = part {
                act.pump_motor = Some((part, on));
            }
        }
        return;
    }
    if !moves {
        // A motor's Run fold is its drive.
        if mech.motors.iter().any(|mo| mo.part == p) {
            return;
        }
        not.push((
            "Drive",
            if frame { "The frame stays still: select a gear, axle or slide." } else { "It has no joint to turn or slide on." },
        ));
        return;
    }
    let ti = tl.track_of(mech, body);
    let on = ti.is_some_and(|i| tl.tracks[i].on);
    let turns = mech.bodies[body as usize].axis.is_some();
    let unit = |t: &Track| match t.target {
        timeline::Target::Motor(_) => "× its speed",
        _ if turns => " rpm",
        _ => " LDU/s",
    };
    let text = match ti.map(|i| &tl.tracks[i]) {
        Some(t) if !t.on => "Track off".to_string(),
        Some(t) if t.keys.len() > 1 => format!("{} keys on the timeline", t.keys.len()),
        Some(t) => format!("{}{}", links::short(((t.value_at(0.0) * t.rate) * 100.0).round() / 100.0), unit(t)),
        None => "Not driven".to_string(),
    };
    let f = Fold::new(("drive", body), "Drive")
        .topic("motors")
        .summary(&text)
        .tick(
            if on { Tick::On } else { Tick::Off },
            if on { "Untick: nothing drives it but the mechanism" } else { "Tick: drive it from the timeline at a steady speed" },
        )
        .show(ui, |ui| {
            let Some(i) = ti.filter(|_| on) else {
                kit::hint(
                    ui,
                    None,
                    "Tick the box to drive this part at a steady speed. It gets a track on the timeline and a knob on the Play pane.",
                );
                return;
            };
            let t = &tl.tracks[i];
            if t.keys.len() == 1 {
                ui.horizontal(|ui| {
                    ui.add_sized([44.0, 18.0], egui::Label::new(egui::RichText::new("Speed").size(theme::size::LABEL).color(P.text_weak)));
                    // The number being dragged or typed, kept until it is let go.
                    let id = egui::Id::unique(("mech-panel-speed", body));
                    let mut v = ui.data(|d| d.get_temp::<f64>(id)).unwrap_or(t.keys[0].v);
                    let step = if matches!(t.target, timeline::Target::Motor(_)) { 0.01 } else { 0.5 };
                    let w = ui
                        .add(egui::DragValue::new(&mut v).speed(step).max_decimals(2).suffix(unit(t)))
                        .on_hover_text("Negative: the other way");
                    if w.changed() {
                        ui.data_mut(|d| d.insert_temp(id, v));
                    }
                    if w.drag_stopped() || w.lost_focus() {
                        ui.data_mut(|d| d.remove::<f64>(id));
                        if (v - t.keys[0].v).abs() > 1e-9 {
                            let mut out = tl.clone();
                            out.tracks[i].keys[0].v = v;
                            act.timeline.set = Some((out, "Drive speed"));
                        }
                    }
                    if (t.rate - 1.0).abs() > 1e-9 {
                        ui.label(
                            egui::RichText::new(format!("× {} on its knob", links::short(t.rate)))
                                .size(theme::size::LABEL)
                                .color(P.text_weak),
                        );
                    }
                });
            } else {
                kit::hint(ui, None, "Its speed changes along the timeline: edit its keys there.");
            }
            to_play(ui, act);
        });
    if let Some(tick) = f.ticked {
        let mut out = tl.clone();
        let label = match (tick, ti) {
            (true, Some(i)) => {
                out.tracks[i].on = true;
                "Drive part"
            }
            (true, None) => {
                let Some(t) = timeline::target_for_body(mech, body) else { return };
                out.tracks.push(Track::new(t, t.own_speed()));
                "Drive part"
            }
            (false, Some(i)) => {
                match out.tracks[i].target {
                    timeline::Target::Motor(_) => out.tracks[i].on = false,
                    _ => {
                        out.tracks.remove(i);
                    }
                }
                "Stop driving"
            }
            (false, None) => return,
        };
        act.timeline.set = Some((out, label));
    }
}

/// A body's Weight (`weight`, with gravity on), or a part's Contacts (with contacts on).
#[allow(clippy::too_many_arguments)]
fn physics(
    ui: &mut egui::Ui,
    m: &ModelView,
    mech: &Mechanism,
    p: u32,
    body: u32,
    frame: bool,
    weight: bool,
    not: &mut Vec<(&str, &str)>,
    act: &mut UiActions,
) {
    let Some(c) = &m.model.conn else { return };
    let ov = &c.overrides;
    if !weight {
        // The part's own: whether it is in the contacts.
    } else if ov.gravity.is_none() {
        not.push(("Weight", "Gravity is off: tick Gravity under The model."));
    } else if frame {
        not.push(("Weight", "The frame has no weight to set."));
    } else {
        let w = ov.weights.iter().rev().find(|&&(q, _)| c.graph.cluster_of.get(q as usize) == Some(&body)).map(|&(_, on)| on);
        // Auto: what it decides for this body now, and why.
        let auto = w.is_none().then(|| kb_sim::explain::auto_weight(mech, body));
        let text = match w {
            None => auto.as_ref().map_or("Auto", |a| a.0),
            Some(true) => "Always: from the start",
            Some(false) => "Never: stays where it is put",
        };
        let on = w != Some(false);
        let f = Fold::new(("weight", body), "Weight").topic("gravity")
            .summary(text)
            .tick(if on { Tick::On } else { Tick::Off }, if on { "Untick: never pulled down, it stays where it is put" } else { "Tick: pulled down once something moves it" })
            .tag(w.and(YOURS))
            .show(ui, |ui| {
                if on {
                    let at = usize::from(w == Some(true));
                    if let Some(k) = kit::segmented(ui, ("mech-panel-weight", body), &[("Auto", None), ("Always", None)], at, false).filter(|&k| k != at) {
                        act.connections_set = selection_ui::with_weight(m, mech, [None, Some(true)][k]);
                    }
                }
                if let Some((_, why)) = &auto {
                    kit::note(ui, Tone::Plain, why, None);
                }
                kit::hint(
                    ui,
                    None,
                    "Auto: pulled down once something moves it (a motor, air, your drag, what it hangs from). Always: from the start, as soon as the model plays. Unticked: it stays where it is put.",
                );
            });
        if let Some(t) = f.ticked {
            act.connections_set = selection_ui::with_weight(m, mech, if t { None } else { Some(false) });
        }
    }
    if weight {
        // The body's parts are listed under its own Contacts fold.
    } else if !ov.contacts_live {
        not.push(("Contacts", "Contacts are off: tick Contacts under The model."));
    } else {
        let off = ov.no_contacts.contains(&p);
        let f = Fold::new(("contacts", p), "Contacts").topic("gravity")
            .summary(if off { "Passes through" } else { "Stops against what it runs into" })
            .tick(if off { Tick::Off } else { Tick::On }, if off { "Tick: it stops against what it runs into" } else { "Untick: it passes through everything but its stops and its own vehicle" })
            .tag(off.then_some("yours"))
            .show(ui, |ui| {
                kit::hint(
                    ui,
                    None,
                    if frame {
                        "Ticked, this part stops what runs into it. Unticked, parts pass through it, but for the stops named for it. It is set for this part alone."
                    } else {
                        "Ticked, it stops against what it runs into. Unticked, it passes through everything but the stops named for it and the parts of its own vehicle (a bucket still rests on its cart). It is set for this part alone: to set everything that moves with it (a pawl and the pin it catches with), select Attached (A) first."
                    },
                );
            });
        if let Some(t) = f.ticked {
            act.connections_set = selection_ui::with_contacts(m, mech, t);
            act.connection_note = selection_ui::contact_note(m, mech, t);
        }
        selection_ui::copies_note(ui, m, mech);
    }
}

/// Frame (this body stands still) and Rest (a loose group lies on what is under it).
fn frame_and_rest(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, p: u32, body: u32, not: &mut Vec<(&str, &str)>, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    let ov = &c.overrides;
    let frame = body == mech.ground;
    let chosen = !ov.ground.is_empty();
    let (tick, tip) = match (frame, chosen) {
        (true, true) => (Tick::On, "Untick: the app chooses the frame again"),
        (true, false) => (Tick::Locked(true), "The app chose this body as the frame. Tick Frame on another part to change it."),
        (false, _) => (Tick::Off, "Tick: this part's body stands still and everything else moves against it"),
    };
    let f = Fold::new(("frame", body), "Frame")
        .topic("selection-pane")
        .summary(if frame { "Stands still" } else { "Moves against the frame" })
        .tick(tick, tip)
        .tag((frame && chosen).then_some("yours"))
        .show(ui, |ui| {
            kit::hint(
                ui,
                None,
                if frame {
                    "This part's body is the frame: it stands still and everything else moves against it."
                } else {
                    "Ticked, this part's body stands still and everything else moves against it. No links change."
                },
            );
        });
    match f.ticked {
        Some(true) => {
            act.connections_set = Some(Overrides { ground: vec![p], ..ov.clone() });
            act.connection_note = Some("This body is the frame now. All links stay as they were: Show body says what holds it.".into());
        }
        Some(false) => {
            let mut out = ov.clone();
            out.ground.clear();
            act.connections_set = Some(out);
        }
        None => {}
    }

    // A group joined to nothing that reaches the frame can rest on what is under it (plan
    // `sim-engine.md`, SE10).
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
    if frame || (!resting && r == root(mech.ground)) {
        not.push(("Rest", "Only a loose group, joined to nothing that reaches the frame, can rest on what is under it."));
        return;
    }
    let f = Fold::new(("rest", r), "Rest").topic("rest")
        .summary(if resting { "Lies on what is under it" } else { "Stays where it is built" })
        .tick(if resting { Tick::On } else { Tick::Off }, if resting { "Untick: the group stays where it is built" } else { "Tick: the group has weight and lies on what is under it" })
        .tag(resting.then_some("yours"))
        .show(ui, |ui| {
            kit::hint(
                ui,
                None,
                "Ticked, this loose group has weight and lies on the rollers, wheels or dishes under it, rolling and rubbing on them. Nothing but that holds it: an axle or a rim keeps it in place.",
            );
        });
    match f.ticked {
        Some(true) => {
            let mut out = ov.clone();
            out.rest.push(p);
            act.connections_set = Some(out);
            act.connection_note = Some("The group rests on what is under it. Play to see it settle.".into());
        }
        Some(false) => {
            let mut out = ov.clone();
            out.rest.retain(|&q| root(c.graph.cluster_of[q as usize]) != r);
            act.connections_set = Some(out);
            act.connection_note = Some("The group stays where it is built again.".into());
        }
        None => {}
    }
}

/// The fold of the joint between graph parts `x` and `q` (link `l` of `x`), on or taken away.
/// `via`: `x` is not the part selected but one it is fixed to.
#[allow(clippy::too_many_arguments)]
fn joint_fold(
    ui: &mut egui::Ui,
    m: &ModelView,
    c: &ConnView,
    x: u32,
    via: bool,
    l: &Link,
    q: u32,
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let on = l.badge != Badge::Removed;
    let text = crate::joint_ui::sentence(c, x, l, label);
    let colour = links::kind_colour(l.badge);
    let r = Fold::new(("joint", x, q), "Joint")
        .topic("edit-connections")
        .summary(&text)
        .tick(
            if on { Tick::On } else { Tick::Off },
            if on { "Untick: not connected, they move apart freely" } else { "Tick: back to the joint the app found" },
        )
        .dot(if on { Dot::Fill(colour) } else { Dot::Ring(colour) })
        .tag(l.edited.then_some("yours"))
        .show(ui, |ui| {
            if via {
                kit::hint(ui, None, &format!("The joint is on {}, which this part is fixed to.", label(x)));
            }
            links::joint_menu(ui, m, c, x, q, label, act, true);
        });
    mark(ui, &r, crate::joint_ui::Hover { axis: l.axis, partner: c.inst_of[q as usize] as usize }, act);
    if let Some(t) = r.ticked {
        act.connections_set = Some(with_joint(&c.overrides, x, q, if t { None } else { Some(ForcedJoint::None) }));
    }
}

/// Marks a fold's link in the view: while its header is pointed at, and, once it was clicked,
/// for as long as it stays open (the fold clicked last, where several are open). Something
/// pointed at elsewhere in the pane comes first.
fn mark(ui: &egui::Ui, f: &kit::FoldResp, hover: crate::joint_ui::Hover, act: &mut UiActions) {
    let key = egui::Id::unique("mech-fold-marked");
    if f.header.clicked() {
        ui.data_mut(|d| d.insert_temp(key, f.id));
    }
    let kept = f.open && act.connection_hover.is_none() && ui.data(|d| d.get_temp::<egui::Id>(key)) == Some(f.id);
    if f.header.hovered() || kept {
        act.connection_hover = Some(hover);
    }
}

/// The most parts a part is fixed to that still get a fold each.
const FIXED_FOLDS: usize = 6;

/// The fold of the rigid joint between graph parts `p` and `q`: unticked, they are no longer
/// connected (and the joint shows as a Joint fold, taken away); the other kinds are inside.
#[allow(clippy::too_many_arguments)]
fn fixed_fold(
    ui: &mut egui::Ui,
    m: &ModelView,
    c: &ConnView,
    p: u32,
    q: u32,
    rigid: &[u32],
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let edited =
        c.graph.joints_of(p).find(|j| j.a == q || j.b == q).is_some_and(|j| matches!(j.source, kb_connect::JointSource::Forced { .. }));
    let r = Fold::new(("fixed", p, q), "Fixed")
        .topic("edit-connections")
        .summary(&format!("Rigid with {}", label(q)))
        .tick(Tick::On, "Untick: not connected, they move apart freely. Open it to make it turn or slide.")
        .dot(Dot::Fill(links::kind_colour(Badge::Rigid)))
        .tag(edited.then_some("yours"))
        .show(ui, |ui| {
            links::joint_menu(ui, m, c, p, q, label, act, true);
            if ui
                .add(kit::Btn::secondary("Slides along…").small())
                .on_hover_text("Pick the parts it slides along; it stops where it would hit another part")
                .clicked()
            {
                act.links_set = Some(Some(links::slide_along(c.inst_of[p as usize] as usize, rigid.to_vec())));
            }
        });
    mark(ui, &r, crate::joint_ui::Hover { axis: None, partner: c.inst_of[q as usize] as usize }, act);
    if r.ticked == Some(false) {
        act.connections_set = Some(with_joint(&c.overrides, p, q, Some(ForcedJoint::None)));
    }
}

/// The fold of limit `r`: its range, and its ends inside.
fn limit_fold(ui: &mut egui::Ui, r: &LimitRow, ov: &Overrides, act: &mut UiActions) {
    let range = if r.string {
        "String".to_string()
    } else {
        format!("{} … {}", crate::limits_ui::fmt(r.lo, r.turn), crate::limits_ui::fmt(r.hi, r.turn))
    };
    let (tick, tip) = match r.set {
        Some(_) => (Tick::On, "Untick: your limit goes, back to what the app found"),
        None => (Tick::Locked(true), "Found by the app. Set its ends inside to change it."),
    };
    let f = Fold::new(("limit", r.index), "Limit").topic("selection-pane").summary(&range).tick(tick, tip).tag(r.set.and(YOURS)).show(
        ui,
        |ui| {
            act.limits_shown = true;
            crate::limits_ui::detail(ui, r, ov, act);
        },
    );
    if f.header.hovered() {
        act.limit_hover = Some(r.index);
    }
    if f.ticked == Some(false)
        && let Some(i) = r.set
    {
        let mut out = ov.clone();
        out.limits.remove(i);
        act.connections_set = Some(out);
    }
}

/// The fold of the gear mesh between (part, feature) `a` and `b`, seen from part `p`: on, or
/// turned off by hand.
#[allow(clippy::too_many_arguments)]
fn gear_fold(
    ui: &mut egui::Ui,
    c: &ConnView,
    p: u32,
    axis: Option<kb_connect::Line3>,
    a: (u32, u32),
    b: (u32, u32),
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let q = if a.0 == p { b.0 } else { a.0 };
    let found = c.graph.meshes.iter().find(|g| same((g.a, g.b), (a, b)));
    let text = match found {
        Some(g) => {
            let ratio = if g.a.0 == p { g.ratio } else { 1.0 / g.ratio }.abs();
            let ratio = if ratio >= 1.0 { format!("{} : 1", links::short(ratio)) } else { format!("1 : {}", links::short(1.0 / ratio)) };
            format!("{ratio} with {}", label(q))
        }
        None => format!("Off, with {}", label(q)),
    };
    let colour = links::kind_colour(Badge::Gear);
    let (tick, tip, dot) = match found {
        Some(_) => (Tick::On, "Untick: the gears no longer drive each other", Dot::Fill(colour)),
        None => (Tick::Off, "Tick: the gears drive each other again", Dot::Ring(colour)),
    };
    let forced = found.is_some_and(|g| g.forced);
    let f = Fold::new(("gear", a, b), "Gear")
        .topic("edit-connections")
        .summary(&text)
        .tick(tick, tip)
        .dot(dot)
        .tag((forced || found.is_none()).then_some("yours"))
        .show(ui, |ui| links::mesh_menu(ui, c, p, a, b, label, act, true));
    mark(ui, &f, crate::joint_ui::Hover { axis, partner: c.inst_of[q as usize] as usize }, act);
    if f.ticked.is_some() {
        let mut out = c.overrides.clone();
        out.meshes.retain(|o| !same((o.a, o.b), (a, b)));
        // A mesh added by hand goes with its edit; one that was found is turned off.
        if let Some(g) = found.filter(|g| !g.forced) {
            out.meshes.push(MeshOverride { a: g.a, b: g.b, on: false });
        }
        act.connections_set = Some(out);
    }
}

/// Two parts selected: what is between them. Their link (a joint, a gear mesh, or the one the app
/// suggests where there is none), the limit of the joint one moves on the other by, and whether
/// they stop each other.
pub fn pair(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let mut parts: Vec<u32> = m.selection.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
    parts.dedup();
    let [a, b] = parts[..] else { return };
    let ov = &c.overrides;
    let (ba, bb) = (c.graph.cluster_of[a as usize], c.graph.cluster_of[b as usize]);
    let mut not: Vec<(&str, &str)> = Vec::new();

    kit::gap(ui);
    kit::section(ui, "Between them", None, |_| {})
        .on_hover_text("What holds between the two parts selected. Ticked: on. Unticked: off, or not set.");
    ui.spacing_mut().item_spacing.y = theme::space::S;

    // Their link. It may be listed on one of the two only (a rigid group's): look from both.
    let (from_a, from_b) = (links::target_for(c, Some(mech), a, b), links::target_for(c, Some(mech), b, a));
    let (p, q, target) = if matches!(from_a, Target::New(_)) { (b, a, from_b) } else { (a, b, from_a) };
    let link = links::all_links(c, Some(mech), p).into_iter().find(|l| l.target == target);
    match (target, &link) {
        (Target::Joint(_), Some(l)) => joint_fold(ui, m, c, p, false, l, q, label, act),
        (Target::Mesh(x, y), Some(l)) => {
            gear_fold(ui, c, p, l.axis, x, y, label, act);
            not.push(("Joint", "They are gears in mesh: neither turns on the other."));
        }
        // One rigid group: the joint that fixes them, when they touch.
        (Target::Rigid, _) => match c.graph.joints_of(p).find(|j| j.a == q || j.b == q) {
            Some(j) => {
                let edited = matches!(j.source, kb_connect::JointSource::Forced { .. });
                let r = Fold::new(("joint", p, q), "Joint")
                    .topic("edit-connections")
                    .summary("Fixed together")
                    .tick(Tick::On, "Untick: not connected, they move apart freely")
                    .dot(Dot::Fill(links::kind_colour(Badge::Rigid)))
                    .tag(edited.then_some("yours"))
                    .show(ui, |ui| links::joint_menu(ui, m, c, p, q, label, act, true));
                if r.ticked == Some(false) {
                    act.connections_set = Some(with_joint(ov, p, q, Some(ForcedJoint::None)));
                }
            }
            None => not.push(("Joint", "They are fixed together through other parts, not to each other.")),
        },
        (Target::New(_), _) => match kb_sim::connect_to::propose(c, p, q) {
            Some((prop, _, _)) => {
                let gears = matches!(prop, kb_sim::connect_to::Proposal::Mesh(..));
                let what = match prop {
                    kb_sim::connect_to::Proposal::Joint(k) => {
                        crate::joint_ui::Kind::of(k.joint_kind(None).ok().flatten()).label().to_lowercase()
                    }
                    kb_sim::connect_to::Proposal::Remove => "back to what was found".to_string(),
                    kb_sim::connect_to::Proposal::Mesh(..) => "gears mesh".to_string(),
                    kb_sim::connect_to::Proposal::SlideOn(_) => "slides along it".to_string(),
                };
                let r = Fold::new(("new", p, q), if gears { "Gear" } else { "Joint" })
                    .topic("edit-connections")
                    .summary(&format!("None. Suggested: {what}"))
                    .tick(Tick::Off, "Tick: make the suggested link")
                    .show(ui, |ui| {
                        // The suggestion again, and every other kind.
                        links::new_menu(ui, m, c, p, q, label, act);
                    });
                if r.ticked == Some(true) {
                    act.connections_set = Some(kb_sim::connect_to::with_proposal(ov, p, q, prop));
                    act.connection_note = Some(format!("Made {what}: {} and {}. Ctrl+Z undoes it.", label(p), label(q)));
                }
            }
            None => not.push(("Joint", "They are pieces of one assembly: a link can't name them apart.")),
        },
        // A ratio, a chain, a cam.
        (_, Some(l)) => {
            other_fold(ui, m, c, p, l, label, act);
        }
        (_, None) => {}
    }

    // The limit of the joint one moves on the other by.
    limit_folds(ui, c, mech, (ba, a), (bb, b), label, act, &mut not);

    // A stop between them: they stop each other where they meet.
    if ba == bb {
        not.push(("Stop", "They move as one: a stop is between two bodies."));
    } else {
        let cl = &c.graph.cluster_of;
        let had = ov.contacts.iter().copied().find(|&(x, y)| same((cl[x as usize], cl[y as usize]), (ba, bb)));
        let f = Fold::new(("stop-pair", a, b), "Stop").topic("interference")
            .summary(if had.is_some() { "They stop each other" } else { "They pass through each other" })
            .tick(if had.is_some() { Tick::On } else { Tick::Off }, if had.is_some() { "Untick: they pass through each other again" } else { "Tick: they stop against each other where they meet" })
            .tag(had.and(YOURS))
            .show(ui, |ui| {
                kit::hint(ui, None, "Ticked, the two stop against each other where they meet, instead of passing through: a lever on its rest, a pawl on its pin. Saved in the model (CONTACT).");
            });
        match (f.ticked, had) {
            (Some(true), None) => {
                let mut out = ov.clone();
                out.contacts.push((a, b));
                out.contacts_off.retain(|&x| !same(x, (a, b)));
                act.connections_set = Some(out);
            }
            (Some(false), Some(pair)) => {
                let mut out = ov.clone();
                out.contacts.retain(|&x| !same(x, pair));
                act.connections_set = Some(out);
            }
            _ => {}
        }
    }

    if !not.is_empty() {
        ui.add_space(theme::space::S);
        ui.label(egui::RichText::new("Not for these two").size(theme::size::SMALL).color(P.text_weak))
            .on_hover_text("Point at one for the reason");
        let chips: Vec<Chip> = not.iter().map(|&(what, why)| Chip { on: false, ..Chip::status(what, Tone::Plain).tip(why) }).collect();
        kit::chips(ui, "mech-panel-not-pair", &chips);
    }
    ui.spacing_mut().item_spacing.y = theme::space::S;
}

/// The limit of the joint one body moves on the other by (body `ba` with its part `a`, `bb` with
/// `b`): a fold for each limit it has, or one to add a limit. What doesn't apply goes in `not`.
#[allow(clippy::too_many_arguments)]
fn limit_folds(
    ui: &mut egui::Ui,
    c: &ConnView,
    mech: &Mechanism,
    (ba, a): (u32, u32),
    (bb, b): (u32, u32),
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
    not: &mut Vec<(&str, &str)>,
) {
    let ov = &c.overrides;
    let body = |x: u32| mech.bodies.get(x as usize);
    let child = match (body(ba), body(bb)) {
        (Some(x), _) if x.parent == Some(bb) && x.coord.is_some() => Some((ba, a, b)),
        (_, Some(y)) if y.parent == Some(ba) && y.coord.is_some() => Some((bb, b, a)),
        _ => None,
    };
    match child {
        Some((cb, moving, on)) => {
            let rows = kb_sim::limits_view::rows(mech, c);
            let mut any = false;
            for r in rows.iter().filter(|r| r.body == cb && !r.string) {
                any = true;
                limit_fold(ui, r, ov, act);
            }
            if !any {
                let turn = mech.bodies[cb as usize].axis.is_some();
                let span = if turn { "a quarter turn each way" } else { "20 LDU each way" };
                let f = Fold::new(("limit-free", moving, on), "Limit")
                    .topic("selection-pane")
                    .summary("Free")
                    .tick(Tick::Off, "Tick: a limit to set from there")
                    .show(ui, |ui| {
                        kit::hint(
                            ui,
                            None,
                            &format!(
                                "{} {} freely on {}. Tick the box for a limit of {span}, then set its ends here or drag them in the view.",
                                label(moving),
                                if turn { "turns" } else { "slides" },
                                label(on)
                            ),
                        );
                    });
                if f.ticked == Some(true) {
                    act.connections_set = Some(crate::limits_ui::with_new_limit(ov, on, moving, turn));
                }
            }
        }
        None => not.push(("Limit", if ba == bb { "They move as one." } else { "Neither turns or slides on the other directly." })),
    }
}

/// Slides set between a body and the frame with the body nudged into the middle of its opening
/// first ([`kb_connect::opening_offset`], [`Mechanism::nudge`]).
#[derive(Debug, Clone)]
pub struct FitSlide {
    /// The body moved, how far, and the line it slides along.
    pub body: kb_mech::BodyId,
    pub shift: glam::DVec3,
    pub along: glam::DVec3,
    /// The overrides with the slide on the moved body's line, and as chosen (when it can't move).
    pub fitted: Overrides,
    pub plain: Overrides,
}

/// The nudge Slides makes in `ov` between bodies `x` and `y` (graph clusters): when one is the
/// frame and the other sits a little off the middle of an opening of it.
fn fit_slide(m: &ModelView, c: &kb_sim::conn_view::ConnView, mech: &Mechanism, ov: &Overrides, x: u32, y: u32) -> Option<FitSlide> {
    // Only from the model as built: the pose it leaves is saved.
    if !m.build || m.model.posed() {
        return None;
    }
    let (body, holder) = match (x == mech.ground, y == mech.ground) {
        (true, false) => (y, x),
        (false, true) => (x, y),
        _ => return None,
    };
    let cl = &c.graph.cluster_of;
    let ours = |p: u32| cl.get(p as usize).is_some_and(|&k| k == body || k == holder);
    let along = ov.joints.iter().find_map(|j| match j.kind {
        ForcedJoint::Slide(Some(l)) if ours(j.a) && ours(j.b) && cl[j.a as usize] != cl[j.b as usize] => Some(l.dir),
        _ => None,
    })?;
    let shift = kb_connect::opening_offset(&c.parts, &c.graph, body, holder, along)?;
    let mut fitted = ov.clone();
    for j in &mut fitted.joints {
        if let ForcedJoint::Slide(Some(l)) = &mut j.kind
            && ours(j.a)
            && ours(j.b)
        {
            l.point += shift;
        }
    }
    Some(FitSlide { body, shift, along, fitted, plain: ov.clone() })
}

/// Two bodies selected (clicks taking bodies; plan body-joints, B2): what is between them. Their
/// joint, with the kinds it can be set to (each set on every part pair underneath, back to found
/// when it is the found kind), their gear meshes, the ratios, chains and cams to open, or the link
/// the app suggests where there is none; then the limit. False when the selection is not two
/// bodies (a pin counts as the body it moves with).
pub fn body_pair(
    ui: &mut egui::Ui,
    m: &ModelView,
    mech: &Mechanism,
    ids: &[u32],
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) -> bool {
    use crate::body_links::{self as bl_, Bodies};
    use crate::joint_ui::{Hover, Kind};
    use kb_sim::connect_to::Proposal;
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return false };
    let bodies = Bodies::new(c, Some(mech));
    let mut shown: Vec<u32> = ids.iter().map(|&b| bodies.body(b)).collect();
    shown.sort_unstable();
    shown.dedup();
    let [x, y] = shown[..] else { return false };
    let names = bl_::names(c, &bodies);
    let bname = |b: u32| bl_::body_name(&bodies, &names, b, label);
    let ov = &c.overrides;
    let mut not: Vec<(&str, &str)> = Vec::new();

    kit::gap(ui);
    kit::section(ui, "Between them", None, |_| {})
        .on_hover_text("What holds between the two bodies selected. The app picks the parts it is saved on.");
    ui.spacing_mut().item_spacing.y = theme::space::S;
    let found_link = bl_::body_links(c, &bodies).into_iter().find(|l| (l.a, l.b) == (x, y) || (l.a, l.b) == (y, x));
    let mut limit_on: Option<(u32, u32)> = None;
    match &found_link {
        Some(bl) => {
            let joints = bl_::joint_pairs(bl);
            if let (Some(kind), Some(&(p0, q0, axis0))) = (bl_::joint_kind(bl), joints.first()) {
                let slot =
                    |p: u32, q: u32| kb_sim::connect_to::joint_override(ov, p, q).is_some_and(|j| matches!(j.kind, ForcedJoint::Slot(_)));
                let kind = if joints.iter().any(|&(p, q, _)| slot(p, q)) { Kind::Slot } else { kind };
                let edited = joints.iter().any(|&(p, q, _)| kb_sim::connect_to::joint_override(ov, p, q).is_some());
                let found = |p: u32, q: u32| Kind::of(bl_::found_kind(c, p, q));
                let badge = match kind {
                    Kind::Slide => Badge::Slide,
                    Kind::TurnSlide | Kind::Slot => Badge::TurnSlide,
                    Kind::None => Badge::Removed,
                    Kind::Rigid => Badge::Rigid,
                    Kind::Turn => Badge::Turn,
                };
                let colour = links::kind_colour(badge);
                let dot = if badge == Badge::Removed { Dot::Ring(colour) } else { Dot::Fill(colour) };
                let summary = bl_::kinds(c, &bodies, bl, label);
                Fold::new(("body-joint", x, y), "Joint")
                    .topic("edit-connections")
                    .summary(&summary)
                    .dot(dot)
                    .tag(edited.then_some("yours"))
                    .open()
                    .show(ui, |ui| {
                        let count = if joints.len() == 1 { "One joint".to_string() } else { format!("{} joints", joints.len()) };
                        let how = if edited {
                            format!("set by hand; the app found: {}", found(p0, q0).label().to_lowercase())
                        } else {
                            "as the app found".to_string()
                        };
                        kit::hint(ui, None, &format!("{count} between them, {how}."));
                        ui.spacing_mut().item_spacing.y = 1.0;
                        for k in [Kind::Turn, Kind::Slide, Kind::TurnSlide, Kind::Slot, Kind::None] {
                            let resp = kit::option(ui, k == kind, k.label(), links::kind_meaning(k));
                            if resp.hovered() {
                                act.connection_hover = Some(Hover { axis: axis0, partner: c.inst_of[q0 as usize] as usize });
                            }
                            if resp.clicked() && k != kind {
                                // A slide where one body carries a rack runs along the rack.
                                let rack = (k == Kind::Slide).then(|| bl_::rack_line(c, &bodies, x, y)).flatten();
                                let line = |p: u32, q: u32| {
                                    rack.or_else(|| crate::joint_ui::candidate_axes(m, p, q, label).first().map(|(_, l)| *l))
                                };
                                let set = match (k, bl_::slot_pin(c, &bodies, x, y)) {
                                    // A pin in a slot: on the pin nearest the other body, the joints
                                    // where they meet as they are.
                                    (Kind::Slot, Some((s, pin, l))) => with_joint(ov, s, pin, Some(ForcedJoint::Slot(Some(l)))),
                                    _ => bl_::with_kind(ov, bl, k, &found, &line),
                                };
                                // Slides: a body a little off the middle of its opening goes there first.
                                let cl = &c.graph.cluster_of;
                                match (k == Kind::Slide).then(|| fit_slide(m, c, mech, &set, cl[p0 as usize], cl[q0 as usize])).flatten() {
                                    Some(f) => act.fit_slide = Some(f),
                                    None => act.connections_set = Some(set),
                                }
                                act.connection_note =
                                    Some(format!("{} and {}: {}. Ctrl+Z undoes it.", bname(x), bname(y), k.label().to_lowercase()));
                            }
                        }
                        ui.spacing_mut().item_spacing.y = theme::space::L;
                        ui.horizontal(|ui| {
                            if edited
                                && ui
                                    .add(Btn::secondary("Reset to found").small())
                                    .on_hover_text(format!("Back to what the app found: {}", found(p0, q0).label().to_lowercase()))
                                    .clicked()
                            {
                                act.connections_set = Some(bl_::reset(ov, bl));
                            }
                            if ui
                                .add(Btn::ghost("Part links…").small())
                                .on_hover_text("The joint between the two parts it is saved on, with the line it turns or slides about")
                                .clicked()
                            {
                                crate::mechanics_ui::select(act, m, c, p0, Target::Joint(q0));
                            }
                        });
                    });
                if kind != Kind::None {
                    limit_on = Some((p0, q0));
                }
            }
            let meshes = bl_::mesh_pairs(bl);
            if let Some(&(ma, mb)) = meshes.first() {
                let on = bl.links.iter().any(|(_, l)| l.badge == Badge::Gear);
                let r = Fold::new(("body-gears", x, y), "Gears")
                    .topic("edit-connections")
                    .summary(if on { "Mesh" } else { "Turned off" })
                    .tick(
                        if on { Tick::On } else { Tick::Off },
                        if on { "Untick: the gears no longer drive each other" } else { "Tick: the gears mesh again" },
                    )
                    .dot(Dot::Fill(links::kind_colour(Badge::Gear)))
                    .tag((!on).then_some("yours"))
                    .show(ui, |ui| {
                        let n = meshes.len();
                        kit::hint(ui, None, &format!("{n} mesh{} between them.", if n == 1 { "" } else { "es" }));
                        if ui.add(Btn::ghost("Part links…").small()).on_hover_text("The mesh, its ratio and Turn to mesh").clicked() {
                            crate::mechanics_ui::select(act, m, c, ma.0, Target::Mesh(ma, mb));
                        }
                    });
                if let Some(t) = r.ticked {
                    act.connections_set = Some(bl_::with_meshes(ov, bl, t));
                }
            }
            // Ratios, chains and cams: as they are, to open.
            for (from, l) in bl.links.iter().filter(|(_, l)| matches!(l.target, Target::Ratio(_) | Target::Chain(_) | Target::Cam(..))) {
                let colour = links::kind_colour(l.badge);
                let dot = if l.badge == Badge::Removed { Dot::Ring(colour) } else { Dot::Fill(colour) };
                let text = format!("{} · {} and {}", links::badge_label(l.badge), label(*from), label(l.partners[0]));
                if ui.add(kit::Row::new(&text).dot(dot)).on_hover_text("Open this link").clicked() {
                    crate::mechanics_ui::select(act, m, c, *from, l.target);
                }
            }
        }
        None => match bl_::suggest(c, &bodies, x, y) {
            Some((p, q, prop, why)) => {
                let what = match prop {
                    Proposal::Joint(k) => Kind::of(k.joint_kind(None).ok().flatten()).label().to_lowercase(),
                    Proposal::Remove => "back to what was found".to_string(),
                    Proposal::Mesh(..) => "gears mesh".to_string(),
                    Proposal::SlideOn(_) => "slides along it".to_string(),
                };
                let axis = match prop {
                    Proposal::Joint(ForcedJoint::Turn(a) | ForcedJoint::Slide(a) | ForcedJoint::TurnSlide(a) | ForcedJoint::Slot(a)) => a,
                    Proposal::SlideOn(l) => Some(l),
                    _ => None,
                }
                // Nothing to turn about found: the first line both parts share, as the part editor picks.
                .or_else(|| crate::joint_ui::candidate_axes(m, p, q, label).first().map(|(_, l)| *l));
                let made = |k: &str| format!("Made {k}: {} and {}. Ctrl+Z undoes it.", bname(x), bname(y));
                let r = Fold::new(("body-new", x, y), "Joint")
                    .topic("edit-connections")
                    .summary(&format!("None. Suggested: {what}"))
                    .tick(Tick::Off, "Tick: make the suggested link")
                    .open()
                    .show(ui, |ui| {
                        kit::hint(ui, None, &format!("{why}. Saved on {} and {}.", label(p), label(q)));
                        ui.spacing_mut().item_spacing.y = 1.0;
                        // A slide where one body carries a rack runs along the rack (a saw blade's
                        // frame on its gear), not across it on a hole or stud line.
                        let rack = bl_::rack_line(c, &bodies, x, y);
                        // A pin in a slot goes on the pin nearest the other body, not where they meet.
                        let slot = bl_::slot_pin(c, &bodies, x, y);
                        for k in [Kind::Turn, Kind::Slide, Kind::TurnSlide, Kind::Slot] {
                            if k == Kind::Slot && slot.is_none() {
                                continue;
                            }
                            let (p, q, axis) = match (k, slot) {
                                (Kind::Slot, Some((s, pin, line))) => (s, pin, Some(line)),
                                (Kind::Slide, _) => (p, q, rack.or(axis)),
                                _ => (p, q, axis),
                            };
                            let resp = kit::option(ui, false, k.label(), links::kind_meaning(k));
                            if resp.hovered() {
                                act.connection_hover = Some(Hover { axis, partner: c.inst_of[q as usize] as usize });
                            }
                            if resp.clicked() {
                                let set = with_joint(ov, p, q, Some(k.forced(axis)));
                                let cl = &c.graph.cluster_of;
                                match (k == Kind::Slide).then(|| fit_slide(m, c, mech, &set, cl[p as usize], cl[q as usize])).flatten() {
                                    Some(f) => act.fit_slide = Some(f),
                                    None => act.connections_set = Some(set),
                                }
                                act.connection_note = Some(made(&k.label().to_lowercase()));
                            }
                        }
                        ui.spacing_mut().item_spacing.y = theme::space::L;
                    });
                if r.ticked == Some(true) {
                    act.connections_set = Some(kb_sim::connect_to::with_proposal(ov, p, q, prop));
                    act.connection_note = Some(made(&what));
                }
            }
            None => not.push(("Joint", "They don't meet: there are no parts to save a link on.")),
        },
    }
    match limit_on {
        Some((p, q)) => {
            let cl = &c.graph.cluster_of;
            limit_folds(ui, c, mech, (cl[p as usize], p), (cl[q as usize], q), label, act, &mut not);
        }
        None => not.push(("Limit", "Nothing turns or slides between them yet.")),
    }
    if !not.is_empty() {
        ui.add_space(theme::space::S);
        ui.label(egui::RichText::new("Not for these two").size(theme::size::SMALL).color(P.text_weak))
            .on_hover_text("Point at one for the reason");
        let chips: Vec<Chip> = not.iter().map(|&(what, why)| Chip { on: false, ..Chip::status(what, Tone::Plain).tip(why) }).collect();
        kit::chips(ui, "mech-panel-not-body-pair", &chips);
    }
    ui.spacing_mut().item_spacing.y = theme::space::S;
    true
}

/// A motor selected: Run (its track, or the controller that runs it) and Real motors. A battery
/// box or regulator selected: its setting.
fn motor(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, p: u32, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let controls = &m.model.controls;
    let to_play = |ui: &mut egui::Ui, act: &mut UiActions| {
        if ui
            .add(Btn::ghost("Show on Play").small())
            .on_hover_text("Its knob or card on the Play pane, and its track on the timeline there")
            .clicked()
        {
            act.show_pane = Some(dock::Pane::Timeline);
        }
    };
    if let Some(k) = controls.list.iter().position(|c| c.part == p) {
        controller(ui, m, k, "Controller", None, label, act);
    }
    let Some(i) = mech.motors.iter().position(|mo| mo.part == p) else { return };
    let mo = &mech.motors[i];
    let tl = &m.model.timeline;
    let real = m.model.real.as_deref();
    if let Some(k) = controls.list.iter().position(|c| c.motors.contains(&i)) {
        // A motor a controller runs has no knob of its own.
        controller(ui, m, k, "Run", Some(i), label, act);
    } else {
        let ti = tl.tracks.iter().position(|t| t.target == timeline::Target::Motor(i));
        let on = ti.is_some_and(|x| tl.tracks[x].on);
        let share = ti.map(|x| tl.tracks[x].value_at(0.0) * tl.tracks[x].rate);
        let keyed = ti.is_some_and(|x| tl.tracks[x].keys.len() > 1);
        let text = match (on, share, real.is_some()) {
            (false, _, _) | (_, None, _) => "Off".to_string(),
            _ if keyed => "Keys on the timeline".to_string(),
            (true, Some(s), true) => format!("{:.0}% power", s * 100.0),
            (true, Some(s), false) => format!("{:.0} rpm", s * mo.rpm),
        };
        let f = Fold::new(("motor-run", i), "Run")
            .topic("motors")
            .summary(&text)
            .tick(
                if on { Tick::On } else { Tick::Off },
                if on { "Untick: the motor stands still" } else { "Tick: the motor runs when the model plays" },
            )
            .show(ui, |ui| {
                kit::hint(ui, None, &format!("Motor {}: {:.0} rpm with nothing on it.", mo.model, mo.rpm));
                if let Some(x) = ti.filter(|_| on && !keyed) {
                    let t = &tl.tracks[x];
                    ui.horizontal(|ui| {
                        ui.add_sized(
                            [44.0, 18.0],
                            egui::Label::new(
                                egui::RichText::new(if real.is_some() { "Power" } else { "Speed" })
                                    .size(theme::size::LABEL)
                                    .color(P.text_weak),
                            ),
                        );
                        // The number being dragged or typed, kept until it is let go.
                        let id = egui::Id::unique(("mech-panel-motor", i));
                        let mut v = ui.data(|d| d.get_temp::<f64>(id)).unwrap_or(t.keys[0].v * 100.0);
                        let w = ui
                            .add(egui::DragValue::new(&mut v).speed(1.0).range(-100.0..=100.0).max_decimals(0).suffix("%"))
                            .on_hover_text("Negative: backwards");
                        if w.changed() {
                            ui.data_mut(|d| d.insert_temp(id, v));
                        }
                        if w.drag_stopped() || w.lost_focus() {
                            ui.data_mut(|d| d.remove::<f64>(id));
                            if (v / 100.0 - t.keys[0].v).abs() > 1e-9 {
                                let mut out = tl.clone();
                                out.tracks[x].keys[0].v = v / 100.0;
                                act.timeline.set = Some((out, "Motor speed"));
                            }
                        }
                        let of = if real.is_some() { "of full power".to_string() } else { format!("of its {:.0} rpm", mo.rpm) };
                        ui.label(egui::RichText::new(of).size(theme::size::LABEL).color(P.text_weak));
                        if (t.rate - 1.0).abs() > 1e-9 {
                            ui.label(
                                egui::RichText::new(format!("× {} on its knob", links::short(t.rate)))
                                    .size(theme::size::LABEL)
                                    .color(P.text_weak),
                            );
                        }
                    });
                } else if keyed {
                    kit::hint(ui, None, "Its speed changes along the timeline: edit its keys there.");
                }
                to_play(ui, act);
            });
        if let Some(tick) = f.ticked {
            let mut out = tl.clone();
            match ti {
                Some(x) => out.tracks[x].on = tick,
                None if tick => out.tracks.push(Track::new(timeline::Target::Motor(i), 1.0)),
                None => return,
            }
            act.timeline.set = Some((out, if tick { "Run motor" } else { "Stop motor" }));
        }
    }
    real_motors(ui, m, Some(i), act);
}

/// Controller `k` (a battery box's switch, a regulator's dial): ticked is on, either way; inside,
/// its setting. `motor`: shown for the motor it runs.
fn controller(
    ui: &mut egui::Ui,
    m: &ModelView,
    k: usize,
    title: &str,
    motor: Option<usize>,
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let c = &m.model.controls.list[k];
    let setting = crate::controller_ui::setting_text(c, c.setting);
    let text = match motor {
        Some(_) => format!("{setting}, by {}", c.name),
        None => format!("{setting} · {} motor{}", c.motors.len(), if c.motors.len() == 1 { "" } else { "s" }),
    };
    let on = c.setting != 0;
    let f = Fold::new(("controller", k, motor), title)
        .topic("controllers")
        .summary(&text)
        .tick(if on { Tick::On } else { Tick::Off }, if on { "Untick: switched off" } else { "Tick: switched on, forward" })
        .show(ui, |ui| {
            if motor.is_some() {
                kit::hint(ui, None, &format!("This motor is wired to {} ({}), which runs it.", c.name, label(c.part)));
            }
            let steps = c.kind.steps() as i32;
            if steps == 1 {
                let at = (c.setting.clamp(-1, 1) + 1) as usize;
                if let Some(pick) =
                    kit::segmented(ui, ("mech-panel-switch", k), &[("Reverse", None), ("Off", None), ("Forward", None)], at, false)
                        .filter(|&x| x != at)
                {
                    act.timeline.control = Some((k, pick as i32 - 1));
                }
            } else {
                ui.horizontal(|ui| {
                    if ui.add_enabled(c.setting > -steps, Btn::secondary("−").small()).on_hover_text("A step back").clicked() {
                        act.timeline.control = Some((k, c.setting - 1));
                    }
                    ui.label(&setting);
                    if ui.add_enabled(c.setting < steps, Btn::secondary("+").small()).on_hover_text("A step on").clicked() {
                        act.timeline.control = Some((k, c.setting + 1));
                    }
                });
            }
            kit::hint(ui, None, "Or work it in the view in drive mode, or on its card on the Play pane.");
        });
    if f.header.hovered() {
        act.timeline.hot = Some(c.part);
    }
    if let Some(tick) = f.ticked {
        act.timeline.control = Some((k, i32::from(tick)));
    }
}

/// Real motors, for every motor in the model: ticked, the motors have torque, slow under load
/// and stall; unticked, they turn at the speed set. `motor`: the one selected, for its readings.
pub fn real_motors(ui: &mut egui::Ui, m: &ModelView, motor: Option<usize>, act: &mut UiActions) {
    let real = m.model.real.as_deref();
    let unit = real.and_then(|r| r.electrics.supplies.first()).map(|s| (s.unit.id.to_string(), s.unit.name.clone()));
    let text = match &unit {
        Some((_, name)) => format!("On · {name}"),
        None if real.is_some() => "On".to_string(),
        None => "Ideal speed".to_string(),
    };
    let f = Fold::new("real-motors", "Real motors").topic("real-motors")
        .summary(&text)
        .tick(if real.is_some() { Tick::On } else { Tick::Off }, if real.is_some() { "Untick: the motors turn at the speed set, whatever the load" } else { "Tick: the motors have torque, slow under load and stall" })
        .show(ui, |ui| {
            let Some(r) = real else {
                kit::hint(ui, None, "Ticked, every motor in the model has its real torque: it slows under load and stalls, fed by a power unit. For this session: it is not saved with the model.");
                return;
            };
            let units = crate::real_motors::data().as_ref().map(|d| d.power.units.clone()).unwrap_or_default();
            let current = unit.as_ref().map(|(id, _)| id.clone()).unwrap_or_default();
            ui.horizontal(|ui| {
                ui.add_sized([44.0, 18.0], egui::Label::new(egui::RichText::new("Power").size(theme::size::LABEL).color(P.text_weak)));
                let shown = units.iter().find(|u| u.id == current).map_or(current.clone(), |u| u.name.clone());
                egui::ComboBox::from_id_salt("mech-panel-power").selected_text(shown).show_ui(ui, |ui| {
                    for u in &units {
                        if ui.selectable_label(u.id == current, &u.name).clicked() && u.id != current {
                            act.controls.real = Some((true, Some(u.id.to_string())));
                        }
                    }
                });
            });
            if let Some(t) = motor.and_then(|i| r.motor(i)) {
                let line = format!("{:+.0} rpm · {:.1} N·cm · {:.2} A · {:+.1} V", t.rpm, t.ncm, t.amps, t.volts);
                match (t.tripped, t.stalled) {
                    (true, _) => kit::text(ui, format!("{line} · cut out"), P.error),
                    (_, true) => kit::text(ui, format!("{line} · stalled"), P.error),
                    _ => kit::text(ui, line, P.text_weak),
                };
            }
            kit::hint(ui, None, "For every motor in the model, and for this session: it is not saved with the model.");
        });
    if let Some(tick) = f.ticked {
        act.controls.real = Some((tick, None));
    }
}

/// The whole model's switches (gravity, contacts, gear teeth, the collision check, the floor,
/// Real motors), each a fold with a tick, and a count of what was set by hand.
fn switches(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let ov = &c.overrides;

    // One switch: `needs` is what must be on first, when it is not.
    let mut switch = |ui: &mut egui::Ui,
                      id: &str,
                      title: &str,
                      on: bool,
                      needs: Option<&str>,
                      text: (&str, &str),
                      hint: &str,
                      set: &dyn Fn(&mut Overrides, bool)| {
        let (tick, tip) = match (on, needs) {
            (true, _) => (Tick::On, "Untick: off"),
            (false, None) => (Tick::Off, "Tick: on"),
            (false, Some(why)) => (Tick::Locked(false), why),
        };
        let topic = match id {
            "gravity" | "contacts" | "teeth" => "gravity",
            "interference" => "interference",
            "floor" => "floor",
            _ => "selection-pane",
        };
        let f = Fold::new(("model", id), title).topic(topic).summary(if on { text.0 } else { text.1 }).tick(tick, tip).show(ui, |ui| {
            kit::hint(ui, None, hint);
            if let Some(why) = needs.filter(|_| !on) {
                kit::hint(ui, None, why);
            }
        });
        if let Some(v) = f.ticked {
            let mut out = ov.clone();
            set(&mut out, v);
            act.connections_set = Some(out);
        }
    };
    let gravity = ov.gravity.is_some();
    switch(
        ui,
        "gravity",
        "Gravity",
        gravity,
        None,
        ("Parts have weight", "Off"),
        "Parts get their weight once something moves them (a motor, air, your drag, what they hang from): then they swing, fall and settle. Nothing falls as the model starts. A part's Weight fold sets it for that part. Unticking it unticks Contacts and Gear teeth too. Saved in the model (GRAVITY on).",
        &|o, v| o.set_gravity(v),
    );
    switch(
        ui,
        "contacts",
        "Contacts",
        ov.contacts_live,
        None,
        ("Parts stop each other", "Off"),
        "With gravity, every part stops against what it runs into and slides along it (a pawl on its wheel, a lever on its catch). A part's Contacts fold leaves that part out. Ticking it ticks Gravity too; unticking it unticks Gear teeth. Saved in the model (CONTACTS on).",
        &|o, v| o.set_contacts_live(v),
    );
    switch(
        ui,
        "teeth",
        "Gear teeth",
        ov.teeth,
        None,
        ("Teeth catch pawls", "Off"),
        "A part resting on a gear's teeth sits in a gap: a pawl trailing its pin catches the wheel. Ticking it ticks Gravity and Contacts too. Saved in the model (TEETH on).",
        &|o, v| o.set_teeth(v),
    );
    switch(
        ui,
        "interference",
        "Collision check",
        ov.interference,
        None,
        ("Checked while playing", "Off"),
        "Parts only motors move that pass through each other are listed in Problems while the model plays. Saved in the model (INTERFERENCE on).",
        &|o, v| o.interference = v,
    );
    // A model with wheels can stand on a floor instead of a fixed frame (plan `sim-engine.md`,
    // SE9). Worked out once for the model as it is, as the Physics tab does.
    let wheels = {
        let id = egui::Id::unique("wheels for the floor").with((c.parts.len(), c.graph.clusters.len()));
        ui.data(|d| d.get_temp::<(bool, bool)>(id))
            .unwrap_or_else(|| {
                let v = (kb_connect::floor(&c.parts, &c.graph).is_some(), !kb_connect::tyres(&c.parts).is_empty());
                ui.data_mut(|d| d.insert_temp(id, v));
                v
            })
            .0
    };
    let standing = mech.floor.is_some();
    switch(
        ui,
        "floor",
        "Floor",
        ov.floor,
        (!wheels).then_some("It needs wheels to stand on."),
        (if standing { "Stands on its wheels" } else { "On, but it stays on its stand" }, "Fixed frame"),
        "Ticked, the model stands on a flat floor under its lowest wheel instead of having a fixed frame: it has weight, its wheels roll, and a driven wheel moves it along. With anything but wheels at the floor it stays on its stand, and Problems says what touches. Saved in the model (FLOOR).",
        &|o, v| o.floor = v,
    );
    // On the floor: the path its wheels keep to, drawn in the view.
    if ov.floor || !ov.path.is_empty() {
        let text = crate::path_draw::summary(m);
        Fold::new(("model", "floor-path"), "Path on the floor")
            .topic("floor")
            .summary(&text)
            .tag((!ov.path.is_empty()).then_some("yours"))
            .show(ui, |ui| crate::path_draw::fold_body(ui, m, act));
    }
    if !mech.motors.is_empty() {
        real_motors(ui, m, None, act);
    }

    // What was set by hand, by kind.
    let counts: Vec<(&str, usize)> = [
        ("Joints", ov.joints.len()),
        ("Gear meshes", ov.meshes.len()),
        ("Fixed ratios", ov.ratios.len()),
        ("Limits", ov.limits.len()),
        ("Loop play", ov.plays.len()),
        ("Stops", ov.contacts.len()),
        ("Pairs passing through", ov.contacts_off.len()),
        ("Cams switched off", ov.cams_off.len()),
        ("Weights", ov.weights.len()),
        ("Parts left out of contacts", ov.no_contacts.len()),
        ("Clutches locked", ov.clutches_locked.len()),
        ("Frame", usize::from(!ov.ground.is_empty())),
        ("Floor path", usize::from(!ov.path.is_empty())),
        ("Groups resting", ov.rest.len()),
    ]
    .into_iter()
    .filter(|&(_, n)| n > 0)
    .collect();
    let total: usize = counts.iter().map(|&(_, n)| n).sum();
    let text = match total {
        0 => "Nothing: all as the app found it".to_string(),
        1 => "1 change".to_string(),
        n => format!("{n} changes"),
    };
    Fold::new("model-yours", "Set by hand").topic("selection-pane").summary(&text).tag((total > 0).then_some("yours")).show(ui, |ui| {
        if counts.is_empty() {
            kit::hint(ui, None, "Every joint, gear and limit is as the app found it. What you change on a part is counted here.");
            return;
        }
        kit::props(ui, "model-yours", counts.iter().map(|&(what, n)| (what, kit::Val::Text(n.to_string()))).collect());
        // Each one, with where it is set, Select and Undo: a setting between two bodies once.
        let scene = &m.model.loaded.scene;
        let mut list: Vec<kb_sim::explain::Setting> = Vec::new();
        for b in 0..mech.bodies.len() as u32 {
            for s in kb_sim::explain::settings(scene, c, mech, b, label) {
                let pair = |x: &kb_sim::explain::Setting| (x.part.min(x.other.unwrap_or(x.part)), x.part.max(x.other.unwrap_or(x.part)));
                if !list.iter().any(|x| x.kind == s.kind && pair(x) == pair(&s) && x.text == s.text) {
                    list.push(s);
                }
            }
        }
        if !list.is_empty() {
            kit::gap(ui);
            kit::hint(ui, None, "Each change: Select shows what it is set on, Undo takes it away.");
            egui::ScrollArea::vertical().id_salt("model-yours-list").max_height(320.0).show(ui, |ui| {
                for (k, s) in list.iter().enumerate() {
                    crate::why_ui::setting_row(ui, m, k, s, label, act);
                }
            });
        }
    });
    ui.spacing_mut().item_spacing.y = theme::space::S;
}

/// The fold of a link that is neither a joint nor a mesh: what the part is fixed to, a fixed
/// ratio, a chain, a cam. Returns whether `l` is one.
fn other_fold(
    ui: &mut egui::Ui,
    m: &ModelView,
    c: &ConnView,
    p: u32,
    l: &Link,
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) -> bool {
    let title = match l.target {
        Target::Ratio(_) => "Ratio",
        Target::Chain(_) => "Chain",
        Target::Cam(..) => "Cam",
        Target::Rigid => "Fixed",
        _ => return false,
    };
    let text = crate::joint_ui::sentence(c, p, l, label);
    let colour = links::kind_colour(l.badge);
    // A cam is switched off by its tick: that is saved (`CAM … off`), so Find cams leaves it off.
    let cam_off = match l.target {
        Target::Cam(a, b) => Some(c.overrides.cams_off.contains(&(a, b))),
        _ => None,
    };
    let salt = format!("{:?}", l.target);
    let mut fold = Fold::new(("other", p, salt), title)
        .summary(&text)
        .topic(if matches!(l.target, Target::Cam(..)) { "cams" } else { "edit-connections" })
        .dot(if l.badge == Badge::Removed { Dot::Ring(colour) } else { Dot::Fill(colour) })
        .tag((l.edited || cam_off == Some(true)).then_some("yours"));
    fold = match cam_off {
        Some(true) => fold.tick(Tick::Off, "Tick: the turning part pushes the other again"),
        Some(false) => {
            fold.tick(Tick::On, "Untick: the turning part no longer pushes the other. It stays off when cams are looked for again.")
        }
        None => fold,
    };
    let f = fold.show(ui, |ui| match l.target {
            Target::Ratio(q) => links::ratio_menu(ui, c, p, q, label, act),
            Target::Cam(a, b) => links::cam_menu(ui, m, c, (a, b), label, act),
            Target::Rigid => links::rigid_menu(ui, c, p, egui::Pos2::ZERO, label, act),
            _ => {
                kit::hint(ui, None, "Found from the chain's links: both wheels turn at the inverse ratio of their teeth. Change it by moving or removing the chain.");
            }
        });
    if let Some(&q) = l.partners.first() {
        mark(ui, &f, crate::joint_ui::Hover { axis: l.axis, partner: c.inst_of[q as usize] as usize }, act);
    }
    if let (Some(on), Target::Cam(a, b)) = (f.ticked, l.target) {
        act.connections_set = Some(kb_sim::connect_to::with_cam(&c.overrides, (a, b), on));
    }
    true
}

/// The whole model, under what is selected and alone with nothing selected: its switches, what
/// was set by hand, and its lists, each in a fold: every link, the limits and stops, what is
/// simulated, the checks. `physics`, `limits` and `checks` draw the last three.
#[allow(clippy::too_many_arguments)]
pub fn model(
    ui: &mut egui::Ui,
    m: &ModelView,
    selected: bool,
    name: &dyn Fn(u32) -> String,
    physics: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    limits: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    checks: &mut dyn FnMut(&mut egui::Ui, &mut UiActions),
    act: &mut UiActions,
) {
    if selected {
        ui.add_space(theme::space::XL);
        ui.separator();
    }
    kit::title(
        ui,
        "The model",
        if selected { "For the whole model, whatever is selected." } else { "Nothing selected. Click a part for what it accepts." },
        |_| {},
    );
    kit::gap(ui);
    kit::section(ui, "Mechanism", None, |_| {}).on_hover_text("What holds for the whole model. Ticked: on.");
    ui.spacing_mut().item_spacing.y = theme::space::S;
    match m.model.mech.as_deref().filter(|_| m.model.conn.is_some() && !m.model.conn_busy()) {
        Some(mech) => switches(ui, m, mech, name, act),
        None => {
            kit::hint(ui, None, "The model's switches show once its mechanism is worked out.");
        }
    }
    ui.add_space(theme::space::L);
    kit::section(ui, "Lists", None, |_| {}).on_hover_text("Everything in the model of a kind, to find and change");
    ui.spacing_mut().item_spacing.y = theme::space::S;
    Fold::new("model-links", "Links")
        .topic("edit-connections")
        .summary("Every link, by kind")
        .show(ui, |ui| crate::mechanics_ui::all_links(ui, m, name, act));
    let n = m.model.mech.as_deref().map_or(0, |x| x.limits.len());
    let stops = m.model.conn.as_ref().map_or(0, |c| c.overrides.contacts.len());
    Fold::new("model-limits", "Limits")
        .topic("simulate")
        .summary(&format!("{n} limit{}, {stops} stop{}", if n == 1 { "" } else { "s" }, if stops == 1 { "" } else { "s" }))
        .show(ui, |ui| limits(ui, act));
    Fold::new("model-simulated", "What is simulated")
        .topic("simulate")
        .summary("Gears, cams, springs, contacts, air")
        .show(ui, |ui| physics(ui, act));
    let problems = crate::listed_problems(m).count()
        + usize::from(!m.missing.is_empty())
        + usize::from(crate::pneumatic_convert::offered(m))
        + usize::from(m.loose_sets > 0)
        + usize::from(m.flex_axle_sets > 0);
    let text = match problems {
        0 => "No problems".to_string(),
        1 => "1 problem".to_string(),
        n => format!("{n} problems"),
    };
    Fold::new("model-checks", "Checks").topic("problems").summary(&text).show(ui, |ui| checks(ui, act));
    ui.spacing_mut().item_spacing.y = theme::space::S;
}

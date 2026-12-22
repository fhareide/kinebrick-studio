//! The Physics tab's (Mechanics pane) list of what is simulated (plan `mechanism-coverage.md`, phase 3):
//! grouped and collapsible, each group with a count, each row naming its parts with a switch. A
//! row lights its parts up in the view while the pointer is on it. Switches change the model's
//! connection overrides (one undo step each), as Edit connections does.

use crate::UiActions;
use crate::help::HelpExt as _;
use crate::joint_ui::Hover;
use crate::view::ModelView;
use kb_connect::{GearMesh, MeshKind, MeshOverride, Overrides};
use kb_mech::Mechanism;
use kb_sim::conn_view::ConnView;
use kb_sim::inferred::{Kind, Source};

/// Both orders of a part pair, for comparing pairs either way round.
fn same(x: (u32, u32), y: (u32, u32)) -> bool {
    x == y || x == (y.1, y.0)
}

/// A group: its title with the count, closed until opened.
fn group(ui: &mut egui::Ui, title: &str, n: usize, body: impl FnOnce(&mut egui::Ui)) {
    let header = egui::CollapsingHeader::new(format!("{title} · {n}")).id_salt(("simulated", title)).default_open(false);
    if n == 0 {
        ui.add_enabled_ui(false, |ui| {
            header.show(ui, |_| {});
        });
    } else {
        header.show(ui, body);
    }
}

/// One row: a switch (`Some(on)`) or none, and the text; hovering it lights up `parts`. True when
/// the switch was flipped.
fn row(ui: &mut egui::Ui, c: &ConnView, switch: Option<bool>, text: &str, parts: &[u32], act: &mut UiActions) -> bool {
    let mut flipped = false;
    let resp = ui
        .horizontal(|ui| {
            if let Some(mut on) = switch {
                flipped = ui.checkbox(&mut on, "").on_hover_text(if on { "Switch it off" } else { "Switch it on" }).changed();
            }
            ui.label(text);
        })
        .response;
    if resp.hovered()
        && let Some(&p) = parts.last()
    {
        act.connection_hover = Some(Hover { axis: None, partner: c.inst_of[p as usize] as usize });
    }
    flipped
}

/// The ratio `r` for reading ("1 : 3", "3 : 1").
fn ratio(r: f64) -> String {
    if r.abs() >= 1.0 { format!("{} : 1", crate::links::short(r.abs())) } else { format!("1 : {}", crate::links::short(1.0 / r.abs())) }
}

/// The overrides with mesh `g` switched off (or, one added by hand, removed).
fn mesh_off(ov: &Overrides, g: &GearMesh) -> Overrides {
    let mut out = ov.clone();
    out.meshes.retain(|o| !(same((o.a.0, o.b.0), (g.a.0, g.b.0))));
    if !g.forced {
        out.meshes.push(MeshOverride { a: g.a, b: g.b, on: false });
    }
    out
}

/// The list: gears, chains and bands, cams, springs and actuators, stops and limits, gravity and
/// contacts.
pub fn simulated(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let ov = &c.overrides;
    let body_part = |b: u32| mech.bodies.get(b as usize).and_then(|x| x.parts.first().copied());
    ui.add_space(4.0);
    simulation(ui, m, c, act);
    if ov.gravity.is_some() {
        ui.add_space(4.0);
        parts_physics(ui, mech, c, act);
    }
    ui.add_space(4.0);
    ui.label(egui::RichText::new("What is simulated").strong());
    // Where each row comes from (`kb_sim::inferred`, made with the mechanism): found from the
    // parts, set by hand, from a helper, switched off.
    let table = &m.model.inferred;
    let sources: std::collections::HashMap<(Kind, u32, u32), Source> = table
        .iter()
        .filter_map(|i| match i.parts[..] {
            [a, b, ..] => Some(((i.kind, a.min(b), a.max(b)), i.source)),
            _ => None,
        })
        .collect();
    let from = |kinds: &[Kind], a: u32, b: u32| {
        kinds.iter().find_map(|&k| sources.get(&(k, a.min(b), a.max(b)))).map_or_else(String::new, |s| format!(" · {}", s.label()))
    };
    if !table.is_empty() {
        let n = |s: Source| table.iter().filter(|i| i.source == s).count();
        let mut parts = vec![format!("{} found", n(Source::Found))];
        for s in [Source::ByHand, Source::Helper, Source::Off, Source::Connected] {
            if n(s) > 0 {
                parts.push(format!("{} {}", n(s), s.label()));
            }
        }
        ui.weak(parts.join(" · ")).on_hover_text(
            "Everything the simulation runs on, joints and limits included, by where it comes from. A report (--report) lists each one with an id.",
        );
    }

    // Gears: spur, bevel, worm and universal joints found, and those switched off.
    let gears: Vec<&GearMesh> = c
        .graph
        .meshes
        .iter()
        .filter(|g| matches!(g.kind, MeshKind::Spur | MeshKind::Bevel | MeshKind::Worm | MeshKind::UJoint | MeshKind::Knob))
        .collect();
    let gears_off: Vec<&MeshOverride> = ov.meshes.iter().filter(|o| !o.on).collect();
    group(ui, "Gears", gears.len() + gears_off.len() + mech.presses.len(), |ui| {
        for g in &gears {
            let kind = match g.kind {
                MeshKind::Bevel => "bevel",
                MeshKind::Worm => "worm",
                MeshKind::UJoint => "universal joint",
                MeshKind::Knob => "knob wheels",
                _ => "mesh",
            };
            let text = format!("{} · {} ({kind}, {}){}", name(g.a.0), name(g.b.0), ratio(g.ratio), from(&[Kind::Gear], g.a.0, g.b.0));
            if row(ui, c, Some(true), &text, &[g.a.0, g.b.0], act) {
                act.connections_set = Some(mesh_off(ov, g));
            }
        }
        // Gears modelled apart that mesh when pressed together (a gear on a sprung lever).
        for (pi, p) in mech.presses.iter().enumerate() {
            let now = if mech.press_engaged(pi) { "in mesh" } else { "apart" };
            let (a, b) = (p.gears[0].0, p.gears[1].0);
            let text = format!("{} · {} (meshes when pressed together, {} · {now})", name(a), name(b), ratio(p.coupling.ratio));
            row(ui, c, None, &text, &[a, b], act);
        }
        for o in &gears_off {
            let text = format!("{} · {} (off)", name(o.a.0), name(o.b.0));
            if row(ui, c, Some(false), &text, &[o.a.0, o.b.0], act) {
                let mut out = ov.clone();
                out.meshes.retain(|x| !same((x.a.0, x.b.0), (o.a.0, o.b.0)));
                act.connections_set = Some(out);
            }
        }
    });

    // Slip clutches: slipping now, and those locked so they never slip.
    let clutches = m.model.clutches();
    group(ui, "Slip clutches", clutches.len() + ov.clutches_locked.len(), |ui| {
        let at = kb_sim::clutch::slip_torque().map_or_else(String::new, |t| format!(", slips at {} N·cm", crate::links::short(t * 100.0)));
        for &(p, slipping) in &clutches {
            let text = format!("{} on its axle{at}{}", name(p), if slipping { " · Slipping" } else { "" });
            if row(ui, c, Some(true), &text, &[p], act) {
                let mut out = ov.clone();
                out.clutches_locked.push(p);
                act.connections_set = Some(out);
            }
        }
        for &p in &ov.clutches_locked {
            if row(ui, c, Some(false), &format!("{} (locked: never slips)", name(p)), &[p], act) {
                let mut out = ov.clone();
                out.clutches_locked.retain(|&x| x != p);
                act.connections_set = Some(out);
            }
        }
        ui.weak("Switched off, a clutch is locked: the train jams instead of slipping.");
    });

    // Chains and bands (and belts set by hand), and wheels driving each other by friction.
    let chains: Vec<&GearMesh> =
        c.graph.meshes.iter().filter(|g| matches!(g.kind, MeshKind::Chain(_) | MeshKind::Ratio | MeshKind::Friction)).collect();
    group(ui, "Chains, bands & friction", chains.len(), |ui| {
        for g in &chains {
            let kind = match g.kind {
                MeshKind::Chain(_) => "chain",
                MeshKind::Friction => "friction",
                _ => "fixed ratio",
            };
            let text = format!(
                "{} · {} ({kind}, {}){}",
                name(g.a.0),
                name(g.b.0),
                ratio(g.ratio),
                from(&[Kind::Chain, Kind::Ratio, Kind::Friction], g.a.0, g.b.0)
            );
            // A friction drive is found from the parts touching: it can be switched off.
            let switch = (g.kind == MeshKind::Friction).then_some(true);
            if row(ui, c, switch, &text, &[g.a.0, g.b.0], act) {
                act.connections_set = Some(mesh_off(ov, g));
            }
        }
        ui.weak("Change a chain or band with its helper; a fixed ratio in Edit connections.");
    });

    // Near misses closed for the simulation (the warnings in Problems apply them or leave them apart).
    let connected: Vec<&kb_sim::inferred::Item> = table.iter().filter(|i| i.source == Source::Connected).collect();
    if !connected.is_empty() {
        group(ui, "Connected for the simulation", connected.len(), |ui| {
            for i in &connected {
                row(ui, c, None, &i.what, &i.parts, act);
            }
            ui.weak("Parts a little off in the file, moved into place for the simulation. Apply one or leave it apart from its warning under Problems (the Checks fold).");
        });
    }

    // Cams, those switched off, and those saved that measure to nothing.
    let unmeasured = unmeasured_cams(m, mech, c);
    group(
        ui,
        "Cams",
        mech.cams.iter().filter(|k| !k.far && (k.step == 0.0 || k.side > 0.0)).count() + ov.cams_off.len() + unmeasured.len(),
        |ui| {
            for &(a, b) in &unmeasured {
                let track = kb_sim::track_cams::track_pair(mech, &c.graph.cluster_of, a, b).is_some();
                let chain = kb_sim::chain_cams::chain_pair(mech, &c.graph.cluster_of, a, b).is_some();
                let why = kb_sim::cams::why_not(mech, &c.graph.cluster_of, a, b, name).unwrap_or_else(|| {
                    if chain {
                        format!("{} doesn't meet {} as its chain goes round", name(a), name(b))
                    } else if track {
                        format!("{} doesn't meet {} as its cart passes", name(b), name(a))
                    } else {
                        format!("{} doesn't reach {} as it turns", name(a), name(b))
                    }
                });
                ui.horizontal(|ui| {
                    row(ui, c, None, &format!("{} · {}: no cam ({why})", name(a), name(b)), &[a, b], act);
                    if ui
                        .small_button("Remove")
                        .on_hover_text(
                            "Takes this saved cam out of the model and leaves it switched off, so Find cams does not put it back",
                        )
                        .clicked()
                    {
                        // Every line that names the two bodies, either way round; and off, which is
                        // what Find cams goes by.
                        let cl = &c.graph.cluster_of;
                        let bodies = |(x, y): (u32, u32)| (cl[x as usize], cl[y as usize]);
                        let mut out = ov.clone();
                        out.cams.retain(|&x| !same(bodies(x), bodies((a, b))));
                        out.track_cams.retain(|&x| !same(bodies(x), bodies((a, b))));
                        out.chain_cams.retain(|&x| !same(bodies(x), bodies((a, b))));
                        if !out.cams_off.iter().any(|&x| same(bodies(x), bodies((a, b)))) {
                            out.cams_off.push((a, b));
                        }
                        act.connections_set = Some(out);
                    }
                });
            }
            for k in &mech.cams {
                // A cam's far face is listed with it.
                if k.far {
                    continue;
                }
                // An indexing drive is two cams, a wall each side: one row.
                if k.step != 0.0 {
                    if k.side < 0.0 {
                        continue;
                    }
                    let text =
                        format!("{} steps {} on {:.0}° a turn (indexing)", name(k.parts.0), name(k.parts.1), k.step.abs().to_degrees());
                    if row(ui, c, Some(true), &text, &[k.parts.0, k.parts.1], act) {
                        act.connections_set = Some(kb_sim::connect_to::with_cam(ov, k.parts, false));
                    }
                    continue;
                }
                // A chain cam's link has a face each side, listed as one: it shoves the follower
                // over all that both faces reach.
                let reach = match &k.chain {
                    Some(ride) => {
                        let all = || k.profile.iter().chain(&ride.other).copied().filter(|v| !v.is_nan());
                        all().fold(f64::NEG_INFINITY, f64::max) - all().fold(f64::INFINITY, f64::min)
                    }
                    None => k.reach().map_or(0.0, |(lo, hi)| hi - lo),
                };
                let how = if mech.bodies[k.follower as usize].axis.is_some() {
                    format!("{:.0}°", reach.to_degrees())
                } else {
                    format!("{reach:.1} LDU")
                };
                let both = k.chain.is_none() && mech.cams.iter().any(|x| x.far && (x.cam, x.follower) == (k.cam, k.follower));
                let verb = if k.chain.is_some() {
                    "shoves"
                } else if k.travel.is_some() {
                    "tips"
                } else {
                    "lifts"
                };
                let passing = if k.chain.is_some() {
                    " as its chain goes round"
                } else if k.travel.is_some() {
                    " as its cart passes"
                } else {
                    ""
                };
                let text = format!(
                    "{} {verb} {}{passing} ({how}{})",
                    name(k.parts.0),
                    name(k.parts.1),
                    if both { ", held both sides" } else { "" }
                );
                if row(ui, c, Some(true), &text, &[k.parts.0, k.parts.1], act) {
                    act.connections_set = Some(kb_sim::connect_to::with_cam(ov, k.parts, false));
                }
            }
            for &(a, b) in &ov.cams_off {
                if row(ui, c, Some(false), &format!("{} · {} (off)", name(a), name(b)), &[a, b], act) {
                    act.connections_set = Some(kb_sim::connect_to::with_cam(ov, (a, b), true));
                }
            }
        },
    );
    make_cam(ui, m, mech, c, name, act);

    // Springs and actuators, as fitted.
    group(ui, "Springs, strings & actuators", mech.springs.len() + mech.ropes.len() + mech.screws.len(), |ui| {
        for (si, s) in mech.springs.iter().enumerate() {
            if s.slack && !s.anchors.is_empty() {
                // A rubber band pulling its anchors together.
                let names: Vec<String> = s.anchors.iter().map(|&p| name(p)).collect();
                let stretched = mech.spring_length(si) / s.rest.max(1e-9);
                let k = s.rate.map_or(0.0, |r| r.0);
                let text = format!("Band: {} (pulls, {k:.0} N/m, {:.0}% of its length)", names.join(" · "), stretched * 100.0);
                row(ui, c, None, &text, &s.anchors, act);
            } else if let (Some(a), Some(b)) = (body_part(s.a), body_part(s.b)) {
                row(ui, c, None, &format!("Spring: {} · {}", name(a), name(b)), &[a, b], act);
            }
        }
        for (ri, r) in mech.ropes.iter().enumerate() {
            let names: Vec<String> = r.anchors.iter().map(|&p| name(p)).collect();
            let slack = mech.rope_slack(ri);
            let how = if slack < 0.05 { "taut".to_string() } else { format!("slack by {slack:.0} LDU") };
            row(ui, c, None, &format!("String: {} ({how})", names.join(" · ")), &r.anchors, act);
        }
        for s in &mech.screws {
            if let (Some(a), Some(b)) = (body_part(s.input), body_part(s.rod)) {
                row(ui, c, None, &format!("Actuator: {} drives {}", name(a), name(b)), &[a, b], act);
            }
        }
        ui.weak("Change one with its helper (select it, K).");
    });

    // Air: what holds it and its pressure, each valve's setting.
    if let Some(net) = &mech.air {
        let rows = crate::air_view::rows(net, mech, name);
        group(ui, "Air", rows.len().saturating_sub(1), |ui| {
            for (text, parts) in &rows {
                row(ui, c, None, text, parts, act);
            }
            ui.weak("Pressures above the open air (bar). Work a valve by its lever; tubes go on with Tube (Shift+J).");
        });
    }

    // Gravity and the live contacts: the rule, the pairs that touched this run, those switched
    // off. A pair stays listed once it touched (a pawl clicking over teeth touches and lets go
    // many times a second; listed only while touching, the rows would blink), until the run stops.
    let gravity_on = ov.gravity.is_some();
    let touching: Vec<(u32, u32)> = {
        let now = (0..mech.stops.len()).filter(|&si| mech.live_stop(si)).map(|si| mech.stops[si].parts);
        let id = egui::Id::unique("touched this run").with(c.graph.cluster_of.len());
        let mut v: Vec<(u32, u32)> =
            if !m.model.playing && mech.stops.is_empty() { Vec::new() } else { ui.data(|d| d.get_temp(id)).unwrap_or_default() };
        v.extend(now);
        v.retain(|&p| !ov.contacts_off.iter().any(|&o| same(o, p)));
        v.sort_unstable();
        v.dedup();
        ui.data_mut(|d| d.insert_temp(id, v.clone()));
        v
    };
    let stuck = crate::stuck_ui::now(ui, m).len();
    group(ui, "Gravity & contacts", 1 + stuck + touching.len() + ov.contacts_off.len(), |ui| {
        ui.weak(match (gravity_on, ov.contacts_live) {
            (true, true) => "A part with weight stops against what it runs into; parts only motors move pass through each other.",
            (true, false) => {
                "Gravity without contacts: parts with weight swing and fall through what they meet; only named stops stop them."
            }
            _ => "No gravity: parts stay where they are put, and only named stops stop them.",
        });
        ui.weak("Set Weight and Contacts for many parts at once in the Selection pane: select them first (Ctrl+A, or Same part: Shift+G).");
        crate::stuck_ui::list(ui, m, name, act);
        for &(a, b) in &touching {
            if row(ui, c, Some(true), &format!("{} on {}", name(a), name(b)), &[a, b], act) {
                let mut out = ov.clone();
                out.contacts_off.push((a, b));
                act.connections_set = Some(out);
            }
        }
        for &(a, b) in &ov.contacts_off {
            if row(ui, c, Some(false), &format!("{} · {} pass through (off)", name(a), name(b)), &[a, b], act) {
                let mut out = ov.clone();
                out.contacts_off.retain(|&x| x != (a, b));
                act.connections_set = Some(out);
            }
        }
    });
}

/// The simulation's switches (each off until the model turns it on, saved as a line in it), and
/// **Find cams**. The costly ones are off by default, so a big model plays at once.
fn simulation(ui: &mut egui::Ui, m: &ModelView, c: &ConnView, act: &mut UiActions) {
    let ov = &c.overrides;
    ui.label(egui::RichText::new("Simulation").strong());
    ui.weak("The model's switches are the folds above: Gravity, Contacts, Gear teeth, Collision check, Floor, Real motors.");
    // A model with tyres and no frame set is offered the floor (plan `sim-engine.md`, SE9).
    let tyres = {
        let id = egui::Id::unique("wheels for the floor").with((c.parts.len(), c.graph.clusters.len()));
        ui.data(|d| d.get_temp::<(bool, bool)>(id))
            .unwrap_or_else(|| {
                let v = (kb_connect::floor(&c.parts, &c.graph).is_some(), !kb_connect::tyres(&c.parts).is_empty());
                ui.data_mut(|d| d.insert_temp(id, v));
                v
            })
            .1
    };
    let standing = m.model.mech.as_deref().is_some_and(|x| x.floor.is_some());
    if ov.floor && !standing {
        ui.weak("It stays on its stand: see Problems for what touches the floor.");
    } else if !ov.floor && tyres && ov.ground.is_empty() {
        ui.horizontal(|ui| {
            ui.weak("It has tyres and no frame set.");
            if ui.button("Put on the floor").on_hover_text("Lets it stand and drive on a floor under its tyres. Saved in the model (FLOOR); untick Floor in the Selection pane to take it back.").clicked() {
                let mut out = ov.clone();
                out.floor = true;
                act.connections_set = Some(out);
            }
        });
    }
    ui.horizontal(|ui| {
        let busy = m.model.find_all_cams && m.model.cams_job.is_some();
        if ui
            .add_enabled(!busy, egui::Button::new("Find cams"))
            .on_hover_text("Turns each part that could be a cam and measures what it pushes. The cams found are saved in the model (CAM lines): only those are measured when it loads.")
            .clicked()
        {
            act.find_cams = true;
        }
        if busy {
            ui.spinner();
            ui.weak("measuring…");
        } else if !ov.cams.is_empty() {
            ui.weak(format!("{} saved", ov.cams.len()));
        }
    });
}

/// Weight and contacts part by part: the parts set by hand, each kind a click from being
/// selected. They are set in the Selection pane.
fn parts_physics(ui: &mut egui::Ui, mech: &Mechanism, c: &ConnView, act: &mut UiActions) {
    let ov = &c.overrides;
    ui.label(egui::RichText::new("Weight and contacts per part").strong()).help("gravity");
    ui.weak("A part's weight and contacts are its Weight and Contacts folds (rows, for several parts).");
    // What was set by hand, by kind.
    let insts = |parts: &mut dyn Iterator<Item = u32>| -> std::collections::BTreeSet<usize> {
        parts.filter_map(|p| c.inst_of.get(p as usize).map(|&i| i as usize)).collect()
    };
    let body_parts = |p: u32| mech.bodies.get(c.graph.cluster_of[p as usize] as usize).map_or_else(Vec::new, |b| b.parts.clone());
    let weighed = |on: bool| insts(&mut ov.weights.iter().filter(|w| w.1 == on).flat_map(|w| body_parts(w.0)));
    let kinds = [
        ("left out of contacts", if ov.contacts_live { insts(&mut ov.no_contacts.iter().copied()) } else { Default::default() }),
        ("with weight Never", weighed(false)),
        ("with weight Always", weighed(true)),
    ];
    for (what, set) in kinds {
        if set.is_empty() {
            continue;
        }
        ui.horizontal(|ui| {
            ui.label(format!("{} part{} {what}", set.len(), if set.len() == 1 { "" } else { "s" }));
            if ui.small_button("Select them").clicked() {
                act.select_instances = Some(set.clone());
            }
        });
    }
}

/// The stops the model names (`CONTACT` lines), each with Remove: in the Mechanics pane's Limits
/// tab. One is added in the Selection pane, with its two parts selected.
pub fn stops(ui: &mut egui::Ui, c: &ConnView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let ov = &c.overrides;
    for &(a, b) in &ov.contacts {
        ui.horizontal_wrapped(|ui| {
            row(ui, c, None, &format!("{} · {}", name(a), name(b)), &[a, b], act);
            if ui.small_button("Remove").on_hover_text("They pass through each other again").clicked() {
                let mut out = ov.clone();
                out.contacts.retain(|&x| !same(x, (a, b)));
                act.connections_set = Some(out);
            }
        });
    }
    ui.weak("To add a stop, select the two parts (Shift+click) and tick Stop.");
}

/// The model's saved cams (one part pair for each pair of bodies) that measured to nothing, once
/// the measuring is done.
fn unmeasured_cams(m: &ModelView, mech: &Mechanism, c: &ConnView) -> Vec<(u32, u32)> {
    if !m.model.cams_found || m.model.cams_job.is_some() {
        return Vec::new();
    }
    let cl = &c.graph.cluster_of;
    let bodies = |(a, b): (u32, u32)| (cl[a as usize], cl[b as usize]);
    let mut out: Vec<(u32, u32)> = Vec::new();
    for &p in &c.overrides.cams {
        let (ba, bb) = bodies(p);
        let off = c.overrides.cams_off.iter().any(|&x| bodies(x) == (ba, bb));
        let measured = mech.cams.iter().any(|k| kb_sim::cams::under(mech, ba, k.cam) && kb_sim::cams::under(mech, bb, k.follower));
        if !off && !measured && !out.iter().any(|&x| bodies(x) == (ba, bb)) {
            out.push(p);
        }
    }
    out
}

/// What **Make cam** has to go on now: the parts that would be the driver (the selection, or the
/// links picked in *Edit chain*), the driver set, and what the selection makes with it.
pub struct CamPick {
    /// The instances that would be the driver.
    pub selection: Vec<usize>,
    /// Their names, and the set driver's (one part for each body).
    pub selected: String,
    pub driver: String,
    /// Whether parts other than the driver's are selected.
    pub followers: bool,
    /// The cams the selection makes with the driver, said in words, and why the others are none.
    pub made: Vec<String>,
    pub why: Vec<String>,
    /// The model's overrides with those cams, when there are any.
    pub overrides: Option<kb_connect::Overrides>,
}

impl CamPick {
    /// What is said when the cams are saved.
    pub fn note(&self) -> String {
        let skipped = if self.why.is_empty() { String::new() } else { format!(" Skipped: {}.", self.why.join("; ")) };
        format!("Cam saved: {}. It is measured now.{skipped}", self.made.join(", "))
    }
}

/// [`CamPick`] for the model as it is selected now.
pub fn cam_pick(m: &ModelView, mech: &Mechanism, c: &ConnView, name: &dyn Fn(u32) -> String) -> CamPick {
    let cl = &c.graph.cluster_of;
    // One part for each body among the instances `insts`.
    let bodies = |insts: &mut dyn Iterator<Item = usize>| -> Vec<u32> {
        let mut out: Vec<u32> = Vec::new();
        for p in insts.filter_map(|i| c.part_of.get(i).copied().flatten()) {
            if !out.iter().any(|&q| cl[q as usize] == cl[p as usize]) {
                out.push(p);
            }
        }
        out
    };
    let names = |ps: &[u32]| ps.iter().map(|&p| name(p)).collect::<Vec<_>>().join(", ");
    // In *Edit chain* the links are picked, not selected: those picked are what is selected here.
    let picked = crate::chain_ui::picked_instances(m);
    let selection: Vec<usize> = if picked.is_empty() { m.selection.iter().copied().collect() } else { picked };
    let selected = bodies(&mut selection.iter().copied());
    let driver = bodies(&mut m.cam_driver.iter().copied());
    let same_body = |x: (u32, u32), y: (u32, u32)| (cl[x.0 as usize], cl[x.1 as usize]) == (cl[y.0 as usize], cl[y.1 as usize]);
    let followers: Vec<u32> = selected.iter().copied().filter(|&p| !driver.iter().any(|&d| cl[d as usize] == cl[p as usize])).collect();
    let pairs: Vec<(u32, u32)> = driver.iter().flat_map(|&d| followers.iter().map(move |&f| (d, f))).collect();
    let mut new = Vec::new();
    let mut why = Vec::new();
    // A ramp beside a track and a part on a vehicle on it: a track cam.
    let track = |(d, f): (u32, u32)| kb_sim::track_cams::track_pair(mech, cl, d, f).is_some();
    // A link of a chain and a part beside it that turns or slides: a chain cam.
    let chain = |(d, f): (u32, u32)| kb_sim::chain_cams::can_pair(mech, cl, d, f);
    let says = |(d, f): (u32, u32)| {
        if chain((d, f)) {
            format!("{} shoves {} as its chain goes round", name(d), name(f))
        } else if track((d, f)) {
            format!("{} tips {} as it passes", name(d), name(f))
        } else {
            format!("{} drives {}", name(d), name(f))
        }
    };
    for &p in &pairs {
        if c.overrides.cams.iter().any(|&x| same_body(x, p)) {
            why.push(format!("{} already drives {}", name(p.0), name(p.1)));
        } else if let Some(w) = kb_sim::cams::why_not(mech, cl, p.0, p.1, name) {
            why.push(w);
        } else {
            new.push(p);
        }
    }
    let overrides = (!new.is_empty()).then(|| {
        let mut out = c.overrides.clone();
        out.cams_off.retain(|&x| !new.iter().any(|&p| same_body(x, p)));
        out.cams.extend(new.iter().copied());
        out.track_cams.extend(new.iter().copied().filter(|&p| track(p)));
        out.chain_cams.extend(new.iter().copied().filter(|&p| chain(p)));
        out
    });
    CamPick {
        selection,
        selected: names(&selected),
        driver: names(&driver),
        followers: !followers.is_empty(),
        made: new.iter().map(|&p| says(p)).collect(),
        why,
        overrides,
    }
}

/// What **Make cam** makes of a selection of two bodies: which one pushes.
pub enum CamOrder {
    /// The instances of the body that pushes (the rest of the selection is what it pushes).
    Driver(Vec<usize>),
    /// Either could push the other: the builder says which.
    Either,
}

/// **Make cam** with two parts selected (two bodies): the one that pushes, worked out from what
/// each can be. A chain link or a ramp beside a track pushes; otherwise the order that makes a
/// cam, when only one does. `None` when the selection isn't two bodies or neither order is a cam.
pub fn cam_order(mech: &Mechanism, c: &ConnView, insts: &[usize]) -> Option<CamOrder> {
    let cl = &c.graph.cluster_of;
    let parts: Vec<(usize, u32)> = insts.iter().filter_map(|&i| Some((i, c.part_of.get(i).copied().flatten()?))).collect();
    let mut bodies: Vec<u32> = Vec::new();
    for &(_, p) in &parts {
        if !bodies.iter().any(|&q| cl[q as usize] == cl[p as usize]) {
            bodies.push(p);
        }
    }
    let [a, b] = bodies[..] else { return None };
    let none = |_: u32| String::new();
    let ok = |d: u32, f: u32| kb_sim::cams::why_not(mech, cl, d, f, &none).is_none();
    let special = |d: u32, f: u32| kb_sim::chain_cams::can_pair(mech, cl, d, f) || kb_sim::track_cams::track_pair(mech, cl, d, f).is_some();
    let driver = match ((ok(a, b), special(a, b)), (ok(b, a), special(b, a))) {
        ((true, true), (_, false)) | ((true, _), (false, _)) => a,
        ((_, false), (true, true)) | ((false, _), (true, _)) => b,
        ((true, _), (true, _)) => return Some(CamOrder::Either),
        _ => return None,
    };
    Some(CamOrder::Driver(parts.iter().filter(|&&(_, p)| cl[p as usize] == cl[driver as usize]).map(|&(i, _)| i).collect()))
}

/// **Make cam**: the parts selected are set as the driver, then the parts selected next are what
/// it pushes. Each pair of bodies is saved as a `CAM` line (driver first) and measured.
fn make_cam(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, c: &ConnView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let pick = cam_pick(m, mech, c, name);
    if pick.driver.is_empty() {
        ui.horizontal(|ui| {
            let hint = if pick.selected.is_empty() {
                "Select the part that turns and pushes (a lobe, a crank with its pin), a ramp beside a track that tips a part on a passing cart, or a link of a chain that shoves a part as it goes round, then click".to_string()
            } else {
                format!("{} turns and pushes: select what it pushes next", pick.selected)
            };
            if ui.add_enabled(!pick.selected.is_empty(), egui::Button::new("Set cam driver")).on_hover_text(hint).clicked() {
                act.cam_driver = Some(pick.selection.clone());
            }
        });
        ui.weak("Make a cam by hand: select the part that turns and pushes (or a ramp beside a track, or a link of a chain), Set cam driver, then select what it pushes. Or right-click the part: Make cam.");
        return;
    }
    ui.label(format!("Cam driver: {}", pick.driver));
    ui.horizontal(|ui| {
        let hint = if pick.followers {
            let mut h = pick.made.clone();
            h.extend(pick.why.iter().map(|w| format!("Not a cam: {w}")));
            h.join("\n")
        } else {
            "Now select the parts the driver pushes".to_string()
        };
        if ui.add_enabled(pick.overrides.is_some(), egui::Button::new("Make cam")).on_hover_text(hint).clicked() {
            act.connections_set.clone_from(&pick.overrides);
            act.cam_driver = Some(Vec::new());
            act.cam_note = Some(pick.note());
        }
        if ui.small_button("Cancel").clicked() {
            act.cam_driver = Some(Vec::new());
        }
    });
    if !pick.followers {
        ui.weak("Select what the driver pushes (Shift+click for several), then Make cam.");
    } else if pick.overrides.is_none() {
        ui.weak(format!("Not a cam: {}", pick.why.join("; ")));
    }
}

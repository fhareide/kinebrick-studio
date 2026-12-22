//! The Selection pane's **What affects this part** (its body, its joints, what drives it, every
//! setting that applies to it and where each comes from) and, paused while playing, **Why did it
//! stop or fall?** (what holds it, what pushes it, with arrows in the view). Built on
//! [`kb_sim::explain`].

use crate::UiActions;
use crate::help::HelpExt;
use crate::kit::{self, Btn, Fold, Tone};
use crate::theme::P;
use crate::view::ModelView;
use kb_mech::{BodyId, Mechanism};
use kb_sim::explain::{self, Drive, Kind, PushKind, Support};

/// Whether the model is paused part way through a run: playing stopped with the parts moved.
pub fn paused(m: &ModelView) -> bool {
    !m.model.playing && m.model.mech.as_deref().is_some_and(|mech| mech.t > 0.0)
}

/// What the parts of body `b` rest on, where built and (paused) now: worked out once per body,
/// pose and set of overrides, as each builds a small collision world.
fn supports_cached(ui: &egui::Ui, m: &ModelView, mech: &Mechanism, b: BodyId, now: bool) -> Vec<Support> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let key = {
        use std::hash::{Hash, Hasher};
        let mut h = std::collections::hash_map::DefaultHasher::new();
        (b, now, c as *const _ as usize).hash(&mut h);
        format!("{:?}", c.overrides.no_contacts).hash(&mut h);
        format!("{:?}{:?}{}", c.overrides.contacts_off, c.overrides.contacts, c.overrides.contacts_live).hash(&mut h);
        if now {
            mech.t.to_bits().hash(&mut h);
        }
        h.finish()
    };
    let id = egui::Id::unique(("why supports", key));
    if let Some(v) = ui.data(|d| d.get_temp::<std::sync::Arc<Vec<Support>>>(id)) {
        return (*v).clone();
    }
    let poses = now.then_some(&mech.poses[..]);
    let v = explain::supports(&m.model.low, &m.model.loaded, c, mech, b, poses);
    // (Empty while the meshes are coming: asked again next frame.)
    if !m.model.low.iter().any(Option::is_none) {
        ui.data_mut(|d| d.insert_temp(id, std::sync::Arc::new(v.clone())));
    }
    v
}

/// **What affects this part**, for scene instance `sel`, and above it while paused, **Why did it
/// stop or fall?**.
pub fn fold(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, sel: usize, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()) else { return };
    let Some(p) = c.part_of.get(sel).copied().flatten() else { return };
    let b = c.graph.cluster_of[p as usize];
    let Some(body) = mech.bodies.get(b as usize) else { return };
    let scene = &m.model.loaded.scene;
    if paused(m) && b != mech.ground {
        why_fold(ui, m, mech, b, label, act);
    }
    let settings = explain::settings(scene, c, mech, b, label);
    let drives = explain::drives(scene, c, mech, &m.model.timeline, b);
    let summary = match settings.len() {
        0 => "No settings".to_string(),
        1 => "1 setting".to_string(),
        n => format!("{n} settings"),
    };
    let warn = settings.iter().any(|s| s.kind == Kind::ContactsOff && s.reach.copies() > 1);
    kit::gap(ui);
    let mut fold =
        Fold::new(("what affects", p), "What affects this part").topic("what-affects").summary(&summary).tag(warn.then_some("all copies"));
    // Open at first when a setting reaches every copy of a submodel: that is the surprise.
    if warn {
        fold = fold.open();
    }
    let f = fold.show(ui, |ui| {
        // Its body: the parts it moves with, shown in the view.
        let frame = b == mech.ground;
        let n = body.parts.len();
        sub(ui, "Body");
        ui.horizontal_wrapped(|ui| {
            let names: Vec<String> = body.parts.iter().take(3).map(|&q| label(q)).collect();
            let more = if n > 3 { format!(" and {} more", n - 3) } else { String::new() };
            let what =
                if frame { format!("The frame: {n} parts stand still together") } else { format!("#{b}: moves as one with {n} parts") };
            ui.label(egui::RichText::new(format!("{what} ({}{more})", names.join(", "))).size(12.0));
            let shown = m.links.as_ref().is_some_and(|l| l.body && l.focus == Some(sel));
            if ui
                .add(Btn::ghost(if shown { "Showing" } else { "Show in view" }).small())
                .on_hover_text("The parts it moves with, solid; the rest greyed")
                .clicked()
            {
                act.links_set =
                    Some(if shown { None } else { Some(crate::links::Mode { focus: Some(sel), body: true, ..Default::default() }) });
            }
        });
        let joints = explain::joints(c, mech, b, label);
        if !joints.is_empty() {
            sub(ui, "Joints");
            for j in joints.iter().take(6) {
                line(ui, j);
            }
            if joints.len() > 6 {
                line(ui, &format!("and {} more", joints.len() - 6));
            }
        }
        sub(ui, "Driven by");
        if drives.is_empty() {
            line(ui, if frame { "Nothing: the frame stands still" } else { "Nothing: it stays where it is built" });
        }
        for d in &drives {
            let text = d.text(label);
            ui.horizontal_wrapped(|ui| {
                ui.label(egui::RichText::new(format!("• {text}")).size(12.0));
                let pane = match d {
                    Drive::Motor { hub: Some(_), .. } => Some(crate::dock::Pane::Program),
                    Drive::Timeline { .. } | Drive::Motor { .. } | Drive::Speed(_) => Some(crate::dock::Pane::Timeline),
                    _ => None,
                };
                if let Some(pane) = pane
                    && ui.add(Btn::ghost("Show").small()).on_hover_text(format!("Open the {} pane", pane.title())).clicked()
                {
                    act.show_pane = Some(pane);
                }
                let part = match d {
                    Drive::Chain { from, .. } => Some(*from),
                    Drive::Carried { by } => Some(*by),
                    Drive::Cam { cam } => Some(*cam),
                    _ => None,
                };
                if let Some(q) = part
                    && ui.add(Btn::ghost("Select").small()).on_hover_text(format!("Select {}", label(q))).clicked()
                {
                    act.select_instances = Some(std::iter::once(c.inst_of[q as usize] as usize).collect());
                }
            });
        }
        sub(ui, "Settings");
        if settings.is_empty() {
            line(ui, "None: it moves as its connections and the model's physics make it");
        }
        for (k, s) in settings.iter().enumerate() {
            setting_row(ui, m, k, s, label, act);
        }
        // What it rests on where built, and whether that holds it.
        // (Paused, Why did it stop or fall? above says it.)
        if mech.spring_physics.as_ref().is_some_and(|ph| ph.gravity != glam::DVec3::ZERO) && !frame && !paused(m) {
            let rests = supports_cached(ui, m, mech, b, false);
            if !rests.is_empty() {
                sub(ui, "Rests on, where built");
                supports_view(ui, m, mech, b, &rests, label, act);
            }
        }
    });
    f.header.on_hover_text("Its body, its joints, what drives it, and every setting that applies to it, with where each is set");
}

/// A setting: what it does, where it comes from, and Select (every part it is set on) and Undo.
pub fn setting_row(ui: &mut egui::Ui, m: &ModelView, k: usize, s: &explain::Setting, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    let many = s.reach.copies() > 1;
    let tone = if s.kind == Kind::ContactsOff && many { Tone::Warn } else { Tone::Plain };
    kit::card(ui, false, |ui| {
        ui.spacing_mut().item_spacing.y = 2.0;
        let colour = if tone == Tone::Warn { P.warn } else { P.text };
        ui.label(egui::RichText::new(&s.text).size(12.0).color(colour)).help(match s.kind {
            Kind::ContactsOff | Kind::PassesThrough | Kind::Stop | Kind::Collide => "gravity",
            Kind::HubPort => "hubs",
            Kind::Limit => "selection-pane",
            _ => "selection-pane",
        });
        ui.label(egui::RichText::new(format!("{} line, {}", s.kind.word(), s.reach.phrase())).size(11.0).color(P.text_weak));
        ui.horizontal(|ui| {
            let insts: std::collections::BTreeSet<usize> = s.select.iter().map(|&q| c.inst_of[q as usize] as usize).collect();
            let tip = if many { format!("Select it in every copy ({})", insts.len()) } else { "Select the part it is set on".to_string() };
            if ui.add(Btn::ghost(if many { "Select all copies" } else { "Select" }).small()).on_hover_text(tip).clicked() {
                act.select_instances = Some(insts);
            }
            if let Some(o) = s.other
                && ui.add(Btn::ghost("Select the other").small()).on_hover_text(format!("Select {}", label(o))).clicked()
            {
                act.select_instances = Some(std::iter::once(c.inst_of[o as usize] as usize).collect());
            }
            let pane = match s.kind {
                Kind::HubPort => Some(crate::dock::Pane::Program),
                Kind::Limit => Some(crate::dock::Pane::Mechanics),
                _ => None,
            };
            if let Some(pane) = pane
                && ui.add(Btn::ghost("Show").small()).on_hover_text(format!("Open the {} pane", pane.title())).clicked()
            {
                act.show_pane = Some(pane);
            }
            if let Some(undo) = &s.undo {
                let tip = if many {
                    format!("Take this setting away: its line goes, so it no longer applies to any of the {} copies", s.reach.copies())
                } else {
                    "Take this setting away".to_string()
                };
                if ui.add(Btn::ghost("Undo").small()).on_hover_text(tip).clicked() {
                    act.connections_set = Some(undo.clone());
                    act.connection_note = Some(format!(
                        "{} taken away{}.",
                        s.text,
                        if many { format!(" from all {} copies of {}", s.reach.copies(), s.reach.file) } else { String::new() }
                    ));
                }
            }
        });
        let _ = k;
    });
}

/// Names with how many of each ("11458 Plate 1 x 2 (2), 87079 Tile 2 x 4 and 3 more").
fn names(parts: &[u32], label: &dyn Fn(u32) -> String) -> String {
    let mut seen: Vec<(String, usize)> = Vec::new();
    for &p in parts {
        let n = label(p);
        match seen.iter_mut().find(|(x, _)| *x == n) {
            Some(e) => e.1 += 1,
            None => seen.push((n, 1)),
        }
    }
    let shown: Vec<String> = seen.iter().take(4).map(|(n, k)| if *k > 1 { format!("{n} ({k})") } else { n.clone() }).collect();
    let more = seen.len().saturating_sub(4);
    if more > 0 { format!("{} and {more} more", shown.join(", ")) } else { shown.join(", ") }
}

/// What the parts of body `b` (and what hangs from it) rest on, grouped by why they don't stop
/// each other, each group with a button to put that right (on every copy).
fn supports_view(
    ui: &mut egui::Ui,
    m: &ModelView,
    mech: &Mechanism,
    b: BodyId,
    list: &[Support],
    label: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let Some(c) = &m.model.conn else { return };
    let scene = &m.model.loaded.scene;
    let ov = &c.overrides;
    let moving: Vec<u32> = (0..mech.bodies.len() as BodyId)
        .filter(|&x| {
            let mut y = Some(x);
            while let Some(z) = y {
                if z == b {
                    return true;
                }
                y = mech.bodies[z as usize].parent;
            }
            false
        })
        .flat_map(|x| mech.bodies[x as usize].parts.iter().copied())
        .collect();
    let dedup = |mut v: Vec<u32>| {
        v.sort_unstable();
        v.dedup();
        v
    };
    let ons = |f: &dyn Fn(&Support) -> bool| dedup(list.iter().filter(|s| f(s)).map(|s| s.on).collect());
    // They stop each other.
    let held = ons(&|s| s.off.is_none());
    if !held.is_empty() {
        line(ui, &format!("Rests on {}: they stop each other", names(&held, label)));
    }
    // Its own parts left out of the contacts.
    let own = |s: &Support| matches!(s.off, Some(explain::Off::PartOff(q)) if moving.contains(&q));
    let through = ons(&own);
    if !through.is_empty() {
        let off: Vec<u32> = dedup(
            list.iter()
                .filter(|s| own(s))
                .filter_map(|s| match s.off {
                    Some(explain::Off::PartOff(q)) => Some(q),
                    _ => None,
                })
                .collect(),
        );
        let all_off: Vec<u32> = moving.iter().copied().filter(|q| ov.no_contacts.contains(q)).collect();
        let spread = explain::spread(scene, c, &all_off);
        let first = off.first().copied().unwrap_or(b);
        let who = if all_off.len() > 1 { format!("{} and {} more of its parts", label(first), all_off.len() - 1) } else { label(first) };
        ui.label(
            egui::RichText::new(format!("• Contacts are off for {who}, so it passes through {}", names(&through, label)))
                .size(12.0)
                .color(P.warn),
        );
        let place = match spread.copies {
            0 | 1 => "NOCONTACTS lines".to_string(),
            n => format!("NOCONTACTS lines on parts of {}, which the model places {n} times: every copy has them", spread.files.join(", ")),
        };
        ui.label(egui::RichText::new(place).size(11.0).color(P.text_weak));
        let what =
            if spread.copies > 1 { format!("Contacts on again (all {} copies)", spread.copies) } else { "Contacts on again".to_string() };
        if ui
            .add(Btn::secondary(&what).small())
            .on_hover_text("Its parts stop against what they run into again: the NOCONTACTS lines for them go")
            .help("what-affects")
            .clicked()
        {
            let mut out = ov.clone();
            out.no_contacts.retain(|q| !spread.parts.contains(q));
            act.connections_set = Some(out);
            act.connection_note = Some(format!(
                "Contacts on again for {} parts{}.",
                spread.parts.len(),
                if spread.copies > 1 { format!(" in all {} copies of {}", spread.copies, spread.files.join(", ")) } else { String::new() }
            ));
        }
    }
    // What it rests on, left out of the contacts.
    let other = |s: &Support| matches!(s.off, Some(explain::Off::PartOff(q)) if !moving.contains(&q));
    let theirs = ons(&other);
    if !theirs.is_empty() {
        let r = explain::reach(scene, c, theirs[0]);
        ui.label(
            egui::RichText::new(format!("• Contacts are off for {}, which it rests on: it passes through", names(&theirs, label)))
                .size(12.0)
                .color(P.warn),
        );
        ui.label(egui::RichText::new(format!("NOCONTACTS, {}", r.phrase())).size(11.0).color(P.text_weak));
    }
    let pairs = ons(&|s| s.off == Some(explain::Off::Pair));
    if !pairs.is_empty() {
        ui.label(egui::RichText::new(format!("• Set to pass through {} (CONTACT … off)", names(&pairs, label))).size(12.0).color(P.warn));
    }
    if list.iter().any(|s| s.off == Some(explain::Off::NoContacts)) {
        ui.label(
            egui::RichText::new("• The model's live contacts are off: nothing stops it but the stops it names").size(12.0).color(P.warn),
        );
    }
}

/// Paused: what holds the body and what pushes it, and what it rested on where built that no
/// longer holds it.
fn why_fold(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, b: BodyId, label: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (holds, pushes) = explain::why(mech, b, label);
    let built = supports_cached(ui, m, mech, b, false);
    let now = supports_cached(ui, m, mech, b, true);
    let passed: Vec<&Support> = built.iter().chain(&now).filter(|s| s.off.is_some()).collect();
    kit::gap(ui);
    let summary = if !passed.is_empty() {
        "It passes through what it rests on".to_string()
    } else if holds.is_empty() {
        "Nothing holds it".to_string()
    } else {
        format!("{} holding it", holds.len())
    };
    let f = Fold::new(("why stopped", b), "Why did it stop or fall?").topic("why-stopped").summary(&summary).open().show(ui, |ui| {
        sub(ui, "What holds it");
        if holds.is_empty() {
            line(ui, "Nothing holds it here now");
        }
        for h in &holds {
            line(ui, &h.text);
        }
        if !passed.is_empty() {
            sub(ui, "Why nothing holds it up");
            let all: Vec<Support> = passed.into_iter().cloned().collect();
            supports_view(ui, m, mech, b, &all, label, act);
        }
        sub(ui, "What pushes it");
        if pushes.is_empty() {
            line(ui, "Nothing pushes it now");
        }
        for p in &pushes {
            ui.horizontal(|ui| {
                let (r, _) = ui.allocate_exact_size(egui::vec2(10.0, 10.0), egui::Sense::hover());
                ui.painter().circle_filled(r.center(), 4.0, push_colour(p.kind));
                ui.label(egui::RichText::new(&p.text).size(12.0));
            });
        }
        kit::hint(ui, None, "The arrows in the view show each push where it acts. Play on to see it move again.");
    });
    f.header.on_hover_text("Paused part way through a run: what holds this part where it is, and what pushes it");
}

fn push_colour(k: PushKind) -> egui::Color32 {
    match k {
        PushKind::Motor => P.accent,
        PushKind::Gravity => egui::Color32::from_rgb(230, 170, 40),
        PushKind::Spring => egui::Color32::from_rgb(170, 110, 230),
        PushKind::Contact => egui::Color32::from_rgb(230, 80, 80),
    }
}

/// A small heading in the fold.
fn sub(ui: &mut egui::Ui, text: &str) {
    ui.add_space(4.0);
    ui.label(egui::RichText::new(text).size(11.0).strong().color(P.text_weak));
}

fn line(ui: &mut egui::Ui, text: &str) {
    ui.label(egui::RichText::new(format!("• {text}")).size(12.0));
}

/// Paused, one part selected: an arrow for each push on its body where it acts, labelled.
pub fn arrows(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &crate::OrbitCamera) {
    if !paused(m) || m.selection.len() != 1 {
        return;
    }
    let (Some(mech), Some(c), Some(sel)) = (m.model.mech.as_deref(), &m.model.conn, m.selected) else { return };
    let Some(p) = c.part_of.get(sel).copied().flatten() else { return };
    let b = c.graph.cluster_of[p as usize];
    if b == mech.ground {
        return;
    }
    let name = |q: u32| crate::part_name(None, m, q);
    let (_, pushes) = explain::why(mech, b, &name);
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let to_screen = |p: glam::DVec3| {
        let clip = vp * p.as_vec3().extend(1.0);
        (clip.w > 0.0).then(|| {
            let ndc = clip.truncate() / clip.w;
            egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height())
        })
    };
    let painter = ui.painter_at(rect);
    for (i, push) in pushes.iter().enumerate() {
        let (Some(a), Some(z)) = (to_screen(push.at), to_screen(push.at + push.dir * 20.0)) else { continue };
        let d = z - a;
        if d.length() < 1e-3 {
            continue;
        }
        let colour = push_colour(push.kind);
        let tip = a + d.normalized() * 70.0;
        // A contact pushes back on the part: its arrow ends at the point.
        let (from, to) = if push.kind == PushKind::Contact { (a - d.normalized() * 70.0, a) } else { (a, tip) };
        painter.circle_filled(if push.kind == PushKind::Contact { a } else { from }, 3.5, colour);
        painter.arrow(from, to - from, egui::Stroke::new(3.0, colour));
        let g = painter.layout_no_wrap(push.text.clone(), egui::FontId::proportional(12.0), P.overlay_label);
        let at = if push.kind == PushKind::Contact { from } else { to } + egui::vec2(6.0, -8.0 + 2.0 * i as f32);
        let bg = egui::Rect::from_min_size(at, g.size()).expand(3.0);
        painter.rect_filled(bg, 3.0, P.overlay_bg);
        painter.galley(at, g, P.overlay_label);
    }
}

/// The settings overlay's legend, at the view's top left (under the tools and the Select tool's
/// toggles): each colour, what it means and how many
/// parts have it. A click on a row selects those parts.
pub fn legend(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    let tags = explain::tags(&m.model.loaded.scene, c, m.model.mech.as_deref());
    egui::Area::new(ui.scope_id().with("settings legend")).fixed_pos(rect.left_top() + egui::vec2(12.0, 88.0)).show(ui.ctx(), |ui| {
        egui::Frame::new().fill(P.overlay_bg).corner_radius(6.0).inner_margin(8.0).show(ui, |ui| {
            ui.spacing_mut().item_spacing.y = 3.0;
            ui.label(egui::RichText::new("Settings").strong().size(12.0).color(P.overlay_label)).help("overlays");
            for t in explain::Tag::ALL {
                let parts: Vec<usize> =
                    tags.iter().enumerate().filter(|(_, x)| **x == Some(t)).map(|(p, _)| c.inst_of[p] as usize).collect();
                let [r, g, b] = t.rgb();
                let resp = ui
                    .horizontal(|ui| {
                        let (sw, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
                        ui.painter().rect_filled(sw, 2.0, egui::Color32::from_rgb(r, g, b));
                        let text = format!("{}  {}", t.label(), parts.len());
                        let colour = if parts.is_empty() { P.text_faint } else { P.overlay_label };
                        ui.add(egui::Label::new(egui::RichText::new(text).size(12.0).color(colour)).sense(egui::Sense::click()))
                    })
                    .inner;
                let resp = resp.on_hover_text(format!("{}\nClick: select these parts", t.tip()));
                if resp.clicked() && !parts.is_empty() {
                    act.select_instances = Some(parts.into_iter().collect());
                }
            }
            ui.horizontal(|ui| {
                let (sw, _) = ui.allocate_exact_size(egui::vec2(12.0, 12.0), egui::Sense::hover());
                ui.painter().rect_filled(sw, 2.0, egui::Color32::from_rgb(150, 150, 150));
                ui.label(egui::RichText::new("None of these").size(12.0).color(P.overlay_label));
            });
        });
    });
}

//! A driven part that doesn't follow its speed while playing ([`kb_sim::stuck`]): what holds it,
//! and fixes a click away. Shown over the viewport while it lasts, and in the Physics tab.

use crate::help::HelpExt;
use crate::view::ModelView;
use crate::{UiActions, theme};
use kb_sim::stuck::Stuck;

/// The parts stuck now that weren't dismissed this run.
pub fn now(ui: &egui::Ui, m: &ModelView) -> Vec<Stuck> {
    let Some(mech) = &m.model.mech else { return Vec::new() };
    let gone = dismissed(ui);
    let list = m.model.stuck.stuck(mech);
    if !m.model.playing {
        ui.data_mut(|d| {
            d.remove::<Vec<u32>>(gone_id());
            d.remove::<Vec<u32>>(shown_id());
        });
    }
    list.into_iter().filter(|s| !gone.contains(&s.body)).collect()
}

fn gone_id() -> egui::Id {
    egui::Id::unique("stuck dismissed")
}

fn dismissed(ui: &egui::Ui) -> Vec<u32> {
    ui.data(|d| d.get_temp(gone_id())).unwrap_or_default()
}

/// The stuck bodies already shown in X-ray this run (each is shown once, so the view is yours after).
fn shown_id() -> egui::Id {
    egui::Id::unique("stuck shown")
}

/// The parts of `s`'s pairs that catch, each once.
fn catching(s: &Stuck) -> Vec<u32> {
    let mut v: Vec<u32> = s.holds.iter().flat_map(|&(a, b)| [a, b]).collect();
    v.sort_unstable();
    v.dedup();
    v
}

/// Over the viewport, at its bottom left: the first part stuck. The parts that catch are shown in
/// X-ray (once, when it is first held), with a short note and the fix most likely wanted; the
/// other fixes are in the Physics tab.
pub fn banner(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let list = now(ui, m);
    let Some(s) = list.first() else { return };
    let mut shown: Vec<u32> = ui.data(|d| d.get_temp(shown_id())).unwrap_or_default();
    if !shown.contains(&s.body) {
        shown.push(s.body);
        ui.data_mut(|d| d.insert_temp(shown_id(), shown));
        act.xray_parts = Some(catching(s));
    }
    let width = (rect.width() - 200.0).clamp(240.0, 420.0);
    egui::Area::new(ui.scope_id().with("stuck banner"))
        // Above the key hints along the viewport's foot.
        .fixed_pos(egui::pos2(rect.left() + 12.0, rect.bottom() - 48.0))
        .pivot(egui::Align2::LEFT_BOTTOM)
        .show(ui.ctx(), |ui| {
            egui::Frame::new()
                .fill(theme::P.overlay_bg)
                .corner_radius(6.0)
                .inner_margin(10.0)
                .stroke(egui::Stroke::new(1.5, theme::P.warn))
                .show(ui, |ui| {
                    ui.set_max_width(width);
                    note(ui, m, s, name, act);
                    ui.horizontal(|ui| {
                        if list.len() > 1 {
                            ui.weak(format!("{} more stuck", list.len() - 1));
                        }
                        if ui.button("Dismiss").on_hover_text("Hide this until the run stops").clicked() {
                            let mut gone = dismissed(ui);
                            gone.push(s.body);
                            ui.data_mut(|d| d.insert_temp(gone_id(), gone));
                        }
                    });
                });
        });
}

/// The banner's note: what catches, in X-ray, and the suggested fix (let the pairs pass), with
/// the way back to X-ray.
fn note(ui: &mut egui::Ui, m: &ModelView, s: &Stuck, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (Some(c), Some(mech)) = (&m.model.conn, &m.model.mech) else { return };
    let driven = mech.bodies[s.body as usize].parts.first().map_or_else(|| format!("body #{}", s.body), |&p| name(p));
    ui.label(egui::RichText::new(format!("{driven} is held back")).strong().color(theme::P.warn));
    let (a, b) = s.holds[0];
    let more = if s.holds.len() > 1 { format!(" (and {} more)", s.holds.len() - 1) } else { String::new() };
    ui.label(format!("{} catches on {}{more}, shown in X-ray. If they only touch because the build is tight:", name(a), name(b)));
    ui.horizontal_wrapped(|ui| {
        let them = if s.holds.len() == 1 { "Let them pass through each other" } else { "Let these pass through each other" };
        if ui.button(them).on_hover_text("These pairs no longer stop each other (their contact is switched off)").clicked() {
            let same = |x: (u32, u32), p: (u32, u32)| x == p || x == (p.1, p.0);
            let mut o = c.overrides.clone();
            for &p in &s.holds {
                o.contacts.retain(|&x| !same(x, p));
                if !o.contacts_off.iter().any(|&x| same(x, p)) {
                    o.contacts_off.push(p);
                }
            }
            act.connections_set = Some(o);
        }
        if ui.button("Show again").on_hover_text("Selects the parts that catch, X-ray on, the camera on them").clicked() {
            act.xray_parts = Some(catching(s));
        }
    });
    ui.weak("More fixes: the What is simulated fold (Selection pane), Gravity & contacts.");
}

/// In the Physics tab: each part stuck, with its fixes.
pub fn list(ui: &mut egui::Ui, m: &ModelView, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    for s in now(ui, m) {
        ui.separator();
        body(ui, m, &s, name, act);
    }
}

/// The driven part's name, what holds it, and the fixes.
fn body(ui: &mut egui::Ui, m: &ModelView, s: &Stuck, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let (Some(c), Some(mech)) = (&m.model.conn, &m.model.mech) else { return };
    let driven = mech.bodies[s.body as usize].parts.first().map_or_else(|| format!("body #{}", s.body), |&p| name(p));
    // Held may be right (a ratchet's pawl holding its wheel), so it says what holds it and offers.
    ui.label(egui::RichText::new(format!("{driven} is held back")).strong().color(theme::P.warn));
    let pairs: Vec<String> = s.holds.iter().map(|&(a, b)| format!("{} on {}", name(a), name(b))).collect();
    ui.label(format!("It doesn't move at its speed. Holding it: {}. If it should move, try one of these:", pairs.join("; ")));
    // The part in the way: of the first pair, the one not on the driven part (else the first).
    let (a, b) = s.holds[0];
    let other = if c.graph.cluster_of[a as usize] == s.body { b } else { a };
    // To fix it by hand: the parts that catch, solid, with the rest see-through.
    if ui
        .button("Show in X-ray")
        .on_hover_text("Selects the parts that catch and turns X-ray on (Alt+X), so the rest is see-through and you can fix them by hand")
        .clicked()
    {
        act.xray_parts = Some(catching(s));
    }
    contact_fixes(ui, m, &s.holds, &[other], name, act);
}

/// Fixes for parts that touch and hold each other (`holds`, graph part pairs) where the touch may
/// be only a near miss in the build: let the pairs pass through each other, leave a part of
/// `parts` out of the contacts or take its weight away, or contacts off for the whole model.
pub fn contact_fixes(
    ui: &mut egui::Ui,
    m: &ModelView,
    holds: &[(u32, u32)],
    parts: &[u32],
    name: &dyn Fn(u32) -> String,
    act: &mut UiActions,
) {
    let (Some(c), Some(mech)) = (&m.model.conn, &m.model.mech) else { return };
    let ov = &c.overrides;
    let body_of = |p: u32| c.graph.cluster_of[p as usize];
    let set = |act: &mut UiActions, f: &dyn Fn(&mut kb_connect::Overrides)| {
        let mut out = ov.clone();
        f(&mut out);
        act.connections_set = Some(out);
    };
    let same = |x: (u32, u32), p: (u32, u32)| x == p || x == (p.1, p.0);
    ui.horizontal_wrapped(|ui| {
        let them = if holds.len() == 1 { "Let them pass through each other" } else { "Let these pass through each other" };
        if ui
            .button(them)
            .on_hover_text("These pairs no longer stop each other (their contact is switched off, and a stop named for them goes)")
            .clicked()
        {
            set(act, &|o| {
                for &p in holds {
                    o.contacts.retain(|&x| !same(x, p));
                    if !o.contacts_off.iter().any(|&x| same(x, p)) {
                        o.contacts_off.push(p);
                    }
                }
            });
        }
        for &p in parts {
            // Set on a part of a submodel placed several times, it reaches every copy: the
            // button says so before it is clicked.
            let body = [p];
            let spread = kb_sim::explain::spread(&m.model.loaded.scene, c, &body);
            let tip = match spread.warning(body.len()) {
                Some(w) => format!(
                    "This part passes through everything but the stops named for it and its own vehicle's parts (its Contacts set to Off in the Selection pane).

{w}"
                ),
                None => "This part passes through everything but the stops named for it and its own vehicle's parts (its Contacts set to Off in the Selection pane)".into(),
            };
            if ov.contacts_live
                && !ov.no_contacts.contains(&p)
                && ui.button(format!("No contacts for {}{}", name(p), spread.suffix())).on_hover_text(tip).help("what-affects").clicked()
            {
                let every = spread.parts.clone();
                set(act, &|o| {
                    o.no_contacts.retain(|q| !every.contains(q));
                    o.no_contacts.extend(every.iter().copied());
                });
                if spread.copies > 1 {
                    act.connection_note = Some(format!(
                        "Contacts off for {} parts, in all {} copies of {}.",
                        spread.parts.len(),
                        spread.copies,
                        spread.files.join(", ")
                    ));
                }
            }
            let pb = body_of(p);
            if pb != mech.ground
                && mech.weighs(pb)
                && ui
                    .button(format!("No weight for {}", name(p)))
                    .on_hover_text("Its body stays where it is put instead of falling onto what it rests on (its Weight set to Never)")
                    .clicked()
            {
                set(act, &|o| {
                    o.weights.retain(|&(q, _)| body_of(q) != pb);
                    o.weights.push((p, false));
                });
            }
        }
        if ov.contacts_live
            && ui
                .button("Turn contacts off")
                .on_hover_text("No part stops against what it runs into, but the stops the model names (the Limits fold)")
                .clicked()
        {
            set(act, &|o| o.contacts_live = false);
        }
    });
}

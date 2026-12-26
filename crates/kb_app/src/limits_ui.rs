//! The Mechanics pane's Limits tab: every limit in the mechanism, one row each. A bar shows the range and where
//! the joint is now (green, amber near an end, red at it), the text says why the limit is there,
//! and the range can be set: that writes a `LIMIT` line (Clear takes the line away again). Pointing
//! at a row, or clicking it, draws the range in the view: a fan for a turn, a bar for a slide. The
//! clicked limit's ends are handles in the view while the pane shows; a part dragged in drive mode
//! shows its joint's limits as it goes.

use crate::UiActions;
use crate::kit::{self, Btn, Dot, Row, Trailing};
use crate::theme;
use crate::view::ModelView;
use kb_connect::LimitOverride;
use kb_mech::Mechanism;
use kb_sim::limits_view::{LimitRow, RowKind, Shape};

/// A bound this close to the value (degrees or LDU) counts as reached.
const AT_END: f64 = 0.05;
/// Within this share of the range of an end, the bar turns amber.
const NEAR: f64 = 0.1;
/// Open ends of a bar or fan are drawn this far (degrees or LDU) past the value.
const OPEN: f64 = 90.0;

fn colour(r: &LimitRow) -> egui::Color32 {
    let span = if r.lo.is_finite() && r.hi.is_finite() { (r.hi - r.lo).abs() } else { OPEN };
    let gap = (r.value - r.lo).abs().min((r.hi - r.value).abs());
    if gap <= AT_END {
        theme::P.error
    } else if gap <= NEAR * span {
        theme::P.warn
    } else {
        egui::Color32::from_rgb(0x5a, 0xc8, 0x78)
    }
}

/// The shown range: open ends drawn [`OPEN`] past the value.
fn shown(r: &LimitRow) -> (f64, f64) {
    let lo = if r.lo.is_finite() { r.lo } else { r.value.min(r.hi) - OPEN };
    let hi = if r.hi.is_finite() { r.hi } else { r.value.max(r.lo) + OPEN };
    (lo, hi)
}

pub(crate) fn fmt(x: f64, turn: bool) -> String {
    if !x.is_finite() {
        return "free".into();
    }
    let unit = if turn { "°" } else { " LDU" };
    let r = (x * 10.0).round() / 10.0;
    let r = if r == 0.0 { 0.0 } else { r };
    format!("{}{unit}", crate::links::short(r))
}

/// The bar: the range, its open ends faded, and the value's mark.
fn bar(ui: &mut egui::Ui, r: &LimitRow) -> egui::Response {
    let (rect, resp) = ui.allocate_exact_size(egui::vec2(ui.available_width().max(60.0), 10.0), egui::Sense::click());
    let p = ui.painter_at(rect);
    let (lo, hi) = shown(r);
    let x = |v: f64| rect.left() + ((v - lo) / (hi - lo).max(1e-9)).clamp(0.0, 1.0) as f32 * rect.width();
    p.rect_filled(rect.shrink2(egui::vec2(0.0, 3.0)), 2.0, theme::P.text_weak.gamma_multiply(0.35));
    for (end, finite) in [(lo, r.lo.is_finite()), (hi, r.hi.is_finite())] {
        if finite {
            p.line_segment([egui::pos2(x(end), rect.top()), egui::pos2(x(end), rect.bottom())], egui::Stroke::new(2.0, theme::P.text));
        }
    }
    let c = colour(r);
    p.circle_filled(egui::pos2(x(r.value), rect.center().y), 4.5, c);
    resp
}

/// A `LIMIT` end this far off (degrees or LDU) is no end at all: what "free" writes.
fn far(turn: bool) -> f64 {
    if turn { 36000.0 } else { 1.0e5 }
}

/// Which limits the tab lists.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
enum Which {
    #[default]
    All,
    Yours,
    Found,
}

/// The Limits tab's filters, kept between frames.
#[derive(Debug, Clone, Default)]
struct Filter {
    which: Which,
    hidden: Vec<RowKind>,
    search: String,
}

const KINDS: [(RowKind, &str); 4] =
    [(RowKind::Angle, "Angle"), (RowKind::Slide, "Slide"), (RowKind::Stroke, "Stroke"), (RowKind::String, "String · drum · load")];

/// A row's title: what moves on what.
fn title(r: &LimitRow, name: &dyn Fn(u32) -> String) -> String {
    match r.kind {
        _ if r.string => format!("String {} to {}", name(r.other), name(r.moving)),
        RowKind::Angle => format!("{} on {}", name(r.moving), name(r.other)),
        RowKind::String if r.turn => format!("Drum {} on {}", name(r.moving), name(r.other)),
        RowKind::String => format!("Load {} on {}", name(r.moving), name(r.other)),
        _ => format!("{} along {}", name(r.moving), name(r.other)),
    }
}

/// The Limits tab: every limit in the model, yours (a `LIMIT` line) in bold and the ones the app
/// found grey with why they are there, grouped by kind. The clicked one opens: its bar, its range
/// to type (or tick free), and Reset to go back to what the app found.
pub fn pane(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    act.limits_shown = true;
    let rows = kb_sim::limits_view::rows(mech, c);
    let yours = rows.iter().filter(|r| r.set.is_some()).count();
    if !rows.is_empty() {
        ui.horizontal_wrapped(|ui| {
            ui.spacing_mut().item_spacing.x = theme::space::M;
            ui.label(egui::RichText::new(format!("{} limits", rows.len())).strong());
            ui.label(
                egui::RichText::new(format!("· {yours} yours · {} found by the app", rows.len() - yours))
                    .size(theme::size::LABEL)
                    .color(theme::P.text_weak),
            );
        });
    }
    kit::hint(ui, None, "To give a part a limit, select it and tick Limit.");
    if rows.is_empty() {
        kit::hint(ui, None, "Nothing in this model is limited: every joint turns or slides freely.");
    } else {
        list(ui, m, &rows, name, act);
    }
    // Two parts that stop against each other instead of passing through (CONTACT lines).
    kit::gap(ui);
    kit::section(ui, "Stops", Some(&c.overrides.contacts.len().to_string()), |_| {});
    crate::mechanism_ui::stops(ui, c, name, act);
}

/// The limits, grouped by kind, with the filters over them.
fn list(ui: &mut egui::Ui, m: &ModelView, rows: &[LimitRow], name: &dyn Fn(u32) -> String, act: &mut UiActions) {
    let Some(c) = &m.model.conn else { return };
    let id = egui::Id::unique("limit_filter");
    let mut f: Filter = ui.data(|d| d.get_temp(id)).unwrap_or_default();
    let whiches = [Which::All, Which::Yours, Which::Found];
    let at = whiches.iter().position(|&w| w == f.which).unwrap_or(0);
    if let Some(i) = kit::segmented(ui, "limit-which", &[("All", None), ("Yours", None), ("Found", None)], at, false) {
        f.which = whiches[i];
    }
    let chips: Vec<kit::Chip> = KINDS.iter().map(|(k, label)| kit::Chip::filter(*label, None, !f.hidden.contains(k))).collect();
    if let Some(i) = kit::chips(ui, "limit-kinds", &chips) {
        let k = KINDS[i].0;
        if f.hidden.contains(&k) {
            f.hidden.retain(|&x| x != k);
        } else {
            f.hidden.push(k);
        }
    }
    kit::search(ui, &mut f.search, "Search limits");
    ui.data_mut(|d| d.insert_temp(id, f.clone()));
    let needle = f.search.to_lowercase();
    let ov = &c.overrides;
    for (kind, label) in KINDS {
        if f.hidden.contains(&kind) {
            continue;
        }
        let shown: Vec<&LimitRow> = rows
            .iter()
            .filter(|r| r.kind == kind)
            .filter(|r| match f.which {
                Which::All => true,
                Which::Yours => r.set.is_some(),
                Which::Found => r.set.is_none(),
            })
            .filter(|r| needle.is_empty() || title(r, name).to_lowercase().contains(&needle) || r.why.to_lowercase().contains(&needle))
            .collect();
        if shown.is_empty() {
            continue;
        }
        ui.add_space(theme::space::L);
        kit::section(ui, label, Some(&shown.len().to_string()), |_| {});
        ui.spacing_mut().item_spacing.y = 1.0;
        for r in shown {
            let focused = m.limit_focus == Some(r.index);
            let mine = r.set.is_some();
            let at_end = colour(r) == theme::P.error;
            let range = if r.string {
                "string".to_string()
            } else if at_end {
                format!("at {}", fmt(r.value, r.turn))
            } else {
                format!("{} – {}", fmt(r.lo, r.turn), fmt(r.hi, r.turn))
            };
            let range = if mine || at_end { range } else { format!("{range} · found") };
            let text = title(r, name);
            let tint = at_end.then_some(egui::Color32::from_rgb(0xff, 0x8a, 0x7e));
            let head = ui.add(
                Row::new(&text).dot(Dot::Fill(colour(r))).strong(mine).weak(!mine).selected(focused).trailing(Trailing::Mono(range, tint)),
            );
            if head.clicked() {
                act.limit_pick = Some(if focused { None } else { Some(r.index) });
            }
            if head.hovered() {
                act.limit_hover = Some(r.index);
                act.connection_hover = Some(crate::joint_ui::Hover { axis: None, partner: c.inst_of[r.moving as usize] as usize });
            }
            if focused {
                ui.add_space(2.0);
                kit::card(ui, true, |ui| detail(ui, r, ov, act));
                ui.add_space(4.0);
            }
        }
        ui.spacing_mut().item_spacing.y = theme::space::S;
    }
}

/// The clicked limit: its bar, where the joint is now and why the limit is there, and its range.
pub(crate) fn detail(ui: &mut egui::Ui, r: &LimitRow, ov: &kb_connect::Overrides, act: &mut UiActions) {
    let resp = bar(ui, r);
    if resp.hovered() {
        act.limit_hover = Some(r.index);
    }
    let line = if !r.string {
        let why = if r.set.is_some() { "set by you".to_string() } else { format!("found: {}", r.why) };
        format!("{} now · {why}", fmt(r.value, r.turn))
    } else if r.value < -0.05 {
        format!("slack by {:.0} LDU · held by {}", -r.value, r.why)
    } else {
        format!("taut · held by {}", r.why)
    };
    ui.label(egui::RichText::new(line).size(theme::size::LABEL).color(colour(r)));
    if !r.editable {
        kit::hint(ui, None, "A string's length is the string itself: move the parts it runs between to change it.");
        return;
    }
    // The range, as a LIMIT line would set it. An open end stays open ("free") until a number is
    // typed in.
    let id = egui::Id::unique(("limit-range", r.index));
    let mut range: (f64, f64) = ui.data(|d| d.get_temp(id)).unwrap_or((r.lo, r.hi));
    let (unit, speed) = if r.turn { ("°", 1.0) } else { (" LDU", 0.5) };
    let mut commit = false;
    let write = |min: f64, max: f64, act: &mut UiActions| {
        let mut out = ov.clone();
        let l = LimitOverride { a: r.other, b: r.moving, min: min.min(max), max: min.max(max), slide: Some(!r.turn) };
        match r.set {
            Some(i) => out.limits[i] = l,
            None => out.limits.push(l),
        }
        act.connections_set = Some(out);
    };
    let open = |v: f64| !v.is_finite() || v.abs() >= far(r.turn) * 0.5;
    let free_fmt = |v: f64, _: std::ops::RangeInclusive<usize>| {
        if open(v) { "free".to_string() } else { format!("{}{unit}", crate::links::short((v * 10.0).round() / 10.0)) }
    };
    for (lower, label) in [(true, "From"), (false, "To")] {
        ui.horizontal(|ui| {
            ui.add_sized([44.0, 18.0], egui::Label::new(egui::RichText::new(label).size(theme::size::LABEL).color(theme::P.text_weak)));
            let v = if lower { &mut range.0 } else { &mut range.1 };
            let was_open = open(*v);
            let w = ui.add_enabled(!was_open, egui::DragValue::new(v).speed(speed).custom_formatter(free_fmt).max_decimals(1));
            if w.changed() {
                ui.data_mut(|d| d.insert_temp(id, range));
            }
            if w.drag_stopped() || w.lost_focus() {
                commit = true;
            }
            let mut free = was_open;
            if ui.checkbox(&mut free, "free").on_hover_text("No end this way").changed() {
                let now = if r.value.is_finite() { (r.value * 10.0).round() / 10.0 } else { 0.0 };
                let end = match (free, lower) {
                    (true, true) => -far(r.turn),
                    (true, false) => far(r.turn),
                    (false, _) => now,
                };
                let lo = if r.lo.is_finite() { r.lo } else { -far(r.turn) };
                let hi = if r.hi.is_finite() { r.hi } else { far(r.turn) };
                ui.data_mut(|d| d.remove::<(f64, f64)>(id));
                if lower {
                    write(end, hi, act);
                } else {
                    write(lo, end, act);
                }
            }
        });
    }
    if commit && ui.data(|d| d.get_temp::<(f64, f64)>(id)).is_some() {
        ui.data_mut(|d| d.remove::<(f64, f64)>(id));
        let fix = |v: f64, lower: bool| match (v.is_finite(), lower) {
            (true, _) => v,
            (false, true) => -far(r.turn),
            (false, false) => far(r.turn),
        };
        write(fix(range.0, true), fix(range.1, false), act);
    }
    if let Some(i) = r.set
        && ui.add(Btn::secondary("Reset to found").small()).on_hover_text("Take your LIMIT line away: back to what the app found").clicked()
    {
        let mut out = ov.clone();
        out.limits.remove(i);
        act.connections_set = Some(out);
        ui.data_mut(|d| d.remove::<(f64, f64)>(id));
    }
    kit::hint(ui, None, "Or drag the round handles on the fan or bar in the view.");
}

/// `ov` with a new limit between graph parts `a` (what it moves on) and `b` (what moves): a
/// quarter turn each way, or 20 LDU, from where it is in the file.
pub fn with_new_limit(ov: &kb_connect::Overrides, a: u32, b: u32, turn: bool) -> kb_connect::Overrides {
    let mut out = ov.clone();
    let span = if turn { 90.0 } else { 20.0 };
    out.limits.push(LimitOverride { a, b, min: -span, max: span, slide: Some(!turn) });
    out
}

/// What **Find range** measured (`f`), as the body's `LIMIT` line in `c`'s overrides (replacing
/// one already on the same joint), and the note to show: the range and what each end runs into.
/// No line when nothing is in its way either way, or when it can't move at all.
pub(crate) fn with_found(
    c: &kb_sim::conn_view::ConnView,
    f: &kb_sim::range::Found,
    name: &dyn Fn(u32) -> String,
) -> (Option<kb_connect::Overrides>, String) {
    let what = if f.turn { "turns" } else { "slides" };
    if f.lo.is_infinite() && f.hi.is_infinite() {
        return (None, format!("Nothing is in its way: it {what} freely both ways. No limit set."));
    }
    // Rounded inwards to a tenth, so an end never reaches into the part it stops at.
    let (lo, hi) = (
        if f.lo.is_finite() { (f.lo * 10.0).ceil() / 10.0 } else { -far(f.turn) },
        if f.hi.is_finite() { (f.hi * 10.0).floor() / 10.0 } else { far(f.turn) },
    );
    let end = |v: f64, hit: Option<u32>| match hit {
        Some(p) if v.is_finite() => format!("{} ({})", fmt(v, f.turn), name(p)),
        _ if v.is_finite() => fmt(v, f.turn),
        _ => "free".to_string(),
    };
    if hi - lo < 0.1 {
        return (
            None,
            format!(
                "It can't move: it already touches {} one way and {} the other. No limit set.",
                f.lo_hit.map_or("a part".into(), name),
                f.hi_hit.map_or("a part".into(), name)
            ),
        );
    }
    let mut out = c.overrides.clone();
    let cl = &c.graph.cluster_of;
    let joint = (cl[f.on as usize], cl[f.moving as usize]);
    let line = LimitOverride { a: f.on, b: f.moving, min: lo, max: hi, slide: Some(!f.turn) };
    match out.limits.iter().position(|l| {
        let x = (cl[l.a as usize], cl[l.b as usize]);
        x == joint || x == (joint.1, joint.0)
    }) {
        Some(i) => out.limits[i] = line,
        None => out.limits.push(line),
    }
    (Some(out), format!("Range found: {} to {}. Set as its limit.", end(lo, f.lo_hit), end(hi, f.hi_hit)))
}

/// The selected part's body's joint to its parent (child, parent, turns), when it moves and
/// nothing limits it.
pub fn free_joint(m: &ModelView, mech: &Mechanism) -> Option<(kb_mech::BodyId, kb_mech::BodyId, bool)> {
    let c = m.model.conn.as_ref()?;
    let p = c.part_of.get(m.selected?).copied().flatten()?;
    let child = c.graph.cluster_of[p as usize];
    let body = mech.bodies.get(child as usize)?;
    let parent = body.parent?;
    let k = body.coord?;
    let limited = mech
        .limits
        .iter()
        .any(|l| l.on == kb_mech::LimitOn::Coord(k) || matches!(l.on, kb_mech::LimitOn::Coaxial(a, b, _) if a == k || b == k));
    (!limited).then_some((child, parent, body.axis.is_some()))
}

/// The play of the joint between parts `p` and `q`, when it closes a loop: how far open it may
/// stay before the loop binds (plan `sim-engine.md`, SE6). Shown in a joint's details; a value
/// set here is a `PLAY` line, **Reset** goes back to what such a joint has.
pub fn joint_play(ui: &mut egui::Ui, m: &ModelView, p: u32, q: u32, act: &mut UiActions) {
    let (Some(c), Some(mech)) = (&m.model.conn, m.model.mech.as_deref()) else { return };
    let (bp, bq) = (c.graph.cluster_of[p as usize], c.graph.cluster_of[q as usize]);
    let same = |a: u32, b: u32| (a, b) == (bp, bq) || (a, b) == (bq, bp);
    let Some((ci, closure)) = mech.closures.iter().enumerate().find(|(_, x)| same(x.a, x.b)) else { return };
    let set = c.overrides.plays.iter().position(|&(a, b, _)| same(c.graph.cluster_of[a as usize], c.graph.cluster_of[b as usize]));
    ui.horizontal_wrapped(|ui| {
        ui.add_sized([76.0, 18.0], egui::Label::new(egui::RichText::new("Play").size(theme::size::LABEL).color(theme::P.text_weak)));
        // The number being dragged or typed, kept until it is let go.
        let id = egui::Id::unique(("joint_play", p, q));
        let mut v = ui.data(|d| d.get_temp::<f64>(id)).unwrap_or(closure.play);
        let w = ui
            .add(egui::DragValue::new(&mut v).speed(0.01).range(0.0..=5.0).max_decimals(3).suffix(" LDU"))
            .on_hover_text("This joint closes a loop. How far open it may stay before the loop binds: within this the linkage runs, and Problems says how far open it has been.");
        if w.changed() {
            ui.data_mut(|d| d.insert_temp(id, v));
        }
        if w.drag_stopped() || w.lost_focus() {
            ui.data_mut(|d| d.remove::<f64>(id));
            if (v - closure.play).abs() > 1e-9 {
                let mut out = c.overrides.clone();
                match set {
                    Some(i) => out.plays[i].2 = v,
                    None => out.plays.push((p, q, v)),
                }
                act.connections_set = Some(out);
            }
        }
        let strain = mech.strain.get(ci).copied().unwrap_or(0.0);
        if strain > kb_mech::BINDING {
            ui.label(egui::RichText::new(format!("{strain:.2} taken up")).color(theme::P.text_weak));
        }
        if let Some(i) = set
            && ui.add(Btn::ghost("Reset").small()).on_hover_text("Back to the play such a joint has (data/play.ron)").clicked()
        {
            let mut out = c.overrides.clone();
            out.plays.remove(i);
            act.connections_set = Some(out);
        }
    });
}

/// In a turning or sliding link's details (Connections tab): its limit, with a link to it in the
/// Limits tab, or **Add a limit** when it moves freely. Graph parts `p` and `q`.
pub fn joint_limit(ui: &mut egui::Ui, m: &ModelView, p: u32, q: u32, act: &mut UiActions) {
    let (Some(c), Some(mech)) = (&m.model.conn, m.model.mech.as_deref()) else { return };
    let (bp, bq) = (c.graph.cluster_of[p as usize], c.graph.cluster_of[q as usize]);
    let (Some(body_p), Some(body_q)) = (mech.bodies.get(bp as usize), mech.bodies.get(bq as usize)) else { return };
    let (child, parent) = if body_p.parent == Some(bq) {
        (bp, bq)
    } else if body_q.parent == Some(bp) {
        (bq, bp)
    } else {
        return;
    };
    let body = &mech.bodies[child as usize];
    let Some(k) = body.coord else { return };
    let turn = body.axis.is_some();
    let found = mech.limits.iter().position(|l| l.on == kb_mech::LimitOn::Coord(k));
    ui.horizontal_wrapped(|ui| {
        ui.add_sized([76.0, 18.0], egui::Label::new(egui::RichText::new("Limit").size(theme::size::LABEL).color(theme::P.text_weak)));
        match found {
            Some(i) => {
                let l = &mech.limits[i];
                let f = |x: f64| fmt(if turn && x.is_finite() { x.to_degrees() } else { x }, turn);
                ui.label(format!("{} to {}", f(l.lo), f(l.hi)));
                if ui.add(Btn::ghost("Edit in Limits").small()).clicked() {
                    act.limit_pick = Some(Some(i));
                    crate::mechanics_ui::set_tab(ui.ctx(), crate::mechanics_ui::Tab::Limits);
                }
            }
            None => {
                ui.label(egui::RichText::new("free").color(theme::P.text_weak));
                let (Some(&a), Some(&b)) = (mech.bodies[parent as usize].parts.first(), body.parts.first()) else { return };
                if ui
                    .add(Btn::ghost("Add a limit").small())
                    .on_hover_text("A quarter turn each way (or 20 LDU), to set in its Limit fold")
                    .clicked()
                {
                    act.connections_set = Some(with_new_limit(&c.overrides, a, b, turn));
                }
            }
        }
    });
}

/// A dragged end handle: (limit index, its top end, the value it is dragged to).
type HandleDrag = (usize, bool, f64);

fn handle_id() -> egui::Id {
    egui::Id::unique("limit-end-drag")
}

/// How close (points) a press must be to an end handle to take it.
const HANDLE_PICK: f32 = 12.0;

/// Point `p` on the screen as a ray into the model.
fn ray(camera: &crate::OrbitCamera, rect: egui::Rect, p: egui::Pos2) -> (glam::DVec3, glam::DVec3) {
    let nx = (p.x - rect.min.x) / rect.width() * 2.0 - 1.0;
    let ny = 1.0 - (p.y - rect.min.y) / rect.height() * 2.0;
    let (o, d) = camera.ray(nx, ny, rect.width() / rect.height().max(1.0));
    (o.as_dvec3(), d.as_dvec3().normalize_or_zero())
}

/// The value the pointer at `p` asks of `shape`: the angle of the fan's plane it points at, or
/// the place along the slide nearest it (`near`: the angle is taken the turn nearest it).
fn value_at(shape: Shape, camera: &crate::OrbitCamera, rect: egui::Rect, p: egui::Pos2, near: f64) -> Option<f64> {
    let (o, d) = ray(camera, rect, p);
    match shape {
        Shape::Turn { centre, axis, zero, .. } => {
            let den = d.dot(axis);
            if den.abs() < 1e-6 {
                return None;
            }
            let hit = o + d * ((centre - o).dot(axis) / den);
            let v = hit - centre;
            let a = v.dot(axis.cross(zero)).atan2(v.dot(zero)).to_degrees();
            Some(a + 360.0 * ((near - a) / 360.0).round())
        }
        Shape::Slide { origin, dir } => {
            let w0 = origin - o;
            let (b, c, dd, e) = (dir.dot(d), d.dot(d), dir.dot(w0), d.dot(w0));
            let den = c - b * b;
            (den.abs() > 1e-9).then_some((b * e - c * dd) / den)
        }
    }
}

/// Where `r`'s shape puts `value` on the screen.
fn screen_of(r: &LimitRow, value: f64, camera: &crate::OrbitCamera, rect: egui::Rect) -> Option<egui::Pos2> {
    let p = match r.shape? {
        Shape::Turn { centre, axis, zero, radius } => {
            let a = value.to_radians();
            centre + (zero * a.cos() + axis.cross(zero) * a.sin()) * radius
        }
        Shape::Slide { origin, dir } => origin + dir * value,
    };
    crate::gizmo::to_screen(camera, rect, p)
}

/// Draws `r` (with its range as `lo`..`hi`), and its end handles when `handles` (the hot one, by
/// its top end, larger).
fn draw_row(ui: &egui::Ui, rect: egui::Rect, camera: &crate::OrbitCamera, r: &LimitRow, handles: bool, hot: Option<bool>) {
    let Some(shape) = r.shape else { return };
    let to_screen = |p: glam::DVec3| crate::gizmo::to_screen(camera, rect, p);
    let painter = ui.painter_at(rect);
    let range = egui::Color32::from_rgb(255, 170, 40);
    let now = colour(r);
    let (lo, hi) = shown(r);
    match shape {
        Shape::Turn { centre, axis, zero, radius } => {
            let side = axis.cross(zero);
            let at = |deg: f64| {
                let a = deg.to_radians();
                centre + (zero * a.cos() + side * a.sin()) * radius
            };
            let steps = ((hi - lo).abs() / 3.0).ceil().max(2.0) as usize;
            let arc: Vec<egui::Pos2> = (0..=steps).filter_map(|i| to_screen(at(lo + (hi - lo) * i as f64 / steps as f64))).collect();
            painter.add(egui::Shape::line(arc, egui::Stroke::new(3.0, range)));
            if let Some(o) = to_screen(centre) {
                for (end, finite) in [(lo, r.lo.is_finite()), (hi, r.hi.is_finite())] {
                    if finite && let Some(e) = to_screen(at(end)) {
                        painter.line_segment([o, e], egui::Stroke::new(2.0, range));
                    }
                }
                if let Some(e) = to_screen(at(r.value)) {
                    painter.line_segment([o, e], egui::Stroke::new(3.0, now));
                    painter.circle_filled(e, 5.0, now);
                }
                painter.circle_filled(o, 3.0, range);
            }
        }
        Shape::Slide { origin, dir } => {
            if let (Some(a), Some(b)) = (to_screen(origin + dir * lo), to_screen(origin + dir * hi)) {
                painter.line_segment([a, b], egui::Stroke::new(3.0, range));
                let across = (b - a).normalized().rot90() * 8.0;
                for (p, finite) in [(a, r.lo.is_finite()), (b, r.hi.is_finite())] {
                    if finite {
                        painter.line_segment([p - across, p + across], egui::Stroke::new(2.0, range));
                    }
                }
            }
            if let Some(p) = to_screen(origin + dir * r.value) {
                painter.circle_filled(p, 5.0, now);
            }
        }
    }
    if handles {
        for (top, end) in [(false, lo), (true, hi)] {
            if let Some(p) = screen_of(r, end, camera, rect) {
                let big = hot == Some(top);
                painter.circle(
                    p,
                    if big { 9.0 } else { 7.0 },
                    ui.visuals().extreme_bg_color.gamma_multiply(0.7),
                    egui::Stroke::new(2.5, if big { theme::P.accent } else { range }),
                );
            }
        }
    }
}

/// The limits in the view: the one pointed at in the Limits pane (or clicked there), and the
/// joints being dragged in drive mode. While the Limits pane shows, the clicked limit's ends are
/// handles: dragging one sets that end, and letting go writes the `LIMIT` line. Returns whether
/// an end is being dragged (the view's own drag waits).
pub fn viewport(
    ui: &egui::Ui,
    rect: egui::Rect,
    resp: &egui::Response,
    camera: &crate::OrbitCamera,
    m: &ModelView,
    act: &mut UiActions,
) -> bool {
    let (Some(mech), Some(c)) = (&m.model.mech, &m.model.conn) else { return false };
    let wanted = act.limit_hover.or(m.limit_focus);
    let dragged_body = m.model.drag.as_ref().map(|(d, _)| d.body);
    if wanted.is_none() && dragged_body.is_none() && ui.data(|d| d.get_temp::<HandleDrag>(handle_id())).is_none() {
        return false;
    }
    let rows = kb_sim::limits_view::rows(mech, c);
    // Dragging a part in drive mode: its joints' limits.
    for r in rows.iter().filter(|r| Some(r.body) == dragged_body && Some(r.index) != wanted) {
        draw_row(ui, rect, camera, r, false, None);
    }
    let Some(focus) = m.limit_focus.and_then(|i| rows.iter().find(|r| r.index == i)) else {
        ui.data_mut(|d| d.remove::<HandleDrag>(handle_id()));
        if let Some(r) = wanted.and_then(|i| rows.iter().find(|r| r.index == i)) {
            draw_row(ui, rect, camera, r, false, None);
        }
        return false;
    };
    // Only the clicked limit has handles, and only while the Limits pane shows.
    let editing = act.limits_shown && focus.editable && focus.shape.is_some();
    let mut drag: Option<HandleDrag> = ui.data(|d| d.get_temp(handle_id())).filter(|d: &HandleDrag| d.0 == focus.index && editing);
    let (lo, hi) = shown(focus);
    let pointer = ui.input(|i| i.pointer.latest_pos());
    let near = |p: egui::Pos2| {
        [(false, lo), (true, hi)]
            .into_iter()
            .filter_map(|(top, v)| Some((top, v, screen_of(focus, v, camera, rect)?.distance(p))))
            .filter(|&(_, _, d)| d <= HANDLE_PICK)
            .min_by(|a, b| a.2.total_cmp(&b.2))
    };
    if editing
        && drag.is_none()
        && resp.drag_started_by(egui::PointerButton::Primary)
        && let Some((top, v, _)) = ui.input(|i| i.pointer.press_origin()).and_then(near)
    {
        drag = Some((focus.index, top, v));
    }
    let mut shown_row = focus.clone();
    if let Some((index, top, mut v)) = drag {
        if let (Some(p), Some(shape)) = (pointer, focus.shape)
            && let Some(nv) = value_at(shape, camera, rect, p, v)
        {
            v = (nv * 2.0).round() / 2.0;
        }
        if top {
            shown_row.hi = v;
        } else {
            shown_row.lo = v;
        }
        if ui.input(|i| i.pointer.primary_released()) {
            // Let go: the LIMIT line, its other end as it was.
            let (min, max) = (shown_row.lo.min(shown_row.hi), shown_row.lo.max(shown_row.hi));
            let mut out = c.overrides.clone();
            let l = LimitOverride { a: focus.other, b: focus.moving, min, max, slide: Some(!focus.turn) };
            match focus.set {
                Some(i) => out.limits[i] = l,
                None => out.limits.push(l),
            }
            act.connections_set = Some(out);
            ui.data_mut(|d| d.remove::<HandleDrag>(handle_id()));
        } else {
            ui.data_mut(|d| d.insert_temp(handle_id(), (index, top, v)));
            let unit = if focus.turn { "°" } else { " LDU" };
            if let Some(p) = pointer {
                let g = ui.painter().layout_no_wrap(
                    format!("{} {}", if top { "to" } else { "from" }, fmt(v, focus.turn).replace(unit, "") + unit),
                    egui::FontId::proportional(13.0),
                    theme::P.text,
                );
                let at = p + egui::vec2(14.0, -22.0);
                ui.painter().rect_filled(egui::Rect::from_min_size(at, g.size()).expand(4.0), 4.0, theme::P.overlay_bg);
                ui.painter().galley(at, g, theme::P.text);
            }
        }
    }
    let hot = drag.map(|d| d.1).or_else(|| pointer.and_then(near).map(|n| n.0)).filter(|_| editing);
    draw_row(ui, rect, camera, &shown_row, editing, hot);
    if let Some(r) = act.limit_hover.filter(|&i| i != focus.index).and_then(|i| rows.iter().find(|r| r.index == i)) {
        draw_row(ui, rect, camera, r, false, None);
    }
    drag.is_some()
}

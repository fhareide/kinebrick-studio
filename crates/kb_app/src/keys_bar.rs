//! The shortcut bar along the bottom of the view (as Blender's status bar): what the mouse and
//! keys do right now, for the tool in use: placing a part, turning on a pivot, a chain or band
//! being placed, a selection, drive mode, or Simulate. Keys show as chips, each with its action.

use crate::keymap::{Cmd, Keymap};
use crate::view::ModelView;

/// The bar's height (points); banners sit above it.
pub const HEIGHT: f32 = 22.0;

/// (keys, what they do) for the current state.
pub fn shortcuts(model: Option<&ModelView>, drive_mode: bool, keys: &Keymap) -> Vec<(String, String)> {
    if let Some(t) = model.and_then(|m| m.transform.as_ref()) {
        return transform(t);
    }
    if let Some(l) = model.and_then(|m| m.links.as_ref()) {
        return links(keys, l.body);
    }
    fixed(model, drive_mode, keys)
}

/// While a G or a Move or Rotate tool drag runs: every key it takes, with what it is set to now.
fn transform(t: &crate::view::Transform) -> Vec<(String, String)> {
    let on = |b: bool| if b { "on" } else { "off" };
    let mut out = vec![
        ("X Y Z".to_string(), format!("Axis: {} (again: local)", t.axis_name())),
        ("Shift+X Y Z".to_string(), "Plane (leave that axis out)".to_string()),
        ("0-9 . -".to_string(), if t.typed.is_empty() { "Type an amount".to_string() } else { format!("Amount: {}", t.typed) }),
        ("Ctrl".to_string(), format!("Off the grid ({}; {})", t.step_name(), on(t.free))),
        ("[ ]".to_string(), "Grid preset".to_string()),
        ("Shift".to_string(), format!("Finer ({})", on(t.fine))),
    ];
    match t.mode {
        crate::view::TransformMode::Move => out.push(("C".to_string(), format!("Snap to connections ({})", on(t.connections)))),
        crate::view::TransformMode::Turn => out.push(("P".to_string(), "About its pivot (whole teeth)".to_string())),
    }
    out.extend([("Click / Enter".to_string(), "Keep".to_string()), ("Esc / RMB".to_string(), "Put back".to_string())]);
    out
}

/// In Edit connections or Show body: what clicks do, and how to leave.
fn links(keys: &Keymap, body: bool) -> Vec<(String, String)> {
    let leave = match keys.labels(Cmd::EditConnections) {
        k if k.is_empty() => "Esc".to_string(),
        k => format!("{k} / Esc"),
    };
    if body {
        return [
            ("Click a part".to_string(), "Trace it to the root".to_string()),
            (keys.labels(Cmd::XRay), "X-ray".to_string()),
            ("RMB drag".to_string(), "Orbit".to_string()),
            (leave, "Leave".to_string()),
        ]
        .into();
    }
    [
        ("Click a marker".to_string(), "Show its link".to_string()),
        ("Click a part".to_string(), "Select it (its links listed)".to_string()),
        ("Ctrl+click".to_string(), "Add a part: two make a new link".to_string()),
        (keys.labels(Cmd::XRay), "X-ray".to_string()),
        ("RMB drag".to_string(), "Orbit".to_string()),
        (leave, "Hide markers".to_string()),
    ]
    .into()
}

/// The shortcuts of every other state; the keymap's keys (a command without one is left out).
fn fixed(model: Option<&ModelView>, drive_mode: bool, keys: &Keymap) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    let mut add = |k: &str, what: &str| out.push((k.to_string(), what.to_string()));
    let cmd = |out: &mut Vec<(String, String)>, c: Cmd, what: &str| {
        let k = keys.labels(c);
        if !k.is_empty() {
            out.push((k, what.to_string()));
        }
    };
    let Some(m) = model else {
        cmd(&mut out, Cmd::Open, "Open a model");
        cmd(&mut out, Cmd::New, "New model");
        out.extend([("RMB drag", "Orbit"), ("Wheel", "Zoom")].map(|(k, w)| (k.to_string(), w.to_string())));
        return out;
    };
    let view = |out: &mut Vec<(String, String)>| {
        out.extend([("RMB drag", "Orbit"), ("MMB / Shift+RMB", "Pan"), ("Wheel", "Zoom")].map(|(k, w)| (k.to_string(), w.to_string())));
        cmd(out, Cmd::FrameAll, if m.selection.is_empty() { "Frame all" } else { "Frame selected" });
        if !m.hidden.is_empty() {
            cmd(out, Cmd::ShowHidden, "Show hidden");
        }
    };
    if m.build_play {
        let stop = match keys.labels(Cmd::Play) {
            k if k.is_empty() => "Esc".to_string(),
            k => format!("{k} / Esc"),
        };
        out.push((stop, "Stop: editing unlocks, parts go back".into()));
        view(&mut out);
        return out;
    }
    if !m.build {
        cmd(&mut out, Cmd::Play, "Play / pause");
        cmd(&mut out, Cmd::Drive, if drive_mode { "Leave drive mode" } else { "Drive mode" });
        if drive_mode {
            out.extend(
                [("Drag part", "Turn it"), ("Shift / Ctrl", "¼ / 4× speed"), ("Alt", "Steps")].map(|(k, w)| (k.to_string(), w.to_string())),
            );
        }
        view(&mut out);
        return out;
    }
    if let Some(p) = &m.placing {
        let esc = if p.is_move() { "Put back" } else { "Drop" };
        for (k, w) in [
            ("Click", "Put down"),
            ("Tab", "Next snap"),
            ("Shift+Tab", "Other connector"),
            ("← →", "Turn"),
            ("↑ ↓", "Tip over"),
            ("Alt", "No snap"),
            ("Shift / Ctrl", "Fine / stud grid"),
        ] {
            add(k, w);
        }
        cmd(&mut out, Cmd::ToggleOverlap, if m.overlap { "Overlap check off" } else { "Overlap check on" });
        if p.replace.is_some() {
            cmd(&mut out, Cmd::Replace, "Replace the selected part (or click it)");
        }
        out.push(("Esc".into(), esc.into()));
        return out;
    }
    if m.turn_pick.is_some() {
        for (k, w) in [("Click a dot", "Turn about that connection"), ("Esc / RMB", "Cancel")] {
            add(k, w);
        }
        return out;
    }
    if m.cam_prompt || !m.cam_driver.is_empty() {
        let step = if m.cam_driver.is_empty() { "The part that pushes" } else { "The part it pushes" };
        let how = if m.cam_prompt { "Makes the cam" } else { "Then Make cam (What is simulated)" };
        for (k, w) in [("Click", step), ("Shift+click", "Several"), ("", how), ("Esc", "Cancel")] {
            if !k.is_empty() || !m.cam_driver.is_empty() {
                add(k, w);
            }
        }
        return out;
    }
    if m.pivot.is_some() {
        for (k, w) in [
            ("Move round", "Turn (whole teeth)"),
            ("Ctrl", "1° steps"),
            ("Alt", "Free"),
            ("Click / Enter", "Keep"),
            ("Esc / RMB", "Put back"),
        ] {
            add(k, w);
        }
        return out;
    }
    if m.chain.is_some() {
        for (k, w) in [
            ("U I", "A link fewer / more"),
            ("Tab", "Next link part"),
            ("Click / Ctrl / Shift link", "Pick links"),
            ("Click wheel", "Flip or add it"),
            ("Enter / click away", "Keep"),
            ("Esc", if m.chain.as_ref().is_some_and(|s| s.is_new()) { "Take it off" } else { "Put back" }),
        ] {
            add(k, w);
        }
        return out;
    }
    if let Some(s) = &m.curve {
        let size = match s.kind {
            kb_editor::curve::CurveKind::Axle => "Shorter / longer axle",
            // A wire comes in its real lengths: U and I step through them.
            kb_editor::curve::CurveKind::Cable(_) | kb_editor::curve::CurveKind::Lead(_) => "Shorter / longer wire",
            _ => "Tighter / rounder bend",
        };
        for (k, w) in [("U I", size), ("Enter / click", "Keep"), ("Esc", "Take it off")] {
            add(k, w);
        }
        return out;
    }
    if m.band.is_some() {
        for (k, w) in [("U I", "Smaller / larger belt"), ("Enter / click", "Keep"), ("Esc", "Take it off")] {
            add(k, w);
        }
        return out;
    }
    // What the selection can do first: the bar shows what fits, from the left.
    if let Some((_, h)) = m.selected_curve() {
        let plug = matches!(h.family.fit, kb_partdata::flex::EndFit::Plug(_));
        if h.family.transmits {
            add("U I", "Shorter / longer axle");
        } else if !h.family.stock.is_empty() {
            add("U I", "Shorter / longer wire");
        } else if !plug {
            // A device's own wire is the one length.
            add("U I", "Tighter / rounder bend");
        }
        add("Drag", if plug { "Move a plug to another socket" } else { "Move an end" });
    }
    if !m.selection.is_empty() && !m.only_flexible_selected() {
        cmd(&mut out, Cmd::Grab, "Move");
        cmd(&mut out, Cmd::TurnPivot, "Turn on its joint");
        cmd(&mut out, Cmd::SelectLinked, "Add linked");
        cmd(&mut out, Cmd::DeselectLinked, "Remove linked");
        cmd(&mut out, Cmd::SelectAttached, "Attached");
        cmd(&mut out, Cmd::SelectAttachedAll, "All linked");
        cmd(&mut out, Cmd::HideSelected, "Hide");
        if crate::chain_ui::can_wrap(m) {
            cmd(&mut out, Cmd::WrapChain, "Wrap with chain");
        } else if crate::chain_ui::editable(m).is_some() {
            cmd(&mut out, Cmd::WrapChain, "Edit chain");
        }
        if crate::band_ui::can_add(m) {
            cmd(&mut out, Cmd::AddBand, "Add band");
        } else if crate::band_ui::editable(m).is_some() {
            cmd(&mut out, Cmd::AddBand, "Edit band");
        }
        if crate::string_ui::can_add(m) {
            cmd(&mut out, Cmd::AddString, "Add string");
        }
        if crate::curve_ui::can_add(m, kb_editor::curve::CurveKind::Axle) {
            cmd(&mut out, Cmd::AddFlexAxle, "Flexible axle");
        }
        if crate::curve_ui::can_add(m, kb_editor::curve::CurveKind::Hose) {
            cmd(&mut out, Cmd::AddHose, "Hose");
        }
        if crate::curve_ui::can_add(m, kb_editor::curve::CurveKind::Tube) {
            cmd(&mut out, Cmd::AddTube, "Tube");
        }
        if crate::curve_ui::can_add(m, kb_editor::curve::CurveKind::CABLE) {
            cmd(&mut out, Cmd::AddCable, "Cable");
        }
        if crate::shock_ui::can_fit(m) {
            cmd(&mut out, Cmd::FitShock, "Fit shock");
        }
        if crate::ujoint_ui::can_fit(m) {
            cmd(&mut out, Cmd::FitShock, "Fit U-joint");
        }
        if crate::valve_ui::can_split(m) {
            cmd(&mut out, Cmd::SplitValve, "Split valve");
        }
        if m.point_edit.is_some() {
            cmd(&mut out, Cmd::NewPoint, "Add point");
            if m.can_relax() {
                cmd(&mut out, Cmd::RelaxCurve, "Hold: relax");
            }
            if m.point_arrows_at().is_some() {
                cmd(&mut out, Cmd::Grab, "Point arrows");
                cmd(&mut out, Cmd::TurnPivot, "Point rings");
                cmd(&mut out, Cmd::Delete, "Delete point");
            }
        } else if m.selected_curve_word().is_some() {
            cmd(&mut out, Cmd::EditCurve, "Edit points");
        }
        cmd(&mut out, Cmd::MakeSubmodel, "Make submodel");
        if !m.releasable().is_empty() {
            cmd(&mut out, Cmd::ReleaseSubmodel, "Release submodel");
        }
        cmd(&mut out, Cmd::Duplicate, "Duplicate");
        cmd(&mut out, Cmd::Delete, "Delete");
        cmd(&mut out, Cmd::SelectNone, "Deselect");
    }
    let submodels = !m.model.loaded.scene.placements.is_empty();
    let click = if m.pick_bodies {
        "Select its body"
    } else if !submodels {
        "Select"
    } else if m.select_parts {
        "Select the part"
    } else {
        "Select its submodel"
    };
    out.extend([("Click", click), ("Ctrl+Click", "Add / remove")].map(|(k, w)| (k.to_string(), w.to_string())));
    cmd(&mut out, Cmd::TogglePickBodies, if m.pick_bodies { "Clicks take parts" } else { "Clicks take bodies" });
    if submodels && !m.pick_bodies {
        cmd(&mut out, Cmd::ToggleSelectParts, if m.select_parts { "Clicks take submodels" } else { "Clicks take parts" });
    }
    out.push(("Drag on nothing".into(), "Box select".into()));
    if m.entered.is_some() && m.selection.is_empty() {
        out.push(("Esc".into(), "Leave submodel".into()));
    }
    if submodels && !m.select_parts && !m.pick_bodies {
        out.push(("Double-click".into(), "Enter submodel".into()));
    }
    if m.entered.is_some() {
        out.push(("Double-click nothing".into(), "Leave submodel".into()));
    }
    if m.selection.is_empty() {
        cmd(&mut out, Cmd::SelectLinked, "Select linked");
    }
    if drive_mode {
        out.push(("Drag part".into(), "Turn it".into()));
        if m.model.posed() {
            cmd(&mut out, Cmd::KeepPose, "Keep pose");
        }
        cmd(&mut out, Cmd::Drive, "Leave (back to rest)");
    } else {
        out.push(("Drag part".into(), "Move".into()));
    }
    cmd(&mut out, Cmd::Play, "Play (locks editing)");
    cmd(&mut out, Cmd::GridNext, "Next grid");
    cmd(&mut out, Cmd::CommandPalette, "All actions");
    cmd(&mut out, Cmd::Undo, "Undo");
    view(&mut out);
    out
}

/// Draws the bar across the bottom of `rect` (the view). Shortcuts that do not fit are left off
/// the end.
pub fn draw(ui: &egui::Ui, rect: egui::Rect, items: &[(String, String)]) {
    let bar = egui::Rect::from_min_max(egui::pos2(rect.min.x, rect.max.y - HEIGHT), rect.max);
    let painter = ui.painter_at(rect);
    let v = ui.visuals();
    painter.rect_filled(bar, 0.0, v.extreme_bg_color.gamma_multiply(0.92));
    let font = egui::FontId::proportional(12.0);
    let (key_text, text) = (v.strong_text_color(), v.text_color());
    let mut x = bar.min.x + 8.0;
    let y = bar.center().y;
    for (key, what) in items {
        let k = painter.layout_no_wrap(key.clone(), font.clone(), key_text);
        let w = painter.layout_no_wrap(what.clone(), font.clone(), text);
        let width = k.size().x + 10.0 + 6.0 + w.size().x + 16.0;
        if x + width > bar.max.x - 8.0 {
            break;
        }
        let chip = egui::Rect::from_min_size(egui::pos2(x, y - 8.0), egui::vec2(k.size().x + 10.0, 16.0));
        painter.rect(chip, 3.0, v.widgets.inactive.bg_fill, v.widgets.inactive.bg_stroke, egui::StrokeKind::Inside);
        painter.galley(egui::pos2(chip.min.x + 5.0, y - k.size().y * 0.5), k, key_text);
        painter.galley(egui::pos2(chip.max.x + 6.0, y - w.size().y * 0.5), w, text);
        x += width;
    }
}

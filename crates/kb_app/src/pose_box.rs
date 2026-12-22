//! The pose box floating beside the selection (Build): the selected part's position (LDU, the
//! file's axes: −Y is up, with studs beside) and rotation (degrees about X, Y, Z), each typed or
//! dragged to an exact value, and a turn about the part's own axes; the whole selection moves or
//! turns with it, one undo entry when the value is let go. During a G or a tool drag it shows what has moved so far. And the axis marker in the view's
//! corner.

use crate::UiActions;
use crate::help::HelpExt;
use crate::view::ModelView;
use crate::view::Turned;
use glam::{DMat3, DQuat, DVec3, EulerRot};
use kb_render::OrbitCamera;

/// The values shown: position (LDU) and rotation (degrees, X then Y then Z about the model's
/// axes), or `None` for the rotation of a mirrored part.
fn values(m: &ModelView, inst: usize) -> ([f64; 3], Option<[f64; 3]>) {
    let x = m.model.loaded.scene.instances[inst].xform;
    let rot = (x.matrix3.determinant() > 0.0).then(|| {
        let (a, b, c) = DQuat::from_mat3(&x.matrix3).normalize().to_euler(EulerRot::XYZ);
        [clean(a.to_degrees()), clean(b.to_degrees()), clean(c.to_degrees())]
    });
    (x.translation.to_array().map(clean), rot)
}

/// Rounding noise off (−0, 89.9999999).
fn clean(v: f64) -> f64 {
    let r = (v * 1e4).round() / 1e4;
    if r == 0.0 { 0.0 } else { r }
}

/// The rotation for angles (degrees) X, Y, Z as [`values`] gives them.
pub fn rotation(deg: [f64; 3]) -> DMat3 {
    DMat3::from_quat(DQuat::from_euler(EulerRot::XYZ, deg[0].to_radians(), deg[1].to_radians(), deg[2].to_radians()))
}

/// `now` turned by angles (degrees) about its own X, Y and Z axes, as they lie now.
fn turned_about_own(now: DMat3, deg: [f64; 3]) -> DMat3 {
    now * rotation(deg)
}

/// Draws the box beside the selection (`at`: its box on screen); an edit let go goes to
/// `act.pose_set` (position, rotation of the selected part).
pub fn draw(ui: &egui::Ui, view: egui::Rect, at: egui::Rect, m: &ModelView, act: &mut UiActions) {
    let Some(inst) = m.selected.or_else(|| m.selection.iter().next().copied()) else { return };
    let (pos, rot) = values(m, inst);
    let id = egui::Id::unique("pose_box");
    // While a value is dragged or typed, it is kept here (the model moves once it is let go).
    // The last three: degrees to turn about the part's own axes, 0 until typed.
    let draft: Option<(usize, [f64; 9])> = ui.data(|d| d.get_temp(id));
    let mut v = match draft {
        Some((i, v)) if i == inst => v,
        _ => {
            let r = rot.unwrap_or([0.0; 3]);
            [pos[0], pos[1], pos[2], r[0], r[1], r[2], 0.0, 0.0, 0.0]
        }
    };
    let width = 210.0;
    let x = (at.right() + 14.0).min(view.right() - width - 8.0).max(view.left() + 8.0);
    // Level with the top of the selection and its handles (the context bar is above that), kept
    // inside the view.
    let y = at.top().clamp(view.top() + 40.0, (view.bottom() - crate::keys_bar::HEIGHT - 320.0).max(view.top() + 40.0));
    let mut changed = false;
    let mut done = false;
    egui::Area::new(id.with("area")).order(egui::Order::Foreground).fixed_pos(egui::pos2(x, y)).show(ui.ctx(), |ui| {
        egui::Frame::popup(ui.style()).show(ui, |ui| {
            ui.set_width(width);
            let name = match &m.model.loaded.scene.instances[inst].mesh {
                kb_mesh::MeshKey::Library(n) => n.stem().to_string(),
                _ => "part".to_string(),
            };
            let more = m.selection.len().saturating_sub(1);
            ui.strong(if more == 0 { name } else { format!("{name} and {more} more") });
            if let Some(t) = &m.transform {
                ui.weak(t.readout());
            }
            egui::Grid::new(id.with("grid")).num_columns(3).spacing([6.0, 3.0]).show(ui, |ui| {
                let mut field = |ui: &mut egui::Ui, label: &str, value: &mut f64, suffix: &str, step: f64, studs: bool| {
                    ui.label(label);
                    let r = ui.add(egui::DragValue::new(value).speed(step).max_decimals(3).suffix(suffix));
                    changed |= r.changed();
                    done |= r.drag_stopped() || (r.lost_focus() && !r.dragged());
                    if studs {
                        ui.weak(format!("{:.2} st", *value / 20.0));
                    } else {
                        ui.label("");
                    }
                    ui.end_row();
                };
                field(ui, "X", &mut v[0], " LDU", 0.5, true);
                field(ui, "Y (−up)", &mut v[1], " LDU", 0.5, true);
                field(ui, "Z", &mut v[2], " LDU", 0.5, true);
                if rot.is_some() {
                    field(ui, "Rot X", &mut v[3], "°", 1.0, false);
                    field(ui, "Rot Y", &mut v[4], "°", 1.0, false);
                    field(ui, "Rot Z", &mut v[5], "°", 1.0, false);
                }
            });
            ui.add_space(4.0);
            ui.weak("Turn about its own axes").help("move-rotate");
            egui::Grid::new(id.with("own")).num_columns(2).spacing([6.0, 3.0]).show(ui, |ui| {
                for (label, value) in ["Own X", "Own Y", "Own Z"].into_iter().zip(&mut v[6..]) {
                    ui.label(label);
                    let r = ui.add(egui::DragValue::new(value).speed(1.0).max_decimals(3).suffix("°"));
                    changed |= r.changed();
                    done |= r.drag_stopped() || (r.lost_focus() && !r.dragged());
                    ui.end_row();
                }
            });
            if rot.is_none() {
                ui.weak("Mirrored: its rotation can't be typed.");
            }
        });
    });
    if done {
        ui.data_mut(|d| d.remove::<(usize, [f64; 9])>(id));
        let now = [pos[0], pos[1], pos[2]];
        let r = rot.unwrap_or([0.0; 3]);
        let pos = DVec3::new(v[0], v[1], v[2]);
        let own = [v[6], v[7], v[8]];
        let typed = rot.is_some() && v[3..6] != r;
        if own != [0.0; 3] {
            let now_m = m.model.loaded.scene.instances[inst].xform.matrix3;
            act.pose_set = Some((pos, Turned::To(turned_about_own(now_m, own))));
        } else if v[..3] != now || typed {
            act.pose_set = Some((pos, if typed { Turned::To(rotation([v[3], v[4], v[5]])) } else { Turned::Kept }));
        }
    } else if changed {
        ui.data_mut(|d| d.insert_temp(id, (inst, v)));
    }
}

/// The model's axes in the view's corner (X red, Y green, Z blue, as the file has them: −Y up).
pub fn axis_marker(ui: &egui::Ui, view: egui::Rect, camera: &OrbitCamera) {
    let vp = camera.view_proj(view.width() / view.height().max(1.0));
    let origin = egui::pos2(view.left() + 34.0, view.bottom() - crate::keys_bar::HEIGHT - 34.0);
    let screen = |p: glam::Vec3| {
        let c = vp * p.extend(1.0);
        glam::Vec2::new(c.x / c.w, -c.y / c.w)
    };
    let base = screen(camera.target);
    let painter = ui.painter_at(view);
    let colours = [egui::Color32::from_rgb(230, 80, 80), egui::Color32::from_rgb(110, 200, 90), egui::Color32::from_rgb(90, 140, 240)];
    for (k, (axis, name)) in [(glam::Vec3::X, "X"), (glam::Vec3::Y, "+Y"), (glam::Vec3::Z, "Z")].into_iter().enumerate() {
        let d = screen(camera.target + axis * camera.distance * 0.1) - base;
        let d = if d.length() > 1e-6 { d.normalize() } else { glam::Vec2::ZERO };
        let tip = origin + egui::vec2(d.x, d.y) * 22.0;
        painter.line_segment([origin, tip], egui::Stroke::new(2.0, colours[k]));
        painter.text(tip + egui::vec2(d.x, d.y) * 8.0, egui::Align2::CENTER_CENTER, name, egui::FontId::proportional(11.0), colours[k]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn own_axes_turn_with_the_part() {
        // Canted 22.5° about Y, then turned about its own X: that axis stays where it lies.
        let canted = rotation([0.0, 22.5, 0.0]);
        let turned = turned_about_own(canted, [45.0, 0.0, 0.0]);
        assert!(turned.x_axis.distance(canted.x_axis) < 1e-9);
        assert!((turned.y_axis.dot(canted.y_axis) - 45f64.to_radians().cos()).abs() < 1e-9);
    }

    #[test]
    fn angles_read_back_to_the_same_rotation() {
        for deg in [[0.0, 90.0, 0.0], [30.0, -45.0, 120.0], [180.0, 0.0, 90.0]] {
            let m = rotation(deg);
            let (a, b, c) = DQuat::from_mat3(&m).to_euler(EulerRot::XYZ);
            let back = rotation([a.to_degrees(), b.to_degrees(), c.to_degrees()]);
            assert!((back - m).abs().to_cols_array().iter().all(|v| *v < 1e-9), "{deg:?}");
        }
    }
}

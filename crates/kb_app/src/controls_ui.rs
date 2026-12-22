//! The *Real motors* controls (plan `docs/plans/p6-dynamics.md` §2.5): the mode (*Ideal speed*, the
//! default, or *Real motors*), the power unit, a row per motor with its setting and telemetry, and
//! labels at the motors in the view.

use crate::help::HelpExt;
use crate::real_motors::{MotorTelemetry, RealMotors};
use crate::theme;
use crate::view::ModelView;
use kb_electric::Command;
use kb_ldraw::Library;
use kb_mech::Mechanism;
use kb_mesh::MeshCache;
use kb_render::OrbitCamera;

/// What the panel asks for this frame.
#[derive(Debug, Default)]
pub struct Act {
    /// Switch *Real motors* on (with a power unit, or the model's) or off.
    pub real: Option<(bool, Option<String>)>,
    /// Set motor `i`'s command.
    pub command: Option<(usize, Command)>,
}

/// Each motor's telemetry, and each supply's name, voltage and current.
type Telemetry = (Vec<Option<MotorTelemetry>>, Vec<(String, f64, f64)>);

/// The motors' telemetry now: from a running ball run's worker, else from the view's own.
fn telemetry(m: &ModelView) -> Option<Telemetry> {
    if let Some(f) = m.model.balls.as_ref().and_then(|b| b.frame.as_ref())
        && !f.motors.is_empty()
    {
        return Some((f.motors.iter().copied().map(Some).collect(), f.supplies.clone()));
    }
    let r = m.model.real.as_ref()?;
    let motors = (0..r.electrics.ports.len()).map(|i| r.motor(i)).collect();
    let supplies = r.electrics.supplies.iter().map(|s| (s.unit.name.clone(), s.volts, s.amps)).collect();
    Some((motors, supplies))
}

/// The panel rows, under the motor speed controls.
pub fn panel(ui: &mut egui::Ui, m: &ModelView, mech: &Mechanism, name: &dyn Fn(u32) -> String) {
    if mech.motors.is_empty() {
        return;
    }
    // The mode and the power unit are the Selection pane's Real motors fold; here, the readings.
    let Some(r) = &m.model.real else { return };
    ui.label(egui::RichText::new("Real motors").strong()).help("real-motors");
    let (motors, supplies) = telemetry(m).unwrap_or_default();
    for (i, mo) in mech.motors.iter().enumerate() {
        let Some(port) = r.electrics.ports.get(i) else { continue };
        // The motor's power comes from its track on the Timeline.
        ui.label(name(mo.part)).on_hover_text(format!("Motor {} ({})", mo.model, r.electrics.supplies[port.supply].unit.name));
        if let Some(Some(t)) = motors.get(i) {
            let text = format!("{:+.0} rpm · {:.1} N·cm · {:.2} A · {:+.1} V", t.rpm, t.ncm, t.amps, t.volts);
            if t.tripped {
                ui.colored_label(theme::P.error, format!("{text} · cut out (change its power on the Timeline to reset)"));
            } else if t.stalled {
                ui.colored_label(theme::P.error, format!("{text} · stalled"));
            } else {
                ui.weak(text);
            }
        }
    }
    for (name, v, a) in &supplies {
        ui.weak(format!("{name}: {v:.2} V, {a:.2} A"));
    }
}

/// Switches *Real motors* on (building the dynamics and electrics: masses from the Low LOD meshes,
/// the model's `POWER` lines or `unit`) or off (the ideal drivers come back). Returns warnings.
pub fn apply(m: &mut ModelView, lib: &Library, cache: &MeshCache, act: &Act) -> Vec<String> {
    let mut warnings = Vec::new();
    if let Some((on, unit)) = &act.real {
        // The poses kept for scrubbing were run with the other motor model.
        m.model.snapshots.clear();
        if *on {
            match enable(m, lib, cache, unit.as_deref()) {
                Ok(w) => warnings.extend(w),
                Err(e) => warnings.push(e),
            }
        } else {
            m.model.real = None;
            if let Some(mech) = &mut m.model.mech {
                mech.run_motors();
            }
        }
    }
    if let Some((i, c)) = act.command {
        if let Some(r) = &mut m.model.real {
            r.electrics.set(i, c);
        }
        if let Some(run) = &m.model.balls {
            run.set_motor(i, c);
        }
    }
    warnings
}

fn enable(m: &mut ModelView, lib: &Library, cache: &MeshCache, unit: Option<&str>) -> Result<Vec<String>, String> {
    let (Some(mech), Some(conn)) = (&mut m.model.mech, &m.model.conn) else { return Err("Real motors: no mechanism".into()) };
    if mech.run_motors() == 0 {
        return Err("Real motors: no motor drives anything".into());
    }
    let parts = crate::real_motors::part_masses(lib, cache, &m.model.loaded.scene, conn);
    let masses = crate::real_motors::masses(&parts, mech);
    let parts: Vec<u32> = mech.motors.iter().map(|mo| mo.part).collect();
    let (mut lines, ids) = crate::overrides::power(&m.model.loaded.scene, conn, &parts);
    if let Some(unit) = unit {
        lines.retain(|l| l.part.is_some());
        lines.push(kb_electric::PowerLine { part: None, unit: unit.to_string(), supply: 0, output: None });
    }
    let (r, warnings) = RealMotors::new(mech, &conn.graph, (&lines, &ids), masses)?;
    m.model.real = Some(r.into());
    m.model.playing = true;
    Ok(warnings)
}

/// A label at each motor with *Real motors* on: its speed and current, red when stalled.
pub fn motor_labels(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, camera: &OrbitCamera) {
    let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) else { return };
    let Some((motors, _)) = telemetry(m) else { return };
    let vp = camera.view_proj(rect.width() / rect.height().max(1.0));
    let painter = ui.painter_at(rect);
    for (i, mo) in mech.motors.iter().enumerate() {
        let Some(Some(t)) = motors.get(i) else { continue };
        let inst = conn.inst_of[mo.part as usize] as usize;
        let pos = (mech.poses[mo.housing as usize] * m.model.loaded.scene.instances[inst].xform).translation.as_vec3();
        let clip = vp * pos.extend(1.0);
        if clip.w <= 0.0 {
            continue;
        }
        let ndc = clip.truncate() / clip.w;
        let screen = egui::pos2(rect.min.x + (ndc.x * 0.5 + 0.5) * rect.width(), rect.min.y + (0.5 - ndc.y * 0.5) * rect.height());
        if !rect.contains(screen) {
            continue;
        }
        let (text, colour) = if t.tripped {
            ("CUT OUT".to_string(), theme::P.error)
        } else if t.stalled {
            (format!("STALLED · {:.1} N·cm · {:.2} A", t.ncm, t.amps), theme::P.error)
        } else {
            (format!("{:+.0} rpm · {:.1} N·cm · {:.2} A", t.rpm, t.ncm, t.amps), theme::P.overlay_label)
        };
        let galley = painter.layout_no_wrap(text, egui::FontId::proportional(12.0), colour);
        let r = egui::Rect::from_center_size(screen - egui::vec2(0.0, 18.0), galley.size()).expand(3.0);
        painter.rect_filled(r, 3.0, theme::P.overlay_bg);
        painter.rect_stroke(r, 3.0, egui::Stroke::new(1.0, colour), egui::StrokeKind::Inside);
        painter.galley(r.min + egui::vec2(3.0, 3.0), galley, colour);
    }
}

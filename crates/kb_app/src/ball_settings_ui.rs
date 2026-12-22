//! The ball settings (`kb_physics::BallPhysics`): one control each, shared by the Balls tab
//! (applied at once) and Settings › Ball simulation (applied with Save).

use kb_physics::BallPhysics;
use kb_physics::settings as r;

/// Each setting: its label and one line on what it changes.
pub const ROWS: [(&str, &str); 7] = [
    (
        "Sub-steps",
        "Ball steps in each 1/240 s step. More stop fast balls passing through thin parts and paddles; each one costs a step's time.",
    ),
    (
        "Solver iterations",
        "Passes the contact solver makes each step. More settle piles of balls and balls pinched between parts, at some cost.",
    ),
    (
        "Contact margin",
        "How near a ball and a part come before their contact is worked out. Wider catches a fast ball sooner, but every step costs more.",
    ),
    ("Friction", "How much balls grip parts and each other. Higher rolls rather than slides; 0 is ice."),
    ("Bounciness", "How much a ball bounces back: 0 stops dead, near 1 bounces back almost as high."),
    ("Air drag", "How fast a ball loses speed in the air, per second. Higher calms balls flung by fast parts."),
    ("Speed limit", "The fastest a ball may go. Keeps a ball hit hard by a moving part from flying off the model."),
];

/// The control for setting `i` ([`ROWS`]), as wide as `width`. Returns whether it changed.
pub fn control(ui: &mut egui::Ui, i: usize, p: &mut BallPhysics, width: f32) -> bool {
    ui.spacing_mut().slider_width = width;
    let d = BallPhysics::default();
    let before = *p;
    let slider = match i {
        0 => egui::Slider::new(&mut p.sub_steps, r::SUB_STEPS),
        1 => egui::Slider::new(&mut p.solver_iterations, r::SOLVER_ITERATIONS),
        2 => egui::Slider::new(&mut p.contact_margin_mm, r::CONTACT_MARGIN_MM).suffix(" mm").fixed_decimals(0).step_by(1.0),
        3 => egui::Slider::new(&mut p.friction, r::FRICTION).fixed_decimals(2).step_by(0.01),
        4 => egui::Slider::new(&mut p.restitution, r::RESTITUTION).fixed_decimals(2).step_by(0.01),
        5 => egui::Slider::new(&mut p.damping, r::DAMPING).fixed_decimals(2).step_by(0.01),
        _ => egui::Slider::new(&mut p.max_speed, r::MAX_SPEED).suffix(" m/s").fixed_decimals(1).step_by(0.1),
    };
    let default = match i {
        0 => d.sub_steps.to_string(),
        1 => d.solver_iterations.to_string(),
        2 => format!("{} mm", d.contact_margin_mm),
        3 => format!("{:.2}", d.friction),
        4 => format!("{:.2}", d.restitution),
        5 => format!("{:.2}", d.damping),
        _ => format!("{} m/s", d.max_speed),
    };
    ui.add(slider).on_hover_text(format!("{} Default {default}.", ROWS[i.min(ROWS.len() - 1)].1));
    *p != before
}

/// The settings that differ from the defaults, for a short line under the run.
pub fn summary(p: &BallPhysics) -> Option<String> {
    let c = p.changed();
    (!c.is_empty()).then(|| c.join(", ").replace('_', " "))
}

/// What happens to balls that leave the run: their label and one line on what each does.
pub const KEEP_ROWS: [(&str, &str); 3] = [
    (
        "Keep balls in the sink",
        "Balls that reach the sink stay in it and pile up, instead of being taken out. Not in loop mode, where they go back to the input.",
    ),
    (
        "Keep balls on the floor",
        "Balls that fall off the module stay on the floor under it, instead of being taken out. They still count as escaped.",
    ),
    (
        "Freeze balls at rest",
        "A ball kept in the sink or on the floor that has come to rest stops being simulated: it stays put as a fixed ball others rest on, so a full sink costs nothing.",
    ),
];

/// The switch for keep option `i` ([`KEEP_ROWS`]), as a checkbox labelled with it when `label`.
/// Returns whether it changed.
pub fn keep_control(ui: &mut egui::Ui, i: usize, p: &mut BallPhysics, label: bool) -> bool {
    let (name, desc) = KEEP_ROWS[i.min(KEEP_ROWS.len() - 1)];
    let value = match i {
        0 => &mut p.keep_in_sink,
        1 => &mut p.keep_on_floor,
        _ => &mut p.freeze_at_rest,
    };
    let text = if label { name } else { "" };
    ui.checkbox(value, text).on_hover_text(format!("{desc} Default off.")).changed()
}

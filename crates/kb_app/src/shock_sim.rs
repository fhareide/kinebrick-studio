//! Shock absorbers in Simulate, drawn: each spring goes where [`kb_sim::flex_follow`] poses it
//! between the shock's pins. Build puts it back.

use crate::view::ModelView;
use glam::DMat4;
use kb_render::Renderer;
use kb_sim::flex_follow::find_shocks;

pub use kb_sim::flex_follow::LiveShock as Live;

/// Each frame in Simulate (or playing or driving in Build): the springs of shocks whose pins moved follow them.
/// Editing in Build (or with no mechanism) they go back to the file's pose.
pub fn follow(m: &mut ModelView, r: &mut Renderer) {
    // Editing with every part at rest (not posed by drive mode).
    if (m.editing() && !m.model.posed()) || m.model.mech.is_none() {
        for s in m.shocks.take().into_iter().flatten().filter(|s| s.moved()) {
            for inst in s.pieces() {
                r.set_instance_model(inst, DMat4::from(m.model.loaded.scene.instances[inst].xform).as_mat4());
            }
        }
        return;
    }
    if m.shocks.is_none() {
        m.shocks = Some(find_shocks(&m.model));
    }
    let Some(mut live) = m.shocks.take() else { return };
    for s in &mut live {
        for (inst, x) in s.update(&m.model).into_iter().flatten() {
            r.set_instance_model(inst, DMat4::from(x).as_mat4());
        }
    }
    m.shocks = Some(live);
}

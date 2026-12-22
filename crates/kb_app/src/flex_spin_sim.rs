//! Flexible axles in Simulate, drawn turning: each one's pieces spin about the axle as far as the
//! part driving it has turned ([`kb_sim::flex_axles::FlexSpin`]). Build puts them back.

use crate::view::ModelView;
use glam::DMat4;
use kb_render::Renderer;

/// Each frame in Simulate (or playing or driving in Build): the flexible axles turn with the parts
/// their ends sit in. Editing in Build (or with no mechanism) they go back to the file's pose.
pub fn follow(m: &mut ModelView, r: &mut Renderer) {
    let rest = |m: &ModelView, i: usize| m.model.loaded.scene.instances[i].xform;
    let at_rest = (m.editing() && !m.model.posed()) || m.model.mech.is_none();
    let Some(conn) = m.model.conn.as_ref() else { return };
    let mut shown = std::mem::take(&mut m.flex_spins);
    shown.resize(conn.flex_spins.len(), 0.0);
    for (spin, last) in conn.flex_spins.iter().zip(shown.iter_mut()) {
        let angle = match (&m.model.mech, at_rest) {
            (Some(mech), false) => {
                let body = conn.graph.cluster_of[spin.driver as usize] as usize;
                mech.poses.get(body).map_or(0.0, |pose| spin.angle(pose))
            }
            _ => 0.0,
        };
        if (angle - *last).abs() < 1e-6 {
            continue;
        }
        *last = angle;
        for (inst, x) in spin.posed(angle, |i| rest(m, i)) {
            r.set_instance_model(inst, DMat4::from(x).as_mat4());
        }
    }
    m.flex_spins = shown;
}

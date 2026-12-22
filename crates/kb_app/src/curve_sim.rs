//! Flexible parts, strings and rubber bands in Simulate, drawn: each curve's or string's shape
//! ([`kb_sim::flex_follow`]) is written over its member's GPU buffers ([`Renderer::set_dynamic`])
//! while it is bent. Build puts the saved shapes back.

use crate::view::ModelView;
use kb_ldraw::Library;
use kb_render::{Renderer, SlotId};
use kb_sim::flex_follow::{LiveBand, LiveCurve, LiveString, Shape, find_bands, find_curves, find_strings};

pub use kb_sim::flex_follow::bake_shape;

/// What follows the mechanism: a flexible part or a string.
#[derive(Debug, Clone)]
enum Follower {
    Curve(Box<LiveCurve>),
    String(LiveString),
    Band(LiveBand),
}

/// A curve or string in the model, and the slot its member draws with.
#[derive(Debug, Clone)]
pub struct Live {
    curve: Follower,
    slot: SlotId,
}

impl Live {
    /// A hose's or tube's member file and its shape now, while its rod runs (Keep pose saves it).
    pub fn kept(&self) -> Option<(String, Vec<glam::DVec3>)> {
        match &self.curve {
            Follower::Curve(c) => Some((c.file(), c.kept()?)),
            _ => None,
        }
    }
    /// Puts the saved shape back.
    pub fn end(&self, r: &mut Renderer) {
        let bent = match &self.curve {
            Follower::Curve(c) => c.bent(),
            Follower::String(s) => s.bent(),
            Follower::Band(b) => b.bent(),
        };
        if bent {
            r.end_dynamic(self.slot);
        }
    }
}

/// Each frame in Simulate (or playing or driving in Build): curves whose ends moved apart are bent
/// again, keeping the shape they were saved in (a hose, tube or cable with nothing moved keeps
/// it exactly, in Drive mode too); editing in Build (or with no mechanism) the saved shapes come
/// back.
pub fn follow(m: &mut ModelView, r: &mut Renderer, lib: &Library) {
    // Editing with every part at rest (not posed by drive mode).
    if (m.editing() && !m.model.posed() && !m.driving) || m.model.mech.is_none() {
        for c in m.curves.take().into_iter().flatten() {
            c.end(r);
        }
        return;
    }
    if m.curves.is_none() {
        m.model.ensure_piece_meshes(lib);
        let mut found: Vec<Live> = find_curves(&m.model)
            .into_iter()
            .map(|mut curve| {
                // Keep pose just saved its shape: it goes on from there.
                if let Some(p) = m.curve_seeds.remove(&curve.file()) {
                    curve.start_from(p);
                }
                Live { slot: m.slot_of(curve.member), curve: Follower::Curve(Box::new(curve)) }
            })
            .collect();
        found.extend(find_strings(&m.model).into_iter().map(|s| Live { slot: m.slot_of(s.member), curve: Follower::String(s) }));
        found.extend(find_bands(&m.model).into_iter().map(|b| Live { slot: m.slot_of(b.member), curve: Follower::Band(b) }));
        m.curves = Some(found);
    }
    let Some(mut live) = m.curves.take() else { return };
    // They keep out of the floor under the model.
    let floor = Some(m.ground_y);
    // Hoses and tubes keep out of the parts around them: the collision world (built once, on a
    // worker, after the Low LOD meshes are in).
    if live.iter().any(|c| matches!(c.curve, Follower::Curve(_))) {
        m.model.interference_world();
    }
    for c in &mut live {
        let shape = match &mut c.curve {
            Follower::Curve(curve) => curve.update(&m.model, lib, floor),
            Follower::String(s) => s.update(&m.model),
            Follower::Band(b) => b.update(&m.model, lib),
        };
        match shape {
            Some(Shape::Saved) => r.end_dynamic(c.slot),
            Some(Shape::Bent(mesh)) => r.set_dynamic(c.slot, &mesh),
            None => {}
        }
    }
    m.curves = Some(live);
}

//! Connectivity graph (spec: `docs/specs/S04-connectivity.md`).
//!
//! From placed parts and their resolved metadata this derives which parts touch through which
//! connectors (contacts), what relative motion that leaves between each pair of parts (joints),
//! which parts move as one rigid body (clusters), and which gears mesh (couplings).

mod balls;
mod body;
mod channels;
mod conveyors;
mod gears;
mod graph;
mod guides;
mod matching;
mod overrides;
mod snap;
mod stops;
mod track;
mod ujoint_fit;

pub use balls::BallJoint;
pub use body::{BodyLink, BodyTree, Hold};
pub use channels::Channel;
pub use conveyors::{ChainPath, Conveyor, ConveyorProblem, ConveyorWheel, PathWheel};
pub use gears::{
    FloorSpec, GearMesh, MeshKind, NO_FEATURE, RackMesh, RackMiss, RestSpec, SPUR_CENTRE_TOL, Wheel, WorldGear, floor, mesh_turns,
    part_gears, rack_misses, rack_offset, round_part, spur_turn, tyres, world_gears,
};
pub use graph::{Cluster, ClusterId, ConnectivityGraph, Joint, JointKind, JointSource, Line3};
pub use guides::{Guide, opening_fit, opening_offset};
pub use matching::{Contact, ContactKind, NearMiss};
pub use overrides::{ForcedJoint, JointOverride, LimitOverride, MeshOverride, OverrideProblem, OverrideRef, Overrides, RatioOverride};
pub use snap::{Break, BreakKind, PlacementCheck, SnapProposal, placement_check};
pub use stops::{BuriedStop, buried_stop, buried_stops, shoulders};
pub use track::{DRAWN_STEPS, Near, PathLine, drawn_path, track_paths};
pub use ujoint_fit::bend_ujoint_ends;

use glam::{DAffine3, DVec3};
use kb_partdata::ResolvedPart;
use std::sync::Arc;

/// A placed part.
#[derive(Debug, Clone)]
pub struct PartInst {
    /// Model-space transform (LDU).
    pub xform: DAffine3,
    pub data: Arc<ResolvedPart>,
    /// Local-space bounding box from the baked mesh, for stud probing.
    pub bounds: Option<(DVec3, DVec3)>,
}

/// Build timings and counts.
#[derive(Debug, Clone, Copy, Default)]
pub struct BuildStats {
    pub connectors: usize,
    pub contacts: usize,
    pub joints: usize,
    pub clusters: usize,
    pub meshes: usize,
    pub millis: f64,
}

/// Builds the whole graph.
pub fn build(parts: &[PartInst]) -> ConnectivityGraph {
    build_with_riders(parts, &[])
}

/// The riders a scene needs (see [`build_with_riders`]): the pieces of a split one-piece assembly
/// ride with its first piece (`assembly_of[p]`: the placing line of the assembly part `p` came
/// from), and a universal joint's centre cross rides with an end whose cross centre it sits on.
pub fn riders(parts: &[PartInst], assembly_of: &[Option<(u32, u32, u32)>]) -> Vec<(u32, u32)> {
    let mut riders = Vec::new();
    let mut carrier: std::collections::HashMap<(u32, u32, u32), u32> = std::collections::HashMap::new();
    for (p, origin) in assembly_of.iter().enumerate() {
        if let Some(origin) = origin {
            let c = *carrier.entry(*origin).or_insert(p as u32);
            riders.push((p as u32, c));
        }
    }
    let world = |p: &PartInst, c: DVec3| p.xform.transform_point3(c);
    let ends: Vec<(u32, DVec3)> = parts
        .iter()
        .enumerate()
        .flat_map(|(i, p)| {
            p.data.features.iter().filter_map(move |f| match f {
                kb_partdata::FeatureR::UJoint { center, .. } => Some((i as u32, world(p, *center))),
                _ => None,
            })
        })
        .collect();
    for (i, p) in parts.iter().enumerate() {
        for f in &p.data.features {
            if let kb_partdata::FeatureR::UJointCross { center, .. } = f
                && let Some(&(end, _)) = ends.iter().find(|(e, c)| *e != i as u32 && c.distance(world(p, *center)) < 2.0)
            {
                riders.push((i as u32, end));
            }
        }
    }
    riders
}

/// Like [`build`], with `(piece, carrier)` pairs from split assembly parts: a piece that touches
/// nothing (a universal joint's centre cross) rides rigidly with its carrier piece.
pub fn build_with_riders(parts: &[PartInst], riders: &[(u32, u32)]) -> ConnectivityGraph {
    build_with(parts, riders, &Overrides::default()).0
}

/// Like [`build_with_riders`], with the user's overrides applied: joints before anything is
/// clustered, gear meshes and ratio couplings after mesh detection. Also returns the overrides
/// that could not be applied.
pub fn build_with(parts: &[PartInst], riders: &[(u32, u32)], ov: &Overrides) -> (ConnectivityGraph, Vec<OverrideProblem>) {
    let t0 = std::time::Instant::now();
    // A tyre with no connectors rides the rim it sits round.
    let tyres = gears::tyre_riders(parts);
    let all_riders: Vec<(u32, u32)> = riders.iter().copied().chain(tyres).collect();
    let riders = &all_riders[..];
    let conns = matching::instance_connectors(parts);
    let mut contacts = matching::find_contacts(parts, &conns);
    contacts.extend(matching::output_contacts(parts, &conns));
    let mut g = graph::assemble(parts.len(), contacts.clone(), riders, &[], &ov.joints, &ov.ground);
    g.meshes = gears::find_meshes(parts, &g);
    let held = mesh_held(&g, &contacts, matching::slop_contacts(parts, &conns));
    let any_held = !held.is_empty();
    let contacts: Vec<_> = contacts.into_iter().chain(held).collect();
    if any_held {
        g = graph::assemble(parts.len(), contacts.clone(), riders, &[], &ov.joints, &ov.ground);
        g.meshes = gears::find_meshes(parts, &g);
    }
    let bearings = gears::ring_bearings(parts, &g);
    if !bearings.is_empty() {
        g = graph::assemble(parts.len(), contacts, riders, &bearings, &ov.joints, &ov.ground);
        g.meshes = gears::find_meshes(parts, &g);
    }
    g.racks = gears::find_racks(parts, &g);
    let mut problems = std::mem::take(&mut g.override_problems);
    problems.extend(gears::apply_overrides(parts, &mut g, &ov.meshes, &ov.ratios));
    gears::add_clutches(&mut g, &ov.clutches);
    g.channels = channels::find_channels(parts, &g);
    g.channels.extend(channels::find_forks(parts, &g));
    let (slots, slot_problems) = channels::slots(parts, &g, &ov.joints);
    g.channels.extend(slots);
    problems.extend(slot_problems);
    g.guides = guides::find_guides(parts, &g);
    g.conveyors = conveyors::find_conveyors(parts, &g);
    let chains = conveyors::chain_meshes(&g);
    g.meshes.extend(chains);
    g.balls = balls::find_balls(parts, &conns);
    let cv = balls::cv_meshes(&g);
    g.meshes.extend(cv);
    g.stats = BuildStats {
        connectors: conns.len(),
        contacts: g.contacts.len(),
        joints: g.joints.len(),
        clusters: g.clusters.len(),
        meshes: g.meshes.len(),
        millis: t0.elapsed().as_secs_f64() * 1e3,
    };
    g.override_problems.clone_from(&problems);
    if ov.floor {
        g.floor = gears::floor(parts, &g).map(|mut f| {
            // The track laid in the model, and a path drawn on the floor: the vehicle keeps to them.
            let (mut lines, track) = track::track_paths(parts);
            let drawn: Vec<DVec3> = ov.path.iter().map(|&[x, z]| DVec3::new(x, f.y, z)).collect();
            lines.extend(track::drawn_path(&drawn, ov.path_closed));
            f.wheels.retain(|w| !track.contains(&w.part));
            (f.paths, f.track_parts) = (lines, track);
            f
        });
    }
    if !ov.rest.is_empty() {
        g.rest = Some(RestSpec { parts: ov.rest.clone(), discs: gears::discs(parts, &g) });
    }
    g.cam_followers = ov.cams.iter().map(|&(_, b)| b).filter(|&b| (b as usize) < parts.len()).collect();
    (g, problems)
}

/// Adds ratio couplings to a built graph (rubber bands, which need the graph to tell a belt from a
/// spring). Problems name them from `first`, the index the first one has among the model's
/// ratio overrides.
pub fn add_ratios(parts: &[PartInst], g: &mut ConnectivityGraph, ratios: &[RatioOverride], first: usize) -> Vec<OverrideProblem> {
    let problems: Vec<OverrideProblem> = gears::apply_overrides(parts, g, &[], ratios)
        .into_iter()
        .map(|(r, why)| match r {
            OverrideRef::Ratio(i) => (OverrideRef::Ratio(first + i), why),
            other => (other, why),
        })
        .collect();
    g.stats.meshes = g.meshes.len();
    g.override_problems.extend(problems.iter().cloned());
    problems
}

/// The slop contacts a gear mesh explains: the part with the hole also holds the shaft of a gear
/// meshing with a gear on the shaft in the hole (a bent beam keeping two gears in mesh, its holes
/// across the bend a little off the pitch distance). Not between bodies already joined: a shaft
/// turning in a frame that has one hole a little off would get a second, misaligned bearing there
/// and lock.
fn mesh_held(g: &ConnectivityGraph, strict: &[Contact], slop: Vec<Contact>) -> Vec<Contact> {
    let joined = |x: u32, y: u32| {
        let (cx, cy) = (g.cluster_of[x as usize], g.cluster_of[y as usize]);
        cx == cy
            || g.joints.iter().any(|j| {
                let (ca, cb) = (g.cluster_of[j.a as usize], g.cluster_of[j.b as usize]);
                (ca, cb) == (cx, cy) || (ca, cb) == (cy, cx)
            })
    };
    let meshed = |x: u32, y: u32| {
        let (cx, cy) = (g.cluster_of[x as usize], g.cluster_of[y as usize]);
        cx != cy
            && g.meshes.iter().any(|m| {
                let (ca, cb) = (g.cluster_of[m.a.0 as usize], g.cluster_of[m.b.0 as usize]);
                (ca, cb) == (cx, cy) || (ca, cb) == (cy, cx)
            })
    };
    slop.into_iter()
        .filter(|c| !joined(c.male, c.female))
        .filter(|c| {
            // The other shafts the holed part holds.
            strict.iter().any(|k| {
                let other = if k.female == c.female {
                    k.male
                } else if k.male == c.female {
                    k.female
                } else {
                    return false;
                };
                other != c.male && meshed(c.male, other)
            })
        })
        .collect()
}

#[cfg(test)]
mod conveyor_tests;
#[cfg(test)]
mod tests;

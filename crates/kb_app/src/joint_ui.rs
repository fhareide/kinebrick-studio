//! Links in words (`sentence`, for the Selection and Mechanics panes), the joint kinds a link can
//! be set to, and the lines a pair could turn or slide about.

use crate::view::ModelView;
use kb_connect::{ForcedJoint, JointKind, Line3};
use kb_partdata::{ConnKind, FeatureR};

/// What the user is pointing at in the list: an axis to draw and the part at the other end.
#[derive(Debug, Clone, Copy)]
pub struct Hover {
    pub axis: Option<Line3>,
    /// Scene instance of the other part.
    pub partner: usize,
}

impl Hover {
    /// Keeps what a pane marked this frame (or that it marked nothing) for the view's next frame.
    pub fn keep(ctx: &egui::Context, hover: Option<Hover>) {
        let frame = ctx.cumulative_frame_nr();
        ctx.data_mut(|d| d.insert_temp(egui::Id::unique("connection-hover-kept"), (frame, hover)));
    }

    /// What was kept last frame.
    pub fn last(ctx: &egui::Context) -> Option<Hover> {
        let kept = ctx.data(|d| d.get_temp::<(u64, Option<Hover>)>(egui::Id::unique("connection-hover-kept")));
        kept.filter(|(frame, _)| frame + 1 >= ctx.cumulative_frame_nr()).and_then(|(_, h)| h)
    }
}

/// The kinds a joint can be set to.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Kind {
    Rigid,
    Turn,
    Slide,
    TurnSlide,
    /// A pin in a slot: never found, only set ([`ForcedJoint::Slot`]).
    Slot,
    None,
}

impl Kind {
    pub(crate) const ALL: [Kind; 6] = [Kind::Rigid, Kind::Turn, Kind::Slide, Kind::TurnSlide, Kind::Slot, Kind::None];

    pub(crate) fn of(k: Option<JointKind>) -> Kind {
        match k {
            None => Kind::None,
            Some(JointKind::Rigid) => Kind::Rigid,
            Some(JointKind::Revolute { slides: true, .. }) => Kind::TurnSlide,
            Some(JointKind::Revolute { .. }) => Kind::Turn,
            Some(JointKind::Prismatic { .. }) => Kind::Slide,
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Kind::Rigid => "Rigid",
            Kind::Turn => "Turns",
            Kind::Slide => "Slides",
            Kind::TurnSlide => "Turns and slides",
            Kind::Slot => "Pin in slot",
            Kind::None => "Not connected",
        }
    }

    pub(crate) fn has_axis(self) -> bool {
        matches!(self, Kind::Turn | Kind::Slide | Kind::TurnSlide | Kind::Slot)
    }

    pub(crate) fn forced(self, axis: Option<Line3>) -> ForcedJoint {
        match self {
            Kind::Rigid => ForcedJoint::Rigid,
            Kind::Turn => ForcedJoint::Turn(axis),
            Kind::Slide => ForcedJoint::Slide(axis),
            Kind::TurnSlide => ForcedJoint::TurnSlide(axis),
            Kind::Slot => ForcedJoint::Slot(axis),
            Kind::None => ForcedJoint::None,
        }
    }
}

pub(crate) fn axis_of(k: Option<JointKind>) -> Option<Line3> {
    match k {
        Some(JointKind::Revolute { axis, .. } | JointKind::Prismatic { axis }) => Some(axis),
        _ => None,
    }
}

/// Lines the pair could turn or slide about: the cylinder connectors of both parts (shared lines
/// first) and their gears' axes, each once.
pub(crate) fn candidate_axes(m: &ModelView, a: u32, b: u32, name: &dyn Fn(u32) -> String) -> Vec<(String, Line3)> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let lines_of = |p: u32| -> Vec<(String, Line3)> {
        let part = &c.parts[p as usize];
        let world = |o, d: glam::DVec3| Line3 { point: part.xform.transform_point3(o), dir: (part.xform.matrix3 * d).normalize() };
        let mut v: Vec<(String, Line3)> = part
            .data
            .conns
            .iter()
            .filter(|k| matches!(k.kind, ConnKind::Cyl { .. }))
            .map(|k| (format!("{} {}", name(p), k.id), world(k.origin, k.axis)))
            .collect();
        v.extend(part.data.features.iter().filter_map(|f| match f {
            FeatureR::Gear { center, axis, .. } => Some((format!("{} gear", name(p)), world(*center, *axis))),
            _ => None,
        }));
        v
    };
    let (la, lb) = (lines_of(a), lines_of(b));
    let mut out: Vec<(String, Line3, bool)> = Vec::new();
    for (label, l) in la.iter().chain(&lb) {
        if out.iter().any(|(_, o, _)| o.same_as(l, 0.5)) {
            continue;
        }
        let shared = la.iter().any(|(_, x)| x.same_as(l, 0.5)) && lb.iter().any(|(_, x)| x.same_as(l, 0.5));
        out.push((if shared { format!("{label} (both parts)") } else { label.clone() }, *l, shared));
    }
    out.sort_by_key(|(_, _, shared)| !shared);
    out.into_iter().take(16).map(|(s, l, _)| (s, l)).collect()
}

/// One link in words: "Turns on 3705 Axle 4", "Meshes with 3648b Gear 24 (1 : 3)".
pub(crate) fn sentence(c: &kb_sim::conn_view::ConnView, p: u32, l: &crate::links::Link, name: &dyn Fn(u32) -> String) -> String {
    use crate::links::Badge;
    let q = l.partners[0];
    let ratio = |r: f64| {
        if r.abs() >= 1.0 { format!("{} : 1", crate::links::short(r.abs())) } else { format!("1 : {}", crate::links::short(1.0 / r.abs())) }
    };
    let mesh_ratio = || {
        c.graph
            .meshes
            .iter()
            .find(|m| (m.a.0 == p && m.b.0 == q) || (m.a.0 == q && m.b.0 == p))
            .map(|m| if m.a.0 == p { m.ratio } else { 1.0 / m.ratio })
    };
    match l.badge {
        Badge::Rigid if l.partners.len() == 1 => format!("Rigid with {}", name(q)),
        Badge::Rigid => format!("Rigid with {} parts directly", l.partners.len()),
        Badge::Turn => format!("Turns on {}", name(q)),
        Badge::Slide => format!("Slides on {}", name(q)),
        Badge::TurnSlide => format!("Turns and slides on {}", name(q)),
        Badge::Gear => match mesh_ratio() {
            Some(r) => format!("Meshes with {} ({})", name(q), ratio(r)),
            None => format!("Meshes with {}", name(q)),
        },
        Badge::Ratio => match mesh_ratio() {
            Some(r) => format!("Fixed ratio with {} ({})", name(q), ratio(r)),
            None => format!("Fixed ratio with {}", name(q)),
        },
        Badge::Chain => format!("Chain to {}", name(q)),
        Badge::Cam if matches!(l.target, crate::links::Target::Cam(a, _) if a == p) => format!("Cam: lifts {}", name(q)),
        Badge::Cam => format!("Cam: lifted by {}", name(q)),
        Badge::Removed if matches!(l.target, crate::links::Target::Cam(..)) => format!("Cam with {} turned off", name(q)),
        Badge::Removed if matches!(l.target, crate::links::Target::Mesh(..)) => format!("Mesh with {} turned off", name(q)),
        Badge::Removed => format!("Not connected to {}", name(q)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use kb_connect::Overrides;
    use kb_sim::connect_to::{joint_override, with_joint};

    fn line() -> Line3 {
        Line3 { point: DVec3::ZERO, dir: DVec3::Z }
    }

    #[test]
    fn kinds_map_both_ways() {
        let axis = line();
        assert_eq!(Kind::of(None), Kind::None);
        assert_eq!(Kind::of(Some(JointKind::Rigid)), Kind::Rigid);
        assert_eq!(Kind::of(Some(JointKind::Revolute { axis, friction: true, slides: false })), Kind::Turn);
        assert_eq!(Kind::of(Some(JointKind::Revolute { axis, friction: false, slides: true })), Kind::TurnSlide);
        assert_eq!(Kind::of(Some(JointKind::Prismatic { axis })), Kind::Slide);
        for k in Kind::ALL.into_iter().filter(|&k| k != Kind::Slot) {
            // Forcing a kind and reading it back gives the same kind (a slot is a loop joint).
            let back = k.forced(Some(axis)).joint_kind(None).unwrap();
            assert_eq!(Kind::of(back), k, "{k:?}");
        }
    }

    #[test]
    fn a_pair_has_one_override_whatever_its_order() {
        let ov = with_joint(&Overrides::default(), 3, 7, Some(ForcedJoint::Rigid));
        let ov = with_joint(&ov, 7, 3, Some(ForcedJoint::Turn(Some(line()))));
        assert_eq!(ov.joints.len(), 1);
        assert!(matches!(joint_override(&ov, 3, 7).unwrap().kind, ForcedJoint::Turn(Some(_))));
        // Reset drops it; other pairs stay.
        let ov = with_joint(&ov, 1, 2, Some(ForcedJoint::None));
        let ov = with_joint(&ov, 3, 7, None);
        assert_eq!(ov.joints.len(), 1);
        assert!(joint_override(&ov, 2, 1).is_some());
    }
}

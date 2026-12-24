//! The physics world for GBC balls (S08; first version before dynamics, plan
//! `docs/plans/p7a-balls.md`).
//!
//! Balls are Rapier rigid bodies. The mechanism moves kinematically (P3S/P4S) and pushes them:
//! each step every moving body's next pose goes to Rapier as a kinematic target, so lifts, cranks
//! and stairs push and flick balls. The balls push back through [`StepReport::loads`]: the
//! contact forces on each mechanism body, which the motor dynamics apply the next step (S08 §3
//! step 3, plan `p6-dynamics.md` §2.6).
//!
//! Units: metres, +Y up. A model point `(x, y, z)` in LDU becomes `(x, −y, −z) × 0.0004` m (a half
//! turn about X keeps the frame right-handed). Rapier uses glam 0.33 inside; values cross over as
//! plain arrays.

pub mod bins;
pub mod feed;
pub mod settings;
pub mod setup;

pub use bins::{Bin, HeightMap, find_bins, input_and_sink, setup_at, standard_setup, standard_sink_size};
pub use feed::{Feeder, Meters, SINK_WALL};
pub use settings::BallPhysics;
pub use setup::{BallSetup, GbcStandard, SetupOrigin, Sidecar, SinkBin, Source, Zone};

use rapier3d_f64::math::{Pose, Rotation, Vector};
use rapier3d_f64::prelude::{
    ColliderBuilder, ColliderHandle, Group, InteractionGroups, InteractionTestMode, PhysicsWorld, RigidBodyBuilder, RigidBodyHandle,
    RigidBodyType, TriMeshFlags,
};

/// One LDraw unit in metres.
pub const LDU: f64 = 0.0004;
/// Simulation step (s), as everywhere else.
pub const DT: f64 = 1.0 / 240.0;

/// How far above a drop point inside parts a ball may be lifted to come in clear (LDU).
const LIFT_MAX_LDU: f64 = 200.0;
/// What a ball may gain in a second beyond its own speed, falling (m/s²): twice gravity's.
const FALL_GAIN: f64 = 2.0 * 9.81;
/// Above what a moving part or ball touching it could give it, the margin a ball may gain in a
/// step (m/s). A ball pinched between a moving part and another gets pushed out of both by the
/// solver at whatever speed undoes the overlap in one step, and flew off the model.
const PUSH_MARGIN: f64 = 0.2;
/// Frame chunks for the broadphase (S08 §4): about 30 × 30 studs.
const CHUNK_LDU: f64 = 600.0;
/// A ball this far outside the model box has escaped (S08 §5): 20 studs.
const ESCAPE_MARGIN_LDU: f64 = 400.0;

const FRAME: Group = Group::GROUP_1;
const MECH: Group = Group::GROUP_2;
const BALL: Group = Group::GROUP_3;

/// The floor and four walls of an open box around `zone`, `thick` thick and outside it, as
/// (min, max) corners in model LDU. Model +Y is down, so the floor is under `zone.hi[1]`.
pub fn box_slabs(zone: &Zone, thick: f64) -> [([f64; 3], [f64; 3]); 5] {
    let (lo, hi, t) = (zone.lo, zone.hi, thick);
    [
        ([lo[0] - t, hi[1], lo[2] - t], [hi[0] + t, hi[1] + t, hi[2] + t]),
        ([lo[0] - t, lo[1], lo[2] - t], [lo[0], hi[1], hi[2] + t]),
        ([hi[0], lo[1], lo[2] - t], [hi[0] + t, hi[1], hi[2] + t]),
        ([lo[0], lo[1], lo[2] - t], [hi[0], hi[1], lo[2]]),
        ([lo[0], lo[1], hi[2]], [hi[0], hi[1], hi[2] + t]),
    ]
}

/// A model-space point (LDU) in world metres.
pub fn to_world(p: [f64; 3]) -> [f64; 3] {
    [p[0] * LDU, -p[1] * LDU, -p[2] * LDU]
}

/// A world point (m) back in model LDU.
pub fn to_model(p: [f64; 3]) -> [f64; 3] {
    [p[0] / LDU, -p[1] / LDU, -p[2] / LDU]
}

fn v(p: [f64; 3]) -> Vector {
    Vector::new(p[0], p[1], p[2])
}

/// A rigid model-space transform (rotation as a row-major 3 × 3 matrix, translation in LDU) as a
/// world pose: rotation M·R·M, translation LDU·M·t, with M = diag(1, −1, −1).
pub fn pose_to_world(rot: [[f64; 3]; 3], t: [f64; 3]) -> Pose {
    let m = [1.0, -1.0, -1.0];
    let mut r = [[0.0; 3]; 3];
    for (i, row) in r.iter_mut().enumerate() {
        for (j, x) in row.iter_mut().enumerate() {
            *x = m[i] * rot[i][j] * m[j];
        }
    }
    // Columns for glam (column-major).
    let mat =
        rapier3d_f64::glamx::DMat3::from_cols_array(&[r[0][0], r[1][0], r[2][0], r[0][1], r[1][1], r[2][1], r[0][2], r[1][2], r[2][2]]);
    let rotation = Rotation::from_mat3(&mat);
    Pose::from_parts(v(to_world(t)), rotation)
}

/// Triangles of one mechanism body, in model space (LDU) at rest.
#[derive(Debug, Clone, Default)]
pub struct BodyMesh {
    pub vertices: Vec<[f64; 3]>,
    pub indices: Vec<[u32; 3]>,
}

/// ABS, kg/m³.
pub const ABS_DENSITY: f64 = 1050.0;

/// Mass properties of a closed triangle mesh (model LDU) of solid ABS: mass (kg), centre of mass
/// (model LDU) and inertia about it (kg·m², row-major, model axes). Signed tetrahedra from the
/// mesh's centroid (Mirtich's method); the volume is capped by the mesh's bounding box, since
/// LDraw meshes are not always closed. `None` for an empty mesh.
pub fn mass_properties(m: &BodyMesh) -> Option<(f64, [f64; 3], [[f64; 3]; 3])> {
    if m.indices.is_empty() {
        return None;
    }
    let n = m.vertices.len() as f64;
    let o = m.vertices.iter().fold([0.0; 3], |a, p| [a[0] + p[0] / n, a[1] + p[1] / n, a[2] + p[2] / n]);
    let rel = |i: u32| {
        let p = m.vertices[i as usize];
        [(p[0] - o[0]) * LDU, (p[1] - o[1]) * LDU, (p[2] - o[2]) * LDU]
    };
    let (mut vol, mut first, mut cov) = (0.0, [0.0; 3], [[0.0; 3]; 3]);
    for t in &m.indices {
        let (a, b, c) = (rel(t[0]), rel(t[1]), rel(t[2]));
        let det = a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0]);
        vol += det / 6.0;
        let s = [a[0] + b[0] + c[0], a[1] + b[1] + c[1], a[2] + b[2] + c[2]];
        for i in 0..3 {
            first[i] += det / 24.0 * s[i];
            for j in 0..3 {
                cov[i][j] += det / 120.0 * (a[i] * a[j] + b[i] * b[j] + c[i] * c[j] + s[i] * s[j]);
            }
        }
    }
    if vol < 0.0 {
        vol = -vol;
        first = first.map(|x| -x);
        cov = cov.map(|r| r.map(|x| -x));
    }
    if vol <= 0.0 {
        return None;
    }
    // Cap by the bounding box (an open mesh can give any volume).
    let (mut lo, mut hi) = ([f64::MAX; 3], [f64::MIN; 3]);
    for p in &m.vertices {
        for k in 0..3 {
            lo[k] = lo[k].min(p[k]);
            hi[k] = hi[k].max(p[k]);
        }
    }
    let boxed = (0..3).map(|k| (hi[k] - lo[k]) * LDU).product::<f64>();
    let scale = if vol > boxed { boxed / vol } else { 1.0 };
    let mass = ABS_DENSITY * vol * scale;
    let c = first.map(|x| x / vol);
    // Inertia about the centroid from the covariance, then about the centre of mass.
    let tr = cov[0][0] + cov[1][1] + cov[2][2];
    let mut inertia = [[0.0; 3]; 3];
    let cc = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    for i in 0..3 {
        for j in 0..3 {
            let d = if i == j { 1.0 } else { 0.0 };
            let about_o = ABS_DENSITY * scale * (tr * d - cov[i][j]);
            inertia[i][j] = about_o - mass * (cc * d - c[i] * c[j]);
        }
    }
    Some((mass, [o[0] + c[0] / LDU, o[1] + c[1] / LDU, o[2] + c[2] / LDU], inertia))
}

/// A ball pushing on a mechanism body during a step: the mean force over the step (N, model
/// axes) at a contact point (model LDU). Normal forces only: friction along the surfaces is left
/// out.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BodyLoad {
    pub body: usize,
    pub point: [f64; 3],
    pub force: [f64; 3],
}

/// What a step reports.
#[derive(Debug, Clone, Default)]
pub struct StepReport {
    /// Balls pushing on mechanism bodies.
    pub loads: Vec<BodyLoad>,
    /// Balls removed this step for leaving the model box, with where they were (model LDU).
    pub escaped: Vec<[f64; 3]>,
    /// The same balls' handles (no longer in the world).
    pub escaped_handles: Vec<RigidBodyHandle>,
}

/// One ball in the world.
#[derive(Debug, Clone, Copy)]
pub struct Ball {
    pub handle: RigidBodyHandle,
    /// Seconds since it was dropped.
    pub age: f64,
    /// Its speed after the last step (m/s), for [`BallWorld::step`]'s limit on what it gains.
    pub speed: f64,
}

/// The world: the frame (fixed), the moving mechanism bodies (kinematic) and the balls.
pub struct BallWorld {
    pub world: PhysicsWorld,
    /// Per mechanism body: its kinematic Rapier body (`None` for the frame and empty bodies).
    kinematic: Vec<Option<RigidBodyHandle>>,
    /// The mechanism body of each kinematic Rapier body.
    body_of: std::collections::HashMap<RigidBodyHandle, usize>,
    /// Ball radius (m) and mass (kg).
    radius: f64,
    mass: f64,
    pub balls: Vec<Ball>,
    /// The model box (world m), grown by the escape margin.
    escape_lo: [f64; 3],
    escape_hi: [f64; 3],
    pub time: f64,
    table_y: Option<f64>,
    /// The builder's ball settings (sub-steps, materials, speed limit).
    physics: BallPhysics,
}

impl std::fmt::Debug for BallWorld {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("BallWorld").field("bodies", &self.kinematic.len()).field("balls", &self.balls.len()).finish()
    }
}

fn groups(member: Group, filter: Group) -> InteractionGroups {
    InteractionGroups::new(member, filter, InteractionTestMode::And)
}

impl BallWorld {
    /// Builds the world. `meshes[b]` holds body `b`'s triangles at rest; `ground` is the frame body.
    /// `ball_radius_ldu` and `ball_mass_g` describe the ball part.
    pub fn new(meshes: &[BodyMesh], ground: usize, ball_radius_ldu: f64, ball_mass_g: f64) -> Self {
        Self::with_physics(meshes, ground, ball_radius_ldu, ball_mass_g, BallPhysics::default())
    }

    /// [`BallWorld::new`] with the builder's ball settings.
    pub fn with_physics(meshes: &[BodyMesh], ground: usize, ball_radius_ldu: f64, ball_mass_g: f64, physics: BallPhysics) -> Self {
        let physics = physics.clamped();
        let mut world = PhysicsWorld::default();
        world.integration_parameters.dt = DT / physics.sub_steps as f64;
        world.integration_parameters.num_solver_iterations = physics.solver_iterations as usize;
        world.integration_parameters.normalized_prediction_distance = physics.contact_margin_mm / 1000.0;
        // Rapier keeps a pair's contacts until it has moved this far, and finds no new ones until then.
        // The frame is few colliders, so a ball at a wall would miss the floor beside it. At most half
        // the margin, and 1 mm: the floor is found before the ball is there (by default 5 cm; issue #28).
        world.integration_parameters.normalized_contact_recycle_distance = (physics.contact_margin_mm / 2.0).min(1.0) / 1000.0;
        let mut lo = [f64::MAX; 3];
        let mut hi = [f64::MIN; 3];
        for m in meshes {
            for p in &m.vertices {
                let w = to_world(*p);
                for k in 0..3 {
                    lo[k] = lo[k].min(w[k]);
                    hi[k] = hi[k].max(w[k]);
                }
            }
        }
        let margin = ESCAPE_MARGIN_LDU * LDU;
        let (escape_lo, escape_hi) = if lo[0] <= hi[0] { (lo.map(|x| x - margin), hi.map(|x| x + margin)) } else { ([-1.0; 3], [1.0; 3]) };

        let frame_body = world.insert_body(RigidBodyBuilder::fixed());
        let mut kinematic = vec![None; meshes.len()];
        for (b, m) in meshes.iter().enumerate() {
            if m.indices.is_empty() {
                continue;
            }
            if b == ground {
                // The frame in chunks, each one trimesh on the fixed body.
                let mut chunks: std::collections::BTreeMap<(i64, i64, i64), BodyMesh> = std::collections::BTreeMap::new();
                for t in &m.indices {
                    let c = t.iter().fold([0.0; 3], |a, &i| {
                        let p = m.vertices[i as usize];
                        [a[0] + p[0] / 3.0, a[1] + p[1] / 3.0, a[2] + p[2] / 3.0]
                    });
                    let key = ((c[0] / CHUNK_LDU).floor() as i64, (c[1] / CHUNK_LDU).floor() as i64, (c[2] / CHUNK_LDU).floor() as i64);
                    let chunk = chunks.entry(key).or_default();
                    let base = chunk.vertices.len() as u32;
                    chunk.vertices.extend(t.iter().map(|&i| m.vertices[i as usize]));
                    chunk.indices.push([base, base + 1, base + 2]);
                }
                for chunk in chunks.values() {
                    if let Some(c) = trimesh(chunk, groups(FRAME, BALL), true, &physics) {
                        world.insert_collider(c, Some(frame_body));
                    }
                }
            } else if let Some(c) = trimesh(m, groups(MECH, BALL), false, &physics) {
                let body = world.insert_body(RigidBodyBuilder::kinematic_position_based());
                world.insert_collider(c, Some(body));
                kinematic[b] = Some(body);
            }
        }
        let body_of = kinematic.iter().enumerate().filter_map(|(b, h)| h.map(|h| (h, b))).collect();
        Self {
            world,
            kinematic,
            body_of,
            radius: ball_radius_ldu * LDU,
            mass: ball_mass_g / 1000.0,
            balls: Vec::new(),
            escape_lo,
            escape_hi,
            time: 0.0,
            table_y: None,
            physics,
        }
    }

    /// The ball settings the world runs with.
    pub fn physics(&self) -> &BallPhysics {
        &self.physics
    }

    /// Drops a ball at a model point (LDU), at rest. The escape box grows to take in where balls
    /// are dropped (a source above the model is inside the world).
    pub fn drop_ball(&mut self, at: [f64; 3]) -> RigidBodyHandle {
        let w = self.clear_spot(to_world(at));
        let margin = ESCAPE_MARGIN_LDU * LDU;
        for (k, x) in w.iter().enumerate() {
            self.escape_lo[k] = self.escape_lo[k].min(x - margin);
            self.escape_hi[k] = self.escape_hi[k].max(x + margin);
        }
        let body = RigidBodyBuilder::dynamic().translation(v(w)).ccd_enabled(true).linear_damping(self.physics.damping);
        let collider = ColliderBuilder::ball(self.radius)
            .mass(self.mass)
            .friction(self.physics.friction)
            .restitution(self.physics.restitution)
            .collision_groups(groups(BALL, FRAME | MECH | BALL));
        let (handle, _) = self.world.insert(body, collider);
        self.balls.push(Ball { handle, age: 0.0, speed: 0.0 });
        handle
    }

    /// `w` (world), or straight above it the first spot where a ball touches no part: a drop
    /// point set inside parts would hold the ball there. Unchanged when none is found within
    /// [`LIFT_MAX_LDU`].
    fn clear_spot(&self, w: [f64; 3]) -> [f64; 3] {
        let ball = rapier3d_f64::parry::shape::Ball::new(self.radius);
        let parts = FRAME | MECH;
        let touches = |p: [f64; 3]| {
            let pose = Pose::from_translation(v(p));
            self.world.colliders.iter().any(|(_, c)| {
                c.collision_groups().memberships.intersects(parts)
                    && rapier3d_f64::parry::query::intersection_test(&pose, &ball, c.position(), c.shape()).is_ok_and(|h| h.intersecting)
            })
        };
        let step = self.radius * 0.5;
        (0..=(LIFT_MAX_LDU * LDU / step) as usize).map(|k| [w[0], w[1] + step * k as f64, w[2]]).find(|&p| !touches(p)).unwrap_or(w)
    }

    /// Where each ball is (model LDU).
    pub fn ball_positions(&self) -> impl Iterator<Item = [f64; 3]> + '_ {
        self.balls.iter().map(|b| {
            let t = self.world.bodies[b.handle].translation();
            to_model([t.x, t.y, t.z])
        })
    }

    /// Each ball's rotation (row-major, model axes) and position (model LDU).
    pub fn ball_poses(&self) -> impl Iterator<Item = ([[f64; 3]; 3], [f64; 3])> + '_ {
        self.balls.iter().map(|b| {
            let body = &self.world.bodies[b.handle];
            let t = body.translation();
            let r = rapier3d_f64::glamx::DMat3::from_quat(*body.rotation());
            // World to model: M·R·M with M = diag(1, −1, −1).
            let m = [1.0, -1.0, -1.0];
            let rot = std::array::from_fn(|i| std::array::from_fn(|j| m[i] * r.col(j)[i] * m[j]));
            (rot, to_model([t.x, t.y, t.z]))
        })
    }

    /// Ball speed (m/s).
    pub fn ball_speed(&self, b: &Ball) -> f64 {
        self.world.bodies[b.handle].linvel().length()
    }

    /// One step: `poses[b]` is mechanism body `b`'s rigid motion from rest (row-major rotation,
    /// translation in LDU), as `Mechanism::poses` gives it. With more than one sub-step
    /// ([`BallPhysics::sub_steps`]) the balls take that many shorter steps, the moving parts going
    /// part of the way each time.
    pub fn step(&mut self, poses: &[([[f64; 3]; 3], [f64; 3])]) -> StepReport {
        let n = self.physics.sub_steps.max(1) as usize;
        // Where each moving body starts and where it ends up this step.
        let mut moves = Vec::new();
        for (b, h) in self.kinematic.iter().enumerate() {
            let (Some(h), Some((r, t))) = (h, poses.get(b)) else { continue };
            let target = pose_to_world(*r, *t);
            let body = &mut self.world.bodies[*h];
            // A jump of more than a ball radius (reset, jam release) teleports instead of flinging.
            if (body.translation() - target.translation).length() > self.radius {
                body.set_position(target, true);
            } else if n == 1 {
                body.set_next_kinematic_position(target);
            } else {
                moves.push((*h, *body.position(), target));
            }
        }
        let mut report = StepReport::default();
        for k in 0..n {
            if n > 1 {
                for (h, from, to) in &moves {
                    let at = if k + 1 == n { *to } else { from.lerp(to, (k + 1) as f64 / n as f64) };
                    self.world.bodies[*h].set_next_kinematic_position(at);
                }
            }
            self.sub_step(&mut report, DT / n as f64);
        }
        report
    }

    /// One of a step's sub-steps, `h` long: Rapier's step, the balls' speed limits, and the balls
    /// that left the model box.
    fn sub_step(&mut self, report: &mut StepReport, h: f64) {
        self.world.step();
        self.time += h;
        // Each sub-step's impulses over the whole step: their sum is the step's mean force.
        report.loads.extend(self.loads());
        let (lo, hi) = (self.escape_lo, self.escape_hi);
        let max_speed = self.physics.max_speed;
        let speeds: std::collections::HashMap<RigidBodyHandle, f64> = self.balls.iter().map(|b| (b.handle, b.speed)).collect();
        let limits: Vec<f64> = self.balls.iter().map(|b| self.speed_limit(b, &speeds, h)).collect();
        let mut kept = Vec::with_capacity(self.balls.len());
        for (mut ball, limit) in std::mem::take(&mut self.balls).into_iter().zip(limits) {
            let body = &mut self.world.bodies[ball.handle];
            let speed = body.linvel().length();
            let limit = limit.min(max_speed);
            if speed > limit {
                let clamped = body.linvel() * (limit / speed);
                body.set_linvel(clamped, false);
            }
            ball.speed = speed.min(limit);
            let t = body.translation();
            let p = [t.x, t.y, t.z];
            if (0..3).any(|k| p[k] < lo[k] || p[k] > hi[k]) {
                report.escaped.push(to_model(p));
                report.escaped_handles.push(ball.handle);
                self.world.remove_body_with_colliders(ball.handle, true);
                continue;
            }
            ball.age += h;
            kept.push(ball);
        }
        self.balls = kept;
    }

    /// How fast `ball` may go after this step: its speed before it and what falling adds, or what
    /// something touching it could give it: up to twice a moving part's speed where it is (a
    /// paddle's hit), another ball's speed, and [`PUSH_MARGIN`] over either.
    fn speed_limit(&self, ball: &Ball, speeds: &std::collections::HashMap<RigidBodyHandle, f64>, h: f64) -> f64 {
        let w = &self.world;
        let max_speed = self.physics.max_speed;
        let Some(body) = w.bodies.get(ball.handle) else { return max_speed };
        let Some(&collider) = body.colliders().first() else { return max_speed };
        let at = body.translation();
        let mut limit = ball.speed + FALL_GAIN * h;
        for pair in w.contact_pairs_with(collider).filter(|p| p.has_any_active_contact()) {
            let other = if pair.collider1 == collider { pair.collider2 } else { pair.collider1 };
            let Some(h) = w.colliders.get(other).and_then(|c| c.parent()) else { continue };
            let Some(b) = w.bodies.get(h) else { continue };
            let pushes = if b.is_kinematic() {
                2.0 * b.velocity_at_point(at).length()
            } else if b.is_dynamic() {
                speeds.get(&h).copied().unwrap_or(0.0)
            } else {
                continue;
            };
            limit = limit.max(pushes + PUSH_MARGIN);
        }
        limit
    }

    /// The contact forces balls put on mechanism bodies in the last step.
    fn loads(&self) -> Vec<BodyLoad> {
        let mut out = Vec::new();
        let colliders = &self.world.colliders;
        for pair in self.world.narrow_phase.contact_pairs() {
            let parent = |c: ColliderHandle| colliders.get(c).and_then(|c| c.parent());
            let (Some(b1), Some(b2)) = (parent(pair.collider1), parent(pair.collider2)) else { continue };
            // The manifold normal points out of collider 1: the impulse pushes collider 2 along it.
            let (body, sign, collider, local) = match (self.body_of.get(&b1), self.body_of.get(&b2)) {
                (Some(&m), None) => (m, -1.0, pair.collider1, true),
                (None, Some(&m)) => (m, 1.0, pair.collider2, false),
                _ => continue,
            };
            let Some(pose) = colliders.get(collider).map(|c| *c.position()) else { continue };
            for manifold in pair.solver_manifolds() {
                let n = manifold.data.normal;
                for pt in &manifold.points {
                    if pt.data.impulse <= 0.0 {
                        continue;
                    }
                    let p = pose.transform_point(if local { pt.local_p1 } else { pt.local_p2 });
                    let f = n * (sign * pt.data.impulse / DT);
                    out.push(BodyLoad { body, point: to_model([p.x, p.y, p.z]), force: [f.x, -f.y, -f.z] });
                }
            }
        }
        out
    }

    /// Puts a table under the model at model `y` (LDU; usually the model's lowest point), as far
    /// as the escape box reaches. A GBC module stands on one, and bins without a floor of their
    /// own use it.
    pub fn add_table(&mut self, y: f64) {
        let top = -y * LDU;
        let (lo, hi) = (self.escape_lo, self.escape_hi);
        let half = [(hi[0] - lo[0]) * 0.5, 0.01, (hi[2] - lo[2]) * 0.5];
        let center = Vector::new((lo[0] + hi[0]) * 0.5, top - half[1], (lo[2] + hi[2]) * 0.5);
        let body = self.world.insert_body(RigidBodyBuilder::fixed().translation(center));
        let c = ColliderBuilder::cuboid(half[0], half[1], half[2])
            .friction(self.physics.friction)
            .restitution(self.physics.restitution)
            .collision_groups(groups(FRAME, BALL));
        self.world.insert_collider(c, Some(body));
        self.table_y = Some(y);
    }

    /// Walls and a floor around `zone` (model LDU), `thick` LDU thick and outside it, open at the
    /// top ([`box_slabs`]): balls that drop in stay in.
    pub fn add_box(&mut self, zone: &Zone, thick: f64) {
        for (a, b) in box_slabs(zone, thick) {
            let center = to_world([0, 1, 2].map(|k| (a[k] + b[k]) * 0.5));
            let half = [0, 1, 2].map(|k| (b[k] - a[k]) * 0.5 * LDU);
            let body = self.world.insert_body(RigidBodyBuilder::fixed().translation(v(center)));
            let c = ColliderBuilder::cuboid(half[0], half[1], half[2])
                .friction(self.physics.friction)
                .restitution(self.physics.restitution)
                .collision_groups(groups(FRAME, BALL));
            self.world.insert_collider(c, Some(body));
        }
    }

    /// Damps a ball's rolling and sliding (per second), so it comes to rest soon.
    pub fn damp_ball(&mut self, handle: RigidBodyHandle, damping: f64) {
        if let Some(body) = self.world.bodies.get_mut(handle) {
            body.set_linear_damping(damping);
            body.set_angular_damping(damping);
        }
    }

    /// Stops simulating a ball: it stays where it is as a fixed body that others can rest on.
    pub fn freeze_ball(&mut self, handle: RigidBodyHandle) {
        if let Some(body) = self.world.bodies.get_mut(handle) {
            body.set_body_type(RigidBodyType::Fixed, true);
        }
    }

    /// The table's model Y, if there is one.
    pub fn table_y(&self) -> Option<f64> {
        self.table_y
    }

    /// Takes a ball out of the world (a sink got it). Returns where it was (model LDU).
    pub fn remove_ball(&mut self, handle: RigidBodyHandle) -> Option<[f64; 3]> {
        let i = self.balls.iter().position(|b| b.handle == handle)?;
        self.balls.swap_remove(i);
        let t = self.world.bodies[handle].translation();
        let p = to_model([t.x, t.y, t.z]);
        self.world.remove_body_with_colliders(handle, true);
        Some(p)
    }

    /// The ball radius (LDU).
    pub fn ball_radius_ldu(&self) -> f64 {
        self.radius / LDU
    }

    /// The colliders of a kinematic body (for tests and debugging).
    pub fn body_colliders(&self, b: usize) -> Vec<ColliderHandle> {
        self.kinematic.get(b).copied().flatten().map(|h| self.world.bodies[h].colliders().to_vec()).unwrap_or_default()
    }
}

/// A collider from a body's triangles. `fix_edges` (the fixed frame): contacts on the edges inside a
/// flat surface follow the surface instead of catching on the edge, which would knock a ball
/// rolling down a slope sideways. Not on moving bodies: with it, their contacts with balls are lost
/// and a turning paddle passes through the balls.
fn trimesh(m: &BodyMesh, groups: InteractionGroups, fix_edges: bool, physics: &BallPhysics) -> Option<ColliderBuilder> {
    let vertices: Vec<Vector> = m.vertices.iter().map(|&p| v(to_world(p))).collect();
    // The half turn about X keeps the winding; triangles that collapse to nothing are skipped.
    let indices: Vec<[u32; 3]> = m
        .indices
        .iter()
        .copied()
        .filter(|t| {
            let [a, b, c] = t.map(|i| vertices[i as usize]);
            (b - a).cross(c - a).length_squared() > 1e-18
        })
        .collect();
    if indices.is_empty() {
        return None;
    }
    // Two-sided: LDraw winding is not always consistent.
    let builder = if fix_edges {
        ColliderBuilder::trimesh_with_flags(vertices, indices, TriMeshFlags::FIX_INTERNAL_EDGES_TWO_SIDED).ok()?
    } else {
        ColliderBuilder::trimesh(vertices, indices).ok()?
    };
    Some(builder.friction(physics.friction).restitution(physics.restitution).collision_groups(groups))
}

#[cfg(test)]
mod tests;

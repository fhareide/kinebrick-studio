//! *Real motors* (plan `docs/plans/p6-dynamics.md` §2.5): the motor dynamics and the electrics
//! around a mechanism, for Simulate, the ball run and `--dynamics`. Motors slow under load and
//! stall, draw current and sag their supply; *Ideal speed* (the default) keeps the kinematic
//! drivers.

use crate::conn_view::ConnView;
use glam::{DMat3, DVec3};
use kb_connect::ConnectivityGraph;
use kb_electric::{Electrics, PowerLine};
use kb_ldraw::{Library, PartName};
use kb_mech::Mechanism;
use kb_mech::dynamics::{BodyMass, DynInputs, DynReport, Engine, ExtForce, GRAVITY, Losses, MotorDynamics};
use kb_mesh::{BakeSettings, Lod, MeshCache, MeshKey, Scene};
use kb_partdata::motors::{DcParams, MotorCatalogue};
use kb_partdata::power::PowerTable;
use kb_partdata::torque::TorqueTable;
use kb_physics::{BodyLoad, BodyMesh};
use std::collections::HashMap;

impl std::fmt::Debug for Data {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Data").finish_non_exhaustive()
    }
}

/// The data files the motors need, read once.
pub struct Data {
    pub torque: TorqueTable,
    pub motors: MotorCatalogue,
    pub power: PowerTable,
}

pub fn data() -> &'static Result<Data, String> {
    static DATA: std::sync::OnceLock<Result<Data, String>> = std::sync::OnceLock::new();
    DATA.get_or_init(|| {
        let dir = crate::conn_view::find_data_dir().ok_or_else(|| "no data folder".to_string())?;
        Ok(Data { torque: TorqueTable::load(&dir)?, motors: MotorCatalogue::load(&dir)?, power: PowerTable::load(&dir)? })
    })
}

/// A part's mass properties at rest in the model: mass (kg), centre of mass (model LDU), inertia
/// about it (kg·m², model axes).
pub type PartMass = (f64, DVec3, DMat3);

/// Each graph part's mass from its own Low LOD triangles, placed in the model (solid ABS,
/// `kb_physics::mass_properties`, capped by the part's own bounding box). Parts are computed once
/// per library part and moved into place.
pub fn part_masses(lib: &Library, cache: &MeshCache, scene: &Scene, conn: &ConnView) -> Vec<Option<PartMass>> {
    let settings = BakeSettings { lod: Lod::Low, ..Default::default() };
    let mut by_name: HashMap<PartName, Option<PartMass>> = HashMap::new();
    conn.inst_of
        .iter()
        .map(|&inst| {
            let inst = &scene.instances[inst as usize];
            let MeshKey::Library(name) = &inst.mesh else { return None };
            let own = *by_name.entry(name.clone()).or_insert_with(|| {
                let mesh = cache.get(lib, name, &settings)?;
                let m = BodyMesh {
                    vertices: mesh.vertices.iter().map(|v| v.pos.map(f64::from)).collect(),
                    indices: mesh.indices.as_chunks::<3>().0.to_vec(),
                };
                let (mass, com, i) = kb_physics::mass_properties(&m)?;
                // A motor is not solid ABS: its catalogue weight, spread as its shape.
                let weight = data().as_ref().ok().and_then(|d| {
                    d.motors
                        .motors
                        .iter()
                        .find(|e| e.ldraw_parts.iter().any(|p| p.eq_ignore_ascii_case(name.as_str())))
                        .and_then(|e| e.weight_g)
                });
                let k = weight.map_or(1.0, |g| g / 1000.0 / mass);
                Some((mass * k, DVec3::from(com), DMat3::from_cols_array_2d(&i) * k))
            });
            let (mass, com, i) = own?;
            let r = inst.xform.matrix3;
            Some((mass, inst.xform.transform_point3(com), r * i * r.transpose()))
        })
        .collect()
}

/// Each body's mass: its parts' together (parallel axes). The frame's does not matter and is left
/// out, unless the model stands on a floor (its frame is then free).
pub fn masses(parts: &[Option<PartMass>], mech: &Mechanism) -> Vec<BodyMass> {
    mech.bodies
        .iter()
        .enumerate()
        .map(|(b, body)| {
            let own: Vec<PartMass> = body.parts.iter().filter_map(|&p| parts.get(p as usize).copied().flatten()).collect();
            let mass: f64 = own.iter().map(|x| x.0).sum();
            if (b == mech.ground as usize && mech.floor.is_none()) || mass <= 0.0 {
                return BodyMass::default();
            }
            let com = own.iter().map(|x| x.1 * x.0).sum::<DVec3>() / mass;
            let mut inertia = DMat3::ZERO;
            for &(m, c, i) in &own {
                let d = (c - com) * kb_mech::dynamics::LDU_M;
                inertia += i + (DMat3::IDENTITY * d.length_squared() - DMat3::from_cols(d * d.x, d * d.y, d * d.z)) * m;
            }
            BodyMass { mass_kg: mass, com, inertia }
        })
        .collect()
}

/// The motors of one mechanism with their supplies, and the last step's report.
#[derive(Debug, Clone)]
pub struct RealMotors {
    pub dynamics: MotorDynamics,
    pub electrics: Electrics,
    pub report: DynReport,
}

impl RealMotors {
    /// Takes over `mech`'s motors (their ideal drivers are replaced at the first step). `power`
    /// holds the model's `POWER` lines and each motor's part id. Returns warnings: motors the
    /// catalogue cannot fit, power lines that do not resolve.
    pub fn new(
        mech: &Mechanism,
        graph: &ConnectivityGraph,
        power: (&[PowerLine], &[Option<String>]),
        masses: Vec<BodyMass>,
    ) -> Result<(Self, Vec<String>), String> {
        let d = data().as_ref().map_err(Clone::clone)?;
        let mut warnings = Vec::new();
        let dc: Vec<Option<DcParams>> = mech
            .motors
            .iter()
            .map(|m| {
                let fit = d.motors.get(&m.model).and_then(DcParams::fit);
                if fit.is_none() {
                    warnings.push(format!("motor {}: no measurements in the catalogue, it runs free", m.model));
                }
                fit
            })
            .collect();
        let (electrics, problems) = kb_electric::electrics(dc, power.1, power.0, &d.power);
        warnings.extend(problems);
        let dynamics = MotorDynamics::new(masses, Losses::from_table(graph, &d.torque));
        Ok((Self { dynamics, electrics, report: DynReport::default() }, warnings))
    }

    /// One step: the electrics' torque lines, the dynamics (with the balls' pushes of the last
    /// physics step), then currents and sag.
    pub fn step(&mut self, mech: &mut Mechanism, loads: &[BodyLoad], dt: f64) {
        let drives = self.electrics.linearize(&self.report.motor_omega, dt);
        let forces: Vec<ExtForce> =
            loads.iter().map(|l| ExtForce { body: l.body as u32, point: DVec3::from(l.point), force: DVec3::from(l.force) }).collect();
        self.report = self.dynamics.step(mech, &DynInputs { motors: &drives, forces: &forces, gravity: GRAVITY }, dt);
        mech.air_step(true, dt);
        self.electrics.commit(&self.report.motor_omega, &self.report.motor_torque, dt);
    }

    /// Motor `i`'s telemetry: rpm, torque (N·cm), current (A), voltage, stalled.
    pub fn motor(&self, i: usize) -> Option<MotorTelemetry> {
        let p = self.electrics.ports.get(i)?;
        Some(MotorTelemetry {
            rpm: p.omega * 60.0 / std::f64::consts::TAU,
            ncm: p.torque * 100.0,
            amps: p.amps,
            volts: p.volts,
            stalled: self.report.stalled.get(i).copied().unwrap_or(false),
            tripped: p.tripped,
        })
    }

    /// A line per motor and per supply.
    pub fn lines(&self, mech: &Mechanism, name: &dyn Fn(u32) -> String) -> Vec<String> {
        let mut out = Vec::new();
        for (i, m) in mech.motors.iter().enumerate() {
            let Some(t) = self.motor(i) else { continue };
            out.push(format!(
                "motor {}: {:+.0} rpm, {:+.2} N·cm, {:.2} A at {:+.2} V{}{}",
                name(m.part),
                t.rpm,
                t.ncm,
                t.amps,
                t.volts,
                if t.stalled { ", stalled" } else { "" },
                if t.tripped { ", cut out" } else { "" }
            ));
        }
        for s in &self.electrics.supplies {
            out.push(format!("supply {}: {:.2} V, {:.2} A", s.unit.name, s.volts, s.amps));
        }
        out
    }
}

/// What a motor is doing, for labels and records.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize)]
pub struct MotorTelemetry {
    pub rpm: f64,
    pub ncm: f64,
    pub amps: f64,
    pub volts: f64,
    pub stalled: bool,
    pub tripped: bool,
}

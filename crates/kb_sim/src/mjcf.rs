//! MuJoCo export, a development check (not part of the app): writes the mechanism as an MJCF model
//! so the same example can run in MuJoCo beside our engine and the two be compared.
//!
//! - **Bodies** nest as the mechanism's tree, every frame at the model origin unturned, so a
//!   body's rotation in MuJoCo is its turn from where it is built, as our poses are. Its joint is
//!   a hinge or slide on the axis it turns or slides on, rubbing with the joint friction we use.
//! - **Masses** are ours (mass, centre and inertia from the parts' shapes).
//! - **Shapes:** MuJoCo collides each mesh by its convex hull, which would fill in a gear's gaps
//!   and a beam's holes. Each body's low-detail triangles are split on a grid of `cell` LDU and
//!   each cell is its own small mesh (hulled), so the shape stays close to the part.
//! - **Gears** become joint equalities at their ratio, **loops** point constraints where they
//!   close, and **drives** stiff velocity servos on a heavy rotor, following our timeline (written
//!   beside the model as `drive.json`: the speed of each driven joint every `DRIVE_DT` s).
//! - **Contacts:** every pair, less pairs that overlap where they are built (pins in holes),
//!   parts joined by a joint, and gears in mesh. Friction 0.3, as ours.

use crate::model::Model;
use glam::DVec3;
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;
use std::path::Path;

/// One LDraw unit in metres.
const M: f64 = 0.0004;
/// The drive table's step (s).
const DRIVE_DT: f64 = 0.01;

/// Writes `model.xml` and `drive.json` into `dir` for `seconds` of the timeline; returns a summary.
pub fn export(model: &Model, dir: &Path, cell: f64, seconds: f64) -> Result<String, String> {
    let mech = model.mech.as_ref().ok_or("no mechanism")?;
    let conn = model.conn.as_ref().ok_or("no connectivity")?;
    let loaded = &model.loaded;
    if model.low.iter().any(Option::is_none) {
        return Err("the low-detail meshes are not loaded".into());
    }
    std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
    let physics = mech.spring_physics.as_ref();
    let v = |p: DVec3| format!("{} {} {}", p.x * M, p.y * M, p.z * M);
    let dir3 = |d: DVec3| format!("{} {} {}", d.x, d.y, d.z);

    // MuJoCo bodies: one per mechanism body, and each part of the frame its own (fixed) body, so a
    // beam pinned to one frame part still meets the others (`nb + part`).
    let nb = mech.bodies.len();
    let mj = |part: u32| {
        let b = conn.graph.cluster_of[part as usize];
        if b == mech.ground { nb + part as usize } else { b as usize }
    };
    let mj_name = |i: usize| if i < nb { format!("b{i}") } else { format!("g{}", i - nb) };
    // Each body's triangles in model space, split on the grid.
    let mut cells: Vec<BTreeMap<(i64, i64, i64), Vec<DVec3>>> = vec![BTreeMap::new(); nb + conn.parts.len()];
    for body in &mech.bodies {
        for &p in &body.parts {
            let b = mj(p);
            let inst = conn.inst_of[p as usize] as usize;
            let key = loaded.instance_key[inst] as usize;
            let Some(mesh) = model.low.get(key).and_then(|m| m.as_ref()) else { continue };
            let xf = loaded.scene.instances[inst].xform;
            let (positions, indices) = mesh.triangles();
            for tri in indices.as_chunks::<3>().0 {
                // Each corner moved in along its normal by our collision shapes' inset, and again
                // as far, so the cell is a thin solid lying just inside the surface: parts built
                // face to face (a beam on its frame) only touch, as in our engine.
                let corner = |i: u32| {
                    let q = positions[i as usize];
                    xf.transform_point3(DVec3::new(f64::from(q[0]), f64::from(q[1]), f64::from(q[2])))
                };
                let (p0, p1, p2) = (corner(tri[0]), corner(tri[1]), corner(tri[2]));
                // The face's own normal (the meshes are wound counter-clockwise seen from outside;
                // a mirrored placement turns that round).
                let mut n = (p1 - p0).cross(p2 - p0).normalize_or_zero();
                if xf.matrix3.determinant() < 0.0 {
                    n = -n;
                }
                let pts: Vec<DVec3> =
                    [p0, p1, p2].into_iter().flat_map(|p| [p - n * kb_collide::INSET, p - n * (2.0 * kb_collide::INSET)]).collect();
                let c = pts.iter().fold(DVec3::ZERO, |a, &p| a + p) / pts.len() as f64;
                let k = ((c.x / cell).floor() as i64, (c.y / cell).floor() as i64, (c.z / cell).floor() as i64);
                cells[b].entry(k).or_default().extend(pts);
            }
        }
    }

    // Bodies made of pins and axles alone.
    let shaft_only: Vec<bool> = mech
        .bodies
        .iter()
        .map(|b| {
            !b.parts.is_empty()
                && b.parts.iter().all(|&p| {
                    let conns = &conn.parts[p as usize].data.conns;
                    // (A pin's own hollow, radius 4, is no hole another part goes in.)
                    conns.iter().any(|c| matches!(c.kind, kb_partdata::ConnKind::Cyl { gender: kb_partdata::Gender::Male, .. }))
                        && conns.iter().all(|c| match &c.kind {
                            kb_partdata::ConnKind::Cyl { gender: kb_partdata::Gender::Male, .. } => true,
                            kb_partdata::ConnKind::Cyl { sections, .. } => sections.iter().all(|x| x.radius < 5.0),
                            _ => false,
                        })
                })
        })
        .collect();
    let mut assets = String::new();
    let mut geoms: Vec<String> = vec![String::new(); cells.len()];
    let mut pieces = 0;
    for (b, body_cells) in cells.iter().enumerate() {
        for (n, pts) in body_cells.values().enumerate() {
            let all = pts.clone();
            let mut text = String::new();
            for p in &all {
                let _ = write!(text, "{} ", v(*p));
            }
            let name = format!("{}c{n}", mj_name(b));
            let _ = writeln!(assets, "    <mesh name=\"{name}\" vertex=\"{}\"/>", text.trim_end());
            // A body of pins and axles alone turns in the holes it sits in: it touches nothing.
            let solid = if b < nb && shaft_only[b] { " contype=\"0\" conaffinity=\"0\"" } else { "" };
            let _ = writeln!(geoms[b], "      <geom type=\"mesh\" mesh=\"{name}\"{solid}/>");
            pieces += 1;
        }
    }

    // The tree.
    let mut children: BTreeMap<Option<u32>, Vec<u32>> = BTreeMap::new();
    for (b, body) in mech.bodies.iter().enumerate() {
        children.entry(body.parent).or_default().push(b as u32);
    }
    let mut body_xml = String::new();
    fn write_body(
        out: &mut String,
        mech: &kb_mech::Mechanism,
        children: &BTreeMap<Option<u32>, Vec<u32>>,
        geoms: &[String],
        physics: Option<&kb_mech::dynamics::SpringPhysics>,
        b: u32,
        depth: usize,
    ) {
        let pad = "  ".repeat(depth + 2);
        let body = &mech.bodies[b as usize];
        let v = |p: DVec3| format!("{} {} {}", p.x * M, p.y * M, p.z * M);
        let _ = writeln!(out, "{pad}<body name=\"b{b}\" pos=\"0 0 0\">");
        let friction = |k: usize| physics.and_then(|p| p.coulomb.get(k).copied()).unwrap_or(0.0);
        if let (Some(k), Some(axis)) = (body.coord, body.axis) {
            let _ = writeln!(
                out,
                "{pad}  <joint name=\"j{k}\" type=\"hinge\" pos=\"{}\" axis=\"{} {} {}\" frictionloss=\"{}\"/>",
                v(axis.point),
                axis.dir.x,
                axis.dir.y,
                axis.dir.z,
                friction(k)
            );
        } else if let (Some(k), Some(dir)) = (body.coord, body.slide) {
            let _ = writeln!(out, "{pad}  <joint name=\"j{k}\" type=\"slide\" axis=\"{} {} {}\"/>", dir.x, dir.y, dir.z);
        }
        if let (Some(k), Some(axis)) = (body.slide_coord, body.axis) {
            let _ = writeln!(out, "{pad}  <joint name=\"j{k}\" type=\"slide\" axis=\"{} {} {}\"/>", axis.dir.x, axis.dir.y, axis.dir.z);
        }
        if body.parent.is_some() {
            match physics.and_then(|p| p.masses.get(b as usize)).filter(|m| m.mass_kg > 0.0) {
                Some(m) => {
                    let i = m.inertia;
                    let _ = writeln!(
                        out,
                        "{pad}  <inertial pos=\"{}\" mass=\"{}\" fullinertia=\"{} {} {} {} {} {}\"/>",
                        v(m.com),
                        m.mass_kg,
                        i.x_axis.x.max(1e-12),
                        i.y_axis.y.max(1e-12),
                        i.z_axis.z.max(1e-12),
                        i.y_axis.x,
                        i.z_axis.x,
                        i.z_axis.y
                    );
                }
                None => {
                    let _ = writeln!(out, "{pad}  <inertial pos=\"{}\" mass=\"1e-6\" diaginertia=\"1e-12 1e-12 1e-12\"/>", v(body.center));
                }
            }
        }
        out.push_str(&geoms[b as usize].replace("      <geom", &format!("{pad}  <geom")));
        for &c in children.get(&Some(b)).map(Vec::as_slice).unwrap_or(&[]) {
            write_body(out, mech, children, geoms, physics, c, depth + 1);
        }
        let _ = writeln!(out, "{pad}</body>");
    }
    for &r in children.get(&None).map(Vec::as_slice).unwrap_or(&[]) {
        write_body(&mut body_xml, mech, &children, &geoms, physics, r, 0);
    }
    for (i, g) in geoms.iter().enumerate().skip(nb).filter(|(_, g)| !g.is_empty()) {
        let _ = writeln!(body_xml, "    <body name=\"{}\" pos=\"0 0 0\">\n{}    </body>", mj_name(i), g);
    }

    // Gears and loops.
    let mut equality = String::new();
    let mut skipped = 0;
    for ci in 0..mech.couplings.len() {
        let coefs: Vec<(usize, f64)> = mech.coupling_coefs(ci).into_iter().filter(|c| c.1.abs() > 1e-12).collect();
        match coefs[..] {
            // c1·q1 + c2·q2 = 0: q1 = −(c2/c1)·q2.
            [(k1, c1), (k2, c2)] => {
                let _ = writeln!(equality, "    <joint joint1=\"j{k1}\" joint2=\"j{k2}\" polycoef=\"0 {} 0 0 0\"/>", -c2 / c1);
            }
            _ => skipped += 1,
        }
    }
    for cl in &mech.closures {
        let _ = writeln!(equality, "    <connect body1=\"b{}\" body2=\"b{}\" anchor=\"{}\"/>", cl.a, cl.b, v(cl.line.point));
    }

    // Pairs that never collide: overlapping as built, joined, or in mesh.
    let ix = crate::interference::WorldInput::gather(&model.low, loaded, conn).build();
    let mut exclude: BTreeSet<(usize, usize)> = BTreeSet::new();
    let mut pair = |a: usize, b: usize| {
        if a != b {
            exclude.insert((a.min(b), a.max(b)));
        }
    };
    for (i, j) in ix.world.overlapping_at_rest() {
        pair(mj(ix.item_part[i as usize]), mj(ix.item_part[j as usize]));
    }
    // Bodies joined, or joined through one part between them (a beam and its frame on one pin):
    // they sit face to face round the joint by design.
    let mut next: BTreeMap<usize, BTreeSet<usize>> = BTreeMap::new();
    for j in &conn.graph.joints {
        let (a, b) = (mj(j.a), mj(j.b));
        next.entry(a).or_default().insert(b);
        next.entry(b).or_default().insert(a);
    }
    for (&a, near) in &next {
        for &b in near {
            pair(a, b);
            for &c in next.get(&b).into_iter().flatten() {
                pair(a, c);
            }
        }
    }
    for c in &mech.couplings {
        let g = &conn.graph.meshes[c.mesh];
        pair(mj(g.a.0), mj(g.b.0));
    }
    let mut contact = String::new();
    for &(a, b) in &exclude {
        // Two frame parts never move against each other.
        if a >= nb && b >= nb {
            continue;
        }
        let _ = writeln!(contact, "    <exclude body1=\"{}\" body2=\"{}\"/>", mj_name(a), mj_name(b));
    }

    // Drives: each driven joint's speed through the timeline, as our timeline sets it.
    let steps = (seconds / DRIVE_DT).round() as usize + 1;
    let mut table: BTreeMap<usize, Vec<f64>> = BTreeMap::new();
    let mut m = mech.clone();
    for s in 0..steps {
        model.timeline.apply(&mut m, None, s as f64 * DRIVE_DT);
        if s == 0 && m.drivers.is_empty() {
            m.run_motors();
        }
        for d in &m.drivers {
            let Some((coefs, rhs)) = m.driver_coefs(d) else { continue };
            if let [(k, c)] = coefs[..] {
                table.entry(k).or_insert_with(|| vec![0.0; steps])[s] = rhs / c;
            }
        }
    }
    let mut actuators = String::new();
    for k in table.keys() {
        let _ = writeln!(actuators, "    <velocity name=\"d{k}\" joint=\"j{k}\" kv=\"50\"/>");
    }
    // A driven joint turns a heavy rotor, so what it pushes barely slows it (our drives are exact).
    for k in table.keys() {
        body_xml = body_xml.replacen(&format!("name=\"j{k}\" "), &format!("name=\"j{k}\" armature=\"1\" "), 1);
    }
    let gravity = physics.map_or(DVec3::ZERO, |p| p.gravity);
    let xml = format!(
        r#"<mujoco model="kinebrick">
  <compiler angle="radian"/>
  <option timestep="0.0005" gravity="{}" integrator="implicitfast"/>
  <default>
    <geom friction="0.3 0.005 0.0001" condim="3" rgba="0.7 0.7 0.7 1"/>
  </default>
  <asset>
{assets}  </asset>
  <worldbody>
{body_xml}  </worldbody>
  <equality>
{equality}  </equality>
  <contact>
{contact}  </contact>
  <actuator>
{actuators}  </actuator>
</mujoco>
"#,
        dir3(gravity)
    );
    std::fs::write(dir.join("model.xml"), xml).map_err(|e| e.to_string())?;
    let mut json = format!("{{\"dt\": {DRIVE_DT}, \"bodies\": {}, \"joints\": {{", mech.bodies.len());
    for (n, (k, speeds)) in table.iter().enumerate() {
        let list: Vec<String> = speeds.iter().map(|s| format!("{s:.6}")).collect();
        let _ = write!(json, "{}\"j{k}\": [{}]", if n > 0 { ", " } else { "" }, list.join(", "));
    }
    json.push_str("}}\n");
    std::fs::write(dir.join("drive.json"), json).map_err(|e| e.to_string())?;
    Ok(format!(
        "mjcf: {} bodies, {pieces} shape pieces ({cell} LDU cells), {} gear equalities ({skipped} left out), {} loop closures, {} pairs excluded, {} driven joints",
        mech.bodies.len(),
        mech.couplings.len() - skipped,
        mech.closures.len(),
        exclude.len(),
        table.len()
    ))
}

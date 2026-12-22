//! Drivetrain kinematics on hand-built models in `tests/models/conn/`, with the real LDraw
//! library. Skipped when no library is installed (CI sets `LDRAWDIR`).

use kb_connect::{PartInst, build};
use kb_ldraw::{Library, discover, parse_document};
use kb_mech::{IslandState, Mechanism};
use kb_mesh::{BakeSettings, MeshKey, bake, flatten_scene};
use kb_partdata::PartDataStore;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};

fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../..")
}

fn env() -> Option<&'static (Library, PartDataStore)> {
    static ENV: OnceLock<Option<(Library, PartDataStore)>> = OnceLock::new();
    ENV.get_or_init(|| {
        let cfg = discover();
        if cfg.roots.is_empty() {
            eprintln!("no LDraw library found; skipping");
            return None;
        }
        let lib = Library::open(cfg, Some(&std::env::temp_dir().join("kb-test-cache"))).ok()?;
        Some((lib, PartDataStore::load(&root().join("data"))))
    })
    .as_ref()
}

fn load(name: &str) -> Option<(Mechanism, Vec<String>)> {
    let (lib, store) = env()?;
    let path = root().join("tests/models/conn").join(name);
    let (doc, _) = parse_document(&std::fs::read(&path).expect("test model"));
    let scene = flatten_scene(lib, Arc::new(doc), Some(&path));
    let mut names = Vec::new();
    let parts: Vec<PartInst> = scene
        .instances
        .iter()
        .map(|i| {
            let MeshKey::Library(n) = &i.mesh else { panic!("library parts only") };
            names.push(n.stem().to_string());
            let bounds = bake(lib, n, &BakeSettings::default())
                .map(|m| (glam::DVec3::from(m.bounds_min.map(f64::from)), glam::DVec3::from(m.bounds_max.map(f64::from))));
            PartInst { xform: i.xform, data: store.resolve(lib, n), bounds }
        })
        .collect();
    let g = build(&parts);
    Some((Mechanism::build(&g, &parts, None), names))
}

fn body_of(m: &Mechanism, part: u32) -> u32 {
    m.bodies.iter().position(|b| b.parts.contains(&part)).unwrap() as u32
}

#[test]
fn frame_is_ground_and_gear_shaft_turns() {
    let Some((mut m, n)) = load("axle_gear.ldr") else { return };
    assert!(m.bodies[m.ground as usize].parts.contains(&0), "the beams are the frame");
    let shaft = body_of(&m, 5);
    assert_eq!(n[5], "3648b");
    assert_eq!(m.bodies[shaft as usize].parent, Some(m.ground));
    assert!(m.set_driver(shaft, 1.0));
    m.step(std::f64::consts::FRAC_PI_2);
    // A quarter turn about the vertical axle moves a tooth tip from +X to ∓Z.
    let p = m.poses[shaft as usize].transform_point3(glam::DVec3::new(30.0, -30.0, 0.0));
    assert!((p.x).abs() < 1e-9 && (p.z.abs() - 30.0).abs() < 1e-9, "{p:?}");
}

#[test]
fn eight_and_twenty_four_tooth_pair() {
    let Some((mut m, _)) = load("gears_8_24.ldr") else { return };
    let (b24, b8) = (body_of(&m, 5), body_of(&m, 7));
    let isl = m.island_of[m.bodies[b24 as usize].coord.unwrap()];
    assert_eq!(m.islands[isl].free_dof, 1);
    m.set_driver(b24, 2.0);
    m.step(0.1);
    assert_eq!(m.islands[isl].state, IslandState::Moving);
    let (w24, w8) = (m.angular_velocity(b24), m.angular_velocity(b8));
    assert!((w24.length() - 2.0).abs() < 1e-9);
    assert!((w8.y + 3.0 * w24.y).abs() < 1e-9, "8T turns 3× faster the other way: {w24:?} {w8:?}");
}

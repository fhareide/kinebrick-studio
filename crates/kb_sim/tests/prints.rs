//! Printed parts take their plain part's connectors, with the real LDraw library and our `data/`
//! folder. Skipped when no library is installed (CI sets `LDRAWDIR`).

use glam::{DAffine3, DVec3};
use kb_editor::snap::{Moving, PortKind, SnapPart, SnapWorld, mate, ports};
use kb_ldraw::{Library, PartName};
use kb_partdata::PartDataStore;
use std::path::Path;

fn open() -> Option<(std::sync::Arc<Library>, PartDataStore)> {
    let Ok(lib) = kb_sim::paths::open_library(None) else {
        eprintln!("no LDraw library found; skipping");
        return None;
    };
    Some((lib, PartDataStore::load(&Path::new(env!("CARGO_MANIFEST_DIR")).join("../../data"))))
}

#[test]
fn a_printed_arm_in_the_library_has_the_plain_ones_connectors() {
    let Some((lib, store)) = open() else { return };
    let conns = |n: &str| store.resolve(&lib, &PartName::new(n)).conns.len();
    assert!(conns("3818.dat") >= 3);
    assert_eq!(conns("3818pdg4.dat"), conns("3818.dat"));
}

/// A figure's printed arm, kept in the model's own file as a converter writes it, and a hand.
#[test]
fn a_hand_snaps_into_a_printed_arm_that_came_in_the_model() {
    let Some((lib, store)) = open() else { return };
    let arm = String::from_utf8(lib.read(&PartName::new("3818pdg4.dat")).unwrap().to_vec()).unwrap();
    let text = format!(
        "0 FILE main.ldr\r\n0 Main\r\n1 320 0 0 0 1 0 0 0 1 0 0 0 1 3818p1041133_1.dat\r\n1 78 -60 20 0 1 0 0 0 1 0 0 0 1 3820.dat\r\n0 NOFILE\r\n\
         0 FILE 3818p1041133_1.dat\r\n{arm}\r\n0 NOFILE\r\n"
    );
    let l = kb_sim::loader::scene_from_bytes(&lib, &store, None, text.as_bytes());
    let conn = kb_sim::loader::build_connectivity(&lib, &kb_mesh::MeshCache::new(None), &store, &l.scene);
    assert_eq!(conn.parts.len(), 2, "the arm is a part of the mechanism");
    let part = |i: usize, xform| SnapPart { xform, data: conn.parts[i].data.clone(), bounds: conn.parts[i].bounds };
    let world = SnapWorld::build(&[Some(part(0, conn.parts[0].xform))]);
    let moving = Moving::new(vec![part(1, DAffine3::IDENTITY)]);
    // The hand's peg (at its origin, along Z) and the arm's hole for it.
    let (arm, hand) = (ports(&conn.parts[0].data, conn.parts[0].bounds), ports(&conn.parts[1].data, conn.parts[1].bounds));
    let peg = hand.iter().position(|p| matches!(p.kind, PortKind::Male { .. }) && p.origin.length() < 0.1).unwrap();
    let hole = arm.iter().position(|p| matches!(p.kind, PortKind::Female { .. })).unwrap();
    let best = mate(&world, &moving, peg, hole as u32, 0).into_iter().next().expect("it snaps");
    let (at, way) = (best.pose.translation, best.pose.matrix3 * DVec3::Z);
    let port = &arm[hole];
    assert!((at - port.origin).reject_from(port.axis).length() < 0.01 && way.dot(port.axis).abs() > 0.999, "{best:?}");
    // And once there they are joined, the hand turning in the arm.
    let m = best.pose.to_cols_array();
    let seated = text.replace(
        "1 78 -60 20 0 1 0 0 0 1 0 0 0 1 3820.dat",
        &format!(
            "1 78 {} {} {} {} {} {} {} {} {} {} {} {} 3820.dat",
            m[9], m[10], m[11], m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]
        ),
    );
    let l = kb_sim::loader::scene_from_bytes(&lib, &store, None, seated.as_bytes());
    let conn = kb_sim::loader::build_connectivity(&lib, &kb_mesh::MeshCache::new(None), &store, &l.scene);
    assert!(
        matches!(conn.graph.joints.as_slice(), [j] if matches!(j.kind, kb_connect::JointKind::Revolute { .. })),
        "{:?}",
        conn.graph.joints
    );
}

#[test]
fn a_printed_arm_in_a_file_beside_the_model_is_one_too() {
    let Some((lib, store)) = open() else { return };
    let dir = tempfile::tempdir().unwrap();
    std::fs::write(dir.path().join("3818p1041133_1.dat"), lib.read(&PartName::new("3818pdg4.dat")).unwrap()).unwrap();
    let model = dir.path().join("main.ldr");
    std::fs::write(&model, "0 Main\r\n1 320 0 0 0 1 0 0 0 1 0 0 0 1 3818p1041133_1.dat\r\n").unwrap();
    let l = kb_sim::loader::load_scene(&lib, &store, &model).unwrap();
    let conn = kb_sim::loader::build_connectivity(&lib, &kb_mesh::MeshCache::new(None), &store, &l.scene);
    assert_eq!(conn.parts.len(), 1);
    assert_eq!(conn.parts[0].data.conns.len(), store.resolve(&lib, &PartName::new("3818.dat")).conns.len());
}

/// `cargo test -p kb_sim --test prints -- --ignored --nocapture`: what the rule reaches.
#[test]
#[ignore]
fn count() {
    let Some((lib, store)) = open() else { return };
    let (mut took, mut other) = (0, Vec::new());
    for e in lib.entries() {
        let Some((digits, rest)) = e.name.stem().split_once('p') else { continue };
        let plain = PartName::new(&format!("{digits}.dat"));
        if rest.is_empty() || !digits.starts_with(|c: char| c.is_ascii_digit()) || lib.entry(&plain).is_none() || e.moved_to.is_some() {
            continue;
        }
        let (a, b) = (store.resolve(&lib, &e.name), store.resolve(&lib, &plain));
        if std::sync::Arc::ptr_eq(&a, &b) {
            took += 1;
        } else if a.conns.len() != b.conns.len() {
            other.push(format!("{} {}/{}", e.name, a.conns.len(), b.conns.len()));
        }
    }
    println!("{took} prints take the plain part's data; {} others differ: {:?}", other.len(), &other[..other.len().min(60)]);
}

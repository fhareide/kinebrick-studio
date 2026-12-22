use crate::lines::{apply_pending, set_colour, set_transform};
use crate::*;
use glam::{DAffine3, DVec3};
use kb_ldraw::{ColorCode, Library, LibraryConfig, LibraryRoot, RootKind, RootSource, parse_document, write_document};
use kb_mesh::edit::PendingEdits;
use kb_mesh::{Scene, flatten_scene, reflatten_scene};
use proptest::prelude::*;
use std::sync::Arc;

const MPD: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16   100 0 0  0 0 1 0 1 0 -1 0 0   step.ldr\r\n0 NOFILE\r\n0 FILE step.ldr\r\n0 Step\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n";

fn editor(text: &str) -> Editor {
    Editor::new(EditDoc::new(vec![Arc::new(parse_document(text.as_bytes()).0)]))
}

fn bytes(ed: &Editor) -> String {
    String::from_utf8(write_document(&ed.docs()[0])).unwrap()
}

fn lib() -> (tempfile::TempDir, Library) {
    let dir = tempfile::tempdir().unwrap();
    let parts = dir.path().join("parts");
    std::fs::create_dir_all(&parts).unwrap();
    std::fs::write(parts.join("a.dat"), "0 A\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n").unwrap();
    std::fs::write(parts.join("b.dat"), "0 B\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n").unwrap();
    let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
    let l = Library::open(cfg, None).unwrap();
    (dir, l)
}

fn scene_of(l: &Library, ed: &Editor) -> Scene {
    reflatten_scene(l, ed.docs().to_vec(), vec![None], &|_| false)
}

#[test]
fn insert_at_the_end_goes_before_nofile_and_undo_restores_bytes() {
    let mut ed = editor(MPD);
    let end = ed.doc().end_of(0, 0).unwrap();
    assert_eq!(end, 4, "after the step line, before NOFILE");
    ed.run("Insert", |tx| tx.insert((0, 0, end), ["1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat".to_string()])).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("step.ldr\r\n1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n0 FILE step.ldr"), "{out}");
    assert_eq!(ed.edited().len(), 1);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), MPD);
    assert!(ed.edited().is_empty(), "back to the file's bytes");
    ed.redo().unwrap();
    assert_eq!(bytes(&ed), out);
}

fn hide_set(ids: &[usize]) -> std::collections::BTreeSet<usize> {
    ids.iter().copied().collect()
}

#[test]
fn a_hide_step_undoes_on_its_own_and_changes_no_document() {
    let mut ed = editor(MPD);
    let end = ed.doc().end_of(0, 0).unwrap();
    ed.run("Insert", |tx| tx.insert((0, 0, end), ["1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat".to_string()])).unwrap();
    let edited = bytes(&ed);
    ed.hide_step("Hide", hide_set(&[]), hide_set(&[1, 2]), hide_set(&[1, 2]));
    assert_eq!(ed.undo_label(), Some("Hide"));
    assert!(ed.hide_on_top() && ed.can_undo_edit());

    let back = ed.undo().unwrap().hidden.unwrap();
    assert_eq!((back.hidden, back.select), (hide_set(&[]), hide_set(&[1, 2])), "shown, and selected again");
    assert_eq!(ed.redo_label(), Some("Hide"));
    let again = ed.redo().unwrap().hidden.unwrap();
    assert_eq!((again.hidden, again.select), (hide_set(&[1, 2]), hide_set(&[])), "the selection stays");

    assert_eq!(bytes(&ed), edited);
    assert_eq!(ed.edited().len(), 1);
    ed.undo().unwrap();
    assert!(ed.undo().unwrap().hidden.is_none(), "next comes the edit");
    assert_eq!(bytes(&ed), MPD);
    assert!(ed.edited().is_empty(), "a hide step does not count as an edit");
}

#[test]
fn a_hide_step_clears_redo_and_does_not_mark_a_saved_model_edited() {
    let mut ed = editor(MPD);
    ed.hide_step("Hide", hide_set(&[]), hide_set(&[0]), hide_set(&[0]));
    assert!(ed.edited().is_empty() && !ed.can_undo_edit());
    ed.undo().unwrap();
    assert!(ed.edited().is_empty() && !ed.can_undo());
    ed.redo().unwrap();

    let end = ed.doc().end_of(0, 0).unwrap();
    ed.run("Insert", |tx| tx.insert((0, 0, end), ["1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat".to_string()])).unwrap();
    ed.undo().unwrap();
    assert!(ed.can_redo());
    ed.hide_step("Show hidden", hide_set(&[0]), hide_set(&[]), hide_set(&[]));
    assert!(!ed.can_redo());
}

#[test]
fn a_hide_step_ends_an_open_drag() {
    let mut ed = editor(MPD);
    let line = |x: i32| format!("1 16 {x} 0 0 1 0 0 0 1 0 0 0 1 a.dat");
    ed.run_merged("Move", 7, |tx| tx.replace((0, 0, 2), line(10))).unwrap();
    ed.hide_step("Hide", hide_set(&[]), hide_set(&[0]), hide_set(&[0]));
    ed.run_merged("Move", 7, |tx| tx.replace((0, 0, 2), line(20))).unwrap();
    ed.undo().unwrap();
    assert!(bytes(&ed).contains(&line(10)), "the later step is an entry of its own");
    assert!(ed.hide_on_top());
}

#[test]
fn appending_after_an_unterminated_last_line() {
    let src = "0 M\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat";
    let mut ed = editor(src);
    ed.run("Insert", |tx| tx.insert((0, 0, 2), ["1 4 0 0 0 1 0 0 0 1 0 0 0 1 b.dat".to_string()])).unwrap();
    assert_eq!(bytes(&ed), "0 M\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 b.dat");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
}

#[test]
fn a_moved_line_keeps_its_style_and_its_id() {
    let mut ed = editor(MPD);
    let id = ed.doc().line_id((0, 0, 3)).unwrap();
    let ch = ed
        .run("Move", |tx| {
            let x = lines::transform(tx.doc(), (0, 0, 3))?;
            tx.apply(set_transform(tx.doc(), (0, 0, 3), DAffine3::from_translation(DVec3::new(0.0, -8.0, 0.0)) * x)?)
        })
        .unwrap();
    assert_eq!(ch.moved.iter().copied().collect::<Vec<_>>(), vec![id]);
    assert!(!ch.structural());
    assert!(bytes(&ed).contains("1 16 100 -8 0 0 0 1 0 1 0 -1 0 0   step.ldr\r\n"), "{}", bytes(&ed));
    assert_eq!(ed.doc().line_id((0, 0, 3)), Some(id));
}

#[test]
fn recolouring_keeps_the_rest_of_the_line() {
    let mut ed = editor(MPD);
    let ch = ed.run("Colour", |tx| tx.apply(set_colour(tx.doc(), (0, 0, 3), ColorCode(14))?)).unwrap();
    assert_eq!(ch.recoloured.len(), 1);
    assert!(bytes(&ed).contains("1 14   100 0 0  0 0 1 0 1 0 -1 0 0   step.ldr\r\n"), "{}", bytes(&ed));
}

#[test]
fn a_drag_is_one_undo_entry() {
    let mut ed = editor(MPD);
    for _ in 0..5 {
        ed.run_merged("Move", 7, |tx| {
            let x = lines::transform(tx.doc(), (0, 0, 2))?;
            tx.apply(set_transform(tx.doc(), (0, 0, 2), DAffine3::from_translation(DVec3::X) * x)?)
        })
        .unwrap();
    }
    ed.seal();
    assert!(bytes(&ed).contains("1 16 5 0 0 1 0 0 0 1 0 0 0 1 a.dat"));
    ed.run("Delete", |tx| tx.remove((0, 0, 3), 1)).unwrap();
    ed.undo().unwrap();
    assert!(bytes(&ed).contains("1 16 5 0 0"), "the delete alone was undone");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), MPD, "the whole drag in one undo");
    assert!(!ed.can_undo());
}

#[test]
fn a_failed_transaction_changes_nothing() {
    let mut ed = editor(MPD);
    let r = ed.run("Bad", |tx| {
        tx.remove((0, 0, 2), 1)?;
        tx.insert((0, 0, 99), ["0 x".to_string()])
    });
    assert!(r.is_err());
    assert_eq!(bytes(&ed), MPD);
    assert!(!ed.can_undo());
    assert!(ed.run("Bad", |tx| tx.insert((0, 0, 1), ["0 FILE x.ldr".to_string()])).is_err());
    assert!(ed.run("Bad", |tx| tx.insert((0, 0, 1), ["0 a\r\n0 b".to_string()])).is_err());
}

#[test]
fn pending_edits_write_what_they_wrote_before() {
    // The placement fixes and connection overrides, as commands, give the same bytes as
    // `PendingEdits::apply` (which wrote them before the undo stack).
    let mut p = PendingEdits::default();
    p.lines.insert((0, 1, 2), DAffine3::from_translation(DVec3::new(10.0, -2.0, 0.0)));
    p.ids.insert((0, 0, 2), "p1".into());
    p.ids.insert((0, 1, 3), "p2".into());
    p.nosnap.insert((0, 1, 3));
    p.connections = Some(vec!["JOINT a=p1 b=p2 kind=turn".into(), "GROUND p1".into()]);
    let (doc, _) = parse_document(MPD.as_bytes());
    let scene = Scene { docs: vec![Arc::new(doc)], ..Default::default() };
    let want = String::from_utf8(write_document(&p.apply(&scene)[&0])).unwrap();
    let mut ed = editor(MPD);
    ed.run("Fixes", |tx| apply_pending(tx, &p)).unwrap();
    assert_eq!(bytes(&ed), want);
    // A second set replaces the first.
    let q = PendingEdits { connections: Some(vec!["JOINT a=p1 b=p2 kind=none".into()]), ..Default::default() };
    ed.run("Connections", |tx| apply_pending(tx, &q)).unwrap();
    let out = bytes(&ed);
    assert_eq!(out.matches("!KINEBRICK JOINT").count(), 1);
    assert!(!out.contains("GROUND") && out.contains("0 !KINEBRICK ID p1"), "{out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), want);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), MPD);
}

#[test]
fn connections_go_before_nofile_when_a_lone_zero_line_follows_it() {
    // Akiyuki's MPDs put a bare `0` after each `0 NOFILE`: it belongs to the file in the parse,
    // but new lines still go inside the file, not after it.
    let mpd = MPD.replace("0 NOFILE\r\n0 FILE step.ldr", "0 NOFILE \r\n0\r\n0 FILE step.ldr");
    let p = PendingEdits { connections: Some(vec!["GRAVITY on".into()]), ..Default::default() };
    let (doc, _) = parse_document(mpd.as_bytes());
    let scene = Scene { docs: vec![Arc::new(doc)], ..Default::default() };
    let want = String::from_utf8(write_document(&p.apply(&scene)[&0])).unwrap();
    let mut ed = editor(&mpd);
    ed.run("Connections", |tx| apply_pending(tx, &p)).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("step.ldr\r\n0 !KINEBRICK GRAVITY on\r\n0 NOFILE \r\n0\r\n0 FILE step.ldr"), "{out}");
    assert_eq!(out, want, "the same place as `PendingEdits::apply`");
    // A second set replaces the first, in the same place.
    ed.run("Connections", |tx| apply_pending(tx, &p)).unwrap();
    assert_eq!(bytes(&ed), out);
}

#[test]
fn inserted_and_removed_parts_flatten_and_round_trip() {
    let (_d, l) = lib();
    let mut ed = editor(MPD);
    let before = scene_of(&l, &ed);
    let keys0 = instance_keys(&before, ed.doc());
    assert_eq!(before.instances.len(), 3);
    // A new part above the first, and the step's first part deleted.
    ed.run("Edit", |tx| {
        tx.insert((0, 0, 2), ["1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat".to_string()])?;
        tx.remove((0, 1, 2), 1)
    })
    .unwrap();
    let after = scene_of(&l, &ed);
    assert_eq!(after.instances.len(), 3);
    let keys1 = instance_keys(&after, ed.doc());
    let map = remap(&keys0, &keys1);
    // Old 0 (a.dat, now line 3) is new 1; old 1 (deleted) is gone; old 2 is new 2.
    assert_eq!(map, vec![Some(1), None, Some(2)]);
    assert!(after.instances[0].mesh == kb_mesh::MeshKey::Library(kb_ldraw::PartName::new("b.dat")));
    // Saved and loaded again, the same parts in the same places.
    let reread = parse_document(&write_document(&ed.docs()[0])).0;
    let again = flatten_scene(&l, Arc::new(reread), None);
    assert_eq!(again.instances.len(), after.instances.len());
    for (a, b) in again.instances.iter().zip(&after.instances) {
        assert_eq!((a.mesh.clone(), a.color, a.origin), (b.mesh.clone(), b.color, b.origin));
        assert!(a.xform.translation.distance(b.xform.translation) < 1e-9);
    }
}

#[test]
fn a_script_edits_undoes_and_saves() {
    let s = script::parse(
        r#"(ops: [
            Insert(lines: ["1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat"]),
            Drag(line: 3, steps: [(10, 0, 0), (10, 0, 0)]),
            Recolour(line: 3, colour: 4),
            Remove(file: 1, line: 3),
            Undo,
            Undo,
            Redo,
        ])"#,
    )
    .unwrap();
    let mut ed = editor(MPD);
    let log = script::run(&mut ed, &s).unwrap();
    assert_eq!(log.len(), 7);
    let out = bytes(&ed);
    assert!(out.contains("1 4 20 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n"), "dragged 20 and recoloured: {out}");
    assert!(out.contains("1 14 0 -24 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE"), "{out}");
    assert!(out.contains("1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30"), "the delete was undone: {out}");
    assert!(script::run(&mut editor(MPD), &script::parse("(ops: [Remove(line: 40)])").unwrap()).is_err());
}

/// A random edit: what it does and where (taken modulo the file's size when applied).
#[derive(Debug, Clone)]
enum Rand {
    Insert(u32, u32, u8),
    Remove(u32, u32, u32),
    Move(u32, u32, i8),
    Colour(u32, u32, u8),
    Undo,
    Redo,
}

fn rand_op() -> impl Strategy<Value = Rand> {
    prop_oneof![
        (0..2u32, any::<u32>(), 0..4u8).prop_map(|(f, l, n)| Rand::Insert(f, l, n)),
        (0..2u32, any::<u32>(), 1..3u32).prop_map(|(f, l, n)| Rand::Remove(f, l, n)),
        (0..2u32, any::<u32>(), any::<i8>()).prop_map(|(f, l, d)| Rand::Move(f, l, d)),
        (0..2u32, any::<u32>(), any::<u8>()).prop_map(|(f, l, c)| Rand::Colour(f, l, c)),
        Just(Rand::Undo),
        Just(Rand::Redo),
    ]
}

fn run_rand(ed: &mut Editor, op: &Rand) {
    let files = ed.docs()[0].files.len() as u32;
    let op = &match *op {
        Rand::Insert(f, l, n) => Rand::Insert(f % files, l, n),
        Rand::Remove(f, l, n) => Rand::Remove(f % files, l, n),
        Rand::Move(f, l, d) => Rand::Move(f % files, l, d),
        Rand::Colour(f, l, c) => Rand::Colour(f % files, l, c),
        ref o => o.clone(),
    };
    let len = |ed: &Editor, f| ed.doc().file_len(0, f).unwrap();
    let refs = |ed: &Editor, f: u32| -> Vec<u32> {
        (0..len(ed, f)).filter(|&l| matches!(ed.doc().entry((0, f, l)).unwrap().line, kb_ldraw::Line::Ref { .. })).collect()
    };
    let _ = match *op {
        Rand::Insert(f, l, n) => {
            let at = l % (len(ed, f) + 1);
            let lines =
                (0..n).map(|k| if k % 2 == 0 { format!("1 {k} {l} 0 0 1 0 0 0 1 0 0 0 1 a.dat") } else { format!("0 // note {k}") });
            ed.run("Insert", |tx| tx.insert((0, f, at), lines.collect::<Vec<_>>()))
        }
        Rand::Remove(f, l, n) if len(ed, f) > n => {
            let at = (0, f, l % (len(ed, f) - n + 1));
            ed.run("Delete", |tx| tx.remove(at, n))
        }
        Rand::Move(f, l, d) if !refs(ed, f).is_empty() => {
            let r = refs(ed, f);
            let at = (0, f, r[l as usize % r.len()]);
            ed.run_merged("Move", u64::from(l % 2), |tx| {
                let x = lines::transform(tx.doc(), at)?;
                tx.apply(set_transform(tx.doc(), at, DAffine3::from_translation(DVec3::splat(f64::from(d) * 0.5)) * x)?)
            })
        }
        Rand::Colour(f, l, c) if !refs(ed, f).is_empty() => {
            let r = refs(ed, f);
            let at = (0, f, r[l as usize % r.len()]);
            ed.run("Colour", |tx| tx.apply(set_colour(tx.doc(), at, ColorCode(u32::from(c)))?))
        }
        Rand::Undo => Ok(ed.undo().unwrap_or_default()),
        Rand::Redo => Ok(ed.redo().unwrap_or_default()),
        _ => Ok(ChangeSet::default()),
    };
}

proptest! {
    #[test]
    fn random_edits_undone_give_the_original_bytes(ops in prop::collection::vec(rand_op(), 1..40)) {
        for src in [MPD, "0 M\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat"] {
            let mut ed = editor(src);
            for op in &ops {
                run_rand(&mut ed, op);
            }
            let edited = bytes(&ed);
            let mut undone = 0;
            while ed.undo().is_some() {
                undone += 1;
            }
            prop_assert_eq!(bytes(&ed), src);
            prop_assert!(ed.edited().is_empty());
            for _ in 0..undone {
                ed.redo();
            }
            prop_assert_eq!(bytes(&ed), edited.clone());
            // What is written reads back to the same lines.
            let reread = parse_document(edited.as_bytes()).0;
            let lines = |d: &kb_ldraw::Document| d.files.iter().flat_map(|f| f.lines.iter().map(|e| e.line.clone())).collect::<Vec<_>>();
            prop_assert_eq!(lines(&reread), lines(&ed.docs()[0]));
        }
    }
}

#[test]
fn deleting_a_part_takes_its_id_and_the_overrides_naming_it() {
    let src = "0 M\r\n0 !KINEBRICK NOSNAP\r\n0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK ID p2\r\n1 4 0 -8 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 0 -16 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK MESH a=p2:0 b=p3:1 on=true\r\n0 !KINEBRICK GROUND p1\r\n";
    let mut ed = editor(src);
    ed.run("Delete", |tx| ops::delete(tx, &[(0, 0, 3)].into_iter().collect())).unwrap();
    let out = bytes(&ed);
    assert_eq!(
        out,
        "0 M\r\n0 !KINEBRICK ID p2\r\n1 4 0 -8 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 0 -16 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK MESH a=p2:0 b=p3:1 on=true\r\n"
    );
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
}

#[test]
fn a_part_in_a_submodel_edits_as_the_submodel_line() {
    let (_d, l) = lib();
    let ed = editor(MPD);
    let s = scene_of(&l, &ed);
    // Instances 1 and 2 are the step's parts: both edit as the step line in the main file.
    assert_eq!(ops::unit_line(&s, 0), (0, 0, 2));
    assert_eq!(ops::unit_line(&s, 1), (0, 0, 3));
    let lines = ops::unit_lines(&s, [2]);
    assert_eq!(ops::instances_of(&s, &lines), vec![1, 2]);
}

/// A wheel submodel used twice, and one plain part.
const TWICE: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 16 200 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n0 Name: wheel.ldr\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n";

#[test]
fn inside_a_submodel_parts_edit_as_their_own_lines() {
    let (_d, l) = lib();
    let ed = editor(TWICE);
    let s = scene_of(&l, &ed);
    assert_eq!(s.placements.len(), 2);
    assert_eq!(ops::copies(&s, s.placements[0].file), 2);
    // Instances: the plain part, then each wheel's two parts.
    assert_eq!(ops::child_placement(&s, 1, None), Some(0));
    assert_eq!(ops::child_placement(&s, 0, None), None);
    assert_eq!(ops::unit_line_in(&s, 1, Some(0)), Some((0, 1, 3)));
    assert_eq!(ops::unit_line_in(&s, 3, Some(0)), None, "the other copy is outside");
    assert_eq!(ops::unit_line_in(&s, 0, Some(0)), None);
    let lines = ops::unit_lines_in(&s, [2], Some(0));
    assert_eq!(ops::instances_of_in(&s, &lines, Some(0)), vec![2], "only this copy's part");
    assert_eq!(ops::child_placement(&s, 2, Some(0)), None);
    assert!(ops::placement_in(&s, 0, 0) && !ops::placement_in(&s, 1, 0));
}

/// A car placing two copies of a wheel and a part of its own.
const NESTED: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 car.ldr\r\n0 NOFILE\r\n0 FILE car.ldr\r\n0 Car\r\n0 Name: car.ldr\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 16 50 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 4 20 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n0 Name: wheel.ldr\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 30 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n";

#[test]
fn a_click_takes_the_whole_submodel_or_just_the_part() {
    let (_d, l) = lib();
    let ed = editor(NESTED);
    let s = scene_of(&l, &ed);
    let x = |i: usize| s.instances[i].xform.translation.x;
    let at_x = |v: f64| (0..s.instances.len()).find(|&i| x(i) == v).unwrap();
    let (plain, wheel1_a, wheel2_b, car_b) = (at_x(0.0), at_x(110.0), at_x(180.0), at_x(120.0));
    let car = s.instances[car_b].parent;
    let wheel2 = s.instances[wheel2_b].parent;
    let mut all: Vec<usize> = (1..s.instances.len()).collect();
    all.retain(|&i| i != plain);

    // Submodel: the car placed in the model, whichever of its parts was clicked.
    let whole = |i| ops::click_pick(&s, i, None, true, 1).unwrap();
    assert_eq!(whole(wheel1_a), (None, all.clone()));
    assert_eq!(whole(car_b), (None, all.clone()));
    assert_eq!(whole(plain), (None, vec![plain]));
    // Inside the car, the wheel copy clicked.
    let (level, wheel) = ops::click_pick(&s, wheel2_b, car, true, 1).unwrap();
    assert_eq!((level, wheel.len()), (car, 2));
    assert!(wheel.contains(&wheel2_b) && !wheel.contains(&wheel1_a));
    assert_eq!(ops::click_pick(&s, plain, car, true, 1), None, "outside the entered car");

    // Part: the clicked part alone, at the level of the file that holds it.
    assert_eq!(ops::part_level(&s, wheel2_b, 1), wheel2);
    assert_eq!(ops::part_level(&s, car_b, 1), car);
    assert_eq!(ops::part_level(&s, plain, 1), None);
    for i in [wheel1_a, wheel2_b, car_b, plain] {
        let (level, picked) = ops::click_pick(&s, i, car, false, 1).unwrap();
        assert_eq!((level, picked), (ops::part_level(&s, i, 1), vec![i]), "even outside the entered car");
    }
    // A file that is not the model's own (here: every file, with no own documents) stays whole.
    assert_eq!(ops::part_level(&s, wheel2_b, 0), None);
    assert_eq!(ops::click_pick(&s, wheel2_b, None, false, 0).unwrap().1, all);
}

/// The 8094 report: every part sits in a submodel placed by the main file. Parts taken together
/// (L) are taken at the innermost submodel holding them all, not as that whole top-level copy.
#[test]
fn parts_taken_together_stay_parts_at_their_common_submodel() {
    let (_d, l) = lib();
    let ed = editor(NESTED);
    let s = scene_of(&l, &ed);
    let x = |i: usize| s.instances[i].xform.translation.x;
    let at_x = |v: f64| (0..s.instances.len()).find(|&i| x(i) == v).unwrap();
    let (plain, wheel1_a, wheel1_b, wheel2_b, car_b) = (at_x(0.0), at_x(110.0), at_x(130.0), at_x(180.0), at_x(120.0));
    let car = s.instances[car_b].parent;
    let (wheel1, wheel2) = (s.instances[wheel1_a].parent, s.instances[wheel2_b].parent);

    assert_eq!(ops::common_level(&s, [wheel1, wheel1]), wheel1);
    assert_eq!(ops::common_level(&s, [wheel1, wheel2]), car);
    assert_eq!(ops::common_level(&s, [wheel1, car]), car);
    assert_eq!(ops::common_level(&s, [wheel1, None]), None);
    assert_eq!(ops::common_level(&s, []), None);

    let pick = |set: &[usize], within| ops::parts_pick(&s, &set.iter().copied().collect(), within, 1).unwrap();
    // Two parts of one wheel copy: just them, inside that wheel.
    assert_eq!(pick(&[wheel1_a, wheel1_b], None), (wheel1, vec![wheel1_a, wheel1_b]));
    // A car part and a wheel part: inside the car, the part and that wheel copy, not the other one.
    let (level, got) = pick(&[car_b, wheel2_b], None);
    assert_eq!(level, car);
    assert!(got.contains(&car_b) && got.contains(&wheel2_b) && !got.contains(&wheel1_a) && got.len() == 3, "{got:?}");
    // With a part of the model itself, the level is the model: the car comes whole.
    let (level, got) = pick(&[plain, wheel1_a], None);
    assert_eq!((level, got.len()), (None, s.instances.len()));
    // Never above the entered submodel.
    assert_eq!(pick(&[wheel1_a, wheel1_b], car).0, wheel1);
    assert_eq!(ops::parts_pick(&s, &[plain].into(), car, 1), None, "outside the entered car");
}

#[test]
fn an_edit_inside_moves_every_copy_until_made_unique() {
    let (_d, l) = lib();
    let mut ed = editor(TWICE);
    ed.run("Move", |tx| {
        let x = crate::lines::transform(tx.doc(), (0, 1, 3))?;
        tx.apply(set_transform(tx.doc(), (0, 1, 3), DAffine3::from_translation(DVec3::new(0.0, -8.0, 0.0)) * x)?)
    })
    .unwrap();
    let s = scene_of(&l, &ed);
    let ys: Vec<f64> = s.instances.iter().map(|i| i.xform.translation.y).collect();
    assert_eq!(ys, vec![0.0, -8.0, 0.0, -8.0, 0.0], "both copies moved");

    let mut name = String::new();
    ed.run("Make unique", |tx| {
        name = ops::make_unique(tx, &s, 1)?;
        Ok(())
    })
    .unwrap();
    assert_eq!(name, "wheel-2.ldr");
    let text = bytes(&ed);
    assert!(text.contains("1 16 200 0 0 1 0 0 0 1 0 0 0 1 wheel-2.ldr"), "{text}");
    assert!(text.contains("0 FILE wheel-2.ldr\r\n0 Wheel\r\n0 Name: wheel-2.ldr\r\n"), "{text}");
    let s = scene_of(&l, &ed);
    assert_eq!(ops::copies(&s, s.placements[1].file), 1);
    let f = s.placements[1].file;
    ed.run("Move", |tx| {
        let at = (f.0, f.1, 3);
        let x = crate::lines::transform(tx.doc(), at)?;
        tx.apply(set_transform(tx.doc(), at, DAffine3::from_translation(DVec3::new(0.0, -8.0, 0.0)) * x)?)
    })
    .unwrap();
    let s = scene_of(&l, &ed);
    let ys: Vec<f64> = s.instances.iter().map(|i| i.xform.translation.y).collect();
    assert_eq!(ys, vec![0.0, -8.0, 0.0, -16.0, 0.0], "only the unique copy moved again");
    ed.undo().unwrap();
    ed.undo().unwrap();
    assert!(!bytes(&ed).contains("wheel-2"));
}

#[test]
fn making_a_plain_model_unique_turns_it_into_mpd_content() {
    let (dir, l) = lib();
    let main = dir.path().join("main.ldr");
    std::fs::write(&main, "0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\r\n1 16 50 0 0 1 0 0 0 1 0 0 0 1 sub.ldr\r\n").unwrap();
    std::fs::write(dir.path().join("sub.ldr"), "0 Sub\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n").unwrap();
    let doc = Arc::new(parse_document(&std::fs::read(&main).unwrap()).0);
    let s0 = kb_mesh::flatten_scene(&l, doc, Some(&main));
    let mut ed = Editor::new(EditDoc::new(s0.docs.clone()));
    let s = reflatten_scene(&l, ed.docs().to_vec(), s0.paths.clone(), &|_| false);
    assert_eq!(s.placements.len(), 2);
    ed.run("Make unique", |tx| ops::make_unique(tx, &s, 0).map(|_| ())).unwrap();
    assert!(ed.docs()[0].is_mpd);
    let s = reflatten_scene(&l, ed.docs().to_vec(), s0.paths.clone(), &|_| false);
    assert_eq!(s.instances.len(), 2);
    assert_ne!(s.placements[0].file, s.placements[1].file);
    assert_eq!(s.placements[0].file.0, 0, "the copy is a member of the model");
}

#[test]
fn appending_a_model_brings_its_files_and_renames_what_clashes() {
    let src = "0 Main\r\n0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n";
    let mut ed = editor(src);
    let a = ops::Appended {
        name: "arm.ldr".into(),
        main: vec![
            "0 An arm".into(),
            "0 Name: arm.ldr".into(),
            "0 !KINEBRICK VERSION 1".into(),
            "0 !KINEBRICK ID p1".into(),
            "1 4 40 0 0 1 0 0 0 1 0 0 0 1 a.dat".into(),
            "1 4 80 0 0 1 0 0 0 1 0 0 0 1 sub.ldr".into(),
            "0 !KINEBRICK GROUND p1".into(),
        ],
        files: vec![("sub.ldr".into(), vec!["0 Sub".into(), "1 1 0 0 0 1 0 0 0 1 0 0 0 1 b.dat".into()])],
    };
    let mut ids = Vec::new();
    ed.run("Append", |tx| {
        ids = ops::append(tx, "main.ldr", &a, &|n| n.eq_ignore_ascii_case("sub.ldr"))?;
        Ok(())
    })
    .unwrap();
    let text = bytes(&ed);
    assert!(text.starts_with("0 FILE main.ldr\r\n0 Main\r\n0 !KINEBRICK ID p1\r\n"), "{text}");
    assert!(text.contains("0 // Appended: arm.ldr\r\n0 // An arm\r\n0 !KINEBRICK ID p1-2\r\n"), "{text}");
    assert!(text.contains("1 4 80 0 0 1 0 0 0 1 0 0 0 1 sub-2.ldr"), "a local sub.ldr beside the model: {text}");
    assert!(text.contains("0 !KINEBRICK GROUND p1-2"), "{text}");
    assert!(text.contains("0 FILE sub-2.ldr\r\n0 Sub\r\n"), "{text}");
    assert!(!text.contains("VERSION") && !text.contains("Name: arm"), "{text}");
    assert_eq!(ids.len(), 7);
    let (_d, l) = lib();
    let s = scene_of(&l, &ed);
    assert_eq!(s.instances.len(), 3);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
}

#[test]
fn copy_and_paste_adds_moved_copies_at_the_end() {
    let mut ed = editor(MPD);
    let text = ops::copy_text(ed.doc(), &[(0, 0, 2), (0, 0, 3)].into_iter().collect());
    assert_eq!(text[1], "1 16   100 0 0  0 0 1 0 1 0 -1 0 0   step.ldr");
    let mut ids = Vec::new();
    ed.run("Paste", |tx| {
        ids = ops::paste(tx, (0, 0), &text, DVec3::new(20.0, 0.0, 0.0))?;
        Ok(())
    })
    .unwrap();
    assert_eq!(ids.len(), 2);
    let out = bytes(&ed);
    assert!(
        out.contains("step.ldr\r\n1 16 20 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16 120 0 0 0 0 1 0 1 0 -1 0 0   step.ldr\r\n0 NOFILE"),
        "{out}"
    );
    assert_eq!(ed.doc().find(ids[0]), Some((0, 0, 4)));
    // Text from another editor: only its part lines are taken.
    assert_eq!(ops::part_lines("0 Studio\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\n0 STEP\n"), vec!["1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat"]);
}

#[test]
fn replacing_a_part_keeps_its_colour_id_and_overrides_in_one_undo() {
    let src = "0 M\r\n0 !KINEBRICK ID p1\r\n1 0x2FF0000   0 0 0  1 0 0 0 1 0 0 0 1   a.dat\r\n0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n";
    let mut ed = editor(src);
    let to = DAffine3::from_translation(DVec3::new(10.0, 0.0, 0.0));
    let id = ed.doc().line_id((0, 0, 2)).unwrap();
    let ch = ed.run("Replace part", |tx| tx.apply(replace::set_part(tx.doc(), (0, 0, 2), to, &kb_ldraw::PartName::new("b.dat"))?)).unwrap();
    assert!(!ch.is_empty());
    assert_eq!(
        bytes(&ed),
        "0 M\r\n0 !KINEBRICK ID p1\r\n1 0x2FF0000 10 0 0 1 0 0 0 1 0 0 0 1   b.dat\r\n0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n"
    );
    assert_eq!(ed.doc().line_id((0, 0, 2)), Some(id), "the line keeps its id");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
    assert!(!ed.can_undo());
}

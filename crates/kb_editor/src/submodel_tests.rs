use crate::submodel::{self, Released};
use crate::*;
use kb_ldraw::{Library, LibraryConfig, LibraryRoot, RootKind, RootSource, parse_document, write_document};
use kb_mesh::{Scene, reflatten_scene};
use std::collections::BTreeSet;
use std::sync::Arc;

const PLAIN: &str = "0 Main\r\n1 4 10 0 20 1 0 0 0 1 0 0 0 1 a.dat\r\n0 STEP\r\n1 16 30.5 -8 20 0 0 1 0 1 0 -1 0 0 b.dat\r\n1 2 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n";

/// A wheel submodel used twice (the second turned, the first in red), and one plain part.
const TWO: &str = "0 FILE main.ldr\r\n0 Main\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 16 100 -8 0 0 0 1 0 1 0 -1 0 0 wheel.ldr\r\n1 14 0 40 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n0 Name: wheel.ldr\r\n1 16 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 STEP\r\n1 1 30 0 5.25 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n";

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
    for name in ["a", "b"] {
        std::fs::write(parts.join(format!("{name}.dat")), "0 P\r\n0 !LDRAW_ORG Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n").unwrap();
    }
    let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
    let l = Library::open(cfg, None).unwrap();
    (dir, l)
}

fn scene_of(l: &Library, ed: &Editor) -> Scene {
    reflatten_scene(l, ed.docs().to_vec(), vec![None], &|_| false)
}

/// Every part: its name, colour and rounded place and axes. The same set means nothing moved.
fn parts(s: &Scene) -> Vec<String> {
    let mut out: Vec<String> = s
        .instances
        .iter()
        .map(|i| {
            let m = i.xform.matrix3;
            let t = i.xform.translation;
            format!(
                "{:?} {} {:.5} {:.5} {:.5} {:.5?}",
                i.mesh,
                i.color.0,
                t.x,
                t.y,
                t.z,
                m.to_cols_array().map(|v| (v * 1e5).round() / 1e5 + 0.0)
            )
        })
        .collect();
    out.sort();
    out
}

fn make(ed: &mut Editor, s: &Scene, lines: &[At], name: &str) -> Result<LineId, EditError> {
    let lines: BTreeSet<At> = lines.iter().copied().collect();
    let mut id = None;
    ed.run("Make submodel", |tx| {
        id = Some(submodel::make(tx, s, &lines, name)?);
        Ok(())
    })?;
    Ok(id.unwrap())
}

fn release(ed: &mut Editor, s: &Scene, placements: &[u32]) -> Result<Released, EditError> {
    let mut out = Released::default();
    ed.run("Release submodel", |tx| {
        out = submodel::release(tx, s, placements)?;
        Ok(())
    })?;
    Ok(out)
}

/// The document as it reads back from its bytes.
fn reloaded(l: &Library, ed: &Editor) -> Scene {
    scene_of(l, &editor(&bytes(ed)))
}

#[test]
fn a_typed_name_becomes_a_file_name() {
    assert_eq!(submodel::file_name(" arm "), Some("arm.ldr".to_string()));
    assert_eq!(submodel::file_name("left arm.LDR"), Some("left arm.LDR".to_string()));
    assert_eq!(submodel::file_name("a/b"), None);
    assert_eq!(submodel::file_name("  "), None);
    let ed = editor(TWO);
    let taken = |n: &str| n == "submodel-1.ldr";
    assert_eq!(submodel::free_name(ed.doc(), 0, &taken), "submodel-2.ldr");
}

#[test]
fn selected_parts_become_a_submodel_where_they_were() {
    let (_d, l) = lib();
    let mut ed = editor(PLAIN);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    make(&mut ed, &s, &[(0, 0, 1), (0, 0, 3)], "arm.ldr").unwrap();
    let after = scene_of(&l, &ed);
    assert_eq!(parts(&after), before, "no part moved or changed colour");
    assert_eq!(after.placements.len(), 1);
    assert_eq!(after.instances.iter().filter(|i| i.parent == Some(0)).count(), 2);
    let text = bytes(&ed);
    assert!(text.starts_with("0 FILE "), "the plain file became MPD content: {text}");
    assert!(text.contains("0 FILE arm.ldr\r\n0 arm\r\n0 Name: arm.ldr\r\n"), "{text}");
    // The placing line stands where the first part was, its origin in whole LDU, in colour 16.
    let at = text.find("1 16 20 -4 20 1 0 0 0 1 0 0 0 1 arm.ldr").expect("placing line");
    assert!(at < text.find("0 STEP").unwrap(), "{text}");
    // The part keeps the number style of its line.
    assert!(text.contains("1 16 10.5 -4 0 0 0 1 0 1 0 -1 0 0 b.dat"), "{text}");
    assert_eq!(parts(&reloaded(&l, &ed)), before, "saved and read back");

    ed.undo().unwrap();
    assert_eq!(bytes(&ed), PLAIN, "undo gives the bytes back");
    ed.redo().unwrap();
    assert_eq!(parts(&scene_of(&l, &ed)), before);
    assert!(bytes(&ed).contains("0 FILE arm.ldr"));
}

#[test]
fn a_submodel_released_goes_back_to_its_lines() {
    let (_d, l) = lib();
    let mut ed = editor(PLAIN);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    make(&mut ed, &s, &[(0, 0, 1), (0, 0, 3)], "arm.ldr").unwrap();
    let s = scene_of(&l, &ed);
    let r = release(&mut ed, &s, &[0]).unwrap();
    assert_eq!((r.lines.len(), r.kept), (2, 0));
    let after = scene_of(&l, &ed);
    assert_eq!(parts(&after), before);
    assert!(after.placements.is_empty());
    let text = bytes(&ed);
    assert!(!text.contains("arm.ldr"), "the unused file went: {text}");
    assert!(text.contains("1 16 30.5 -8 20 0 0 1 0 1 0 -1 0 0 b.dat"), "the numbers come back: {text}");
}

#[test]
fn releasing_one_copy_keeps_the_others_linked() {
    let (_d, l) = lib();
    let mut ed = editor(TWO);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    let r = release(&mut ed, &s, &[1]).unwrap();
    assert_eq!((r.lines.len(), r.kept), (2, 1));
    let after = scene_of(&l, &ed);
    assert_eq!(parts(&after), before, "the turned copy stays where it was");
    assert_eq!(after.placements.len(), 1);
    assert_eq!(after.instances.iter().filter(|i| i.parent.is_none()).count(), 3);
    assert!(bytes(&ed).contains("0 FILE wheel.ldr"), "the other copy still needs it");

    ed.undo().unwrap();
    assert_eq!(bytes(&ed), TWO);
}

#[test]
fn releasing_every_copy_removes_the_file_and_colours_stay() {
    let (_d, l) = lib();
    let mut ed = editor(TWO);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    release(&mut ed, &s, &[0, 1]).unwrap();
    let after = scene_of(&l, &ed);
    assert_eq!(parts(&after), before, "colour 16 took the red of its placing line");
    assert!(after.placements.is_empty());
    let text = bytes(&ed);
    assert!(!text.contains("wheel.ldr"), "{text}");
    assert!(text.contains("1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat"), "{text}");
    assert_eq!(parts(&reloaded(&l, &ed)), before);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), TWO);
}

#[test]
fn a_submodel_nests_and_releases_one_level_at_a_time() {
    let (_d, l) = lib();
    let mut ed = editor(TWO);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    // A placed submodel and a loose part into one new submodel.
    make(&mut ed, &s, &[(0, 0, 2), (0, 0, 4)], "outer.ldr").unwrap();
    let s = scene_of(&l, &ed);
    assert_eq!(parts(&s), before);
    assert_eq!(s.placements.len(), 3, "outer, the wheel in it, the other wheel");
    let wheel = s.placements.iter().position(|p| p.parent.is_some()).unwrap() as u32;
    assert_eq!(s.placements[wheel as usize].parent.map(|p| s.placements[p as usize].parent), Some(None));
    // Inside the submodel, one of its lines goes a level deeper.
    let outer = s.placements.iter().position(|p| p.parent.is_none() && s.placements[wheel as usize].parent == Some(0)).unwrap();
    assert_eq!(outer, 0);
    let f = s.placements[0].file;
    let loose = s.instances.iter().find(|i| i.parent == Some(0)).unwrap().origin;
    assert_eq!((loose.0, loose.1), f);
    make(&mut ed, &s, &[loose], "inner.ldr").unwrap();
    let s = scene_of(&l, &ed);
    assert_eq!(parts(&s), before);
    assert_eq!(s.placements.len(), 4);
    assert_eq!(parts(&reloaded(&l, &ed)), before, "saved and read back");
    // The outer one released: the wheel and inner are placed by the model again.
    let r = release(&mut ed, &s, &[0]).unwrap();
    assert_eq!((r.lines.len(), r.kept), (2, 0));
    let s = scene_of(&l, &ed);
    assert_eq!(parts(&s), before);
    assert_eq!(s.placements.iter().filter(|p| p.parent.is_none()).count(), 3);
    assert!(!bytes(&ed).contains("outer.ldr"), "{}", bytes(&ed));
}

#[test]
fn making_inside_a_repeated_submodel_changes_every_copy_alike() {
    let (_d, l) = lib();
    let mut ed = editor(TWO);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    let f = s.placements[0].file;
    make(&mut ed, &s, &[(f.0, f.1, 3)], "hub.ldr").unwrap();
    let s = scene_of(&l, &ed);
    assert_eq!(parts(&s), before);
    assert_eq!(s.placements.iter().filter(|p| p.parent.is_some()).count(), 2, "each copy has it");
}

#[test]
fn ids_and_marks_travel_with_their_parts() {
    let (_d, l) = lib();
    let text = "0 Main\r\n0 !KINEBRICK NOSNAP\r\n0 !KINEBRICK ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK ID p2\r\n1 4 40 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n";
    let mut ed = editor(text);
    let s = scene_of(&l, &ed);
    make(&mut ed, &s, &[(0, 0, 3)], "one.ldr").unwrap();
    let out = bytes(&ed);
    assert!(out.contains("0 Name: one.ldr\r\n0 !KINEBRICK NOSNAP\r\n0 !KINEBRICK ID p1\r\n1 4 0 0 0"), "{out}");
    let main = out.split("0 FILE one.ldr").next().unwrap();
    assert!(!main.contains("ID p1") && !main.contains("NOSNAP"), "{out}");
    assert!(main.contains("JOINT a=p1 b=p2"), "overrides stay in the main file: {out}");
    // Released, the last copy keeps its id and mark.
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[0]).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("0 !KINEBRICK NOSNAP\r\n0 !KINEBRICK ID p1\r\n1 4 0 0 0"), "{out}");
    assert_eq!(out.matches("ID p1").count(), 1);
}

#[test]
fn a_mark_on_the_placing_line_goes_to_each_part() {
    let (_d, l) = lib();
    let text = TWO.replace("1 4 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr", "0 !KINEBRICK NOSNAP\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr");
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[0]).unwrap();
    assert_eq!(bytes(&ed).matches("NOSNAP").count(), 2, "{}", bytes(&ed));
}

/// `wheel.ldr` used twice with its two parts named; p9 is outside, at the far end of `x`.
fn named(extra: &str, x: f64) -> String {
    format!(
        "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n0 !KINEBRICK ID p9\r\n1 14 {x} 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n{extra}0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK ID p2\r\n1 16 20 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 NOFILE\r\n"
    )
}

#[test]
fn a_released_copy_gets_its_own_ids_and_overrides() {
    let (_d, l) = lib();
    let overrides = "0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK CONTACT a=p1,p2 b=p2\r\n";
    let mut ed = editor(&named(overrides, 0.0));
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[1]).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("0 !KINEBRICK ID p1-2\r\n1 16 100 0 0"), "{out}");
    assert!(out.contains("0 !KINEBRICK ID p2-2\r\n1 16 120 0 0"), "{out}");
    assert!(out.contains("0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK JOINT a=p1-2 b=p2-2 kind=turn\r\n"), "{out}");
    assert!(out.contains("0 !KINEBRICK CONTACT a=p1-2,p2-2 b=p2-2\r\n"), "{out}");
    assert_eq!(out.matches("ID p1\r\n").count(), 1, "the file keeps p1: {out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), named(overrides, 0.0));
}

#[test]
fn a_link_to_a_part_outside_stays_with_the_nearest_copy() {
    let (_d, l) = lib();
    let link = "0 !KINEBRICK JOINT a=p1 b=p9 kind=turn\r\n";
    // p9 beside the second copy: that copy's link goes with it, the file's id is free of it.
    let mut ed = editor(&named(link, 110.0));
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[1]).unwrap();
    assert!(bytes(&ed).contains("JOINT a=p1-2 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1 "), "{}", bytes(&ed));
    // p9 beside the first copy: the link stays there.
    let mut ed = editor(&named(link, 10.0));
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[1]).unwrap();
    assert!(bytes(&ed).contains("JOINT a=p1 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1-2"), "{}", bytes(&ed));
}

#[test]
fn both_copies_released_share_nothing() {
    let (_d, l) = lib();
    let mut ed = editor(&named("0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n", 0.0));
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[0, 1]).unwrap();
    let out = bytes(&ed);
    assert_eq!(out.matches("ID p1\r\n").count(), 1, "{out}");
    assert_eq!(out.matches("ID p1-2\r\n").count(), 1, "{out}");
    assert_eq!(out.matches("JOINT").count(), 2, "{out}");
    assert!(!out.contains("wheel.ldr"), "{out}");
}

fn make_unique(ed: &mut Editor, s: &Scene, p: u32) -> String {
    let mut name = String::new();
    ed.run("Make unique", |tx| {
        name = ops::make_unique(tx, s, p)?;
        Ok(())
    })
    .unwrap();
    name
}

/// `file`'s text in the saved bytes.
fn member(text: &str, file: &str) -> String {
    let from = text.find(&format!("0 FILE {file}\r\n")).unwrap_or_else(|| panic!("no {file}: {text}"));
    text[from..].split("0 NOFILE").next().unwrap().to_string()
}

#[test]
fn a_copy_made_unique_gets_its_own_ids_and_overrides() {
    let (_d, l) = lib();
    let overrides = "0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n";
    let text = named(overrides, 0.0);
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    assert_eq!(make_unique(&mut ed, &s, 1), "wheel-2.ldr");
    let out = bytes(&ed);
    let copy = member(&out, "wheel-2.ldr");
    assert!(copy.contains("0 !KINEBRICK ID p1-2\r\n1 16 0 0 0"), "{out}");
    assert!(copy.contains("0 !KINEBRICK ID p2-2\r\n1 16 20 0 0"), "{out}");
    assert_eq!(out.matches("ID p1\r\n").count(), 1, "an id names one line: {out}");
    assert_eq!(out.matches("ID p2\r\n").count(), 1, "{out}");
    assert!(out.contains("0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n0 !KINEBRICK JOINT a=p1-2 b=p2-2 kind=turn\r\n"), "{out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), text, "undo gives the bytes back");
}

#[test]
fn an_override_inside_the_file_stays_with_its_copy() {
    let (_d, l) = lib();
    let joint = "0 !KINEBRICK JOINT a=p1 b=p2 kind=turn\r\n";
    let text =
        named("", 0.0).replace("1 16 20 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n", &format!("1 16 20 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n{joint}"));
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    let out = bytes(&ed);
    assert!(member(&out, "wheel.ldr").contains(joint), "{out}");
    assert_eq!(member(&out, "wheel.ldr").matches("JOINT").count(), 1, "{out}");
    assert!(member(&out, "wheel-2.ldr").contains("JOINT a=p1-2 b=p2-2 kind=turn"), "{out}");
    assert_eq!(out.matches("JOINT").count(), 2, "{out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), text);
}

#[test]
fn a_link_to_a_part_outside_goes_with_the_copy_made_unique_when_it_was_the_nearest() {
    let (_d, l) = lib();
    let link = "0 !KINEBRICK JOINT a=p1 b=p9 kind=turn\r\n";
    // In the main file: the line takes the new id, or stays.
    let mut ed = editor(&named(link, 110.0));
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    assert!(bytes(&ed).contains("JOINT a=p1-2 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1 "), "{}", bytes(&ed));
    let mut ed = editor(&named(link, 10.0));
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    assert!(bytes(&ed).contains("JOINT a=p1 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1-2"), "{}", bytes(&ed));
    // In the file itself: one line, in the file of the copy it was for.
    let inside = |x: f64| named("", x).replace("b.dat\r\n", &format!("b.dat\r\n{link}"));
    let text = inside(110.0);
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    let out = bytes(&ed);
    assert!(member(&out, "wheel-2.ldr").contains("JOINT a=p1-2 b=p9"), "{out}");
    assert_eq!(out.matches("JOINT").count(), 1, "{out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), text);
    let mut ed = editor(&inside(10.0));
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    let out = bytes(&ed);
    assert!(member(&out, "wheel.ldr").contains("JOINT a=p1 b=p9"), "{out}");
    assert_eq!(out.matches("JOINT").count(), 1, "{out}");
}

#[test]
fn an_override_on_parts_elsewhere_stays_in_the_file_it_is_in() {
    let (_d, l) = lib();
    let text = named("", 0.0)
        .replace(
            "0 NOFILE\r\n0 FILE wheel.ldr",
            "0 !KINEBRICK ID p8\r\n1 14 0 40 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n0 FILE wheel.ldr",
        )
        .replace("b.dat\r\n", "b.dat\r\n0 !KINEBRICK JOINT a=p8 b=p9 kind=turn\r\n");
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    let out = bytes(&ed);
    assert_eq!(out.matches("JOINT a=p8 b=p9 kind=turn").count(), 1, "overrides apply to the whole model: {out}");
    assert!(member(&out, "wheel.ldr").contains("JOINT a=p8"), "{out}");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), text);
}

/// `outer.ldr` used twice, 1000 apart, with one line placing `wheel.ldr`; p9 beside its second use.
fn nested(link: &str) -> String {
    format!(
        "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 outer.ldr\r\n1 16 1000 0 0 1 0 0 0 1 0 0 0 1 outer.ldr\r\n1 16 0 80 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n0 !KINEBRICK ID p9\r\n1 14 1010 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n{link}0 NOFILE\r\n0 FILE outer.ldr\r\n0 Outer\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 wheel.ldr\r\n0 NOFILE\r\n0 FILE wheel.ldr\r\n0 Wheel\r\n0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n"
    )
}

/// The placing line in `outer.ldr` stands for two placements; the first is the one picked.
fn in_outer(s: &Scene) -> u32 {
    s.placements.iter().position(|p| p.parent.is_some()).unwrap() as u32
}

#[test]
fn every_placement_of_a_line_counts_as_the_nearest_copy() {
    let (_d, l) = lib();
    let link = "0 !KINEBRICK JOINT a=p1 b=p9 kind=turn\r\n";
    // p9 is nearest the wheel in the second outer. The line changed is the same for both.
    let mut ed = editor(&nested(link));
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, in_outer(&s));
    assert!(bytes(&ed).contains("JOINT a=p1-2 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1 "), "{}", bytes(&ed));

    let mut ed = editor(&nested(link));
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[in_outer(&s)]).unwrap();
    assert!(bytes(&ed).contains("JOINT a=p1-2 b=p9"), "{}", bytes(&ed));
    assert!(!bytes(&ed).contains("JOINT a=p1 "), "{}", bytes(&ed));
}

#[test]
fn a_helper_in_a_copy_made_unique_runs_on_the_new_ids() {
    let (_d, l) = lib();
    let block = "0 !KINEBRICK FLEX BEGIN id=f1\r\n0 !KINEBRICK FLEX wrap=p1 side=in\r\n0 !KINEBRICK GENERATED BEGIN\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK FLEX END\r\n";
    let text = named("", 0.0);
    let text = format!("{}{block}0 NOFILE\r\n", text.strip_suffix("0 NOFILE\r\n").unwrap());
    let mut ed = editor(&text);
    ed.run("Stamp", |tx| helpers::stamp(tx, &helpers::blocks(tx.doc(), 0, 1)[0])).unwrap();
    let s = scene_of(&l, &ed);
    make_unique(&mut ed, &s, 1);
    let out = bytes(&ed);
    assert!(member(&out, "wheel-2.ldr").contains("FLEX wrap=p1-2 side=in"), "{out}");
    assert!(member(&out, "wheel.ldr").contains("FLEX wrap=p1 side=in"), "{out}");
    assert!(helpers::blocks(ed.doc(), 0, 2)[0].intact(ed.doc()), "the stamp still holds: {out}");
}

const HELPER: &str = "0 Main\r\n0 !KINEBRICK ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 4 40 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK ID p3\r\n1 4 80 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK FLEX BEGIN id=f1\r\n0 !KINEBRICK FLEX wrap=p1,p3 side=in\r\n0 !KINEBRICK GENERATED BEGIN\r\n1 0 40 -8 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK FLEX END\r\n";

/// [`HELPER`] with its block stamped.
fn with_helper() -> Editor {
    let mut ed = editor(HELPER);
    ed.run("Stamp", |tx| helpers::stamp(tx, &helpers::blocks(tx.doc(), 0, 0)[0])).unwrap();
    ed
}

#[test]
fn a_helper_goes_whole_with_what_it_runs_on() {
    let (_d, l) = lib();
    for start in [(0, 0, 2), (0, 0, 5), (0, 0, 9)] {
        // One wheel, the other, or the chain itself: all three come.
        let mut ed = with_helper();
        let s = scene_of(&l, &ed);
        let before = parts(&s);
        let picked = BTreeSet::from([start]);
        assert_eq!(submodel::with_helpers(ed.doc(), &picked).len(), 3);
        make(&mut ed, &s, &[start], "x.ldr").unwrap();
        let after = scene_of(&l, &ed);
        assert_eq!(parts(&after), before);
        let f = after.placements[0].file;
        let b = &helpers::blocks(ed.doc(), f.0, f.1)[0];
        assert!(b.intact(ed.doc()), "its parts moved with it and it is stamped again: {}", bytes(&ed));
        assert!(helpers::find_id(ed.doc(), f.0, f.1, "p1").is_some() && helpers::find_id(ed.doc(), f.0, f.1, "p3").is_some());
        assert!(helpers::blocks(ed.doc(), 0, 0).is_empty(), "{}", bytes(&ed));
        assert!(bytes(&ed).contains("1 4 40 0 0 1 0 0 0 1 0 0 0 1 a.dat"), "a part it doesn't use stays: {}", bytes(&ed));
        assert_eq!(parts(&reloaded(&l, &ed)), before);
        ed.undo().unwrap();
        assert_eq!(helpers::blocks(ed.doc(), 0, 0).len(), 1);
        assert!(helpers::blocks(ed.doc(), 0, 0)[0].intact(ed.doc()));
    }
}

#[test]
fn a_helper_comes_back_out_whole() {
    let (_d, l) = lib();
    let mut ed = with_helper();
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    let start = bytes(&ed);
    make(&mut ed, &s, &[(0, 0, 9)], "x.ldr").unwrap();
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[0]).unwrap();
    assert_eq!(parts(&scene_of(&l, &ed)), before);
    let b = &helpers::blocks(ed.doc(), 0, 0)[0];
    assert!(b.intact(ed.doc()), "{}", bytes(&ed));
    assert_eq!(b.id.as_deref(), Some("f1"));
    assert!(!bytes(&ed).contains("x.ldr"));
    ed.undo().unwrap();
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), start);
}

/// A wheel with a band round its two pulleys and a bent member, used twice.
const BANDED: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 w.ldr\r\n1 16 100 -8 0 0 0 1 0 1 0 -1 0 0 w.ldr\r\n0 NOFILE\r\n0 FILE w.ldr\r\n0 W\r\n0 !KINEBRICK ID p1\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK ID p2\r\n1 16 40 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK BAND BEGIN id=b1\r\n0 !KINEBRICK BAND file=kb-b1.dat\r\n0 !KINEBRICK BAND pulley=p1\r\n0 !KINEBRICK BAND pulley=p2\r\n0 !KINEBRICK GENERATED BEGIN\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK BAND END\r\n0 NOFILE\r\n0 FILE kb-b1.dat\r\n0 Band\r\n0 !LDRAW_ORG Unofficial_Part\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n";

fn banded() -> Editor {
    let mut ed = editor(BANDED);
    ed.run("Stamp", |tx| helpers::stamp(tx, &helpers::blocks(tx.doc(), 0, 1)[0])).unwrap();
    ed
}

#[test]
fn a_released_copy_of_a_helper_is_its_own() {
    let (_d, l) = lib();
    let mut ed = banded();
    let s = scene_of(&l, &ed);
    let start = bytes(&ed);
    let before: Vec<String> = parts(&s).into_iter().filter(|p| !p.contains("Doc")).collect();
    release(&mut ed, &s, &[1]).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("BAND BEGIN id=b1-2\r\n0 !KINEBRICK BAND file=kb-b1-2.dat\r\n0 !KINEBRICK BAND pulley=p1-2\r\n"), "{out}");
    assert!(out.contains("0 FILE kb-b1-2.dat\r\n") && out.contains("0 FILE kb-b1.dat\r\n"), "each its own member: {out}");
    let b = &helpers::blocks(ed.doc(), 0, 0)[0];
    assert!(b.intact(ed.doc()), "{out}");
    assert_eq!(b.subfiles(ed.doc()), vec!["kb-b1-2.dat"]);
    assert!(helpers::blocks(ed.doc(), 0, 1)[0].intact(ed.doc()), "the file's own stays");
    let after = scene_of(&l, &ed);
    assert_eq!(after.instances.len(), s.instances.len());
    assert_eq!(after.instances.iter().filter(|i| i.parent.is_none()).count(), 3, "two pulleys and the band");
    let now: Vec<String> = parts(&after).into_iter().filter(|p| !p.contains("Doc")).collect();
    assert_eq!(now, before);
    // Where the bent member stands in the model is what matters: it turned with its copy.
    let member = after.instances.iter().find(|i| i.parent.is_none() && matches!(i.mesh, kb_mesh::MeshKey::Doc { .. })).unwrap();
    assert!((member.xform.translation - s.placements[1].xform.translation).length() < 1e-6);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), start);
}

#[test]
fn the_last_copy_of_a_helper_keeps_its_names() {
    let (_d, l) = lib();
    let mut ed = banded();
    let s = scene_of(&l, &ed);
    release(&mut ed, &s, &[0, 1]).unwrap();
    let out = bytes(&ed);
    assert_eq!(out.matches("BAND BEGIN").count(), 2, "{out}");
    assert_eq!(out.matches("BAND BEGIN id=b1\r\n").count(), 1, "{out}");
    assert!(!out.contains("FILE w.ldr"), "{out}");
    for b in helpers::blocks(ed.doc(), 0, 0) {
        assert!(b.intact(ed.doc()), "{out}");
    }
}

#[test]
fn a_copy_made_unique_gets_its_own_helper_member() {
    let (_d, l) = lib();
    let mut ed = banded();
    let s = scene_of(&l, &ed);
    ed.run("Make unique", |tx| ops::make_unique(tx, &s, 1).map(|_| ())).unwrap();
    let out = bytes(&ed);
    assert!(out.contains("BAND BEGIN id=b1-2\r\n") && out.contains("1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-b1-2.dat"), "{out}");
    assert!(out.contains("0 FILE kb-b1-2.dat\r\n"), "{out}");
    let f = scene_of(&l, &ed).placements[1].file;
    assert!(helpers::blocks(ed.doc(), f.0, f.1)[0].intact(ed.doc()), "{out}");
}

#[test]
fn a_curves_free_points_keep_their_place() {
    let (_d, l) = lib();
    let block = "0 !KINEBRICK CURVE BEGIN id=c1\r\n0 !KINEBRICK CURVE family=f colour=0 handle=0.4 file=kb-c1.dat\r\n0 !KINEBRICK CURVE end=a on=p1 at=0,0,0 axis=0,1,0 hole=axle w=1\r\n0 !KINEBRICK CURVE end=b on=p1 at=0,0,10 axis=0,1,0 hole=axle w=1\r\n0 !KINEBRICK CURVE point at=30,-8,4 in=1 out=1\r\n0 !KINEBRICK GENERATED BEGIN\r\n1 0 0 0 0 1 0 0 0 1 0 0 0 1 kb-c1.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK CURVE END\r\n";
    let text = format!("0 Main\r\n0 !KINEBRICK ID p1\r\n1 4 100 40 0 1 0 0 0 1 0 0 0 1 a.dat\r\n{block}");
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    make(&mut ed, &s, &[(0, 0, 2)], "x.ldr").unwrap();
    let out = bytes(&ed);
    assert!(out.contains("1 16 100 40 0 1 0 0 0 1 0 0 0 1 x.ldr"), "{out}");
    assert!(out.contains("point at=-70,-48,4"), "the point stays where it is in the model: {out}");
    assert!(out.contains("end=a on=p1 at=0,0,0"), "ends on a part don't change: {out}");
}

#[test]
fn a_mirrored_turned_placement_keeps_the_parts_in_place() {
    let (_d, l) = lib();
    let text = TWO.replace("1 16 100 -8 0 0 0 1 0 1 0 -1 0 0 wheel.ldr", "1 16 100.125 -8 3 0.6 0 0.8 0 -1 0 -0.8 0 0.6 wheel.ldr");
    let mut ed = editor(&text);
    let s = scene_of(&l, &ed);
    let before = parts(&s);
    release(&mut ed, &s, &[1]).unwrap();
    assert_eq!(parts(&scene_of(&l, &ed)), before);
}

/// A panel submodel inside an arm submodel: a helper in the model reaches its part by id.
const NESTED: &str = "0 FILE main.ldr\r\n0 Main\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 arm.ldr\r\n0 NOFILE\r\n0 FILE arm.ldr\r\n0 Arm\r\n1 16 0 -50 0 0 0 1 0 1 0 -1 0 0 panel.ldr\r\n0 NOFILE\r\n0 FILE panel.ldr\r\n0 Panel\r\n0 !KINEBRICK ID p7\r\n1 4 10 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n";

#[test]
fn an_id_in_a_nested_submodel_is_found_through_its_placements() {
    let ed = editor(NESTED);
    let doc = ed.doc();
    assert!(helpers::find_id(doc, 0, 0, "p7").is_none(), "not a line of the model itself");
    let path = helpers::find_path(doc, 0, 0, "p7").unwrap();
    assert_eq!(path, vec![(0, 0, 2), (0, 1, 2), (0, 2, 3)]);
    // Arm at x 100; panel turned a quarter about Y (its +X to −Z) and 50 up; the part 10 along it.
    let x = helpers::id_pose(doc, 0, 0, "p7").unwrap();
    assert!(x.translation.distance(glam::DVec3::new(100.0, -50.0, -10.0)) < 1e-9, "{}", x.translation);
    // From the arm's own file, just the panel's placement and the line.
    assert_eq!(helpers::find_path(doc, 0, 1, "p7").unwrap(), vec![(0, 1, 2), (0, 2, 3)]);
    assert!(helpers::find_path(doc, 0, 0, "p9").is_none());
}

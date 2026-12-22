//! Helper blocks: finding, stamping, grouping, detaching, deleting and regenerating.

use crate::helpers::{self, Generated, Helper, Kinds};
use crate::lines::{set_transform, transform};
use crate::*;
use glam::{DAffine3, DVec3};
use kb_ldraw::{parse_document, write_document};
use smol_str::SmolStr;
use std::collections::BTreeSet;
use std::sync::Arc;

fn editor(text: &str) -> Editor {
    Editor::new(EditDoc::new(vec![Arc::new(parse_document(text.as_bytes()).0)]))
}

fn bytes(ed: &Editor) -> String {
    String::from_utf8(write_document(&ed.docs()[0])).unwrap()
}

/// A model with one helper of two generated parts, stamped with its real hash (or `bad`).
fn model(stamp: bool) -> String {
    let body = "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK TEST BEGIN id=t1\r\n0 !KINEBRICK TEST n=2\r\n0 !KINEBRICK GENERATED BEGIN hash=HASH\r\n1 4 0 -8 0 1 0 0 0 1 0 0 0 1 b.dat\r\n1 4 0 -16 0 1 0 0 0 1 0 0 0 1 b.dat\r\n0 !KINEBRICK GENERATED END\r\n0 !KINEBRICK TEST END\r\n1 16 40 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n";
    let ed = editor(&body.replace("HASH", "0"));
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    let h = if stamp { helpers::content_hash(ed.doc(), &b) } else { 1 };
    body.replace("HASH", &format!("{h:016x}"))
}

#[test]
fn a_block_is_found_with_its_wrapper_and_intent() {
    let ed = editor(&model(true));
    let bs = helpers::blocks(ed.doc(), 0, 0);
    assert_eq!(bs.len(), 1);
    let b = &bs[0];
    assert_eq!((b.span, b.begin, b.end), ((3, 10), 5, 8));
    assert_eq!((b.word.as_str(), b.id.as_deref()), ("TEST", Some("t1")));
    assert_eq!(b.intent(ed.doc()), ["n=2"]);
    assert_eq!(b.part_lines(ed.doc()), [(0, 0, 6), (0, 0, 7)]);
    assert!(b.intact(ed.doc()));
    assert!(!helpers::blocks(editor(&model(false)).doc(), 0, 0)[0].intact(editor(&model(false)).doc()), "a wrong hash: edited elsewhere");
}

#[test]
fn the_hash_ignores_spacing_but_not_content() {
    let ed = editor(&model(true));
    let spaced = model(true).replace("1 4 0 -8 0", "1  4  0  -8  0");
    assert!(helpers::blocks(editor(&spaced).doc(), 0, 0)[0].intact(editor(&spaced).doc()));
    let moved = model(true).replace("1 4 0 -8 0", "1 4 0 -9 0");
    assert!(!helpers::blocks(editor(&moved).doc(), 0, 0)[0].intact(editor(&moved).doc()));
    assert!(helpers::blocks(ed.doc(), 0, 0)[0].intact(ed.doc()));
}

/// The stamp is part of the file format (S13 §3.4): FNV-1a 64 over each generated line written
/// canonically (single spaces, numbers without trailing zeros) and a newline. Files saved by
/// every earlier version hold hashes made this way; a change here detaches all their helpers.
#[test]
fn the_hash_is_fnv1a_over_the_canonical_lines() {
    let text = model(true).replace("1 4 0 -8 0 1", "1  4  0.50 -8.250 0 1");
    let ed = editor(&text);
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    let canonical = "1 4 0.5 -8.25 0 1 0 0 0 1 0 0 0 1 b.dat\n1 4 0 -16 0 1 0 0 0 1 0 0 0 1 b.dat\n";
    let fnv = canonical.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, c| (h ^ u64::from(c)).wrapping_mul(0x0100_0000_01b3));
    assert_eq!(helpers::content_hash(ed.doc(), &b), fnv);
}

#[test]
fn one_part_selects_its_whole_intact_block() {
    let ed = editor(&model(true));
    let one: BTreeSet<At> = [(0, 0, 6)].into();
    assert_eq!(helpers::group_lines(ed.doc(), &one), [(0, 0, 6), (0, 0, 7)].into());
    let ed = editor(&model(false));
    assert_eq!(helpers::group_lines(ed.doc(), &one), one, "edited elsewhere: plain parts");
    let outside: BTreeSet<At> = [(0, 0, 2)].into();
    assert_eq!(helpers::group_lines(ed.doc(), &outside), outside);
}

fn move_lines(ed: &mut Editor, lines: &[At], by: DVec3) {
    ed.run("Move", |tx| {
        for &at in lines {
            let x = transform(tx.doc(), at)?;
            let cmd = set_transform(tx.doc(), at, DAffine3::from_translation(by) * x)?;
            tx.apply(cmd)?;
        }
        Ok(())
    })
    .unwrap();
}

#[test]
fn moving_an_intact_block_restamps_it_in_the_same_undo_entry() {
    let src = model(true);
    let mut ed = editor(&src);
    move_lines(&mut ed, &[(0, 0, 6), (0, 0, 7)], DVec3::new(20.0, 0.0, 0.0));
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    assert!(b.intact(ed.doc()), "restamped: still the helper's");
    assert_ne!(bytes(&ed), src);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src, "one undo puts the parts and the stamp back");
}

#[test]
fn a_block_edited_elsewhere_is_not_restamped() {
    let src = model(false);
    let mut ed = editor(&src);
    move_lines(&mut ed, &[(0, 0, 6)], DVec3::new(20.0, 0.0, 0.0));
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    assert_eq!(b.hash, Some(1), "the stamp stays as it was");
}

#[test]
fn detach_keeps_the_parts_as_plain_parts() {
    let src = model(true);
    let mut ed = editor(&src);
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    ed.run("Detach", |tx| helpers::detach(tx, &b)).unwrap();
    let out = bytes(&ed);
    assert!(!out.contains("!KINEBRICK"), "{out}");
    assert_eq!(out.matches("b.dat").count(), 2);
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
}

#[test]
fn deleting_all_of_a_blocks_parts_deletes_the_helper() {
    let src = model(true);
    let mut ed = editor(&src);
    let lines: BTreeSet<At> = [(0, 0, 6), (0, 0, 7), (0, 0, 10)].into();
    ed.run("Delete", |tx| ops::delete(tx, &lines)).unwrap();
    assert_eq!(bytes(&ed), "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n");
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
}

#[test]
fn files_go_into_an_mpd_only_and_undo_byte_for_byte() {
    let src = model(true);
    let mut ed = editor(&src);
    ed.run("File", |tx| tx.insert_file(0, 1, "kb-x.dat", &["0 X".to_string(), "3 16 0 0 0 1 0 0 0 1 0".to_string()])).unwrap();
    assert!(bytes(&ed).ends_with("0 NOFILE\r\n0 FILE kb-x.dat\r\n0 X\r\n3 16 0 0 0 1 0 0 0 1 0\r\n0 NOFILE\r\n"), "{}", bytes(&ed));
    assert_eq!(ed.doc().file_named(0, "KB-X.DAT"), Some(1));
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), src);
    let mut plain = editor("0 M\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n");
    let e = plain.run("File", |tx| tx.insert_file(0, 1, "kb-x.dat", &[])).unwrap_err();
    assert_eq!(e, EditError::NotMpd(0));
}

/// A test kind: `n` parts stacked above anchor `a`, and one bent part as an embedded file.
struct Stack {
    anchor: SmolStr,
    n: u32,
}

impl Helper for Stack {
    fn word(&self) -> &str {
        "STACK"
    }

    fn intent(&self) -> Vec<String> {
        vec![format!("a={} n={}", self.anchor, self.n)]
    }

    fn anchors(&self) -> Vec<SmolStr> {
        vec![self.anchor.clone()]
    }

    fn generate(&self, anchors: &[DAffine3]) -> Result<Generated, String> {
        let p = anchors[0].translation;
        let mut lines: Vec<String> =
            (1..=self.n).map(|k| format!("1 4 {} {} {} 1 0 0 0 1 0 0 0 1 b.dat", p.x, p.y - 8.0 * k as f64, p.z)).collect();
        lines.push(format!("1 4 {} {} {} 1 0 0 0 1 0 0 0 1 kb-s1.dat", p.x, p.y, p.z));
        let files = vec![("kb-s1.dat".to_string(), vec!["0 Bent".to_string(), format!("3 16 0 0 0 {} 0 0 0 1 0", p.x)])];
        Ok(Generated { lines, files })
    }
}

fn parse_stack(intent: &[String]) -> Option<Box<dyn Helper>> {
    let t = intent.first()?;
    let get = |k: &str| t.split_whitespace().find_map(|w| w.strip_prefix(k).and_then(|v| v.strip_prefix('=')));
    Some(Box::new(Stack { anchor: get("a")?.into(), n: get("n")?.parse().ok()? }))
}

const BASE: &str =
    "0 FILE main.ldr\r\n0 Main\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n1 16 100 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 NOFILE\r\n";

#[test]
fn a_helper_is_written_and_follows_its_anchor() {
    let mut ed = editor(BASE);
    let kinds = Kinds::default().with("STACK", parse_stack);
    ed.run("Stack", |tx| {
        let (id, _) = helpers::ensure_id(tx, (0, 0, 3))?;
        let end = tx.doc().end_of(0, 0).unwrap();
        helpers::insert(tx, (0, 0), end, "s1", &Stack { anchor: id, n: 2 })?;
        Ok(())
    })
    .unwrap();
    let made = bytes(&ed);
    assert!(made.contains("0 !KINEBRICK ID p1\r\n1 16 100 0 0"), "{made}");
    assert!(made.contains("0 !KINEBRICK STACK BEGIN id=s1\r\n0 !KINEBRICK STACK a=p1 n=2\r\n0 !KINEBRICK GENERATED BEGIN hash="), "{made}");
    assert!(made.contains("1 4 100 -16 0"), "{made}");
    assert!(made.contains("0 FILE kb-s1.dat\r\n0 Bent\r\n3 16 0 0 0 100 0"), "{made}");
    let b = helpers::blocks(ed.doc(), 0, 0).remove(0);
    assert!(b.intact(ed.doc()));
    assert!(kinds.helper(ed.doc(), &b).is_some(), "its intent reads back");

    // Move the anchor: the stack and its file follow, in one undo entry.
    let anchor = helpers::find_id(ed.doc(), 0, 0, "p1").unwrap();
    let mut changes = ChangeSet::default();
    ed.run("Move", |tx| {
        let x = transform(tx.doc(), anchor)?;
        let cmd = set_transform(tx.doc(), anchor, DAffine3::from_translation(DVec3::new(0.0, 0.0, 40.0)) * x)?;
        tx.apply(cmd)?;
        changes = tx.changes().clone();
        assert_eq!(helpers::follow_anchors(tx, &kinds, 0, &changes)?, 1);
        Ok(())
    })
    .unwrap();
    let out = bytes(&ed);
    assert!(out.contains("1 4 100 -16 40"), "{out}");
    assert_eq!(out.matches("0 FILE kb-s1.dat").count(), 1, "the file is replaced, not added");
    assert!(helpers::blocks(ed.doc(), 0, 0)[0].intact(ed.doc()));
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), made);

    // Deleting the stack's parts takes its file too.
    let parts: BTreeSet<At> = helpers::blocks(ed.doc(), 0, 0)[0].part_lines(ed.doc()).into_iter().collect();
    ed.run("Delete", |tx| ops::delete(tx, &parts)).unwrap();
    assert!(!bytes(&ed).contains("kb-s1"), "{}", bytes(&ed));
    ed.undo().unwrap();
    ed.undo().unwrap();
    assert_eq!(bytes(&ed), BASE);
}

#[test]
fn markers_another_program_left_alone_are_found() {
    let whole = model(true);
    assert!(helpers::stray_markers(editor(&whole).doc(), 0, 0).is_empty());
    // A program that dropped the wrapper's END and the generated BEGIN.
    let cut = whole.replace("0 !KINEBRICK TEST END\r\n", "").replacen("0 !KINEBRICK GENERATED BEGIN", "0 dropped", 1);
    let stray = helpers::stray_markers(editor(&cut).doc(), 0, 0);
    assert_eq!(stray, [(3, "TEST BEGIN".to_string()), (8, "GENERATED END".to_string())]);
    // A LOCKED block wraps parts with no generated block: fine.
    let locked = "0 Main\r\n0 !KINEBRICK LOCKED BEGIN\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n0 !KINEBRICK LOCKED END\r\n";
    assert!(helpers::stray_markers(editor(locked).doc(), 0, 0).is_empty());
}

#[test]
fn a_generated_part_goes_by_its_piece_id() {
    // A plug on a cable's plug: the part under it is generated, so it is `t1.1`, and no id line
    // goes into the generated block.
    let mut ed = editor(&model(true));
    let mut got = SmolStr::default();
    ed.run("Id", |tx| {
        got = helpers::ensure_id(tx, (0, 0, 7))?.0;
        Ok(())
    })
    .unwrap();
    assert_eq!(got, "t1.1");
    assert!(!bytes(&ed).contains("!KINEBRICK ID"));
    assert_eq!(helpers::find_id(ed.doc(), 0, 0, "t1.1"), Some((0, 0, 7)));
}

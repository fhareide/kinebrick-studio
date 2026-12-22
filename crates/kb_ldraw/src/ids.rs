//! Part ids that stay on their parts (plan `docs/plans/ldraw-roundtrip.md`, R1/R2).
//!
//! A `0 !KINEBRICK ID p4` line names the part line after it. Other programs keep such lines by
//! position (LeoCAD keeps them by line index and writes parts in step order), so after an edit
//! there the line can sit above another part. Saving writes what the id stood on:
//!
//! ```text
//! 0 !KINEBRICK ID p4 of=32123a.dat at=0,0,65
//! ```
//!
//! `of` is the part's file (normalised as [`PartName`], spaces as `%20`) and `at` its position,
//! in the frame of the file it is in. Loading checks each id against the part line under it
//! ([`reattach`]):
//! - the same part, where it was: fine;
//! - another line of the same part exactly where the id's part was: the id drifted onto a copy
//!   (a row of pins); it goes back to that line;
//! - the same part somewhere else, and no line where it was: the part was moved; fine;
//! - another part, or none: the id goes to the line of its part where it was, else it is left out
//!   (what named it then says so). It never goes to a part it may not have named.
//!
//! Ids without `of`/`at` (files saved before, or written by hand) are read as they are.

use crate::ast::{Line, Meta};
use crate::name::PartName;
use crate::parse::parse_line;
use crate::write::fmt_num;
use glam::{DAffine3, DVec3};

/// How close (LDU) a part must be to the id's `at` to be its part (`at` is written to 0.001).
const SAME_PLACE: f64 = 0.01;

/// What [`reattach`] did to an id.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct IdRepair {
    pub id: String,
    /// The part file the id said it stood on.
    pub part: String,
    /// The `0 FILE` member it is in (empty for a file without members).
    pub file: String,
    /// True: back on its part; false: left out, no line of its part was where it stood.
    pub moved: bool,
}

/// The words saved after an id for the part line `xform`/`file`: `of=32123a.dat at=0,0,65`.
pub fn fingerprint(file: &PartName, xform: &DAffine3) -> String {
    let t = xform.translation;
    let n = |v: f64| fmt_num((v * 1000.0).round() / 1000.0);
    format!("of={} at={},{},{}", spell(file), n(t.x), n(t.y), n(t.z))
}

/// `name` as an `of=` value: one word.
fn spell(name: &PartName) -> String {
    name.as_str().replace('%', "%25").replace(' ', "%20")
}

/// `ID` text (after `!KINEBRICK`) without its fingerprint words, then with `words` added.
pub fn with_fingerprint(text: &str, words: &str) -> String {
    let mut out: Vec<&str> = text.split_whitespace().filter(|w| !w.starts_with("of=") && !w.starts_with("at=")).collect();
    out.push(words);
    out.join(" ")
}

/// The id, `of` and `at` of an `ID` line's text (after `!KINEBRICK`).
fn read_id(text: &str) -> Option<(String, Option<String>, Option<DVec3>)> {
    let mut w = text.split_whitespace();
    if !w.next()?.eq_ignore_ascii_case("ID") {
        return None;
    }
    let id = w.next()?.to_string();
    let (mut of, mut at) = (None, None);
    for word in w {
        if let Some(v) = word.strip_prefix("of=") {
            of = Some(v.to_string());
        } else if let Some(v) = word.strip_prefix("at=") {
            let n: Vec<f64> = v.split(',').filter_map(|x| x.parse().ok()).collect();
            if let [x, y, z] = n[..] {
                at = Some(DVec3::new(x, y, z));
            }
        }
    }
    Some((id, of, at))
}

enum Kind {
    Id {
        id: String,
        of: Option<String>,
        at: Option<DVec3>,
    },
    Part {
        of: String,
        at: DVec3,
    },
    File(String),
    /// `GENERATED BEGIN` (true) or `END`.
    Generated(bool),
    Other,
}

/// `text` with every id that no longer stands on its part put back on it (or left out); as it
/// is, with no repairs, when every id is where it was.
pub fn reattach(text: Vec<u8>) -> (Vec<u8>, Vec<IdRepair>) {
    // Only files saved with fingerprints can have any to check.
    if !contains(&text, b"!KINEBRICK ID") || !contains(&text, b" of=") {
        return (text, Vec::new());
    }
    let lines: Vec<&[u8]> = text.split_inclusive(|&b| b == b'\n').collect();
    let mut diags = Vec::new();
    let kinds: Vec<Kind> = lines
        .iter()
        .map(|l| {
            let s = String::from_utf8_lossy(l);
            match parse_line(s.trim_end_matches(['\r', '\n']), 0, &mut diags) {
                Line::Meta(Meta::Kinebrick(t)) => match read_id(&t) {
                    Some((id, of, at)) => Kind::Id { id, of, at },
                    None => {
                        let mut w = t.split_whitespace();
                        match (w.next(), w.next()) {
                            (Some(g), Some(e)) if g.eq_ignore_ascii_case("GENERATED") => Kind::Generated(e.eq_ignore_ascii_case("BEGIN")),
                            _ => Kind::Other,
                        }
                    }
                },
                Line::Meta(Meta::File(name)) => Kind::File(name.to_string()),
                Line::Ref { xform, file, .. } => Kind::Part { of: spell(&file), at: xform.translation },
                _ => Kind::Other,
            }
        })
        .collect();
    // A helper's generated lines are hashed: ids and parts there are left as they are.
    let mut kinds = kinds;
    let mut generated = false;
    for k in &mut kinds {
        match k {
            Kind::Generated(begin) => generated = *begin,
            Kind::File(_) => generated = false,
            _ if generated => *k = Kind::Other,
            _ => {}
        }
    }
    // (first line, end) of each member.
    let mut members = Vec::new();
    let mut start = 0;
    for (i, k) in kinds.iter().enumerate() {
        if matches!(k, Kind::File(_)) && i > start {
            members.push((start, i));
            start = i;
        }
    }
    members.push((start, kinds.len()));

    // Line index of each id to move, and the part line it goes above (`None`: left out).
    let mut moves: Vec<(usize, Option<usize>)> = Vec::new();
    let mut repairs = Vec::new();
    for &(a, b) in &members {
        let file = match &kinds[a] {
            Kind::File(n) => n.clone(),
            _ => String::new(),
        };
        // The part line each id line stands on: the next one, unless another id comes first.
        let mut on: Vec<(usize, Option<usize>)> = Vec::new();
        let mut open: Vec<usize> = Vec::new();
        for (i, k) in kinds.iter().enumerate().take(b).skip(a) {
            match k {
                Kind::Id { .. } => {
                    on.extend(open.drain(..).map(|j| (j, None)));
                    open.push(i);
                }
                Kind::Part { .. } => on.extend(open.drain(..).map(|j| (j, Some(i)))),
                _ => {}
            }
        }
        on.extend(open.drain(..).map(|j| (j, None)));
        let part = |i: usize| match &kinds[i] {
            Kind::Part { of, at } => Some((of.as_str(), *at)),
            _ => None,
        };
        // Lines ids stay on.
        let mut claimed: Vec<usize> = Vec::new();
        let mut doubtful = Vec::new();
        for &(i, p) in &on {
            let Kind::Id { of: Some(of), at: Some(at), .. } = &kinds[i] else {
                claimed.extend(p);
                continue;
            };
            match p.and_then(|p| Some((p, part(p)?))) {
                Some((p, (o, pos))) if o == of && pos.distance(*at) <= SAME_PLACE => claimed.push(p),
                _ => doubtful.push((i, p)),
            }
        }
        for (i, p) in doubtful {
            let Kind::Id { id, of: Some(of), at: Some(at) } = &kinds[i] else { continue };
            let home =
                (a..b).find(|&j| !claimed.contains(&j) && part(j).is_some_and(|(o, pos)| o == of && pos.distance(*at) <= SAME_PLACE));
            let same_part = p.filter(|&p| !claimed.contains(&p) && part(p).is_some_and(|(o, _)| o == of));
            match (home, same_part) {
                (Some(h), _) => {
                    claimed.push(h);
                    moves.push((i, Some(h)));
                    repairs.push(IdRepair {
                        id: id.clone(),
                        part: of.replace("%20", " ").replace("%25", "%"),
                        file: file.clone(),
                        moved: true,
                    });
                }
                // Its part, moved: the id is where it belongs.
                (None, Some(p)) => claimed.push(p),
                (None, None) => {
                    moves.push((i, None));
                    repairs.push(IdRepair {
                        id: id.clone(),
                        part: of.replace("%20", " ").replace("%25", "%"),
                        file: file.clone(),
                        moved: false,
                    });
                }
            }
        }
    }
    if moves.is_empty() {
        return (text, repairs);
    }
    let eol: &[u8] = if contains(&text, b"\r\n") { b"\r\n" } else { b"\n" };
    let mut out = Vec::with_capacity(text.len());
    for (i, l) in lines.iter().enumerate() {
        if moves.iter().any(|&(m, _)| m == i) {
            continue;
        }
        for &(m, _) in moves.iter().filter(|&&(_, to)| to == Some(i)) {
            out.extend_from_slice(lines[m]);
            if !lines[m].ends_with(b"\n") {
                out.extend_from_slice(eol);
            }
        }
        out.extend_from_slice(l);
    }
    (out, repairs)
}

fn contains(hay: &[u8], needle: &[u8]) -> bool {
    hay.windows(needle.len()).any(|w| w == needle)
}

#[cfg(test)]
mod tests {
    use super::*;

    const A: &str = "1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
    const B: &str = "1 4 40 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n";
    const C: &str = "1 14 0 24 0 1 0 0 0 1 0 0 0 1 3002.dat\r\n";

    fn run(text: &str) -> (String, Vec<IdRepair>) {
        let (out, r) = reattach(text.as_bytes().to_vec());
        (String::from_utf8(out).unwrap(), r)
    }

    #[test]
    fn fingerprint_words() {
        let x = DAffine3::from_translation(DVec3::new(40.6317134, -8.5, 0.0));
        assert_eq!(fingerprint(&PartName::new("S\\My Part.DAT"), &x), "of=s/my%20part.dat at=40.632,-8.5,0");
        assert_eq!(with_fingerprint("ID p1 of=a.dat at=1,2,3 x=1", "of=b.dat at=0,0,0"), "ID p1 x=1 of=b.dat at=0,0,0");
    }

    #[test]
    fn ids_in_place_are_left_alone() {
        let text = format!("0 Main\r\n0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{A}0 !KINEBRICK ID p2 of=3001.dat at=40,0,0\r\n{B}");
        assert_eq!(run(&text), (text.clone(), vec![]));
        // No fingerprint: read as written.
        let old = format!("0 !KINEBRICK ID p1\r\n{C}{A}");
        assert_eq!(run(&old).0, old);
    }

    #[test]
    fn an_id_on_a_copy_of_its_part_goes_back() {
        // Parts reordered (a step change in another program): p1 now stands on the part at 40.
        let text = format!("0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{B}{A}");
        let (out, r) = run(&text);
        assert_eq!(out, format!("{B}0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{A}"));
        assert_eq!(r, vec![IdRepair { id: "p1".into(), part: "3001.dat".into(), file: String::new(), moved: true }]);
    }

    #[test]
    fn an_id_on_another_part_goes_to_its_own() {
        let text = format!("0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{C}{A}");
        assert_eq!(run(&text).0, format!("{C}0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{A}"));
    }

    #[test]
    fn a_moved_part_keeps_its_id() {
        let text = format!("0 !KINEBRICK ID p1 of=3001.dat at=0,0,-20\r\n{A}{C}");
        assert_eq!(run(&text), (text.clone(), vec![]));
    }

    #[test]
    fn an_id_whose_part_is_gone_is_left_out() {
        // Its part deleted elsewhere: it must not take the 3002 or the other 3001.
        let text = format!("0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{C}0 !KINEBRICK ID p2 of=3001.dat at=40,0,0\r\n{B}");
        let (out, r) = run(&text);
        assert_eq!(out, format!("{C}0 !KINEBRICK ID p2 of=3001.dat at=40,0,0\r\n{B}"));
        assert!(!r[0].moved);
    }

    #[test]
    fn generated_lines_are_not_touched() {
        let text = format!(
            "0 !KINEBRICK ID p1 of=3001.dat at=0,0,0
{C}0 !KINEBRICK GENERATED BEGIN hash=1
{A}0 !KINEBRICK GENERATED END
"
        );
        let (out, r) = run(&text);
        assert!(
            out.contains(
                "GENERATED BEGIN hash=1
1 4 0 0 0"
            ),
            "{out}"
        );
        assert!(!r[0].moved);
    }

    #[test]
    fn members_are_checked_on_their_own() {
        // The same part at the same place in another member is not this id's part.
        let text = format!("0 FILE main.ldr\r\n0 !KINEBRICK ID p1 of=3001.dat at=0,0,0\r\n{C}0 FILE sub.ldr\r\n{A}");
        let (out, r) = run(&text);
        assert_eq!(out, format!("0 FILE main.ldr\r\n{C}0 FILE sub.ldr\r\n{A}"));
        assert_eq!(r[0].file, "main.ldr");
    }
}

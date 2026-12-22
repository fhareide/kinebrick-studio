//! Giving our hand fixes back to LDCad's shadow library (<https://github.com/RolandMelkert/LDCadShadowLibrary>).
//!
//! For a part with a hand fix (`data/parts`), ours and LDCad's connectors are compared. The ones
//! LDCad's data does not cover are written as `0 !LDCAD` lines: appended to LDCad's own file for
//! the part when it has one, or in a new file with the library's header. Nothing of LDCad's is
//! removed: what LDCad has and we do not is only listed, for a person to judge. The files go in a
//! folder laid out like the library (`parts/…`), beside a `CHANGES.md` that says, part by part,
//! what was added, from which of our notes, and what was guessed (LDCad knows things we do not
//! model, like sliding).
//!
//! Matching: two connectors match when they are the same kind and gender on the same line, and
//! LDCad's cover ours along its whole length with the same section kind (round or axle) at every
//! point. Radii are not compared: LDCad draws pins with flexible ends and collars.

use crate::resolve::{Conn, ConnKind, ResolvedPart};
use crate::schema::{Gender, SecKind};
use glam::DVec3;
use kb_ldraw::{Library, PartName};
use std::fmt::Write as _;
use std::path::Path;

/// What one part gives back.
#[derive(Debug, Clone)]
pub struct GiveBack {
    pub name: PartName,
    pub description: String,
    /// Ours, not covered by LDCad's.
    pub added: Vec<Conn>,
    /// LDCad's, not covered by ours: listed, never removed.
    pub ldcad_only: Vec<Conn>,
    /// Whether LDCad has a file for the part (the new lines are appended to it).
    pub has_file: bool,
    /// The file to contribute, when anything was added.
    pub file: Option<String>,
    /// What the `!LDCAD` lines say that our data does not know.
    pub guesses: Vec<String>,
    /// Our data file's note.
    pub note: Option<String>,
}

impl GiveBack {
    /// Whether there is anything to contribute or look at.
    pub fn is_empty(&self) -> bool {
        self.added.is_empty() && self.ldcad_only.is_empty()
    }
}

/// Compares ours (`ours`) with LDCad's (`ldcad`) for one part and writes the file to contribute.
/// `ldcad_text` is LDCad's own file for the part, if it has one; `author` and `date` (YYYY-MM-DD)
/// go in its `!HISTORY` line.
pub fn give_back(
    name: &PartName,
    description: &str,
    ours: &ResolvedPart,
    ldcad: &ResolvedPart,
    ldcad_text: Option<&str>,
    author: &str,
    date: &str,
) -> GiveBack {
    let added: Vec<Conn> = ours.conns.iter().filter(|c| !covered(c, &ldcad.conns)).cloned().collect();
    let ldcad_only: Vec<Conn> = ldcad.conns.iter().filter(|c| !covered(c, &ours.conns)).cloned().collect();
    let mut guesses = Vec::new();
    let file = (!added.is_empty()).then(|| {
        let history = format!("0 !HISTORY {date} {{{author}}} Connectors from Kinebrick Studio's part data");
        let mut text = match ldcad_text {
            Some(t) => with_history(t, &history),
            None => format!(
                "0 LDCad shadow info for \"{description}\"\n\n0 Author: LDCad Shadow Library\n0 !LICENSE CC BY-SA 4.0, see LICENSE.md\n\n{history}\n\n"
            ),
        };
        for c in &added {
            let (line, guess) = snap_line(c);
            text.push_str(&line);
            text.push('\n');
            guesses.extend(guess);
            for o in ldcad.conns.iter().filter(|o| overlaps(c, o)) {
                guesses.push(format!(
                    "The added {} lies on the library's {}: keep one of the two (the file now has both).",
                    conn_text(c),
                    conn_text(o)
                ));
            }
        }
        text
    });
    guesses.sort();
    guesses.dedup();
    GiveBack {
        name: name.clone(),
        description: description.to_string(),
        added,
        ldcad_only,
        has_file: ldcad_text.is_some(),
        file,
        guesses,
        note: None,
    }
}

/// [`give_back`] for a part of `store`: ours as resolved from our data alone, LDCad's from its
/// shadow library (empty if the store has none). `None` when there is nothing to give back.
pub fn give_back_part(store: &crate::PartDataStore, lib: &Library, name: &PartName, author: &str, date: &str) -> Option<GiveBack> {
    let ours = store.resolve_with(lib, name, store.get(name));
    let ldcad = store.ldcad().map(|l| (*l.resolve(lib, name)).clone()).unwrap_or_default();
    let text = store.ldcad_dir().and_then(|d| std::fs::read(d.join("parts").join(name.as_str())).ok());
    let text = text.map(|b| String::from_utf8_lossy(&b).into_owned());
    let description = lib.entry(name).map_or_else(|| name.to_string(), |e| e.description.to_string());
    let mut g = give_back(name, &description, &ours, &ldcad, text.as_deref(), author, date);
    g.note = store.get(name).and_then(|d| d.notes.clone());
    (!g.is_empty()).then_some(g)
}

/// LDCad's text with our `!HISTORY` line after its last one (or after its header), ending in a
/// blank line so our lines follow.
fn with_history(text: &str, history: &str) -> String {
    let lines: Vec<&str> = text.lines().collect();
    let at = lines
        .iter()
        .rposition(|l| l.trim_start().starts_with("0 !HISTORY"))
        .or_else(|| lines.iter().position(|l| l.trim_start().starts_with("0 !LICENSE")));
    let mut out = String::new();
    for (i, l) in lines.iter().enumerate() {
        out.push_str(l);
        out.push('\n');
        if Some(i) == at {
            out.push_str(history);
            out.push('\n');
        }
    }
    if at.is_none() {
        out.push_str(history);
        out.push('\n');
    }
    if !out.ends_with("\n\n") {
        out.push('\n');
    }
    out
}

/// Whether `others` cover `c`: see the module comment.
pub(crate) fn covered(c: &Conn, others: &[Conn]) -> bool {
    match &c.kind {
        ConnKind::Stud { height } => others.iter().any(|o| {
            matches!(o.kind, ConnKind::Stud { height: h } if (h - height).abs() < 0.5)
                && o.origin.distance(c.origin) < 0.5
                && o.axis.dot(c.axis) > 0.99
        }),
        ConnKind::Ball { gender, radius } => others.iter().any(|o| {
            matches!(o.kind, ConnKind::Ball { gender: g, radius: r } if g == *gender && (r - radius).abs() < 0.5)
                && o.origin.distance(c.origin) < 0.5
        }),
        ConnKind::Cyl { gender, .. } => {
            let line: Vec<&Conn> = others
                .iter()
                .filter(|o| matches!(&o.kind, ConnKind::Cyl { gender: g, .. } if g == gender))
                .filter(|o| o.axis.dot(c.axis).abs() > 0.999 && (o.origin - c.origin).reject_from(c.axis).length() < 0.5)
                .collect();
            let len = c.length();
            // Every point along ours (1 LDU apart, ends left out) lies in one of theirs, of the
            // same section kind.
            let steps = (len.floor() as usize).max(1);
            (0..steps).all(|i| {
                let t = if len <= 1.0 { len * 0.5 } else { 0.5 + i as f64 * (len - 1.0) / (steps.max(2) - 1) as f64 };
                let Some(kind) = c.section_at(t).map(|s| s.kind) else { return false };
                let p = c.origin + c.axis * t;
                line.iter().any(|o| {
                    let u = (p - o.origin).dot(o.axis);
                    u >= -0.5 && u <= o.length() + 0.5 && o.section_at(u.clamp(0.0, o.length())).is_some_and(|s| s.kind == kind)
                })
            })
        }
    }
}

/// Whether two cylinders of the same gender share a line and overlap along it.
pub(crate) fn overlaps(a: &Conn, b: &Conn) -> bool {
    let (ConnKind::Cyl { gender: ga, .. }, ConnKind::Cyl { gender: gb, .. }) = (&a.kind, &b.kind) else { return false };
    if ga != gb || a.axis.dot(b.axis).abs() < 0.999 || (b.origin - a.origin).reject_from(a.axis).length() > 0.5 {
        return false;
    }
    let u0 = (b.origin - a.origin).dot(a.axis);
    let u1 = u0 + b.axis.dot(a.axis) * b.length();
    u0.max(u1) > 0.5 && u0.min(u1) < a.length() - 0.5
}

/// One connector as a `0 !LDCAD` line, and what in it our data does not say.
fn snap_line(c: &Conn) -> (String, Vec<String>) {
    let mut guesses = Vec::new();
    let pos = vec_text(c.origin);
    let line = match &c.kind {
        ConnKind::Stud { height } => {
            format!("0 !LDCAD SNAP_CYL [gender=M] [caps=one] [secs=R 6 {}] [pos={pos}] [ori={}]", num(*height), ori_text(c.axis))
        }
        ConnKind::Ball { gender, radius } => {
            format!("0 !LDCAD SNAP_SPH [gender={}] [radius={}] [pos={pos}]", gender_text(*gender), num(*radius))
        }
        ConnKind::Cyl { gender, sections, caps, friction } => {
            let secs: Vec<String> = sections
                .iter()
                .map(|s| format!("{} {} {}", if s.kind == SecKind::Axle { "A" } else { "R" }, num(s.radius), num(s.length)))
                .collect();
            let female = *gender == Gender::Female;
            let caps = match *caps {
                c if c == (!female, female) => "one",
                (false, false) => "none",
                (true, true) => "two",
                (true, false) => "A",
                (false, true) => "B",
            };
            guesses.push("`slide=true` on every cylinder: our data does not say where a pin or axle may slide.".to_string());
            if *friction {
                guesses.push("Friction is not in LDCad's data: friction pins and axles are written as plain ones.".to_string());
            }
            format!(
                "0 !LDCAD SNAP_CYL [gender={}] [caps={caps}] [secs={}] [slide=true] [pos={pos}] [ori={}]",
                gender_text(*gender),
                secs.join("   "),
                ori_text(c.axis)
            )
        }
    };
    (line, guesses)
}

fn gender_text(g: Gender) -> &'static str {
    if g == Gender::Female { "F" } else { "M" }
}

/// A number as LDCad writes them: up to 4 decimals, no trailing zeros, no `-0`.
fn num(v: f64) -> String {
    let r = (v * 10_000.0).round() / 10_000.0;
    let s = format!("{r:.4}");
    let s = s.trim_end_matches('0').trim_end_matches('.');
    if s == "-0" { "0".to_string() } else { s.to_string() }
}

fn vec_text(v: DVec3) -> String {
    format!("{} {} {}", num(v.x), num(v.y), num(v.z))
}

/// An `ori` whose −Y is `axis` (LDCad's sections run along the shape's −Y), row by row. The X
/// column is the world axis least along `axis`, made square to it, so axis-aligned connectors
/// get whole numbers.
fn ori_text(axis: DVec3) -> String {
    let y = -axis.normalize_or(DVec3::NEG_Y);
    let pick = [DVec3::X, DVec3::Z, DVec3::Y].into_iter().min_by(|a, b| a.dot(y).abs().total_cmp(&b.dot(y).abs())).unwrap_or(DVec3::X);
    let x = (pick - y * pick.dot(y)).normalize();
    let z = x.cross(y);
    let m = [x, y, z];
    (0..3).flat_map(|row| m.iter().map(move |col| num(col[row]))).collect::<Vec<_>>().join(" ")
}

fn conn_text(c: &Conn) -> String {
    let o = vec_text(c.origin);
    let a = vec_text(c.axis);
    match &c.kind {
        ConnKind::Stud { .. } => format!("stud at ({o})"),
        ConnKind::Ball { gender, radius } => {
            format!("{} ball r{} at ({o})", if *gender == Gender::Female { "female" } else { "male" }, num(*radius))
        }
        ConnKind::Cyl { gender, sections, .. } => {
            let kinds = if sections.iter().any(|s| s.kind == SecKind::Axle) { "axle" } else { "round" };
            let what = match (gender, kinds) {
                (Gender::Male, "axle") => "axle",
                (Gender::Male, _) => "pin",
                (Gender::Female, "axle") => "axle hole",
                (Gender::Female, _) => "hole",
            };
            let secs: Vec<String> = sections
                .iter()
                .map(|s| format!("{} r{} × {}", if s.kind == SecKind::Axle { "axle" } else { "round" }, num(s.radius), num(s.length)))
                .collect();
            format!("{what} {} LDU from ({o}) along ({a}): {}", num(c.length()), secs.join(", "))
        }
    }
}

/// Writes `items` into `dir`: each file at `parts/<name>`, and their sections in `dir/CHANGES.md`
/// (replacing the sections of the same parts from an earlier export, keeping the others).
/// Returns the paths written.
pub fn write(dir: &Path, items: &[GiveBack]) -> Result<Vec<std::path::PathBuf>, String> {
    let mut written = Vec::new();
    for g in items {
        if let Some(text) = &g.file {
            let p = dir.join("parts").join(g.name.as_str());
            if let Some(d) = p.parent() {
                std::fs::create_dir_all(d).map_err(|e| format!("{}: {e}", d.display()))?;
            }
            std::fs::write(&p, text).map_err(|e| format!("{}: {e}", p.display()))?;
            written.push(p);
        }
    }
    let changes = dir.join("CHANGES.md");
    let old = std::fs::read_to_string(&changes).unwrap_or_default();
    let mut sections: Vec<(String, String)> = split_sections(&old);
    for g in items {
        let key = g.name.as_str().to_string();
        let body = section(g);
        match sections.iter_mut().find(|(k, _)| *k == key) {
            Some(s) => s.1 = body,
            None => sections.push((key, body)),
        }
    }
    sections.sort_by(|a, b| a.0.cmp(&b.0));
    let mut out = String::from(
        "# Connector data from Kinebrick Studio\n\n\
         Hand-made connector data from Kinebrick Studio, offered to the \
         LDCad Shadow Library under its licence, CC BY-SA 4.0. Each part lists the lines added, what they are \
         based on, and what to check in LDCad before sending them.\n",
    );
    for (_, body) in &sections {
        out.push('\n');
        out.push_str(body);
    }
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    std::fs::write(&changes, out).map_err(|e| format!("{}: {e}", changes.display()))?;
    written.push(changes);
    Ok(written)
}

/// `CHANGES.md`'s part sections, keyed by part name (the `## ` heading's first word).
fn split_sections(text: &str) -> Vec<(String, String)> {
    let mut out: Vec<(String, String)> = Vec::new();
    for line in text.lines() {
        if let Some(h) = line.strip_prefix("## ") {
            out.push((h.split_whitespace().next().unwrap_or("").to_string(), String::new()));
        }
        if let Some(last) = out.last_mut() {
            last.1.push_str(line);
            last.1.push('\n');
        }
    }
    out
}

fn section(g: &GiveBack) -> String {
    let mut s = format!("## {} {}\n\n", g.name.as_str(), g.description);
    match (&g.file, g.has_file) {
        (Some(_), true) => s.push_str("Lines appended to the library's file `parts/"),
        (Some(_), false) => s.push_str("A new file `parts/"),
        (None, _) => s.push_str("Nothing to add for `parts/"),
    }
    let _ = writeln!(s, "{}`.\n", g.name.as_str());
    if let Some(n) = &g.note {
        let _ = writeln!(s, "Our note: {n}\n");
    }
    if !g.added.is_empty() {
        s.push_str("Added:\n\n");
        for c in &g.added {
            let _ = writeln!(s, "- {}", conn_text(c));
        }
        s.push('\n');
    }
    if !g.ldcad_only.is_empty() {
        s.push_str("In the library but not in our data (left as they are; check whether they are right):\n\n");
        for c in &g.ldcad_only {
            let _ = writeln!(s, "- {}", conn_text(c));
        }
        s.push('\n');
    }
    if !g.guesses.is_empty() {
        s.push_str("To check in LDCad:\n\n");
        for q in &g.guesses {
            let _ = writeln!(s, "- {q}");
        }
        s.push('\n');
    }
    s
}

/// Today's date as YYYY-MM-DD (UTC), for the `!HISTORY` line.
pub fn today() -> String {
    let secs = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let days = (secs / 86_400) as i64;
    // Civil date from days since 1970-01-01 (Howard Hinnant's algorithm).
    let z = days + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = if mp < 10 { mp + 3 } else { mp - 9 };
    let y = yoe + era * 400 + i64::from(m <= 2);
    format!("{y:04}-{m:02}-{d:02}")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ldcad::convert;
    use crate::schema::Section;

    fn cyl(gender: Gender, origin: DVec3, axis: DVec3, secs: &[(SecKind, f64, f64)]) -> Conn {
        Conn {
            id: "c".into(),
            spins: false,
            group: None,
            origin,
            axis,
            kind: ConnKind::Cyl {
                gender,
                sections: secs.iter().map(|&(kind, radius, length)| Section { kind, radius, length }).collect(),
                caps: (gender == Gender::Male, gender == Gender::Female),
                friction: false,
            },
        }
    }

    fn part(conns: Vec<Conn>) -> ResolvedPart {
        ResolvedPart { conns, ..Default::default() }
    }

    #[test]
    fn written_lines_read_back_the_same() {
        let conns = [
            cyl(Gender::Male, DVec3::new(-30.0, 0.0, 0.0), DVec3::X, &[(SecKind::Round, 6.0, 60.0)]),
            cyl(Gender::Female, DVec3::new(0.0, 10.0, 5.0), DVec3::new(0.0, 0.6, 0.8), &[(SecKind::Axle, 6.0, 20.0)]),
            Conn {
                id: "s".into(),
                spins: false,
                group: None,
                origin: DVec3::new(10.0, 0.0, 0.0),
                axis: DVec3::NEG_Y,
                kind: ConnKind::Stud { height: 4.0 },
            },
            Conn {
                id: "b".into(),
                spins: false,
                group: None,
                origin: DVec3::new(0.0, 0.0, 20.0),
                axis: DVec3::Y,
                kind: ConnKind::Ball { gender: Gender::Female, radius: 8.0 },
            },
        ];
        let text: String = conns.iter().map(|c| snap_line(c).0 + "\n").collect();
        let back = convert([(PartName::new("x.dat"), text)]);
        let d = &back.files[&PartName::new("x.dat")];
        assert_eq!(d.connectors.len(), 4);
        for (c, b) in conns.iter().zip(&d.connectors) {
            assert!(DVec3::from(b.pos).distance(c.origin) < 1e-3, "{c:?} → {b:?}");
            assert!(DVec3::from(b.axis).dot(c.axis) > 0.9999 || matches!(c.kind, ConnKind::Ball { .. }), "{c:?} → {b:?}");
        }
        let rd: Vec<Conn> = d
            .connectors
            .iter()
            .map(|b| Conn {
                id: b.id.clone(),
                spins: false,
                group: b.group.clone(),
                origin: b.pos.into(),
                axis: b.axis.into(),
                kind: kind_of(&b.shape),
            })
            .collect();
        assert!(conns.iter().all(|c| covered(c, &rd)));
    }

    fn kind_of(s: &crate::schema::Shape) -> ConnKind {
        match s {
            crate::schema::Shape::Cyl { gender, sections, caps, friction } => {
                ConnKind::Cyl { gender: *gender, sections: sections.clone(), caps: *caps, friction: *friction }
            }
            crate::schema::Shape::Stud { height } => ConnKind::Stud { height: *height },
            crate::schema::Shape::Ball { gender, radius } => ConnKind::Ball { gender: *gender, radius: *radius },
        }
    }

    #[test]
    fn only_what_ldcad_lacks_is_added() {
        // Ours: one 60 LDU pin. LDCad's: the two ends only (the 32556a gap), and a bar hole.
        let ours = part(vec![cyl(Gender::Male, DVec3::new(-30.0, 0.0, 0.0), DVec3::X, &[(SecKind::Round, 6.0, 60.0)])]);
        let theirs = part(vec![
            cyl(Gender::Male, DVec3::new(-30.0, 0.0, 0.0), DVec3::X, &[(SecKind::Round, 6.0, 20.0)]),
            cyl(Gender::Male, DVec3::new(30.0, 0.0, 0.0), DVec3::NEG_X, &[(SecKind::Round, 6.0, 20.0)]),
            cyl(Gender::Female, DVec3::new(-30.0, 0.0, 0.0), DVec3::X, &[(SecKind::Round, 4.0, 20.0)]),
        ]);
        let g = give_back(
            &"p.dat".into(),
            "Pin",
            &ours,
            &theirs,
            Some("0 LDCad shadow info\n0 !HISTORY 2025-01-01 {x} first\n"),
            "Me",
            "2026-10-26",
        );
        assert_eq!(g.added.len(), 1);
        assert_eq!(g.ldcad_only.len(), 1, "the bar hole is listed, not removed");
        let f = g.file.unwrap();
        assert!(f.contains("0 !HISTORY 2025-01-01 {x} first\n0 !HISTORY 2026-10-26 {Me}"));
        assert!(f.contains("[secs=R 6 60]"));

        // Covered once LDCad has the whole pin.
        let full = part(vec![cyl(Gender::Male, DVec3::new(30.0, 0.0, 0.0), DVec3::NEG_X, &[(SecKind::Round, 6.0, 60.0)])]);
        assert!(give_back(&"p.dat".into(), "Pin", &ours, &full, None, "Me", "2026-10-26").is_empty());
        // An axle hole is not covered by a round hole on the same line.
        let axle = part(vec![cyl(Gender::Female, DVec3::ZERO, DVec3::Y, &[(SecKind::Axle, 6.0, 20.0)])]);
        let round = part(vec![cyl(Gender::Female, DVec3::ZERO, DVec3::Y, &[(SecKind::Round, 6.0, 20.0)])]);
        assert_eq!(give_back(&"h.dat".into(), "Hole", &axle, &round, None, "Me", "2026-10-26").added.len(), 1);
    }

    #[test]
    fn numbers_and_orientations() {
        assert_eq!(num(-0.00001), "0");
        assert_eq!(num(6.5), "6.5");
        assert_eq!(num(20.0), "20");
        assert_eq!(ori_text(DVec3::NEG_Y), "1 0 0 0 1 0 0 0 1");
        assert!(today().len() == 10);
    }
}

//! `0 !GBCW …` lines: the meta prefix from before the rename to Kinebrick Studio. A model saved
//! then is read with them made `0 !KINEBRICK …` in its text, so everything after (the parser, the
//! editor's line texts, a save) sees only the new prefix.
//!
//! Ids are one namespace across the model, so a file saved with both prefixes can name one id
//! twice (`!GBCW ID p1` on an old part, `!KINEBRICK ID p1` on a part added since). The newer line
//! keeps the id; the old one gets the first free `p1-2`, `p1-3` … and the old lines naming it
//! (`JOINT a=p1 …`) are renamed with it, since old lines can only mean old ids.

use std::collections::{BTreeSet, HashMap};

const OLD: &[u8] = b"!GBCW";
const NEW: &str = "!KINEBRICK";

/// What became of a text's `!GBCW` lines.
#[derive(Debug, Clone, Default, PartialEq, Eq)]
pub struct Legacy {
    /// How many lines had the old prefix.
    pub lines: usize,
    /// Old ids that a newer line also used: (old name, the name it has now).
    pub renamed: Vec<(String, String)>,
    /// Ids another program left on the wrong part, put back or left out ([`crate::ids::reattach`]).
    pub ids: Vec<crate::ids::IdRepair>,
}

impl Legacy {
    /// Adds what another file's conversion found.
    pub fn add(&mut self, other: Legacy) {
        self.lines += other.lines;
        self.renamed.extend(other.renamed);
        self.ids.extend(other.ids);
    }
}

/// `text` as it is read: its `!GBCW` lines made `!KINEBRICK` lines ([`gbcw`]), then its ids
/// checked against the parts they stand on ([`crate::ids::reattach`]).
pub fn upgrade(text: Vec<u8>) -> (Vec<u8>, Legacy) {
    let (text, mut legacy) = gbcw(text);
    let (text, ids) = crate::ids::reattach(text);
    legacy.ids = ids;
    (text, legacy)
}

/// `text` with its `!GBCW` lines made `!KINEBRICK` lines, ids clashing with newer ones renamed;
/// as it is when it has none.
fn gbcw(text: Vec<u8>) -> (Vec<u8>, Legacy) {
    let lines: Vec<&[u8]> = text.split_inclusive(|&b| b == b'\n').collect();
    let old: Vec<Option<usize>> = lines.iter().map(|l| old_prefix(l)).collect();
    if old.iter().all(Option::is_none) {
        return (text, Legacy::default());
    }
    // Ids by prefix: (old, new).
    let mut old_ids = Vec::new();
    let mut taken = BTreeSet::new();
    for (l, at) in lines.iter().zip(&old) {
        let Some(id) = id_of(l) else { continue };
        if at.is_some() {
            old_ids.push(id.clone());
        }
        taken.insert(id);
    }
    let new_ids: BTreeSet<String> = lines.iter().zip(&old).filter(|(_, at)| at.is_none()).filter_map(|(l, _)| id_of(l)).collect();
    let mut map = HashMap::new();
    let mut legacy = Legacy { lines: old.iter().flatten().count(), ..Default::default() };
    for id in old_ids.into_iter().filter(|i| new_ids.contains(i)) {
        if map.contains_key(&id) {
            continue;
        }
        let free = (2..).map(|n| format!("{id}-{n}")).find(|n| !taken.contains(n)).expect("a free id");
        taken.insert(free.clone());
        legacy.renamed.push((id.clone(), free.clone()));
        map.insert(id, free);
    }
    let mut out = Vec::with_capacity(text.len() + legacy.lines * (NEW.len() - OLD.len()));
    for (l, at) in lines.iter().zip(&old) {
        let Some(at) = *at else {
            out.extend_from_slice(l);
            continue;
        };
        out.extend_from_slice(&l[..at]);
        out.extend_from_slice(NEW.as_bytes());
        let rest = &l[at + OLD.len()..];
        if map.is_empty() {
            out.extend_from_slice(rest);
            continue;
        }
        let body = rest.trim_ascii_end();
        out.extend_from_slice(rename_ids(&String::from_utf8_lossy(body), &map).as_bytes());
        out.extend_from_slice(&rest[body.len()..]);
    }
    (out, legacy)
}

/// Where the `!GBCW` word starts on a `0 !GBCW …` line.
fn old_prefix(line: &[u8]) -> Option<usize> {
    let lead = line.iter().take_while(|b| b.is_ascii_whitespace()).count();
    let t = &line[lead..];
    if t.first() != Some(&b'0') {
        return None;
    }
    let gap = t[1..].iter().take_while(|b| b.is_ascii_whitespace()).count();
    let word = &t[1 + gap..];
    let ends = word.get(OLD.len()).is_none_or(u8::is_ascii_whitespace);
    (gap > 0 && ends && word.len() >= OLD.len() && word[..OLD.len()].eq_ignore_ascii_case(OLD)).then_some(lead + 1 + gap)
}

/// The id an `ID` line (either prefix) names.
fn id_of(line: &[u8]) -> Option<String> {
    let t = std::str::from_utf8(line).ok()?;
    match t.split_whitespace().collect::<Vec<_>>().as_slice() {
        ["0", p, k, id, ..] if (p.eq_ignore_ascii_case("!GBCW") || p.eq_ignore_ascii_case(NEW)) && k.eq_ignore_ascii_case("ID") => {
            Some(id.to_string())
        }
        _ => None,
    }
}

/// The words of a line's body with the ids in `map` renamed (`ID p1`, `a=p1`, `b=p1:2`, `GROUND
/// p1`), each after the whitespace it had.
fn rename_ids(body: &str, map: &HashMap<String, String>) -> String {
    let mut out = String::with_capacity(body.len());
    let mut rest = body;
    while !rest.is_empty() {
        let gap = rest.len() - rest.trim_start().len();
        out.push_str(&rest[..gap]);
        rest = &rest[gap..];
        let end = rest.find(char::is_whitespace).unwrap_or(rest.len());
        let tok = &rest[..end];
        rest = &rest[end..];
        let (key, val) = tok.split_once('=').map_or((None, tok), |(k, v)| (Some(k), v));
        let (id, more) = val.split_once(':').map_or((val, None), |(i, r)| (i, Some(r)));
        if let Some(k) = key {
            out.push_str(k);
            out.push('=');
        }
        out.push_str(map.get(id).map_or(id, String::as_str));
        if let Some(r) = more {
            out.push(':');
            out.push_str(r);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn up(t: &str) -> (String, Legacy) {
        let (b, l) = upgrade(t.as_bytes().to_vec());
        (String::from_utf8(b).unwrap(), l)
    }

    #[test]
    fn old_lines_get_the_new_prefix_and_keep_their_line_endings() {
        let (t, l) = up(
            "0 Old\r\n0 !GBCW ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n  0  !gbcw JOINT a=p1 b=p2 kind=rigid\n0 !GBCWX x\r\n0 !GBCW",
        );
        assert_eq!(
            t,
            "0 Old\r\n0 !KINEBRICK ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3001.dat\r\n  0  !KINEBRICK JOINT a=p1 b=p2 kind=rigid\n0 !GBCWX x\r\n0 !KINEBRICK"
        );
        assert_eq!(l, Legacy { lines: 3, ..Default::default() });
    }

    #[test]
    fn a_text_without_old_lines_is_unchanged() {
        let text = b"0 !KINEBRICK ID p1\r\n0 GBCW\r\n".to_vec();
        assert_eq!(upgrade(text.clone()), (text, Legacy::default()));
    }

    #[test]
    fn a_clashing_old_id_is_renamed_on_old_lines_only() {
        let (t, l) = up(concat!(
            "0 !GBCW ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n",
            "0 !GBCW ID p1-2\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n",
            "0 !GBCW JOINT a=p1:1 b=p1-2  kind=rigid\r\n",
            "0 !KINEBRICK ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 c.dat\r\n",
            "0 !KINEBRICK TRACK part=p1\r\n",
        ));
        assert_eq!(
            t,
            concat!(
                "0 !KINEBRICK ID p1-3\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 a.dat\r\n",
                "0 !KINEBRICK ID p1-2\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 b.dat\r\n",
                "0 !KINEBRICK JOINT a=p1-3:1 b=p1-2  kind=rigid\r\n",
                "0 !KINEBRICK ID p1\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 c.dat\r\n",
                "0 !KINEBRICK TRACK part=p1\r\n",
            )
        );
        assert_eq!(l, Legacy { lines: 3, renamed: vec![("p1".into(), "p1-3".into())], ..Default::default() });
    }
}

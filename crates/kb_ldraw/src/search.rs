//! Part search for the part bin (S01 §Search).

use crate::library::{FileKind, IndexEntry, Library};

#[derive(Debug, Clone)]
pub struct Query<'a> {
    /// Free text: words, part numbers, size patterns like `1x9`; `!word` excludes.
    pub text: &'a str,
    /// Include subparts, primitives and `~Moved to` stubs (normally hidden).
    pub include_internal: bool,
    /// Boost Technic parts in the ranking.
    pub technic_focus: bool,
    pub limit: usize,
}

impl<'a> Query<'a> {
    pub fn new(text: &'a str) -> Self {
        Self { text, include_internal: false, technic_focus: true, limit: 200 }
    }
}

/// Lowercases and joins dimension patterns so `1 x 4`, `1X4` and `1 x  4` all become `1x4`.
pub fn normalize(s: &str) -> String {
    let lower = s.to_lowercase();
    let toks: Vec<&str> = lower.split_whitespace().collect();
    let mut out: Vec<String> = Vec::with_capacity(toks.len());
    let mut i = 0;
    while i < toks.len() {
        let t = toks[i];
        let ends_digit = |s: &str| s.ends_with(|c: char| c.is_ascii_digit());
        let starts_digit = |s: &str| s.starts_with(|c: char| c.is_ascii_digit());
        if t == "x" && i + 1 < toks.len() && out.last().is_some_and(|p| ends_digit(p)) && starts_digit(toks[i + 1]) {
            let last = out.pop().unwrap_or_default();
            out.push(format!("{last}x{}", toks[i + 1]));
            i += 2;
            continue;
        }
        if let Some(rest) = t.strip_prefix('x').filter(|r| starts_digit(r))
            && let Some(last) = out.last_mut().filter(|p| ends_digit(p))
        {
            last.push('x');
            last.push_str(rest);
            i += 1;
            continue;
        }
        if t.ends_with('x') && t.len() > 1 && ends_digit(&t[..t.len() - 1]) && i + 1 < toks.len() && starts_digit(toks[i + 1]) {
            out.push(format!("{t}{}", toks[i + 1]));
            i += 2;
            continue;
        }
        out.push(t.to_string());
        i += 1;
    }
    out.join(" ")
}

/// The normalized text an entry is matched against: number, description, keywords, category.
pub(crate) fn haystack(e: &IndexEntry) -> String {
    let mut s = normalize(&format!("{} {}", e.name.stem(), e.description));
    for k in &e.keywords {
        s.push(' ');
        s.push_str(&normalize(k));
    }
    if let Some(c) = &e.category {
        s.push(' ');
        s.push_str(&c.to_lowercase());
    }
    s
}

impl Library {
    /// Ranked search: exact number > number prefix > description word > substring > keyword.
    pub fn search(&self, q: &Query) -> Vec<&IndexEntry> {
        let norm = normalize(q.text);
        let (neg, pos): (Vec<&str>, Vec<&str>) = norm.split_whitespace().partition(|t| t.starts_with('!'));
        let neg: Vec<&str> = neg.iter().map(|t| &t[1..]).filter(|t| !t.is_empty()).collect();
        if pos.is_empty() && neg.is_empty() {
            return Vec::new();
        }
        let mut hits: Vec<(i32, &IndexEntry)> = self
            .entries()
            .iter()
            .zip(self.search_text())
            .filter(|(e, _)| q.include_internal || is_user_facing(e))
            .filter_map(|(e, hay)| {
                if neg.iter().any(|n| hay.contains(n)) {
                    return None;
                }
                let stem = e.name.stem();
                let mut score = 0;
                for t in &pos {
                    let s = if stem == *t {
                        100
                    } else if t.len() >= 3 && stem.starts_with(t) {
                        50
                    } else if hay.split_whitespace().any(|w| w == *t) {
                        20
                    } else if hay.contains(t) {
                        8
                    } else {
                        return None;
                    };
                    score += s;
                }
                if q.technic_focus && e.category.as_deref().is_some_and(|c| c.eq_ignore_ascii_case("technic")) {
                    score += 3;
                }
                // Prefer tight matches: penalize description words the query didn't ask for.
                let extra = e.description.split_whitespace().count().saturating_sub(pos.len());
                score -= extra.min(10) as i32;
                if e.description.starts_with('=') {
                    score -= 5; // `=` marks an alias of another part
                }
                Some((score, e))
            })
            .collect();
        hits.sort_by(|a, b| b.0.cmp(&a.0).then_with(|| a.1.name.cmp(&b.1.name)));
        hits.into_iter().take(q.limit).map(|(_, e)| e).collect()
    }
}

fn is_user_facing(e: &IndexEntry) -> bool {
    matches!(e.kind, FileKind::Part | FileKind::Model) && e.moved_to.is_none() && !e.description.starts_with('~')
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dimension_patterns_normalize() {
        assert_eq!(normalize("Brick  1 x  4"), "brick 1x4");
        assert_eq!(normalize("Plate 2 X 2"), "plate 2x2");
        assert_eq!(normalize("1x4"), "1x4");
        assert_eq!(normalize("Technic Beam 1 x 15 Thick"), "technic beam 1x15 thick");
        assert_eq!(normalize("2 x4"), "2x4");
        assert_eq!(normalize("2x 4"), "2x4");
        assert_eq!(normalize("box x 2"), "box x 2");
    }
}

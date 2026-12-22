//! Parts bins: lists of parts in colours with counts, read from LDCad's `.pbg` part bin group files
//! (Rebrickable exports set and part lists as these, with LDraw part names and colour codes).
//!
//! A `.pbg` has an `[options]` section of `key=value` lines (`caption` names the bin) and an
//! `<items>` section of one item per line: `3001.dat:[sourceInv=parts] [color=4] [count=2]`. A `#`
//! starts a comment. Items that are not `.dat` files (groups listing other groups) are skipped, as
//! are the other sections (`<rules>`, `<exclude>`).

use serde::{Deserialize, Serialize};

/// One line of a bin: a part, in a colour, so many times.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BinItem {
    /// The part's file name (`3001.dat`).
    pub part: String,
    #[serde(default)]
    pub colour: Option<u32>,
    #[serde(default)]
    pub count: Option<u32>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PartBin {
    pub name: String,
    pub items: Vec<BinItem>,
}

impl PartBin {
    /// Reads a `.pbg`; `fallback` names a bin without a caption (the file's stem).
    pub fn parse_pbg(text: &str, fallback: &str) -> Self {
        let mut section = "";
        let mut name = None;
        let mut items = Vec::new();
        for raw in text.lines() {
            let line = raw.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            if line.starts_with('[') && line.ends_with(']') || line.starts_with('<') && line.ends_with('>') {
                section = line;
                continue;
            }
            match section {
                "[options]" => {
                    if let Some(c) = line.strip_prefix("caption=").map(str::trim).filter(|c| !c.is_empty()) {
                        name = Some(c.to_string());
                    }
                }
                "<items>" => {
                    let (part, rest) = line.split_once(':').unwrap_or((line, ""));
                    let part = part.trim();
                    if !part.to_ascii_lowercase().ends_with(".dat") {
                        continue;
                    }
                    let mut item = BinItem { part: part.replace('\\', "/"), colour: None, count: None };
                    for field in rest.split('[').filter_map(|f| f.split(']').next()) {
                        match field.split_once('=') {
                            Some(("color", v)) => item.colour = v.trim().parse().ok(),
                            Some(("count", v)) => item.count = v.trim().parse().ok(),
                            _ => {}
                        }
                    }
                    items.push(item);
                }
                _ => {}
            }
        }
        Self { name: name.unwrap_or_else(|| fallback.to_string()), items }
    }

    /// The bin's parts in file order, each once, with the colour it has most of (the first such on a
    /// tie) and its count over every colour.
    pub fn parts(&self) -> Vec<(String, Option<u32>, u32)> {
        // Each part's colours with their counts.
        type Colours = Vec<(Option<u32>, u32)>;
        let mut out: Vec<(String, Colours)> = Vec::new();
        for it in &self.items {
            let n = it.count.unwrap_or(1);
            let i = match out.iter().position(|(p, _)| p.eq_ignore_ascii_case(&it.part)) {
                Some(i) => i,
                None => {
                    out.push((it.part.clone(), Vec::new()));
                    out.len() - 1
                }
            };
            let colours = &mut out[i].1;
            match colours.iter_mut().find(|(c, _)| *c == it.colour) {
                Some((_, k)) => *k += n,
                None => colours.push((it.colour, n)),
            }
        }
        out.into_iter()
            .map(|(p, cs)| {
                let total = cs.iter().map(|(_, k)| k).sum();
                // max_by_key keeps the last of equals: reversed, the first.
                let colour = cs.iter().rev().max_by_key(|(_, k)| *k).and_then(|(c, _)| *c);
                (p, colour, total)
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SET: &str = "[options]\r\nkind=basic\r\ncaption=42639 - Modern Mansion\r\nsortOn=description\r\n\r\n<items>\r\n\
        3001.dat:[sourceInv=parts] [color=0] [count=1]\r\n\
        32054.dat:[sourceInv=parts] [color=71] [count=8]  # a comment\r\n\
        3001.dat:[sourceInv=parts] [color=4] [count=3]\r\n\
        history\\week\r\n\
        3673.dat\r\n";

    #[test]
    fn reads_caption_and_items() {
        let b = PartBin::parse_pbg(SET, "file");
        assert_eq!(b.name, "42639 - Modern Mansion");
        assert_eq!(b.items.len(), 4, "the group reference is skipped");
        assert_eq!(b.items[1], BinItem { part: "32054.dat".into(), colour: Some(71), count: Some(8) });
        assert_eq!(b.items[3], BinItem { part: "3673.dat".into(), colour: None, count: None });
    }

    #[test]
    fn no_caption_takes_the_file_name() {
        assert_eq!(PartBin::parse_pbg("<items>\n3001.dat:[color=1]\n", "mine").name, "mine");
    }

    #[test]
    fn parts_merge_colours() {
        let p = PartBin::parse_pbg(SET, "f").parts();
        assert_eq!(p, [("3001.dat".to_string(), Some(4), 4), ("32054.dat".to_string(), Some(71), 8), ("3673.dat".to_string(), None, 1),]);
    }
}

//! `playgrounds`: our File › Examples models (`data/examples/dev`, listed in developer mode). Each
//! playground is one `.ldr` with a group of small
//! demos laid out on a grid, each demo its own build step headed by its description:
//!
//! - *Shock absorber playground*: the shock fitting and simulation rigs
//!   (`data/examples/sources/Shock absorbers`).
//! - *Helper playground*: the help clips' models (`data/help/models`): gears, a chain, a band, a
//!   flexible axle and a hose to put in.
//!
//! Each demo is moved by a whole number of studs; its `!KINEBRICK` ids get a prefix of their own
//! (`d3p1`) so the demos don't share any, and generated helper blocks are stamped again with the
//! hash of their moved lines (as `kb_editor::helpers::content_hash`), so they stay intact.
//! Run it after changing a demo: `cargo xtask playgrounds`.

use kb_ldraw::{Line, format_line, parse_line};
use std::collections::HashMap;
use std::path::Path;

/// (playground file, its first line, where its demos are).
const PLAYGROUNDS: &[(&str, &str, &str)] = &[
    (
        "Shock absorber playground.ldr",
        "Shock absorber playground: every shock and pump on a pin with pins around its stroke, and two fitted shocks swinging an arm. Select a shock and press K to fit it; play the two arms in Simulate.",
        "data/examples/sources/Shock absorbers",
    ),
    (
        "Helper playground.ldr",
        "Helper playground: gears to drive, sprockets to wrap with a chain, pulleys for a rubber band, and beams for a flexible axle or a hose. Select two parts and press W, B, J or Ctrl+H.",
        "data/help/models",
    ),
];

/// Space between demos (LDU): two studs past each one's parts.
const GAP: f64 = 160.0;

pub fn playgrounds(_args: &[String]) -> Result<(), String> {
    for (file, about, dir) in PLAYGROUNDS {
        let text = build(about, Path::new(dir), file)?;
        let out = Path::new("data/examples/dev").join(file);
        std::fs::write(&out, text).map_err(|e| format!("{}: {e}", out.display()))?;
        println!("wrote {}", out.display());
    }
    Ok(())
}

/// One demo: its description and lines.
struct Demo {
    about: String,
    lines: Vec<String>,
    /// The span of its parts' origins in X and Z.
    lo: [f64; 2],
    hi: [f64; 2],
}

fn read_demo(path: &Path) -> Result<Demo, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let mut it = text.lines();
    let about = it.next().unwrap_or_default().trim_start_matches('0').trim();
    // The help models say which clip they are for: not what the playground needs.
    let about = about.split(", for the ").next().unwrap_or(about).to_string();
    let mut lines = Vec::new();
    let (mut lo, mut hi) = ([f64::MAX; 2], [f64::MIN; 2]);
    for l in it {
        let t = l.trim();
        if t.starts_with("0 Name:") || t.starts_with("0 Author:") || t.starts_with("0 !LICENSE") || t.is_empty() {
            continue;
        }
        if let Line::Ref { xform, .. } = parse_line(t, 0, &mut Vec::new()) {
            let p = xform.translation;
            for (k, v) in [p.x, p.z].into_iter().enumerate() {
                lo[k] = lo[k].min(v);
                hi[k] = hi[k].max(v);
            }
        }
        lines.push(t.to_string());
    }
    if lo[0] > hi[0] {
        (lo, hi) = ([0.0; 2], [0.0; 2]);
    }
    Ok(Demo { about, lines, lo, hi })
}

fn build(about: &str, dir: &Path, file: &str) -> Result<String, String> {
    let mut paths: Vec<_> = std::fs::read_dir(dir)
        .map_err(|e| format!("{}: {e}", dir.display()))?
        .flatten()
        .map(|e| e.path())
        .filter(|p| p.extension().is_some_and(|x| x.eq_ignore_ascii_case("ldr")))
        .collect();
    paths.sort();
    let demos: Vec<Demo> = paths.iter().map(|p| read_demo(p)).collect::<Result<_, _>>()?;
    let cols = (demos.len() as f64).sqrt().ceil().max(1.0) as usize;
    // Column widths and row depths: the widest demo in each.
    let size = |d: &Demo, k: usize| d.hi[k] - d.lo[k] + GAP;
    let mut col_w = vec![0.0f64; cols];
    let mut row_d = vec![0.0f64; demos.len().div_ceil(cols)];
    for (i, d) in demos.iter().enumerate() {
        col_w[i % cols] = col_w[i % cols].max(size(d, 0));
        row_d[i / cols] = row_d[i / cols].max(size(d, 1));
    }
    let mut out = vec![format!("0 {about}"), format!("0 Name: {file}"), "0 Author: Kinebrick Studio examples".to_string()];
    out.push("0 !LICENSE Licensed under CC BY 4.0 : see CAreadme.txt".to_string());
    for (i, d) in demos.iter().enumerate() {
        let (c, r) = (i % cols, i / cols);
        let x0: f64 = col_w[..c].iter().sum();
        let z0: f64 = row_d[..r].iter().sum();
        // Whole studs, so the demo stays on the grid it was built on.
        let snap = |v: f64| (v / 20.0).round() * 20.0;
        let offset = glam::DVec3::new(snap(x0 - d.lo[0]), 0.0, snap(z0 - d.lo[1]));
        out.push(String::new());
        out.push(format!("0 // {}", d.about));
        out.extend(moved(&d.lines, offset, &format!("d{}", i + 1)));
        out.push("0 STEP".to_string());
    }
    let mut text = out.join("\r\n");
    text.push_str("\r\n");
    Ok(text)
}

/// `lines` moved by `offset`, their ids prefixed with `prefix` and generated blocks stamped again.
fn moved(lines: &[String], offset: glam::DVec3, prefix: &str) -> Vec<String> {
    // The ids the demo declares.
    let mut ids: HashMap<String, String> = HashMap::new();
    for l in lines {
        let mut w = l.split_whitespace().skip(2);
        if l.starts_with("0 !KINEBRICK ") {
            match (w.next(), w.next()) {
                (Some(k), Some(id)) if k.eq_ignore_ascii_case("ID") => {
                    ids.insert(id.to_string(), format!("{prefix}{id}"));
                }
                _ => {}
            }
            for tok in l.split_whitespace() {
                if let Some(id) = tok.strip_prefix("id=") {
                    ids.insert(id.to_string(), format!("{prefix}{id}"));
                }
            }
        }
    }
    let rename = |tok: &str| -> String {
        let (key, val) = match tok.split_once('=') {
            Some((k, v)) => (Some(k), v),
            None => (None, tok),
        };
        let (id, rest) = match val.split_once(':') {
            Some((i, r)) => (i, Some(r)),
            None => (val, None),
        };
        let id = ids.get(id).map_or(id, String::as_str);
        let mut s = key.map_or_else(String::new, |k| format!("{k}="));
        s.push_str(id);
        if let Some(r) = rest {
            s.push(':');
            s.push_str(r);
        }
        s
    };
    let mut out: Vec<String> = lines
        .iter()
        .map(|l| match parse_line(l, 0, &mut Vec::new()) {
            Line::Ref { color, xform, file } => {
                let mut xform = xform;
                xform.translation += offset;
                format_line(&Line::Ref { color, xform, file })
            }
            _ if l.starts_with("0 !KINEBRICK ") => l.split_whitespace().map(&rename).collect::<Vec<_>>().join(" "),
            _ => l.clone(),
        })
        .collect();
    // Generated blocks: the hash of their (moved) lines, as the app computes it.
    let mut begin = None;
    for k in 0..out.len() {
        if out[k].starts_with("0 !KINEBRICK GENERATED BEGIN") {
            begin = Some(k);
        } else if out[k].starts_with("0 !KINEBRICK GENERATED END")
            && let Some(b) = begin.take()
        {
            let mut h: u64 = 0xcbf2_9ce4_8422_2325;
            for l in &out[b + 1..k] {
                let line = parse_line(l, 0, &mut Vec::new());
                if matches!(line, Line::Empty) {
                    continue;
                }
                for byte in format_line(&line).bytes().chain(*b"\n") {
                    h ^= u64::from(byte);
                    h = h.wrapping_mul(0x0100_0000_01b3);
                }
            }
            let kept: Vec<String> = out[b].split_whitespace().filter(|t| !t.starts_with("hash=")).map(str::to_string).collect();
            out[b] = format!("{} hash={h:016x}", kept.join(" "));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_demo_left_in_place_keeps_its_hash_and_moved_gets_a_new_one() {
        let d = read_demo(Path::new("../data/examples/sources/Shock absorbers/simulate-41838-arm.ldr")).unwrap();
        let begin = |ls: &[String]| ls.iter().find(|l| l.contains("GENERATED BEGIN")).cloned().unwrap();
        assert_eq!(begin(&moved(&d.lines, glam::DVec3::ZERO, "")), begin(&d.lines), "same lines, same hash");
        let m = moved(&d.lines, glam::DVec3::new(40.0, 0.0, 0.0), "d2");
        assert_ne!(begin(&m), begin(&d.lines));
        assert!(m.contains(&"0 !KINEBRICK ID d2p1".to_string()));
        assert!(m.iter().any(|l| l.contains("end=d2p2")));
        assert!(m.contains(&"0 !KINEBRICK GROUND d2g1".to_string()));
    }
}

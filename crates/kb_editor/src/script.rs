//! Edit scripts (`--edit-script <file.ron>`): commands run headless on a model, for tests and
//! checks.
//!
//! ```ron
//! (
//!     ops: [
//!         Insert(lines: ["1 4 0 -24 0 1 0 0 0 1 0 0 0 1 3001.dat"]),
//!         Move(line: 3, by: (0, -8, 0)),
//!         Drag(line: 3, steps: [(10, 0, 0), (10, 0, 0)]),
//!         Rotate(line: 3, axis: (0, 1, 0), degrees: 90),
//!         Recolour(line: 3, colour: 14),
//!         Remove(line: 2),
//!         Delete(lines: [4, 5]),
//!         Duplicate(lines: [3], by: (20, 0, 0)),
//!         Undo,
//!         Redo,
//!     ],
//!     save: Some("edited.ldr"),
//! )
//! ```
//!
//! `line` is the 1-based line number within file `file` of document `doc` (both 0 by default: the
//! model's main file; an MPD member's `0 FILE` line is its line 1). `Insert` without `line` adds at
//! the file's end (before its connection overrides and `0 NOFILE`). Moves and rotations are in the
//! line's own file frame (the model's for a top-level part); a rotation turns the part about its
//! own origin. A `Drag` is one undo entry however many steps it has. `Delete` removes part lines
//! with their `!KINEBRICK ID`/`NOSNAP` lines and the connection overrides naming them; `Duplicate`
//! copies part lines to the file's end, moved by `by`.

use crate::doc::{At, EditError};
use crate::history::Editor;
use crate::lines::{set_colour, set_transform, transform};
use glam::{DAffine3, DQuat, DVec3};
use kb_ldraw::ColorCode;
use serde::Deserialize;
use std::path::PathBuf;

#[derive(Debug, Clone, Deserialize)]
pub struct Script {
    pub ops: Vec<Op>,
    /// Where to write the edited model (relative to the script).
    #[serde(default)]
    pub save: Option<PathBuf>,
}

#[derive(Debug, Clone, Deserialize)]
pub enum Op {
    Insert {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        #[serde(default)]
        line: Option<u32>,
        lines: Vec<String>,
    },
    Remove {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        line: u32,
        #[serde(default = "one")]
        count: u32,
    },
    Move {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        line: u32,
        by: (f64, f64, f64),
    },
    Drag {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        line: u32,
        steps: Vec<(f64, f64, f64)>,
    },
    Rotate {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        line: u32,
        axis: (f64, f64, f64),
        degrees: f64,
    },
    Delete {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        lines: Vec<u32>,
    },
    Duplicate {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        lines: Vec<u32>,
        by: (f64, f64, f64),
    },
    Recolour {
        #[serde(default)]
        doc: u32,
        #[serde(default)]
        file: u32,
        line: u32,
        colour: u32,
    },
    Undo,
    Redo,
}

fn one() -> u32 {
    1
}

pub fn parse(text: &str) -> Result<Script, String> {
    ron::from_str(text).map_err(|e| format!("edit script: {e}"))
}

fn at(doc: u32, file: u32, line: u32) -> Result<At, EditError> {
    line.checked_sub(1).map(|l| (doc, file, l)).ok_or(EditError::NoLine(doc, file, 0))
}

/// Runs the script's commands. Returns one line of log per command.
pub fn run(ed: &mut Editor, script: &Script) -> Result<Vec<String>, String> {
    let mut log = Vec::new();
    for (k, op) in script.ops.iter().enumerate() {
        let err = |e: EditError| format!("edit script op {}: {e}", k + 1);
        let changes = match op {
            Op::Insert { doc, file, line, lines } => {
                let l = match line {
                    Some(n) => at(*doc, *file, *n).map_err(err)?.2,
                    None => ed.doc().end_of(*doc, *file).ok_or(EditError::NoLine(*doc, *file, 0)).map_err(err)?,
                };
                ed.run("Insert", |tx| tx.insert((*doc, *file, l), lines.iter().cloned())).map_err(err)?
            }
            Op::Remove { doc, file, line, count } => {
                let a = at(*doc, *file, *line).map_err(err)?;
                ed.run("Delete", |tx| tx.remove(a, *count)).map_err(err)?
            }
            Op::Move { doc, file, line, by } => {
                let a = at(*doc, *file, *line).map_err(err)?;
                let t = DVec3::new(by.0, by.1, by.2);
                ed.run("Move", |tx| {
                    let x = transform(tx.doc(), a)?;
                    tx.apply(set_transform(tx.doc(), a, DAffine3::from_translation(t) * x)?)
                })
                .map_err(err)?
            }
            Op::Drag { doc, file, line, steps } => {
                let a = at(*doc, *file, *line).map_err(err)?;
                let mut all = crate::ChangeSet::default();
                for s in steps {
                    let t = DVec3::new(s.0, s.1, s.2);
                    all.merge(
                        ed.run_merged("Move", k as u64, |tx| {
                            let x = transform(tx.doc(), a)?;
                            tx.apply(set_transform(tx.doc(), a, DAffine3::from_translation(t) * x)?)
                        })
                        .map_err(err)?,
                    );
                }
                ed.seal();
                all
            }
            Op::Rotate { doc, file, line, axis, degrees } => {
                let a = at(*doc, *file, *line).map_err(err)?;
                let r = DQuat::from_axis_angle(DVec3::new(axis.0, axis.1, axis.2).normalize(), degrees.to_radians());
                ed.run("Rotate", |tx| {
                    let x = transform(tx.doc(), a)?;
                    let about =
                        DAffine3::from_translation(x.translation) * DAffine3::from_quat(r) * DAffine3::from_translation(-x.translation);
                    tx.apply(set_transform(tx.doc(), a, about * x)?)
                })
                .map_err(err)?
            }
            Op::Recolour { doc, file, line, colour } => {
                let a = at(*doc, *file, *line).map_err(err)?;
                ed.run("Colour", |tx| tx.apply(set_colour(tx.doc(), a, ColorCode(*colour))?)).map_err(err)?
            }
            Op::Delete { doc, file, lines } => {
                let set = lines.iter().map(|&n| at(*doc, *file, n)).collect::<Result<_, _>>().map_err(err)?;
                ed.run("Delete", |tx| crate::ops::delete(tx, &set)).map_err(err)?
            }
            Op::Duplicate { doc, file, lines, by } => {
                let set = lines.iter().map(|&n| at(*doc, *file, n)).collect::<Result<_, _>>().map_err(err)?;
                let text = crate::ops::copy_text(ed.doc(), &set);
                ed.run("Duplicate", |tx| crate::ops::paste(tx, (*doc, *file), &text, DVec3::new(by.0, by.1, by.2)).map(|_| ()))
                    .map_err(err)?
            }
            Op::Undo => ed.undo().ok_or_else(|| format!("edit script op {}: nothing to undo", k + 1))?,
            Op::Redo => ed.redo().ok_or_else(|| format!("edit script op {}: nothing to redo", k + 1))?,
        };
        log.push(format!(
            "{:>3}. {op:?}: +{} -{} moved {} recoloured {}{}",
            k + 1,
            changes.added.len(),
            changes.removed.len(),
            changes.moved.len(),
            changes.recoloured.len(),
            if changes.intent { ", other lines" } else { "" }
        ));
    }
    Ok(log)
}

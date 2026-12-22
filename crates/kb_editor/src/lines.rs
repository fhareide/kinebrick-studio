//! Commands built from what the app asks for: a line moved or recoloured, and the placement
//! fixes and connection overrides (`kb_mesh::edit::PendingEdits`) as one transaction.

use crate::doc::{At, Command, EditDoc, EditError, NewLine};
use crate::history::Tx;
use glam::DAffine3;
use kb_ldraw::{ColorCode, Line, format_line};
use kb_mesh::edit::{Origin, PendingEdits, is_connection, restyle};
use std::collections::BTreeSet;

/// The command giving the part reference at `at` a new transform (in its file's frame), written
/// in the line's own number style.
pub fn set_transform(doc: &EditDoc, at: At, xform: DAffine3) -> Result<Command, EditError> {
    let Line::Ref { color, file, .. } = &doc.entry(at).ok_or(EditError::NoLine(at.0, at.1, at.2))?.line else {
        return Err(EditError::NotRef(at.2));
    };
    let text = doc
        .text(at)
        .and_then(|t| restyle(&t, &xform))
        .unwrap_or_else(|| format_line(&Line::Ref { color: *color, xform, file: file.clone() }));
    Ok(Command::ReplaceLine { at, line: NewLine::text(text) })
}

/// The type-1 line `text` in another colour, the rest kept as written.
pub fn recoloured(text: &str, colour: ColorCode) -> Option<String> {
    let code = if colour.direct_rgb().is_some() { format!("0x{:07X}", colour.0) } else { colour.0.to_string() };
    // `1 <colour> <rest>`: swap the second token.
    let rest = text.trim_start().strip_prefix('1')?;
    let lead = rest.len() - rest.trim_start().len();
    let after = rest.trim_start();
    let end = after.find(char::is_whitespace)?;
    Some(format!("1{}{code}{}", &rest[..lead], &after[end..]))
}

/// The command giving the part reference at `at` another colour; the rest of the line is kept as
/// written.
pub fn set_colour(doc: &EditDoc, at: At, colour: ColorCode) -> Result<Command, EditError> {
    let Line::Ref { xform, file, .. } = &doc.entry(at).ok_or(EditError::NoLine(at.0, at.1, at.2))?.line else {
        return Err(EditError::NotRef(at.2));
    };
    let text = doc.text(at).and_then(|t| recoloured(&t, colour));
    let text = text.unwrap_or_else(|| format_line(&Line::Ref { color: colour, xform: *xform, file: file.clone() }));
    Ok(Command::ReplaceLine { at, line: NewLine::text(text) })
}

/// The part reference at `at` becomes part `file` in `colour`, where it is and turned as it is
/// (the palette's Replace selected).
pub fn set_part(doc: &EditDoc, at: At, file: &kb_ldraw::PartName, colour: ColorCode) -> Result<Command, EditError> {
    let xform = transform(doc, at)?;
    Ok(Command::ReplaceLine { at, line: NewLine::text(format_line(&Line::Ref { color: colour, xform, file: file.clone() })) })
}

/// The current transform of the part reference at `at`.
pub fn transform(doc: &EditDoc, at: At) -> Result<DAffine3, EditError> {
    match &doc.entry(at).ok_or(EditError::NoLine(at.0, at.1, at.2))?.line {
        Line::Ref { xform, .. } => Ok(*xform),
        _ => Err(EditError::NotRef(at.2)),
    }
}

/// Applies accepted placement fixes, skips (`NOSNAP`), part ids and a new set of connection
/// overrides, the way `PendingEdits::apply` writes them.
pub fn apply_pending(tx: &mut Tx, p: &PendingEdits) -> Result<(), EditError> {
    for (&at, &xform) in &p.lines {
        let cmd = set_transform(tx.doc(), at, xform)?;
        tx.apply(cmd)?;
    }
    // NOSNAP and ID lines go above their line, from the bottom up so earlier indices stay valid.
    let marked: BTreeSet<Origin> = p.nosnap.iter().chain(p.ids.keys()).copied().collect();
    for &at in marked.iter().rev() {
        let mut metas = Vec::new();
        if p.nosnap.contains(&at) {
            metas.push("0 !KINEBRICK NOSNAP".to_string());
        }
        if let Some(id) = p.ids.get(&at) {
            metas.push(format!("0 !KINEBRICK ID {id}"));
        }
        tx.insert(at, metas)?;
    }
    // The connection overrides replace the old set, at the end of the main file.
    if let Some(lines) = &p.connections {
        let n = tx.doc().file_len(0, 0).ok_or(EditError::NoLine(0, 0, 0))?;
        for l in (0..n).rev() {
            if tx.doc().entry((0, 0, l)).is_some_and(|e| is_connection(&e.line)) {
                tx.remove((0, 0, l), 1)?;
            }
        }
        let end = tx.doc().end_of(0, 0).unwrap_or(0);
        tx.insert((0, 0, end), lines.iter().map(|t| format!("0 !KINEBRICK {t}")))?;
    }
    Ok(())
}

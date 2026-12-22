//! *Make pieces whole*: a model from another program may draw a shock absorber, linear actuator
//! or pneumatic cylinder or pump as its pieces (the 6.5L shock's `~` cylinder 4255, rod 4254 and
//! spring, each its own line). Each such set the app knows (every part whose data has a
//! `Telescope`) becomes:
//!
//! - **a fitted one** (a `SPRING` helper, as *Fit shock* makes) when both its ends are on pins
//!   and their length is in its stroke (a pump: its base's end, the knob free): it works in
//!   Simulate. Pieces drawn in a colour of their own keep it.
//! - **the whole part** placed where the pieces were otherwise, ready for *Fit shock*.
//!
//! [`on_open`] does it when a model opens, after *Convert pneumatics* (whose hoses need the
//! cylinders they are on as they are drawn), unless the setting is off; then the Mechanics pane's
//! Checks tab offers both.
//!
//! The spring tells the kinds apart (the 6.5L's soft, normal, stiff and extra stiff share their
//! cylinder and rod); one not drawn takes the first kind whose pieces match. Each goes where its
//! pieces were, in the same step (a fitted one whose pins are in other submodels goes at the end
//! of the file placing them all). All of it is one undo step, with a note saying what changed.

use crate::pneumatic_convert as pc;
use crate::view::ModelView;
use glam::DAffine3;
use kb_editor::helpers;
use kb_editor::shock::{Follows, Shock, ShockEnd};
use kb_editor::{At, LineId};
use kb_ldraw::{ColorCode, Library, Line, PartName};
use kb_partdata::PartDataStore;
use kb_render::Renderer;
use std::collections::BTreeSet;
use std::sync::Arc;

/// A set of loose pieces and what it becomes.
#[derive(Debug, Clone)]
struct Found {
    /// The shock, its pieces' colours as they are drawn (no ends).
    shock: Shock,
    /// Its frame in the model, how far end B is out, and the pieces' instances.
    frame: DAffine3,
    slid: f64,
    insts: Vec<usize>,
    /// Fitted on these pins, else placed whole.
    fit: Option<pc::Fit>,
}

/// A kind of part made of pieces: its `Telescope`, and whether it is a pump (its knob may be
/// free).
#[derive(Debug, Clone)]
struct Kind {
    shock: Shock,
    pump: bool,
}

/// The parts in the store made of pieces: each complete part's `Telescope` as a shock in colour
/// 16, by name.
fn kinds(lib: &Library, store: &PartDataStore) -> Vec<Kind> {
    use kb_partdata::schema::Feature;
    let mut out = Vec::new();
    for (name, data) in store.files() {
        if !data.features.iter().any(|f| matches!(f, Feature::Telescope(_))) {
            continue;
        }
        let pump = data.features.iter().any(|f| matches!(f, Feature::Air(a) if a.kind == kb_partdata::AirKind::Pump));
        let r = store.resolve(lib, name);
        if let Some((shock, _)) = r.features.iter().find_map(|f| crate::shock_ui::shock_of(f, name.stem(), 16)) {
            out.push(Kind { shock, pump });
        }
    }
    out.sort_by(|a, b| a.shock.part.cmp(&b.shock.part));
    out
}

/// `shock` with the colours its pieces are drawn in (`drawn`: each found piece and its line's
/// colour), the body's being the shock's; and how many pieces were drawn in the colour the whole
/// part gives them.
pub(crate) fn with_drawn_colours(shock: &Shock, body_colour: u32, drawn: &[(usize, u32)]) -> (Shock, usize) {
    let mut s = Shock { colour: body_colour, ..shock.clone() };
    let mut same = 0;
    for &(n, c) in drawn {
        let p = &mut s.pieces[n];
        let given = if p.colour == 16 { body_colour } else { p.colour };
        if given == c {
            same += 1;
        } else {
            // Its own colour stays its own; the shock's makes it follow the shock again.
            p.colour = if c == body_colour { 16 } else { c };
        }
    }
    (s, same)
}

/// The loose sets in the model, each instance once (a submodel's first copy).
fn find(m: &ModelView, lib: &Library, store: &PartDataStore) -> Vec<Found> {
    let scene = &m.model.loaded.scene;
    let doc = m.model.editor.doc();
    let kinds = kinds(lib, store);
    let mut seen: BTreeSet<At> = BTreeSet::new();
    let mut used: BTreeSet<usize> = BTreeSet::new();
    let mut out = Vec::new();
    for (i, inst) in scene.instances.iter().enumerate() {
        if inst.assembly.is_some() || used.contains(&i) || !seen.insert(inst.origin) || helpers::block_at(doc, inst.origin).is_some() {
            continue;
        }
        let Some((body_colour, _, _)) = pc::line_ref(doc, inst.origin) else { continue };
        // Every kind whose pieces are here: the most pieces drawn, then the most in its colours.
        let mut best: Option<((usize, usize), Found, bool)> = None;
        let kb_mesh::MeshKey::Library(stem) = &inst.mesh else { continue };
        let body = |k: &&Kind| k.shock.pieces.iter().any(|q| q.follows == Follows::A && q.part.eq_ignore_ascii_case(stem.stem()));
        for kind in kinds.iter().filter(body) {
            let shock = &kind.shock;
            let Some(l) = pc::loose_pieces(scene, lib, shock, i, &used) else { continue };
            let drawn: Vec<(usize, u32)> =
                l.pieces.iter().zip(&l.insts).filter_map(|(&n, &k)| Some((n, pc::line_ref(doc, scene.instances[k].origin)?.0.0))).collect();
            let (shock, same) = with_drawn_colours(shock, body_colour.0, &drawn);
            let score = (l.insts.len(), same);
            if best.as_ref().is_none_or(|(s, _, _)| score > *s) {
                best = Some((score, Found { shock, frame: l.frame, slid: l.slid, insts: l.insts, fit: None }, kind.pump));
            }
        }
        let Some((_, mut f, pump)) = best else { continue };
        // On both its pins; a pump also on its base's alone, its knob free.
        let need = if pump { 1 } else { 2 };
        f.fit = pc::fit_on_pins(m, &f.shock, f.frame, f.slid, &f.insts).ok().filter(|fit| fit.pins.len() >= need);
        used.extend(f.insts.iter().copied());
        out.push(f);
    }
    out
}

/// How many loose sets the open model has.
pub fn count(m: &ModelView, lib: &Library, store: &PartDataStore) -> usize {
    find(m, lib, store).len()
}

/// Swaps the loose pieces in the open model for whole parts, as one undo step. `None`:
/// there were none. Otherwise the note saying what changed.
pub fn convert(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
) -> Option<Result<String, String>> {
    let found = find(m, lib, store);
    if found.is_empty() {
        return None;
    }
    let scene = m.model.loaded.scene.clone();
    let doc = m.model.editor.doc();
    let lid = |at: At| doc.line_id(at).ok_or_else(|| format!("line {at:?} is gone"));
    let lines: Result<Vec<Vec<LineId>>, String> =
        found.iter().map(|f| f.insts.iter().map(|&k| lid(scene.instances[k].origin)).collect()).collect();
    let pins: Result<Vec<Vec<LineId>>, String> =
        found.iter().map(|f| f.fit.iter().flat_map(|fit| &fit.pins).map(|p| lid(scene.instances[p.inst].origin)).collect()).collect();
    let (lines, pins) = match (lines, pins) {
        (Ok(l), Ok(p)) => (l, p),
        (Err(e), _) | (_, Err(e)) => return Some(Err(e)),
    };
    // The whole part's line where its body piece is, in that file's frame.
    let whole_lines: Vec<Option<String>> = found
        .iter()
        .map(|f| {
            let n = f.shock.pieces.iter().position(|q| q.follows == Follows::A)?;
            let (_, xform, _) = pc::line_ref(doc, scene.instances[f.insts[0]].origin)?;
            let x = xform * pc::piece_local(&f.shock.pieces[n]).inverse();
            Some(kb_ldraw::format_line(&Line::Ref {
                color: ColorCode(f.shock.colour),
                xform: x,
                file: PartName::new(&format!("{}.dat", f.shock.part)),
            }))
        })
        .collect();
    let (mut fitted, mut placed) = (Vec::new(), Vec::new());
    let res = m.edit(r, lib, cache, store, "Make pieces whole", |tx| {
        let before = pc::override_targets(tx.doc());
        let find =
            |tx: &kb_editor::Tx, l: LineId| tx.doc().find(l).ok_or_else(|| kb_editor::EditError::Helper("a line went missing".into()));
        for (k, f) in found.iter().enumerate() {
            let label = crate::short_label(lib, PartName::new(&format!("{}.dat", f.shock.part)));
            let mut ends = Vec::new();
            if let Some(fit) = &f.fit {
                for (e, (p, &l)) in fit.pins.iter().zip(&pins[k]).enumerate() {
                    let id = helpers::ensure_id(tx, find(tx, l)?)?.0;
                    ends.push(ShockEnd { id, at: p.at, axis: p.axis, roll: if e == 0 { fit.roll } else { None }, along: fit.along });
                }
            }
            // It goes where its body piece is (above that piece's id line, if it has one), in the
            // same step; the pieces go after (by line id, so the insert doesn't move them).
            let body = find(tx, lines[k][0])?;
            let here = if pc::id_above(tx.doc(), body).is_some() { (body.0, body.1, body.2 - 1) } else { body };
            match (&f.fit, &whole_lines[k]) {
                (Some(fit), _) => {
                    let (file, _) = pc::file_of(&scene, &fit.chain);
                    let at = if (here.0, here.1) == file { here.2 } else { tx.doc().end_of(file.0, file.1).unwrap_or(0) };
                    let id = helpers::free_id(tx.doc(), 0, "s").to_string();
                    helpers::insert(tx, file, at, &id, &Shock { ends, ..f.shock.clone() })?;
                    fitted.push(label);
                }
                (None, Some(whole)) => {
                    tx.insert(here, [whole.clone()])?;
                    placed.push(label);
                }
                (None, None) => continue,
            }
            for &l in &lines[k] {
                pc::remove_part(tx, find(tx, l)?)?;
            }
        }
        pc::drop_overrides(tx, &before, &BTreeSet::new()).map(|_| ())
    });
    Some(res.map(|_| note(&fitted, &placed)))
}

/// What was swapped, for the note.
fn note(fitted: &[String], placed: &[String]) -> String {
    let n = fitted.len() + placed.len();
    let list = |v: &[String]| {
        let mut v = v.to_vec();
        v.sort();
        v.dedup();
        v.join(", ")
    };
    let mut parts = Vec::new();
    if !fitted.is_empty() {
        parts.push(format!("{} fitted on {} pins ({})", fitted.len(), if fitted.len() == 1 { "its" } else { "their" }, list(fitted)));
    }
    if !placed.is_empty() {
        let fit = if placed.len() == 1 { "select it and Fit shock (K)" } else { "select each and Fit shock (K)" };
        parts.push(format!("{} placed whole ({}): {fit}", placed.len(), list(placed)));
    }
    format!(
        "{n} part{} drawn as loose pieces became whole: {}. Edit › Undo puts the pieces back.",
        if n == 1 { "" } else { "s" },
        parts.join("; ")
    )
}

/// When a model's connections first come in: with `auto`, converts its pneumatics and then (once
/// the connections are rebuilt, [`on_rebuilt`]) makes its loose pieces whole; without, works out
/// what the Checks tab offers. The note to show.
pub fn on_open(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
    auto: bool,
) -> Option<String> {
    let offer = pc::refresh(m, lib, store);
    if !auto || m.diff.is_some() {
        m.loose_sets = count(m, lib, store);
        m.flex_axle_sets = crate::flex_axle_convert::count(m, lib);
        let n = m.loose_sets;
        let s = if n == 1 { "" } else { "s" };
        let loose = (n > 0).then(|| {
            format!("This model draws {n} shock{s}, actuator{s} or cylinder{s} as loose pieces: Mechanics › Checks › Make pieces whole.")
        });
        let a = m.flex_axle_sets;
        let axles = (a > 0).then(|| {
            let s = if a == 1 { "" } else { "s" };
            format!("It has {a} flexible axle{s} made in LDCad: Mechanics › Checks › Convert flexible axles.")
        });
        let notes: Vec<String> = [offer, loose, axles].into_iter().flatten().collect();
        return (!notes.is_empty()).then(|| notes.join(" "));
    }
    if pc::offered(m) {
        match pc::convert(m, r, lib, cache, store) {
            Ok(note) => {
                // The pieces wait for the connections of the converted model.
                m.convert_pending = Some(note.clone());
                return Some(note);
            }
            Err(e) => return whole_note(m, r, lib, cache, store, Some(format!("Could not convert the pneumatics: {e}"))),
        }
    }
    whole_note(m, r, lib, cache, store, None)
}

/// When the connections are rebuilt: what the Checks tab offers, and the pieces made whole if
/// [`on_open`] left them for now. The note to show, if any.
pub fn on_rebuilt(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
) -> Option<String> {
    pc::refresh(m, lib, store);
    match m.convert_pending.take() {
        Some(before) => whole_note(m, r, lib, cache, store, Some(before)),
        None if std::mem::take(&mut m.axles_pending) => axles_note(m, r, lib, cache, store, None),
        None => {
            m.loose_sets = count(m, lib, store);
            m.flex_axle_sets = crate::flex_axle_convert::count(m, lib);
            None
        }
    }
}

/// Makes the loose pieces whole: the note, after `before` (the pneumatics').
pub fn whole_note(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
    before: Option<String>,
) -> Option<String> {
    let now = match convert(m, r, lib, cache, store) {
        Some(Ok(n)) => Some(n),
        Some(Err(e)) => Some(format!("Could not make the loose pieces whole: {e}")),
        None => None,
    };
    m.loose_sets = 0;
    let before = join(before, now.clone());
    if now.is_some() {
        // The flexible axles wait for the connections of the model made whole.
        m.axles_pending = true;
        return before;
    }
    axles_note(m, r, lib, cache, store, before)
}

/// Converts the LDCad flexible axles: the note, after `before`.
pub fn axles_note(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<PartDataStore>,
    before: Option<String>,
) -> Option<String> {
    let now = match crate::flex_axle_convert::convert(m, r, lib, cache, store) {
        Some(Ok(n)) => Some(n),
        Some(Err(e)) => Some(format!("Could not convert the flexible axles: {e}")),
        None => None,
    };
    m.flex_axle_sets = 0;
    join(before, now)
}

/// Two notes as one.
fn join(a: Option<String>, b: Option<String>) -> Option<String> {
    match (a, b) {
        (Some(a), Some(b)) => Some(format!("{a} {b}")),
        (a, b) => a.or(b),
    }
}

/// The Checks tab's offer, with its button; true when it was clicked.
pub fn checks_note(ui: &mut egui::Ui, m: &ModelView) -> bool {
    let n = m.loose_sets;
    if n == 0 {
        return false;
    }
    crate::kit::gap(ui);
    let (s, are) = if n == 1 { ("", "is") } else { ("s", "are") };
    let text = format!(
        "{n} shock absorber{s}, actuator{s} or pneumatic cylinder{s} {are} drawn as loose pieces. Make pieces whole swaps each for the whole part, fitted on its pins where they hold it so it works in Simulate (one Undo puts them back)."
    );
    crate::kit::note(ui, crate::kit::Tone::Plain, &text, None);
    ui.add_space(crate::theme::space::S);
    ui.add(crate::kit::Btn::primary("Make pieces whole")).on_hover_text("Swaps each set of loose pieces for the whole part").clicked()
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::{DMat3, DVec3};
    use kb_editor::shock::Piece;

    fn shock() -> Shock {
        let piece = |part: &str, colour: u32, follows: Follows| Piece {
            part: part.into(),
            colour,
            at: DVec3::ZERO,
            turn: DMat3::IDENTITY,
            follows,
        };
        Shock {
            part: "89954".into(),
            colour: 16,
            a: DVec3::ZERO,
            b: DVec3::new(0.0, 110.0, 0.0),
            pin: DVec3::Z,
            pin_b: DVec3::Z,
            slide: DVec3::Y,
            min: 90.0,
            max: 110.0,
            rest: 110.0,
            pieces: vec![piece("4255", 16, Follows::A), piece("4254", 16, Follows::B), piece("90033", 494, Follows::Stretch(44.0))],
            spring: true,
            screw: None,
            ends: Vec::new(),
        }
    }

    #[test]
    fn drawn_as_the_whole_part_draws_it() {
        let (s, same) = with_drawn_colours(&shock(), 71, &[(0, 71), (1, 71), (2, 494)]);
        assert_eq!(same, 3);
        assert_eq!(s.colour, 71);
        assert_eq!(s.pieces.iter().map(|p| p.colour).collect::<Vec<_>>(), [16, 16, 494]);
    }

    #[test]
    fn a_piece_in_its_own_colour_keeps_it() {
        // A black rod on a grey cylinder: the rod stays black when the shock is recoloured.
        let (s, same) = with_drawn_colours(&shock(), 71, &[(0, 71), (1, 0), (2, 494)]);
        assert_eq!(same, 2);
        assert_eq!(s.pieces[1].colour, 0);
        assert_eq!(s.posed_colours(), [71, 0, 494]);
    }

    #[test]
    fn a_fixed_piece_drawn_in_the_shocks_colour_follows_it() {
        let (s, _) = with_drawn_colours(&shock(), 71, &[(0, 71), (1, 71), (2, 71)]);
        assert_eq!(s.pieces[2].colour, 16);
    }

    #[test]
    fn the_note_lists_both_kinds() {
        let n = note(&["89954 Technic Shock".into()], &["73129 Technic Shock".into(), "73129 Technic Shock".into()]);
        assert!(n.starts_with("3 parts drawn as loose pieces"), "{n}");
        assert!(n.contains("1 fitted on its pins (89954 Technic Shock)"), "{n}");
        assert!(n.contains("2 placed whole (73129 Technic Shock)"), "{n}");
    }

    trait Colours {
        fn posed_colours(&self) -> Vec<u32>;
    }
    impl Colours for Shock {
        fn posed_colours(&self) -> Vec<u32> {
            self.pieces.iter().map(|p| if p.colour == 16 { self.colour } else { p.colour }).collect()
        }
    }
}

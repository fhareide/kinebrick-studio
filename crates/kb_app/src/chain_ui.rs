//! *Wrap with chain* (plan `build-helpers.md` B1): two or more selected wheels of one chain or
//! tread family get a chain round them, written as a `FLEX` helper.
//!
//! The chain goes in at once, as one undo entry, and a session stays open on it: a click on a
//! wheel flips it between wrapped round (inside) and against (a tensioner), a click on another
//! wheel adds it, and every change folds into the same undo entry. Enter keeps the chain, Esc
//! takes it off again. The banner shows the link count and slack.
//!
//! The banner's link list (or Tab) makes the chain of another link part of its family. Links
//! are picked as parts are (click, Ctrl+click, Shift+click for a run along the chain, or every
//! n-th link), shown selected, and the banner's row gives them another part of the family (one
//! with a pin or a fitting, say). *Edit chain* (`W` on a selected chain) opens the same session on a chain
//! already in the model.

use crate::UiActions;
use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_connect::MeshKind;
use kb_editor::chain::{Chain, ChainWheel, Fit, LinkPin, Side, Teeth, default_sides};
use kb_editor::helpers;
use kb_ldraw::Library;
use kb_mech::{BodyId, Mechanism};
use kb_partdata::FeatureR;
use kb_partdata::flex::{FlexCatalogue, FlexFamily, pin_circle_radius};
use kb_render::Renderer;
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;

/// The chain being placed.
#[derive(Debug, Clone)]
pub struct Session {
    /// Its helper id (`f1`).
    pub id: String,
    /// Undo merge key: the wrap and its changes are one entry.
    key: u64,
    pub fit: Option<Fit>,
    pub links: String,
    /// A problem with the layout (wheels not parallel, …).
    pub problem: Option<String>,
    /// Gears turned so their teeth meet the chain, and gears that could not be.
    pub turned: usize,
    pub notes: Vec<String>,
    /// Esc takes the session's undo entry back: always after a wrap; once something changed
    /// when editing a chain already there.
    changed: bool,
    /// The chain went in with this session (not opened with *Edit chain*).
    new: bool,
    /// The link parts of the chain's family: part and title.
    pub choices: Vec<(String, String)>,
    /// Links swapped for another part.
    pub swapped: usize,
    /// The links picked (indices along the chain), and the one clicked last (a Shift+click
    /// runs from it).
    pub picked: BTreeSet<u32>,
    anchor: Option<u32>,
    /// *Pick every n-th link*: n, and the link to start from.
    pub every: u32,
    pub from: u32,
    /// What *Copy to picked links* copies.
    pub source: Source,
    /// The file the chain is in and the copy of it the session works in (gears turned to mesh
    /// and fittings copied go there).
    home: crate::helper_home::Home,
}

/// The parts copied along the chain: those on link `link`, or the ones chosen there (*Repeat
/// along chain* on selected parts).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Source {
    pub link: u32,
    pub lines: Option<Vec<kb_editor::LineId>>,
}

impl Session {
    /// The chain went in with this session (Esc takes it off), not opened with *Edit chain*.
    pub fn is_new(&self) -> bool {
        self.new
    }

    /// The undo step the session's edits make, as one.
    fn label(&self) -> &'static str {
        if self.new { "Wrap with chain" } else { "Edit chain" }
    }
}

/// The link parts of `fam` to choose from (aliases and moved parts left out), with titles.
fn choices(fam: &FlexFamily, lib: &Library) -> Vec<(String, String)> {
    fam.links
        .iter()
        .filter_map(|l| {
            let e = lib.entry(&kb_ldraw::PartName::new(&format!("{}.dat", l.part)));
            let title = e.map(|e| e.description.trim().to_string()).unwrap_or_default();
            (!title.starts_with('=') && !title.starts_with('~') && e.is_none_or(|e| e.moved_to.is_none()))
                .then(|| (l.part.clone(), if title.is_empty() { l.part.clone() } else { format!("{title} ({})", l.part) }))
        })
        .collect()
}

/// A selected part that is a wheel of `family`: its instance, line, and engagement circle in its
/// own frame.
#[derive(Debug, Clone)]
struct Wheel {
    inst: usize,
    at: kb_editor::At,
    n: u32,
    centre: DVec3,
    axis: DVec3,
    xform: DAffine3,
    teeth: Option<Teeth>,
}

impl Wheel {
    fn chain_wheel(&self, id: kb_editor::helpers::IdStr, side: Side) -> ChainWheel {
        ChainWheel { id, n: self.n, at: self.centre, axis: self.axis, side, teeth: self.teeth }
    }
}

/// The wheels of `fam` among instances `insts`, in the main model or a submodel
/// ([`crate::helper_home::of`] says whether they share a file).
fn wheels_of(m: &ModelView, fam: &FlexFamily, insts: impl IntoIterator<Item = usize>) -> Vec<Wheel> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    insts
        .into_iter()
        .filter_map(|i| {
            let inst = &scene.instances[i];
            if inst.assembly.is_some() {
                return None;
            }
            let p = c.part_of.get(i).copied().flatten()?;
            let data = &c.parts[p as usize].data;
            data.features.iter().find_map(|f| {
                let n = fam.links_per_rev(f)?;
                let (centre, axis, teeth) = match f {
                    FeatureR::Gear { center, axis, teeth, tooth_phase_deg, ref_dir, .. } => {
                        (*center, *axis, Some(Teeth { count: *teeth, tip_deg: *tooth_phase_deg, ref_dir: *ref_dir }))
                    }
                    FeatureR::Sprocket { center, axis, .. } => (*center, *axis, None),
                    _ => return None,
                };
                Some(Wheel { inst: i, at: inst.origin, n, centre, axis, xform: inst.xform, teeth })
            })
        })
        .collect()
}

/// The family with the most wheels among the selected parts (two or more), and those wheels.
fn selected_wheels<'a>(m: &ModelView, cat: &'a FlexCatalogue) -> Option<(&'a FlexFamily, Vec<Wheel>)> {
    cat.families
        .iter()
        .map(|f| (f, wheels_of(m, f, m.selection.iter().copied())))
        .filter(|(_, w)| w.len() >= 2)
        .max_by_key(|(_, w)| w.len())
}

/// True when the selection is two or more wheels of one family and nothing else (the action
/// shows; with other parts selected too it would be noise in the menus).
pub fn can_wrap(m: &ModelView) -> bool {
    m.build
        && m.chain.is_none()
        && m.model.flex.as_deref().and_then(|cat| selected_wheels(m, cat)).is_some_and(|(_, w)| w.len() == m.selection.len())
}

fn chain_for(fam: &FlexFamily, wheels: Vec<ChainWheel>) -> Option<Chain> {
    let link = fam.links.first()?;
    Some(Chain {
        family: fam.id.clone(),
        part: link.part.as_str().into(),
        colour: 0,
        pitch: fam.pitch,
        rear: link.rear.into(),
        front: link.front.into(),
        link_axis: link.axis.into(),
        wheels,
        links: None,
        swaps: Vec::new(),
    })
}

fn next_key() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1 << 40);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// Wraps the selected wheels with a chain and opens a session on it.
pub fn wrap(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<(), String> {
    let cat = m.model.flex.clone().ok_or("no chain families loaded")?;
    let (fam, wheels) = selected_wheels(m, &cat).ok_or("select two or more gears or sprockets of one chain")?;
    // Default sides from the hull of the wheels, in the plane of the first one.
    let normal = (wheels[0].xform.matrix3 * wheels[0].axis).normalize_or_zero();
    let centres: Vec<DVec3> = wheels.iter().map(|w| w.xform.transform_point3(w.centre)).collect();
    let radii: Vec<f64> = wheels.iter().map(|w| pin_circle_radius(fam.pitch, w.n)).collect();
    let sides = default_sides(&centres, &radii, normal);
    let mut used: Vec<(Wheel, Side)> = wheels.into_iter().zip(sides).filter_map(|(w, s)| Some((w, s?))).collect();
    if used.len() < 2 {
        return Err("the chain needs two wheels on its outline".into());
    }
    // The chain goes in the file its wheels are placed in: the main model or one submodel.
    let home = crate::helper_home::of(m, &used.iter().map(|(w, _)| w.inst).collect::<Vec<_>>(), "the wheels")?;
    // ID lines go in from the bottom up, so the wheels above keep their lines.
    used.sort_by_key(|(w, _)| std::cmp::Reverse(w.at));
    let key = next_key();
    let fam = fam.clone();
    // Gears off the chain's plane slide along their axles onto it (only the gear moves).
    let (slid, mut notes) = onto_plane(m, &mut used, normal)?;
    // The gears turn first (with what they drive), so the chain's pins sit between their teeth.
    let plan = chain_for(&fam, used.iter().rev().map(|(w, side)| w.chain_wheel("w".into(), *side)).collect());
    let insts: Vec<usize> = used.iter().rev().map(|(w, _)| w.inst).collect();
    let (turns, turn_notes, turned) = plan.as_ref().map_or_else(Default::default, |c| mesh_gears(m, home, c, &insts, &slid));
    notes.extend(turn_notes);
    let mut id = String::new();
    m.edit_merged(r, lib, cache, store, "Wrap with chain", key, |tx| {
        apply_turns(tx, &turns)?;
        let mut ws = Vec::new();
        for (w, side) in &used {
            let (wid, _) = helpers::ensure_id(tx, w.at)?;
            ws.push(w.chain_wheel(wid, *side));
        }
        ws.reverse();
        let chain = chain_for(&fam, ws).ok_or_else(|| kb_editor::EditError::Helper("the family has no link part".into()))?;
        id = helpers::free_id(tx.doc(), 0, "f").to_string();
        let end = tx.doc().end_of(home.file.0, home.file.1).unwrap_or(0);
        helpers::insert(tx, home.file, end, &id, &chain)?;
        Ok(())
    })?;
    m.chain = Some(Session {
        id,
        key,
        fit: None,
        links: fam.links[0].part.clone(),
        problem: None,
        turned,
        notes,
        changed: true,
        new: true,
        choices: choices(&fam, lib),
        swapped: 0,
        picked: BTreeSet::new(),
        anchor: None,
        every: 2,
        from: 0,
        source: Source::default(),
        home,
    });
    refresh(m);
    outline(m, r);
    Ok(())
}

/// The selected chain (all its links selected, no other helper), when *Edit chain* can open
/// it: its helper id.
pub fn editable(m: &ModelView) -> Option<String> {
    if !m.build || m.chain.is_some() || m.band.is_some() || m.curve.is_some() {
        return None;
    }
    let blocks = m.selected_helpers();
    let [b] = blocks.as_slice() else { return None };
    let doc = m.model.editor.doc();
    if b.file.0 != 0 || !b.word.eq_ignore_ascii_case(kb_editor::chain::WORD) {
        return None;
    }
    let c = Chain::parse(&b.intent(doc))?;
    m.model.flex.as_deref()?.get(&c.family)?;
    b.id.as_deref().filter(|id| !id.is_empty()).map(str::to_string)
}

/// *Edit chain*: opens a session on the selected chain (Esc undoes only what it changes).
pub fn edit(m: &mut ModelView, r: &mut Renderer, lib: &Library) -> Result<(), String> {
    let id = editable(m).ok_or("select a chain to edit it")?;
    edit_chain(m, r, lib, id)
}

/// A double-click on instance `inst`: when it is a link of a chain in the file shown now (the
/// main model, or the entered submodel), opens *Edit chain* on it with that link picked. False
/// when it is no chain link.
pub fn enter_at(m: &mut ModelView, r: &mut Renderer, lib: &Library, inst: usize) -> bool {
    if !m.build || m.chain.is_some() || m.band.is_some() || m.curve.is_some() || !crate::helper_home::at_this_level(m, inst) {
        return false;
    }
    let Some(i) = m.model.loaded.scene.instances.get(inst) else { return false };
    let doc = m.model.editor.doc();
    let Some(b) = helpers::block_at(doc, i.origin) else { return false };
    let chain = b.word.eq_ignore_ascii_case(kb_editor::chain::WORD) && b.intact(doc) && Chain::parse(&b.intent(doc)).is_some();
    let Some(id) = b.id.clone().filter(|_| chain) else { return false };
    if edit_chain(m, r, lib, id.to_string()).is_err() {
        return false;
    }
    if let Some(k) = link_at(m, inst) {
        pick(m, r, k, crate::view::SelectMode::Replace);
    }
    true
}

fn edit_chain(m: &mut ModelView, r: &mut Renderer, lib: &Library, id: String) -> Result<(), String> {
    let cat = m.model.flex.clone().ok_or("no chain families loaded")?;
    let b = helpers::find_block(m.model.editor.doc(), 0, &id).ok_or("the chain is gone")?;
    let c = Chain::parse(&b.intent(m.model.editor.doc())).ok_or("the chain's lines can't be read")?;
    let fam = cat.get(&c.family).ok_or_else(|| format!("no chain family {}", c.family))?;
    let home = crate::helper_home::copy_of(m, b.file);
    m.chain = Some(Session {
        id,
        key: next_key(),
        fit: None,
        links: c.part.to_string(),
        problem: None,
        turned: 0,
        notes: Vec::new(),
        changed: false,
        new: false,
        choices: choices(fam, lib),
        swapped: c.swapped_parts(),
        picked: BTreeSet::new(),
        anchor: None,
        every: 2,
        from: 0,
        source: Source::default(),
        home,
    });
    // The chain was selected to open it: from here its links are picked one by one.
    m.select_with(r, 0, crate::view::SelectMode::Replace);
    refresh(m);
    outline(m, r);
    Ok(())
}

/// The index of the session chain's link that instance `inst` is.
pub fn link_at(m: &ModelView, inst: usize) -> Option<u32> {
    let (b, c) = current(m)?;
    let i = m.model.loaded.scene.instances.get(inst)?;
    let k = b.part_lines(m.model.editor.doc()).iter().position(|&at| at == i.origin)?;
    let links = c.links.or(m.chain.as_ref()?.fit.map(|f| f.links))?;
    u32::try_from(k).ok().filter(|&k| k < links)
}

/// Rewrites the session's chain as `change` leaves it (the same undo entry).
fn rewrite(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    change: impl FnOnce(&mut Chain, &FlexFamily) -> Result<(), String>,
) -> Result<(), String> {
    let (Some((b, mut c)), Some(cat), Some(s)) = (current(m), m.model.flex.clone(), m.chain.clone()) else { return Ok(()) };
    let fam = cat.get(&c.family).ok_or_else(|| format!("no chain family {}", c.family))?;
    drop(b);
    change(&mut c, fam)?;
    m.edit_merged(r, lib, cache, store, s.label(), s.key, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("the chain is gone".into()))?;
        helpers::replace(tx, &b, &c).map(|_| ())
    })?;
    if let Some(s) = &mut m.chain {
        s.changed = true;
        s.links = c.part.to_string();
        s.swapped = c.swapped_parts();
    }
    refresh(m);
    outline(m, r);
    Ok(())
}

/// Every plain link becomes `part` of the chain's family; swapped links stay.
pub fn set_part(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    part: &str,
) -> Result<(), String> {
    rewrite(m, r, lib, cache, store, |c, fam| {
        let l = fam.links.iter().find(|l| l.part.eq_ignore_ascii_case(part)).ok_or_else(|| format!("{part} is no link of {}", fam.id))?;
        c.set_part(&l.part, l.rear.into(), l.front.into(), l.axis.into());
        Ok(())
    })
}

/// Tab: the chain's next link part (Shift+Tab: the one before).
pub fn cycle_part(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    by: i32,
) -> Result<(), String> {
    let Some(s) = &m.chain else { return Ok(()) };
    let n = s.choices.len() as i32;
    if n < 2 {
        return Ok(());
    }
    let now = s.choices.iter().position(|(p, _)| p.eq_ignore_ascii_case(&s.links)).map_or(0, |k| k as i32);
    let part = s.choices[(now + by).rem_euclid(n) as usize].0.clone();
    set_part(m, r, lib, cache, store, &part)
}

/// Selected parts that all ride one link of a chain (fittings): the chain's id, the link and
/// their lines, for *Repeat along chain*.
pub fn repeatable(m: &ModelView) -> Option<(String, u32, Vec<kb_editor::LineId>)> {
    if !m.build || m.chain.is_some() || m.band.is_some() || m.curve.is_some() || m.selection.is_empty() || m.within().is_some() {
        return None;
    }
    let doc = m.model.editor.doc();
    let lines: Vec<kb_editor::LineId> = m.selected_lines().into_iter().map(|at| doc.line_id(at)).collect::<Option<_>>()?;
    m.model.riders().into_iter().find_map(|r| {
        let k = r.links.iter().position(|l| lines.iter().all(|id| l.contains(id)))?;
        Some((r.id.to_string(), k as u32, lines.clone()))
    })
}

/// *Repeat along chain*: opens the chain session with the selected parts to copy, from their
/// link (where *Pick 1 in every* starts too).
pub fn repeat(m: &mut ModelView, r: &mut Renderer, lib: &Library) -> Result<(), String> {
    let (id, link, lines) = repeatable(m).ok_or("select parts built onto one link of a chain")?;
    edit_chain(m, r, lib, id)?;
    if let Some(s) = &mut m.chain {
        s.source = Source { link, lines: Some(lines) };
        s.from = link;
    }
    Ok(())
}

/// The lines *Copy to picked links* copies now: the chosen ones, or what rides the link.
pub fn source_lines(m: &ModelView) -> Vec<kb_editor::LineId> {
    let Some(s) = &m.chain else { return Vec::new() };
    if let Some(l) = &s.source.lines {
        return l.clone();
    }
    m.model.riders().into_iter().find(|r| r.id == s.id).and_then(|r| r.links.get(s.source.link as usize).cloned()).unwrap_or_default()
}

/// Copies the source parts onto every picked link, placed on each as they are on theirs. A link
/// the copy would not be held by (no connection to it), or where the same parts already are, is
/// skipped. The banner says how many went where.
pub fn copy(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<(), String> {
    let Some(s) = m.chain.clone() else { return Ok(()) };
    if s.picked.is_empty() {
        return Err("pick the links to copy to".into());
    }
    let lines = source_lines(m);
    if lines.is_empty() {
        return Err(format!("link {} carries no parts to copy", s.source.link + 1));
    }
    let conn = m.model.conn.as_ref().filter(|_| !m.model.conn_busy()).ok_or("the connections are not ready yet: try again in a moment")?;
    let doc = m.model.editor.doc();
    let scene = &m.model.loaded.scene;
    let b = helpers::find_block(doc, 0, &s.id).ok_or("the chain is gone")?;
    let links = b.part_lines(doc);
    let from_at = *links.get(s.source.link as usize).ok_or("that link is past the chain's end")?;
    let pose = |at| kb_editor::lines::transform(doc, at).map_err(|e| e.to_string());
    let from = pose(from_at)?;
    // The parts of the chain's file, in the copy the session works in.
    let inst_at: HashMap<kb_editor::At, usize> = scene
        .instances
        .iter()
        .enumerate()
        .filter(|(_, i)| (i.origin.0, i.origin.1) == b.file && i.parent == s.home.within)
        .map(|(k, i)| (i.origin, k))
        .collect();
    let part_at =
        |at: kb_editor::At| inst_at.get(&at).and_then(|&i| conn.part_of.get(i).copied().flatten()).map(|p| conn.parts[p as usize].clone());
    // The parts to copy: colour, file, transform, and their connection data.
    let mut src = Vec::new();
    for id in &lines {
        let Some(at) = doc.find(*id) else { continue };
        if let Some(kb_ldraw::Line::Ref { color, xform, file }) = doc.entry(at).map(|e| &e.line) {
            src.push((*color, file.clone(), *xform, part_at(at)));
        }
    }
    // What is in the chain's file already (for parts already in place).
    let (d, f) = b.file;
    let n = doc.docs()[d as usize].files[f as usize].lines.len() as u32;
    let existing: Vec<(String, DAffine3)> = (0..n)
        .filter_map(|l| match &doc.entry((d, f, l))?.line {
            kb_ldraw::Line::Ref { xform, file, .. } => Some((file.stem().to_lowercase(), *xform)),
            _ => None,
        })
        .collect();
    let (mut out, mut copied, mut had, mut loose) = (Vec::new(), 0, 0, 0);
    for &j in &s.picked {
        let Some(&at) = links.get(j as usize).filter(|_| j != s.source.link) else { continue };
        let to = pose(at)?;
        let rel = to * from.inverse();
        let placed: Vec<(kb_ldraw::ColorCode, kb_ldraw::PartName, DAffine3)> =
            src.iter().map(|(c, f, x, _)| (*c, f.clone(), rel * *x)).collect();
        if placed.iter().any(|(_, f, x)| existing.iter().any(|(g, y)| *g == f.stem().to_lowercase() && y.abs_diff_eq(*x, 0.5))) {
            had += 1;
            continue;
        }
        // Held by the link: one of the copies joins it (rigidly or on a joint).
        let held = part_at(at).is_some_and(|link| {
            let mut parts = vec![kb_connect::PartInst { xform: to, ..link }];
            parts.extend(src.iter().filter_map(|(_, _, x, p)| p.clone().map(|p| kb_connect::PartInst { xform: rel * *x, ..p })));
            let g = kb_connect::build(&parts);
            let l = g.cluster_of[0];
            (1..parts.len()).any(|i| {
                let c = g.cluster_of[i];
                c == l || g.relations.iter().any(|&(a, b, _)| (a, b) == (l, c) || (a, b) == (c, l))
            })
        });
        if !held {
            loose += 1;
            continue;
        }
        copied += 1;
        out.extend(placed.into_iter().map(|(color, file, xform)| kb_ldraw::format_line(&kb_ldraw::Line::Ref { color, xform, file })));
    }
    if !out.is_empty() {
        m.edit_merged(r, lib, cache, store, s.label(), s.key, |tx| {
            let end = tx.doc().end_of(d, f).unwrap_or(0);
            tx.insert((d, f, end), out)?;
            Ok(())
        })?;
    }
    let mut note = format!("copied to {copied} link{}", if copied == 1 { "" } else { "s" });
    if had > 0 {
        note += &format!(" · {had} already had it");
    }
    if loose > 0 {
        note += &format!(" · {loose} {} nothing it fits", if loose == 1 { "has" } else { "have" });
    }
    if let Some(s) = &mut m.chain {
        s.changed |= copied > 0;
        s.notes = vec![note];
    }
    refresh(m);
    outline(m, r);
    Ok(())
}

/// The number of links the session's chain has now.
pub fn link_count(m: &ModelView) -> u32 {
    current(m).map_or(0, |(b, _)| b.part_lines(m.model.editor.doc()).len() as u32)
}

/// A click on link `index`: picks it alone, adds or takes it out (Ctrl, `Toggle`), or adds the
/// run along the chain from the link clicked last (Shift, `Add`).
pub fn pick(m: &mut ModelView, r: &mut Renderer, index: u32, mode: crate::view::SelectMode) {
    use crate::view::SelectMode;
    unselect(m, r);
    let n = link_count(m);
    let Some(s) = &mut m.chain else { return };
    match (mode, s.anchor) {
        (SelectMode::Replace, _) => s.picked = BTreeSet::from([index]),
        (SelectMode::Toggle, _) => {
            if !s.picked.remove(&index) {
                s.picked.insert(index);
            }
        }
        (SelectMode::Add, Some(a)) => s.picked.extend(kb_editor::chain::link_run(n, a, index)),
        (SelectMode::Add, None) => {
            s.picked.insert(index);
        }
    }
    s.anchor = Some(index);
    s.from = index;
    outline(m, r);
}

/// The parts selected before the session (the wheels wrapped) let go: only picked links show
/// selected.
fn unselect(m: &mut ModelView, r: &mut Renderer) {
    if !m.selection.is_empty() {
        m.select_with(r, 0, crate::view::SelectMode::Replace);
    }
}

/// Picks every `step`-th link from link `from` (replacing the pick).
pub fn pick_every(m: &mut ModelView, r: &mut Renderer, step: u32, from: u32) {
    unselect(m, r);
    let n = link_count(m);
    let Some(s) = &mut m.chain else { return };
    s.every = step.max(1);
    s.from = from.min(n.saturating_sub(1));
    s.picked = kb_editor::chain::every_nth(n, s.every, s.from).into_iter().collect();
    s.anchor = Some(s.from);
    outline(m, r);
}

/// No link picked.
pub fn clear_pick(m: &mut ModelView, r: &mut Renderer) {
    if let Some(s) = &mut m.chain {
        s.picked.clear();
        s.anchor = None;
    }
    outline(m, r);
}

/// The picked links take LDraw colour `colour` (the chain's own: plain again). They stay picked.
pub fn recolour(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    colour: u32,
) -> Result<(), String> {
    let picked: Vec<u32> = m.chain.as_ref().map(|s| s.picked.iter().copied().collect()).unwrap_or_default();
    rewrite(m, r, lib, cache, store, |c, _| {
        for &k in &picked {
            c.recolour(k, Some(colour));
        }
        Ok(())
    })
}

/// The picked links become `part` of the chain's family (`None`: the chain's own part again).
/// They stay picked.
pub fn apply(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    part: Option<&str>,
) -> Result<(), String> {
    let picked: Vec<u32> = m.chain.as_ref().map(|s| s.picked.iter().copied().collect()).unwrap_or_default();
    if picked.is_empty() {
        return Err("pick links first (click one)".into());
    }
    // Picked links carrying fittings whose part changes: the fittings stay where they are, and
    // may not fit the new part.
    let riders = m.chain.as_ref().and_then(|s| m.model.riders().into_iter().find(|r| r.id == s.id)).unwrap_or_default();
    let fitted = current(m).map_or(0, |(_, c)| {
        let to = part.unwrap_or(c.part.as_str());
        let carries = |k: u32| riders.links.get(k as usize).is_some_and(|l| !l.is_empty());
        picked.iter().filter(|&&k| carries(k) && !c.link_part(k).0.eq_ignore_ascii_case(to)).count()
    });
    rewrite(m, r, lib, cache, store, |c, fam| {
        let swap = match part {
            None => None,
            Some(part) => {
                let l = fam
                    .links
                    .iter()
                    .find(|l| l.part.eq_ignore_ascii_case(part))
                    .ok_or_else(|| format!("{part} is no link of {}", fam.id))?;
                Some(LinkPin { part: l.part.as_str().into(), rear: l.rear.into(), front: l.front.into(), axis: l.axis.into() })
            }
        };
        for &k in &picked {
            c.swap(k, swap.clone());
        }
        Ok(())
    })?;
    if let Some(s) = &mut m.chain {
        s.notes.retain(|n| !n.starts_with(FITTED));
        if fitted > 0 {
            let links = if fitted == 1 { "link".to_string() } else { format!("{fitted} links") };
            s.notes.push(format!("{FITTED} on the swapped {links} stayed put: check they still hold (Problems lists loose parts)"));
        }
    }
    Ok(())
}

/// The start of the note on fittings left on swapped links.
const FITTED: &str = "Fittings";

/// The session's chain as it is in the file, and its block.
fn current(m: &ModelView) -> Option<(helpers::Block, Chain)> {
    let s = m.chain.as_ref()?;
    let b = helpers::find_block(m.model.editor.doc(), 0, &s.id)?;
    let c = Chain::parse(&b.intent(m.model.editor.doc()))?;
    Some((b, c))
}

/// Updates the banner's fit from the chain's wheels as they are.
fn refresh(m: &mut ModelView) {
    let Some((b, c)) = current(m) else { return };
    let doc = m.model.editor.doc();
    let poses: Option<Vec<DAffine3>> = c
        .wheels
        .iter()
        .map(|w| helpers::find_id(doc, b.file.0, b.file.1, &w.id).and_then(|at| kb_editor::lines::transform(doc, at).ok()))
        .collect();
    let layout = poses.ok_or_else(|| "a wheel is gone".to_string()).and_then(|p| c.layout(&p));
    if let Some(s) = &mut m.chain {
        (s.fit, s.problem) = match layout {
            Ok(l) => (Some(l.fit), None),
            Err(e) => (None, Some(e)),
        };
    }
}

/// A click on instance `inst` while the session is open: flips a wheel of the chain, or adds a
/// wheel of its family. False when the click was not on a wheel.
pub fn click(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    inst: usize,
) -> Result<bool, String> {
    let (Some((b, mut c)), Some(cat), Some(s)) = (current(m), m.model.flex.clone(), m.chain.clone()) else { return Ok(false) };
    let Some(fam) = cat.get(&c.family) else { return Ok(false) };
    let Some(w) = wheels_of(m, fam, [inst]).pop() else { return Ok(false) };
    let doc = m.model.editor.doc();
    let (d, f) = b.file;
    if !s.home.instance(m, w.at).is_some_and(|i| i == w.inst) {
        return Err(
            "that wheel is in another file (or another copy of it) than the chain: a chain goes round the parts of its own file".into()
        );
    }
    let known = c.wheels.iter().position(|cw| helpers::find_id(doc, d, f, &cw.id) == Some(w.at));
    let mut new_wheel = None;
    match known {
        Some(k) => c.wheels[k].side = if c.wheels[k].side == Side::In { Side::Out } else { Side::In },
        None => {
            // A wheel on the new outline goes round; one inside it, against the chain.
            let world = |at: kb_editor::At, centre: DVec3| kb_editor::lines::transform(doc, at).ok().map(|x| x.transform_point3(centre));
            let mut centres: Vec<DVec3> = c
                .wheels
                .iter()
                .filter_map(|cw| Some(s.home.frame(m).transform_point3(world(helpers::find_id(doc, d, f, &cw.id)?, cw.at)?)))
                .collect();
            let mut radii: Vec<f64> = c.wheels.iter().map(|cw| pin_circle_radius(c.pitch, cw.n)).collect();
            centres.push(w.xform.transform_point3(w.centre));
            radii.push(pin_circle_radius(c.pitch, w.n));
            let normal = (w.xform.matrix3 * w.axis).normalize_or_zero();
            let side = if centres.len() == radii.len() { default_sides(&centres, &radii, normal).pop().flatten() } else { None };
            new_wheel = Some((w, side.unwrap_or(Side::Out)));
        }
    }
    drop(b);
    // The chain's wheels as instances (the new one last), for turning the gears to mesh.
    let mut plan = c.clone();
    let mut insts: Vec<usize> = c.wheels.iter().filter_map(|cw| s.home.instance(m, helpers::find_id(doc, d, f, &cw.id)?)).collect();
    if let Some((w, side)) = &new_wheel {
        plan.wheels.push(w.chain_wheel("w".into(), *side));
        insts.push(w.inst);
    }
    let (turns, notes, turned) =
        if insts.len() == plan.wheels.len() { mesh_gears(m, s.home, &plan, &insts, &HashMap::new()) } else { Default::default() };
    m.edit_merged(r, lib, cache, store, s.label(), s.key, |tx| {
        apply_turns(tx, &turns)?;
        if let Some((w, side)) = &new_wheel {
            let (wid, _) = helpers::ensure_id(tx, w.at)?;
            c.wheels.push(w.chain_wheel(wid, *side));
        }
        // Found again: a new ID line above the chain moves it down.
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("the chain is gone".into()))?;
        helpers::replace(tx, &b, &c).map(|_| ())
    })?;
    if let Some(s) = &mut m.chain {
        s.turned += turned;
        s.notes = notes;
        s.changed = true;
    }
    refresh(m);
    outline(m, r);
    Ok(true)
}

/// Most a gear slides along its axle onto the chain's plane (LDU, two studs).
const MAX_SLIDE: f64 = 40.0;

/// Slides wheels that sit off the chain's plane along their own axles onto it: the plane most
/// wheels share (within [`kb_editor::chain::OFF_PLANE`]). Only the wheel part moves, as a gear
/// slides on its axle. Updates `used` and returns the new transforms (by instance) and a note
/// for each. A wheel further off than [`MAX_SLIDE`] is an error that says so.
fn onto_plane(m: &ModelView, used: &mut [(Wheel, Side)], normal: DVec3) -> Result<(HashMap<usize, DAffine3>, Vec<String>), String> {
    use kb_editor::chain::OFF_PLANE;
    let at = |w: &Wheel| w.xform.transform_point3(w.centre).dot(normal);
    let heights: Vec<f64> = used.iter().map(|(w, _)| at(w)).collect();
    let shared = |h: f64| heights.iter().filter(|o| (*o - h).abs() <= OFF_PLANE).count();
    let Some(&plane) = heights.iter().max_by_key(|&&h| shared(h)) else { return Ok(Default::default()) };
    let name = |w: &Wheel| {
        m.model
            .conn
            .as_ref()
            .and_then(|c| c.part_of.get(w.inst).copied().flatten())
            .map_or_else(String::new, |p| crate::m_scene_name(m, p).stem().to_string())
    };
    let mut slid = HashMap::new();
    let mut notes = Vec::new();
    for (w, _) in used.iter_mut() {
        let off = plane - at(w);
        if off.abs() <= OFF_PLANE {
            continue;
        }
        // Along the wheel's own axis (parallel to the chain's normal, either way round).
        let axis = (w.xform.matrix3 * w.axis).normalize_or_zero();
        let along = off / axis.dot(normal);
        if !along.is_finite() || along.abs() > MAX_SLIDE {
            return Err(format!(
                "{} is {:.0} LDU out of the plane of the other wheels: slide it along its axle (or move the others) so they line up",
                name(w),
                off.abs()
            ));
        }
        w.xform = DAffine3::from_translation(axis * along) * w.xform;
        slid.insert(w.inst, w.xform);
        notes.push(format!("{} slid {:.0} LDU along its axle onto the chain's plane", name(w), along.abs()));
    }
    Ok((slid, notes))
}

/// Moved parts: (line, new transform).
type Turns = Vec<(kb_editor::LineId, DAffine3)>;

fn apply_turns(tx: &mut kb_editor::Tx, turns: &Turns) -> Result<(), kb_editor::EditError> {
    for (id, x) in turns {
        if let Some(at) = tx.doc().find(*id) {
            let cmd = kb_editor::lines::set_transform(tx.doc(), at, *x)?;
            tx.apply(cmd)?;
        }
    }
    Ok(())
}

/// Turns the chain's gears after the first one, each through the mechanism (so what is fixed or
/// geared to it turns too), until their teeth meet the chain's pins. `insts`: the instance of
/// each of `chain`'s wheels. Returns the moved parts' new transforms, notes on gears that could
/// not turn, and how many turned.
fn mesh_gears(
    m: &ModelView,
    home: crate::helper_home::Home,
    chain: &Chain,
    insts: &[usize],
    slid: &HashMap<usize, DAffine3>,
) -> (Turns, Vec<String>, usize) {
    let mut notes = Vec::new();
    let scene = &m.model.loaded.scene;
    // Lines take transforms in their file's frame: model space taken back through the copy.
    let to_file = home.frame(m).inverse();
    // A gear slid onto the chain's plane is where it is going, not where it was.
    let base = |i: usize| slid.get(&i).copied().unwrap_or(scene.instances[i].xform);
    let slid_only = || {
        slid.iter().filter_map(|(&i, &x)| Some((m.model.editor.doc().line_id(scene.instances[i].origin)?, to_file * x))).collect::<Turns>()
    };
    let (Some(conn), Some(mech0)) = (&m.model.conn, &m.model.mech) else { return (slid_only(), notes, 0) };
    let poses: Vec<DAffine3> = insts.iter().map(|&i| base(i)).collect();
    let Ok(turns) = chain.turns(&poses) else { return (slid_only(), notes, 0) };
    // The mechanism at rest without chain couplings: a gear turns alone, with its own train.
    let mut mech = mech0.clone();
    mech.retain_couplings(|c| !matches!(conn.graph.meshes.get(c.mesh).map(|g| &g.kind), Some(MeshKind::Chain(_))));
    mech.drivers.clear();
    // The islands again without the drivers: `reset` solves with them.
    mech.rebuild_islands();
    mech.reset();
    let first = chain.wheels.iter().position(|w| w.teeth.is_some());
    let keep = first.and_then(|k| m.model.body_of_instance(insts[k]));
    let mut turned = 0;
    for (k, &turn) in turns.iter().enumerate() {
        if Some(k) == first || turn.abs() < 1e-4 {
            continue;
        }
        let name = crate::m_scene_name(m, conn.part_of[insts[k]].unwrap_or(0)).stem().to_string();
        let Some(body) = m.model.body_of_instance(insts[k]) else { continue };
        let axis = (poses[k].matrix3 * chain.wheels[k].axis).normalize_or_zero();
        match turn_body(&mech, body, axis, turn, keep) {
            Ok(next) => {
                mech = next;
                turned += 1;
            }
            Err(why) => notes.push(format!("{name} not turned to mesh: {why}")),
        }
    }
    let mut out = Vec::new();
    let mut nested = false;
    for (i, inst) in scene.instances.iter().enumerate() {
        let Some(b) = m.model.body_of_instance(i) else { continue };
        let pose = mech.poses[b as usize];
        if pose.abs_diff_eq(DAffine3::IDENTITY, 1e-9) && !slid.contains_key(&i) {
            continue;
        }
        // Parts of the chain's own file, in this copy: the rest are in other files.
        if inst.parent != home.within || inst.assembly.is_some() || (inst.origin.0, inst.origin.1) != home.file {
            nested = true;
            continue;
        }
        if let Some(id) = m.model.editor.doc().line_id(inst.origin) {
            out.push((id, to_file * pose * base(i)));
        }
    }
    if nested {
        notes.push("parts in other files (submodels) did not turn with their gears".into());
    }
    (out, notes, turned)
}

/// `mech` with `body` turned by `turn` radians about `axis`, driven so its train follows; an
/// error when it can't turn, turns otherwise, or turns `keep` (the gear the chain sits on).
pub(crate) fn turn_body(mech: &Mechanism, body: BodyId, axis: DVec3, turn: f64, keep: Option<BodyId>) -> Result<Mechanism, String> {
    let angle = |m: &Mechanism, b: BodyId| {
        let v = axis.any_orthonormal_vector();
        let w = m.poses[b as usize].matrix3 * v;
        axis.dot(v.cross(w)).atan2(v.dot(w))
    };
    let wrap = |a: f64| (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
    for sign in [1.0, -1.0] {
        let mut t = mech.clone();
        if !t.set_driver(body, sign) {
            return Err("it has no joint to turn on".into());
        }
        let (start, kept) = (angle(&t, body), keep.map(|k| angle(&t, k)));
        let steps = ((turn.abs() / 0.01).ceil() as usize).max(1);
        for _ in 0..steps {
            t.step(turn.abs() / steps as f64);
        }
        let got = wrap(angle(&t, body) - start);
        if got.abs() < 1e-6 {
            return Err("it is held (locked or blocked)".into());
        }
        if (got - turn).abs() < 2e-3 {
            if let (Some(k), Some(a)) = (keep, kept)
                && wrap(angle(&t, k) - a).abs() > 1e-4
            {
                return Err("it turns with the gear the chain is placed on".into());
            }
            t.remove_driver(body);
            return Ok(t);
        }
    }
    Err("it doesn't turn by the angle needed".into())
}

/// Outlines the chain or band being placed as one shape (every other outline goes).
pub fn outline(m: &ModelView, r: &mut Renderer) {
    let mut lines: std::collections::BTreeSet<kb_editor::At> =
        current(m).map(|(b, _)| b.part_lines(m.model.editor.doc()).into_iter().collect()).unwrap_or_default();
    lines.extend(crate::band_ui::part_lines(m));
    lines.extend(crate::curve_ui::part_lines(m));
    // With links picked, those are outlined (selected) and the rest of the chain is not, so they
    // stand out; with none, the whole chain is.
    let links: Vec<kb_editor::At> = current(m).map(|(b, _)| b.part_lines(m.model.editor.doc())).unwrap_or_default();
    let picked: BTreeSet<kb_editor::At> =
        m.chain.iter().flat_map(|s| s.picked.iter().filter_map(|&k| links.get(k as usize).copied())).collect();
    for (i, inst) in m.model.loaded.scene.instances.iter().enumerate() {
        let flags = r.instance_flags(i);
        // Every copy of the helper's lines (a helper in a submodel is in each copy of it).
        let top = inst.origin.0 == 0;
        let want = top && lines.contains(&inst.origin) && (picked.is_empty() || !links.contains(&inst.origin));
        let now = if want { flags | kb_render::INST_OUTLINE } else { flags & !kb_render::INST_OUTLINE };
        let now = if top && picked.contains(&inst.origin) {
            now | kb_render::INST_SELECTED
        } else if top && links.contains(&inst.origin) {
            now & !kb_render::INST_SELECTED
        } else {
            now
        };
        if now != flags {
            r.set_instance_flags(i, now);
        }
    }
}

/// The instances of the links picked in the chain being edited (none outside *Edit chain*): what
/// **Set cam driver** takes while the chain is open, where the links are picked, not selected.
pub fn picked_instances(m: &ModelView) -> Vec<usize> {
    let Some(s) = m.chain.as_ref().filter(|s| !s.picked.is_empty()) else { return Vec::new() };
    let links: Vec<kb_editor::At> = current(m).map(|(b, _)| b.part_lines(m.model.editor.doc())).unwrap_or_default();
    let picked: BTreeSet<kb_editor::At> = s.picked.iter().filter_map(|&k| links.get(k as usize).copied()).collect();
    let all = m.model.loaded.scene.instances.iter().enumerate();
    all.filter(|(_, inst)| inst.origin.0 == 0 && picked.contains(&inst.origin)).map(|(i, _)| i).collect()
}

/// Lets go of the picked links (their highlight too) while the session still knows them.
fn let_go(m: &mut ModelView, r: &mut Renderer) {
    if let Some(s) = &mut m.chain
        && !s.picked.is_empty()
    {
        s.picked.clear();
        outline(m, r);
    }
}

/// Enter: the chain stays, and the next edit is an undo entry of its own.
pub fn keep(m: &mut ModelView, r: &mut Renderer) {
    let_go(m, r);
    m.chain = None;
    m.model.editor.seal();
    outline(m, r);
}

/// Esc: the chain (and the ids it gave the wheels) go again; a chain opened with *Edit chain* is
/// put back as it was.
pub fn cancel(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) {
    let_go(m, r);
    if m.chain.take().is_some_and(|s| s.changed) {
        m.undo(r, lib, cache, store);
    }
    outline(m, r);
}

/// `U` / `I`: one link fewer or more (the slack hangs in a sag; fewer stretch the chain, up to
/// [`kb_editor::chain::MAX_STRETCH`]).
pub fn resize(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    by: i32,
) -> Result<(), String> {
    let (Some((b, mut c)), Some(s)) = (current(m), m.chain.clone()) else { return Ok(()) };
    let now = c.links.or(s.fit.map(|f| f.links)).unwrap_or(3);
    let links = (now as i32 + by).max(3) as u32;
    drop(b);
    c.links = Some(links);
    m.edit_merged(r, lib, cache, store, s.label(), s.key, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("the chain is gone".into()))?;
        helpers::replace(tx, &b, &c).map(|_| ())
    })?;
    if let Some(s) = &mut m.chain {
        s.changed = true;
    }
    refresh(m);
    outline(m, r);
    Ok(())
}

/// The banner's text.
pub fn banner(s: &Session) -> String {
    let what = match (&s.fit, &s.problem) {
        (_, Some(p)) => format!("Chain: {p}"),
        (Some(f), None) => {
            let pitch = if f.links > 0 { (f.length + f.slack) / f64::from(f.links) } else { 0.0 };
            let slack = if f.slack.abs() < 0.05 {
                "fits exactly".to_string()
            } else if f.slack > 0.0 {
                format!("slack {:.1} LDU, hanging {:.1} LDU on the lowest run", f.slack, f.sag)
            } else if f.stretch(pitch) * 100.0 > 0.05 {
                format!(
                    "stretched {:.2} % of the {:.2} % links take ({:.1} LDU short)",
                    f.stretch(pitch) * 100.0,
                    kb_editor::chain::MAX_STRETCH * 100.0,
                    -f.slack
                )
            } else {
                format!("fits within the links' play ({:.1} LDU tight)", -f.slack)
            };
            let turned = match s.turned {
                0 => String::new(),
                1 => " · 1 gear turned to mesh".to_string(),
                n => format!(" · {n} gears turned to mesh"),
            };
            let swapped = match s.swapped {
                0 => String::new(),
                1 => " · 1 link swapped".to_string(),
                n => format!(" · {n} links swapped"),
            };
            format!("Chain: {} × {}, {slack}{swapped}{turned}", f.links, s.links)
        }
        (None, None) => "Chain".to_string(),
    };
    s.notes.iter().fold(what, |w, n| format!("{w} · {n}"))
}

/// Short names for the link parts: their titles without the words all of them start with, and
/// the part number ("Link with Bar 3249").
fn short_names(choices: &[(String, String)]) -> Vec<String> {
    let words: Vec<Vec<&str>> = choices.iter().map(|(p, t)| t.trim_end_matches(&format!(" ({p})")).split_whitespace().collect()).collect();
    let shortest = words.iter().map(Vec::len).min().unwrap_or(0);
    let common = (0..shortest).take_while(|&k| words.iter().all(|w| w[k].eq_ignore_ascii_case(words[0][k]))).count();
    // At least one word of its own stays.
    let common = if words.len() < 2 { 0 } else { common.min(shortest.saturating_sub(1)) };
    choices.iter().zip(&words).map(|((p, _), w)| format!("{} {p}", w[common..].join(" ")).trim().to_string()).collect()
}

/// The chain's banner at the bottom of the view: the link part, picking links and giving them
/// a part, and the fit.
pub fn banner_ui(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, act: &mut UiActions) {
    let Some(s) = &m.chain else { return };
    let chain = current(m).map(|(_, c)| c);
    let n = link_count(m);
    let short = short_names(&s.choices);
    let at = egui::pos2(rect.center().x, rect.bottom() - 8.0 - crate::keys_bar::HEIGHT);
    egui::Area::new(ui.scope_id().with("chain_banner"))
        .order(egui::Order::Foreground)
        .pivot(egui::Align2::CENTER_BOTTOM)
        .fixed_pos(at)
        .constrain_to(rect)
        .show(ui.ctx(), |ui| {
            let fill = ui.visuals().extreme_bg_color.gamma_multiply(0.9);
            egui::Frame::new().fill(fill).corner_radius(4.0).inner_margin(egui::vec2(8.0, 4.0)).show(ui, |ui| {
                ui.set_max_width((rect.width() - 40.0).min(820.0));
                ui.horizontal_wrapped(|ui| {
                    if s.choices.len() > 1 {
                        ui.label("Links");
                        let now = s.choices.iter().position(|(p, _)| p.eq_ignore_ascii_case(&s.links));
                        egui::ComboBox::from_id_salt("chain_part")
                            .width(200.0)
                            .selected_text(now.map_or(s.links.as_str(), |k| short[k].as_str()))
                            .show_ui(ui, |ui| {
                                for (p, t) in &s.choices {
                                    if ui.selectable_label(p.eq_ignore_ascii_case(&s.links), t).clicked() {
                                        act.chain_part = Some(p.clone());
                                    }
                                }
                            })
                            .response
                            .on_hover_text("The chain's link part (Tab: the next one). Links given a part of their own stay as they are.");
                        ui.separator();
                    }
                    // Pick links as clicked, or 1 in every n round the chain.
                    let (mut every, mut from) = (s.every, s.from + 1);
                    ui.label("Pick 1 in every");
                    let a = ui.add(egui::DragValue::new(&mut every).range(1..=n.max(1)));
                    ui.label("from link");
                    let b = ui.add(egui::DragValue::new(&mut from).range(1..=n.max(1)));
                    if a.changed() || b.changed() {
                        act.chain_pattern = Some((every.max(1), from.saturating_sub(1)));
                    }
                    if ui
                        .button("Pick")
                        .on_hover_text("Picks these links round the chain, in place of the ones picked (2: every other link)")
                        .clicked()
                    {
                        act.chain_pattern = Some((every.max(1), from.saturating_sub(1)));
                        act.chain_pick_every = true;
                    }
                    if !s.picked.is_empty() && ui.button("Clear").on_hover_text("No link picked (Esc)").clicked() {
                        act.chain_pick_clear = true;
                    }
                });
                if let (false, Some(c)) = (s.picked.is_empty(), &chain) {
                    // What the picked links are now: one part for all, or several.
                    let parts: BTreeSet<String> = s.picked.iter().map(|&k| c.link_part(k).0.to_lowercase()).collect();
                    ui.horizontal_wrapped(|ui| {
                        ui.strong(match s.picked.len() {
                            1 => format!("Link {} picked:", s.picked.first().map_or(0, |k| k + 1)),
                            k => format!("{k} links picked:"),
                        });
                        for ((p, t), name) in s.choices.iter().zip(&short) {
                            let own = p.eq_ignore_ascii_case(&c.part);
                            let on = parts.len() == 1 && parts.contains(&p.to_lowercase());
                            let hover = if own { format!("{t}: the chain's own link (plain again)") } else { t.clone() };
                            if ui
                                .selectable_label(on, if own { format!("{name} (plain)") } else { name.clone() })
                                .on_hover_text(hover)
                                .clicked()
                                && !on
                            {
                                act.chain_apply = Some((!own).then(|| p.clone()));
                            }
                        }
                    });
                }
                // Fittings: copy what is on one link to the picked links.
                let fit = source_lines(m).len();
                if fit > 0 || s.source.lines.is_some() || !s.picked.is_empty() {
                    ui.horizontal_wrapped(|ui| {
                        let mut from = s.source.link + 1;
                        ui.label("Copy the parts on link");
                        if ui.add(egui::DragValue::new(&mut from).range(1..=n.max(1))).changed() {
                            act.chain_source = Some(from.saturating_sub(1));
                        }
                        let what = match (fit, s.source.lines.is_some()) {
                            (0, _) => "(none)".to_string(),
                            (k, true) => format!("({k} selected part{})", if k == 1 { "" } else { "s" }),
                            (k, false) => format!("({k} part{})", if k == 1 { "" } else { "s" }),
                        };
                        ui.weak(what);
                        let can = fit > 0 && !s.picked.is_empty();
                        if ui
                            .add_enabled(can, egui::Button::new("Copy to picked links"))
                            .on_hover_text("Puts a copy on each picked link, placed as on its own; links that wouldn't hold it, or have it already, are skipped")
                            .on_disabled_hover_text("Pick links, and a link that carries parts")
                            .clicked()
                        {
                            act.chain_copy = true;
                        }
                    });
                }
                ui.add(egui::Label::new(egui::RichText::new(banner(s)).strong()).wrap());
            });
        });
}

#[cfg(test)]
mod tests {
    use super::short_names;

    #[test]
    fn short_names_drop_the_words_every_title_starts_with() {
        let c = |p: &str, t: &str| (p.to_string(), format!("{t} ({p})"));
        let names = short_names(&[
            c("3711", "Technic Chain Link"),
            c("3873", "Technic Chain Tread 2.5 Wide"),
            c("3249", "Technic Chain Link with Bar"),
        ]);
        assert_eq!(names, ["Link 3711", "Tread 2.5 Wide 3873", "Link with Bar 3249"]);
        // Titles all alike but for the number: one word stays.
        assert_eq!(short_names(&[c("1", "Tread Link"), c("2", "Tread Link")]), ["Link 1", "Link 2"]);
        assert_eq!(short_names(&[c("1", "Tread Link")]), ["Tread Link 1"]);
    }
}

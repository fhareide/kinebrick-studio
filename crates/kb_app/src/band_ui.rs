//! *Add band* (plan `build-helpers.md` B4): two or more selected pulleys get a round rubber belt
//! stretched round their grooves, written as a `BAND` helper.
//!
//! The smallest belt that reaches without overstretching is chosen. The band goes in at once, as
//! one undo entry (a plain model becomes MPD content for the belt's shape), and a session stays
//! open: the banner's dropdown (or `U` and `I`) changes the belt within the same undo entry, Enter
//! keeps it, Esc takes it off. Each belt comes in the colour LEGO makes its size in (`flex.ron`).
//! The banner shows how far the belt is stretched. In Simulate the pulleys turn together
//! at the groove ratio ([`crate::overrides::band_couplings`]).

use crate::UiActions;
use crate::view::ModelView;
use glam::{DAffine3, DVec3};
use kb_editor::band::{Band, BandPulley};
use kb_editor::chain::{Side, default_sides};
use kb_editor::helpers;
use kb_ldraw::Library;
use kb_partdata::FeatureR;
use kb_partdata::flex::{BandPart, FlexFamily, FlexKind};
use kb_render::Renderer;
use std::sync::Arc;

/// The band being placed.
#[derive(Debug, Clone)]
pub struct Session {
    /// Its helper id (`b1`).
    pub id: String,
    key: u64,
    /// Index of its belt in the family.
    pub size: usize,
    pub stretch: Option<f64>,
    pub problem: Option<String>,
    /// The band went in with this session (Esc takes it off), else it was there (Esc undoes
    /// only what the session changed).
    fresh: bool,
    changed: bool,
}

/// A selected pulley: its instance, line, groove circle in its own frame.
#[derive(Debug, Clone)]
struct Pulley {
    inst: usize,
    at: kb_editor::At,
    r: f64,
    centre: DVec3,
    axis: DVec3,
    xform: DAffine3,
}

fn family(m: &ModelView) -> Option<FlexFamily> {
    m.model.flex.as_deref()?.families.iter().find(|f| f.kind == FlexKind::Band && !f.bands.is_empty()).cloned()
}

/// The selected parts a band can go round: pulley grooves, and pins and axles. In the main model
/// or a submodel ([`crate::helper_home`] says whether they share a file).
fn selected_pulleys(m: &ModelView) -> Vec<Pulley> {
    let Some(c) = &m.model.conn else { return Vec::new() };
    let scene = &m.model.loaded.scene;
    m.selection
        .iter()
        .filter_map(|&i| {
            let inst = &scene.instances[i];
            if inst.assembly.is_some() {
                return None;
            }
            let p = c.part_of.get(i).copied().flatten()?;
            let data = &c.parts[p as usize].data;
            let groove = data.features.iter().find_map(|f| match f {
                FeatureR::Pulley { groove_radius, center, axis, .. } => {
                    Some(Pulley { inst: i, at: inst.origin, r: *groove_radius, centre: *center, axis: *axis, xform: inst.xform })
                }
                _ => None,
            });
            // A pin or an axle (every connection of it male): the band goes round its far end (a
            // band spring hooked on it, plan `mechanism-coverage.md` phase 5).
            let pin = !data.conns.is_empty()
                && data.conns.iter().all(|cn| !matches!(&cn.kind, kb_partdata::ConnKind::Cyl { gender: kb_partdata::Gender::Female, .. }));
            groove.or_else(|| {
                if !pin {
                    return None;
                }
                let (conn, last) = data.conns.iter().rev().find_map(|cn| match &cn.kind {
                    kb_partdata::ConnKind::Cyl { gender: kb_partdata::Gender::Male, sections, .. } => Some((cn, sections.last()?)),
                    _ => None,
                })?;
                let centre = conn.origin + conn.axis * (conn.length() - last.length * 0.5);
                Some(Pulley { inst: i, at: inst.origin, r: last.radius, centre, axis: conn.axis, xform: inst.xform })
            })
        })
        .collect()
}

/// True when two or more pulleys are selected (the action shows).
pub fn can_add(m: &ModelView) -> bool {
    // Pulleys (or the pins and axles a band hooks round) and nothing else.
    let n = selected_pulleys(m).len();
    m.build && m.band.is_none() && m.chain.is_none() && family(m).is_some() && n >= 2 && n == m.selection.len()
}

fn band_with(b: &BandPart, stretch: f64, file: &str, pulleys: Vec<BandPulley>) -> Band {
    Band {
        part: b.part.as_str().into(),
        colour: b.colour.unwrap_or(0),
        length: b.length(),
        thickness: b.thickness,
        stretch,
        file: file.into(),
        pulleys,
        mode: None,
    }
}

/// The belt for a path: the smallest that reaches without overstretching; if even the smallest is
/// slack, that one; if even the largest is overstretched, that one.
fn pick(fam: &FlexFamily, pulleys: &[BandPulley], poses: &[DAffine3]) -> usize {
    let max = fam.max_stretch.unwrap_or(1.5);
    let stretch = |k: usize| band_with(&fam.bands[k], max, "x", pulleys.to_vec()).layout(poses).map(|l| l.stretch).ok();
    let n = fam.bands.len();
    (0..n).find(|&k| stretch(k).is_some_and(|s| (1.0..=max).contains(&s))).unwrap_or_else(|| {
        // None fits: slack even on the smallest, or overstretched even on the largest.
        if stretch(0).is_some_and(|s| s < 1.0) { 0 } else { n - 1 }
    })
}

fn next_key() -> u64 {
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1 << 41);
    NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed)
}

/// Stretches a belt round the selected pulleys and opens a session on it.
pub fn add(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<(), String> {
    let fam = family(m).ok_or("no belts in the part data")?;
    let pulleys = selected_pulleys(m);
    if pulleys.len() < 2 {
        return Err("select two or more pulleys".into());
    }
    // The band goes in the file its pulleys are placed in: the main model or one submodel.
    let insts: Vec<usize> = pulleys.iter().map(|p| p.inst).collect();
    let home = crate::helper_home::of(m, &insts, "the pulleys")?;
    let normal = (pulleys[0].xform.matrix3 * pulleys[0].axis).normalize_or_zero();
    let centres: Vec<DVec3> = pulleys.iter().map(|p| p.xform.transform_point3(p.centre)).collect();
    let radii: Vec<f64> = pulleys.iter().map(|p| p.r + fam.bands[0].thickness).collect();
    let sides = default_sides(&centres, &radii, normal);
    let mut used: Vec<(Pulley, Side)> = pulleys.into_iter().zip(sides).filter_map(|(p, s)| Some((p, s?))).collect();
    if used.len() < 2 {
        return Err("the band needs two pulleys on its outline".into());
    }
    // ID lines go in from the bottom up, so the pulleys above keep their lines.
    used.sort_by_key(|(p, _)| std::cmp::Reverse(p.at));
    let plan: Vec<BandPulley> =
        used.iter().rev().map(|(p, side)| BandPulley { id: "q".into(), r: p.r, at: p.centre, axis: p.axis, side: *side }).collect();
    let poses: Vec<DAffine3> = used.iter().rev().map(|(p, _)| p.xform).collect();
    let size = pick(&fam, &plan, &poses);
    let key = next_key();
    let max = fam.max_stretch.unwrap_or(1.5);
    let name = m.model.loaded.path.file_name().map_or_else(|| "model.ldr".to_string(), |f| f.to_string_lossy().into_owned());
    let mut id = String::new();
    m.edit_merged(r, lib, cache, store, "Add band", key, |tx| {
        let mut ps = Vec::new();
        for (p, side) in &used {
            let (pid, _) = helpers::ensure_id(tx, p.at)?;
            ps.push(BandPulley { id: pid, r: p.r, at: p.centre, axis: p.axis, side: *side });
        }
        ps.reverse();
        // The belt's shape is an embedded member: a plain model becomes MPD content (same name).
        // After the ids: its `0 FILE` line moves every line down one. (A submodel's model is one
        // already.)
        tx.make_mpd(0, &name)?;
        id = helpers::free_id(tx.doc(), 0, "b").to_string();
        let band = band_with(&fam.bands[size], max, &format!("kb-{id}.dat"), ps);
        let end = tx.doc().end_of(home.file.0, home.file.1).unwrap_or(0);
        helpers::insert(tx, home.file, end, &id, &band).map(|_| ())
    })?;
    m.band = Some(Session { id, key, size, stretch: None, problem: None, fresh: true, changed: false });
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// The session's band as it is in the file, and its block.
fn current(m: &ModelView) -> Option<(helpers::Block, Band)> {
    let s = m.band.as_ref()?;
    let b = helpers::find_block(m.model.editor.doc(), 0, &s.id)?;
    let band = Band::parse(&b.intent(m.model.editor.doc()))?;
    Some((b, band))
}

/// The session band's generated parts (for the outline).
pub fn part_lines(m: &ModelView) -> Vec<kb_editor::At> {
    current(m).map(|(b, _)| b.part_lines(m.model.editor.doc())).unwrap_or_default()
}

fn refresh(m: &mut ModelView) {
    let Some((b, band)) = current(m) else { return };
    let doc = m.model.editor.doc();
    let poses: Option<Vec<DAffine3>> = band
        .pulleys
        .iter()
        .map(|p| helpers::find_id(doc, b.file.0, b.file.1, &p.id).and_then(|at| kb_editor::lines::transform(doc, at).ok()))
        .collect();
    let layout = poses.ok_or_else(|| "a pulley is gone".to_string()).and_then(|p| band.layout(&p));
    if let Some(s) = &mut m.band {
        (s.stretch, s.problem) = match layout {
            Ok(l) => (Some(l.stretch), None),
            Err(e) => (None, Some(e)),
        };
    }
}

/// `U` / `I`: the next smaller (`-1`) or larger (`+1`) belt, in the same undo entry.
pub fn resize(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    by: i32,
) -> Result<(), String> {
    let (Some(fam), Some(s)) = (family(m), m.band.as_ref()) else { return Ok(()) };
    let size = (s.size as i32 + by).clamp(0, fam.bands.len() as i32 - 1) as usize;
    set_size(m, r, lib, cache, store, size)
}

/// The belts to choose from: part name and a label (`85545 · 26 mm, blue`).
pub fn choices(m: &ModelView) -> Vec<(String, String)> {
    let Some(fam) = family(m) else { return Vec::new() };
    fam.bands
        .iter()
        .map(|b| {
            // The size LEGO names it by: the centreline's diameter, 0.4 mm an LDU (85543: 15 mm).
            let mm = b.radius * 2.0 * 0.4;
            let colour = b.colour.and_then(colour_name).map_or_else(String::new, |c| format!(", {c}"));
            (b.part.clone(), format!("{} · {mm:.0} mm{colour}", b.part))
        })
        .collect()
}

fn colour_name(c: u32) -> Option<&'static str> {
    Some(match c {
        0 => "black",
        1 => "blue",
        4 => "red",
        14 => "yellow",
        15 => "white",
        _ => return None,
    })
}

/// The belt at `size` in the family, in the same undo entry. The band takes the new belt's colour,
/// unless it was given one of its own (not the old belt's, nor black, the old default).
pub fn set_size(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
    size: usize,
) -> Result<(), String> {
    let (Some((b, band)), Some(fam), Some(s)) = (current(m), family(m), m.band.clone()) else { return Ok(()) };
    if size == s.size || size >= fam.bands.len() {
        return Ok(());
    }
    // Painting the band recolours its part line, not the intent: the line has the colour it shows.
    let doc = m.model.editor.doc();
    let shown = b
        .part_lines(doc)
        .first()
        .and_then(|&at| match &doc.entry(at)?.line {
            kb_ldraw::Line::Ref { color, .. } => Some(color.0),
            _ => None,
        })
        .unwrap_or(band.colour);
    let old = fam.bands.get(s.size).and_then(|b| b.colour);
    let mut next = Band { mode: band.mode, ..band_with(&fam.bands[size], band.stretch, &band.file, band.pulleys.clone()) };
    if shown != 0 && Some(shown) != old {
        next.colour = shown;
    }
    m.edit_merged(r, lib, cache, store, if s.fresh { "Add band" } else { "Edit band" }, s.key, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("the band is gone".into()))?;
        helpers::replace(tx, &b, &next).map(|_| ())
    })?;
    if let Some(s) = &mut m.band {
        s.size = size;
        s.changed = true;
    }
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// `M`: the band works as a belt, then as a spring, then as its anchors decide (plan
/// `mechanism-coverage.md` phase 5), in the same undo entry.
pub fn next_mode(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) -> Result<(), String> {
    use kb_editor::band::BandMode;
    let (Some((_, band)), Some(s)) = (current(m), m.band.clone()) else { return Ok(()) };
    let mode = match band.mode {
        None => Some(BandMode::Belt),
        Some(BandMode::Belt) => Some(BandMode::Spring),
        Some(BandMode::Spring) => None,
    };
    let next = Band { mode, ..band };
    m.edit_merged(r, lib, cache, store, if s.fresh { "Add band" } else { "Edit band" }, s.key, |tx| {
        let b = helpers::find_block(tx.doc(), 0, &s.id).ok_or_else(|| kb_editor::EditError::Helper("the band is gone".into()))?;
        helpers::replace(tx, &b, &next).map(|_| ())
    })?;
    if let Some(s) = &mut m.band {
        s.changed = true;
    }
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// The selected band (its belt, no other helper), when *Edit band* can open it: its helper id.
pub fn editable(m: &ModelView) -> Option<String> {
    if !m.build || m.chain.is_some() || m.band.is_some() || m.curve.is_some() {
        return None;
    }
    let blocks = m.selected_helpers();
    let [b] = blocks.as_slice() else { return None };
    if b.file.0 != 0 || !b.word.eq_ignore_ascii_case(kb_editor::band::WORD) {
        return None;
    }
    Band::parse(&b.intent(m.model.editor.doc()))?;
    b.id.as_deref().filter(|id| !id.is_empty()).map(str::to_string)
}

/// *Edit band*: opens the band session on the selected band (`U` / `I` size, `M` belt or
/// spring, Enter keeps, Esc undoes only what the session changed).
pub fn edit(m: &mut ModelView, r: &mut Renderer) -> Result<(), String> {
    let id = editable(m).ok_or("select a band to edit it")?;
    open(m, r, id)
}

/// A double-click on instance `inst`: when it is a band's belt in the file shown now (the main
/// model, or the entered submodel), opens *Edit band* on it. False when it is no band.
pub fn enter_at(m: &mut ModelView, r: &mut Renderer, inst: usize) -> bool {
    if !m.build || m.chain.is_some() || m.band.is_some() || m.curve.is_some() || !crate::helper_home::at_this_level(m, inst) {
        return false;
    }
    let Some(i) = m.model.loaded.scene.instances.get(inst) else { return false };
    let doc = m.model.editor.doc();
    let Some(b) = helpers::block_at(doc, i.origin) else { return false };
    let band = b.word.eq_ignore_ascii_case(kb_editor::band::WORD) && Band::parse(&b.intent(doc)).is_some();
    let Some(id) = b.id.clone().filter(|_| band) else { return false };
    open(m, r, id.to_string()).is_ok()
}

fn open(m: &mut ModelView, r: &mut Renderer, id: String) -> Result<(), String> {
    let fam = family(m).ok_or("no belts in the part data")?;
    let b = helpers::find_block(m.model.editor.doc(), 0, &id).ok_or("the band is gone")?;
    let band = Band::parse(&b.intent(m.model.editor.doc())).ok_or("the band's lines can't be read")?;
    let size = fam.bands.iter().position(|x| x.part == band.part.as_str()).unwrap_or(0);
    m.band = Some(Session { id, key: next_key(), size, stretch: None, problem: None, fresh: false, changed: false });
    refresh(m);
    crate::chain_ui::outline(m, r);
    Ok(())
}

/// Enter: the band stays.
pub fn keep(m: &mut ModelView, r: &mut Renderer) {
    m.band = None;
    m.model.editor.seal();
    crate::chain_ui::outline(m, r);
}

/// Esc: a new band (and what it added: ids, the MPD start) goes again; an edited one is put back
/// as it was.
pub fn cancel(
    m: &mut ModelView,
    r: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<kb_mesh::MeshCache>,
    store: &Arc<kb_partdata::PartDataStore>,
) {
    let undo = m.band.take().is_some_and(|s| s.fresh || s.changed);
    if undo {
        m.undo(r, lib, cache, store);
    }
    crate::chain_ui::outline(m, r);
}

/// How far the belt is stretched, and what to try when it doesn't fit.
pub(crate) fn fit_text(m: &ModelView, s: &Session) -> String {
    let max = family(m).and_then(|f| f.max_stretch).unwrap_or(1.5);
    match (s.stretch, &s.problem) {
        (_, Some(p)) => p.clone(),
        (Some(k), None) if k > max => {
            format!("overstretched, {:.0}% (most {:.0}%): try a larger belt", (k - 1.0) * 100.0, (max - 1.0) * 100.0)
        }
        (Some(k), None) if k < 1.0 => format!("slack, {:.0}% too long: try a smaller belt", (1.0 - k) * 100.0),
        (Some(k), None) => format!("stretched {:.0}%", (k - 1.0) * 100.0),
        (None, None) => String::new(),
    }
}

/// The banner at the bottom of the view: the belt (a dropdown), how far it stretches, the keys.
pub fn banner_ui(ui: &egui::Ui, rect: egui::Rect, m: &ModelView, act: &mut UiActions) {
    let Some(s) = &m.band else { return };
    let choices = choices(m);
    let mode = match current(m).and_then(|(_, b)| b.mode) {
        Some(kb_editor::band::BandMode::Belt) => "belt",
        Some(kb_editor::band::BandMode::Spring) => "spring",
        None => "belt or spring by its pulleys",
    };
    let at = egui::pos2(rect.center().x, rect.bottom() - 8.0 - crate::keys_bar::HEIGHT);
    egui::Area::new(ui.scope_id().with("band_banner"))
        .order(egui::Order::Foreground)
        .pivot(egui::Align2::CENTER_BOTTOM)
        .fixed_pos(at)
        .constrain_to(rect)
        .show(ui.ctx(), |ui| {
            let fill = ui.visuals().extreme_bg_color.gamma_multiply(0.9);
            egui::Frame::new().fill(fill).corner_radius(4.0).inner_margin(egui::vec2(8.0, 4.0)).show(ui, |ui| {
                ui.set_max_width((rect.width() - 40.0).min(820.0));
                ui.horizontal_wrapped(|ui| {
                    ui.label("Band");
                    egui::ComboBox::from_id_salt("band_part")
                        .width(170.0)
                        .selected_text(choices.get(s.size).map_or("", |(_, t)| t.as_str()))
                        .show_ui(ui, |ui| {
                            for (k, (_, t)) in choices.iter().enumerate() {
                                if ui.selectable_label(k == s.size, t).clicked() && k != s.size {
                                    act.band_pick = Some(k);
                                }
                            }
                        })
                        .response
                        .on_hover_text("The belt (U / I: smaller / larger). It takes the colour LEGO makes that size in.");
                    let fit = fit_text(m, s);
                    if !fit.is_empty() {
                        ui.label(fit);
                    }
                    ui.separator();
                    ui.label(format!("M: {mode} · Enter or click: keep · Esc: take it off"));
                });
            });
        });
}

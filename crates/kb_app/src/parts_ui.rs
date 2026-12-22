//! The Parts pane: the model file as a tree, as its LDraw lines have it — build steps, the part
//! lines in each (by description), and submodels that open to their own lines. A row selects what
//! its line places (Shift: a range, Ctrl: toggle); parts selected elsewhere are highlighted and
//! scrolled to. Parts in a problem are marked. Each row's eye hides what it places, or shows it.
//! The Bodies view ([`crate::parts_bodies`]) lists the same parts by the body they move with.
//!
//! The open rows are flattened into a list each frame and only those on screen are drawn
//! (`show_rows`), so a model of tens of thousands of parts costs what fits in the pane. Which rows
//! are open is kept here, not in egui's collapsing state. Look: `docs/style-guide.md` (trees).

use crate::common_colours::CommonColours;
use crate::help::HelpExt;
use crate::kit::{self, Btn, Lead, TreeRow, icon};
use crate::model_lines;
use crate::view::{ModelView, SelectMode};
use kb_editor::{At, helpers};
use kb_ldraw::{ColorCode, Library, Line};
use std::collections::{BTreeMap, BTreeSet, HashMap};

pub use crate::kit::Eye;

#[derive(Debug, Default)]
pub struct Actions {
    pub select: Option<(Vec<At>, SelectMode)>,
    /// Append a `0 STEP` to this file: parts added next go in a new step.
    pub add_step: Option<(u32, u32)>,
    /// An eye was clicked: hide what these lines place (`true`) or show it.
    pub hide: Option<(Vec<At>, bool)>,
    /// The Bodies view: select these scene instances.
    pub select_insts: Option<(std::collections::BTreeSet<usize>, SelectMode)>,
    /// A row was picked: clicks take bodies from now (a body's row) or parts (a part's).
    pub pick_bodies: Option<bool>,
    /// The Bodies view: hide these scene instances (`true`) or show them.
    pub hide_insts: Option<(Vec<usize>, bool)>,
    /// A row's *Show only this*: hide every part but what these lines place.
    pub isolate: Option<Vec<At>>,
    /// The Bodies view's *Show only this*: hide every part but these scene instances.
    pub isolate_insts: Option<Vec<usize>>,
    /// A row's *Show everything*.
    pub show_all: bool,
    /// The view was switched (saved with the workspace's layout).
    pub view: Option<View>,
    /// A part row's *Show in palette*: open the palette at this part's category.
    pub reveal: Option<kb_ldraw::PartName>,
}

/// A part's category in the palette ("Beams › Straight"), named by a part row's *Show in
/// palette*. `None` where there is no palette (Simulate): the rows leave the item out.
pub type Category<'a> = Option<&'a dyn Fn(&kb_ldraw::PartName) -> Option<String>>;

/// How the pane lists the parts.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum View {
    /// As the file has them: steps, lines and submodels.
    #[default]
    File,
    /// By body: the parts that move as one, in the order the joints reach them.
    Bodies,
    /// As the file has them, without the steps: one list of lines and submodels.
    Flat,
}

/// A row a click selects from, and where a Shift+click range starts: a part line (or a helper's
/// or a submodel's) or a step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Pick {
    Line(At),
    Step(u32, u32, usize),
}

/// Build's warnings: the parts in a colour that part doesn't come in, with why, worked out again
/// when the model or the colour data changes.
#[derive(Debug, Default)]
pub(crate) struct OddColours {
    key: (u64, usize, usize, usize),
    /// By scene instance.
    pub by_inst: BTreeMap<usize, String>,
    /// By line: a part's own line, and the submodel lines above it.
    pub by_line: BTreeMap<At, String>,
}

impl OddColours {
    fn key(m: &ModelView, cc: &CommonColours) -> (u64, usize, usize, usize) {
        let scene = &m.model.loaded.scene;
        (m.model.revision, scene.instances.len(), scene.instances.as_ptr() as usize, cc as *const CommonColours as usize)
    }

    fn find(m: &ModelView, lib: &Library, cc: &CommonColours) -> OddColours {
        let scene = &m.model.loaded.scene;
        let mut out = OddColours { key: Self::key(m, cc), ..Default::default() };
        let mut seen: HashMap<(kb_ldraw::PartName, ColorCode), Option<String>> = HashMap::new();
        for (i, inst) in scene.instances.iter().enumerate() {
            let name = match (&inst.assembly, &inst.mesh) {
                (Some(a), _) => a.clone(),
                (None, kb_mesh::MeshKey::Library(n)) => n.clone(),
                _ => continue,
            };
            let why = seen
                .entry((name.clone(), inst.color))
                .or_insert_with(|| cc.not_made_in(&name, inst.color).then(|| odd_colour_why(lib, cc, &name, inst.color)))
                .clone();
            let Some(why) = why else { continue };
            out.by_inst.insert(i, why.clone());
            out.by_line.insert(inst.origin, why);
            let mut p = inst.parent;
            while let Some(pi) = p {
                let pl = &scene.placements[pi as usize];
                out.by_line.entry(pl.origin).or_insert_with(|| "A part in it is in a colour that part doesn't come in.".into());
                p = pl.parent;
            }
        }
        out
    }
}

/// "Not made in Red: …" and the colours `name` does come in.
fn odd_colour_why(lib: &Library, cc: &CommonColours, name: &kb_ldraw::PartName, colour: ColorCode) -> String {
    let t = lib.colours();
    let cname = |c: ColorCode| t.get(c).map_or_else(|| c.0.to_string(), |d| d.name.replace('_', " "));
    let made = cc.colours(name).unwrap_or_default();
    let mut list: Vec<String> = made.iter().take(6).map(|&c| cname(c)).collect();
    if made.len() > 6 {
        list.push(format!("{} more", made.len() - 6));
    }
    format!(
        "Not made in {}: no set on Rebrickable has this part in that colour. It comes in {}.",
        cname(colour),
        match list.split_last() {
            Some((last, rest)) if !rest.is_empty() => format!("{} and {last}", rest.join(", ")),
            _ => list.join(""),
        }
    )
}

/// Rows marked with a warning: parts the library lacks; in Simulate, parts in a problem; in
/// Build, parts that cut into another (the overlap check) and parts in a colour that part
/// doesn't come in.
struct Flags<'a> {
    problems: BTreeMap<At, Vec<usize>>,
    colours: Option<&'a BTreeMap<At, String>>,
    missing: &'a crate::missing_parts::Info,
    overlaps: BTreeMap<At, String>,
}

impl Flags<'_> {
    /// Whether `lines` carry a warning, and the row's tooltip `tip` with the reason added.
    fn mark(&self, m: &ModelView, lines: &[At], tip: Option<String>) -> (bool, Option<String>) {
        let gone = self.missing.tip(lines);
        let tip = match &gone {
            Some(why) => Some(tip.map_or_else(
                || why.clone(),
                |t| {
                    format!(
                        "{t}

{why}"
                    )
                },
            )),
            None => tip,
        };
        let mut gone = gone.is_some();
        let cuts: Vec<&String> = lines.iter().filter_map(|a| self.overlaps.get(a)).collect();
        let why = match cuts.as_slice() {
            [] => None,
            [one] => Some(one.to_string()),
            many => Some(format!("{} parts cut into another part.", many.len())),
        };
        let tip = match why {
            Some(why) => Some(tip.map_or_else(|| why.clone(), |t| format!("{t}\n\n{why}"))),
            None => tip,
        };
        gone |= !cuts.is_empty();
        let probs: BTreeSet<usize> = lines.iter().filter_map(|a| self.problems.get(a)).flatten().copied().collect();
        if !probs.is_empty() {
            return (true, with_problems(m, &probs, tip));
        }
        let odd: Vec<&String> = self.colours.map(|c| lines.iter().filter_map(|a| c.get(a)).collect()).unwrap_or_default();
        let why = match odd.as_slice() {
            [] => return (gone, tip),
            [one] => one.to_string(),
            many => format!("{} parts in a colour that part doesn't come in.", many.len()),
        };
        (true, Some(tip.map_or_else(|| why.clone(), |t| format!("{t}\n\n{why}"))))
    }
}

/// Build's overlap check: the line of each part that cuts into another (the one shown as glass),
/// and the lines of the submodels it is in, with what it cuts into.
fn overlap_tips(m: &ModelView, lib: &Library) -> BTreeMap<At, String> {
    let mut out = BTreeMap::new();
    let (Some(found), Some(c)) = (m.model.overlaps.as_ref().filter(|_| m.build && m.overlap), &m.model.conn) else { return out };
    let scene = &m.model.loaded.scene;
    let name = |p: u32| {
        let inst = c.inst_of.get(p as usize).and_then(|&i| scene.instances.get(i as usize));
        match inst.map(|i| &i.mesh) {
            Some(kb_mesh::MeshKey::Library(n)) => {
                let d = lib.entry(n).map(|e| e.description.split_whitespace().collect::<Vec<_>>().join(" ")).unwrap_or_default();
                format!("{} ({})", n.stem(), d)
            }
            _ => "another part".to_string(),
        }
    };
    for o in found.iter() {
        let Some(inst) = c.inst_of.get(o.a as usize).and_then(|&i| scene.instances.get(i as usize)) else { continue };
        let why = if o.collar {
            format!(
                "Its collar is inside a hole of {}: pushed in only part way, or too far, so the real parts would not go together like this. Drag it out and snap it in again. It shows as glass while the overlap check is on (Settings › Building).",
                name(o.b)
            )
        } else if o.unseated {
            format!(
                "Goes into a hole of {} the wrong way (sideways, say), so it is not joined to it. Drag it out and snap it in again. It shows as glass while the overlap check is on (Settings › Building).",
                name(o.b)
            )
        } else {
            format!(
                "Cuts into {} about {:.0} LDU deep. It shows as glass while the overlap check is on (Settings › Building).",
                name(o.b),
                o.depth
            )
        };
        out.entry(inst.origin).or_insert(why);
        let mut p = inst.parent;
        while let Some(pi) = p {
            let pl = &scene.placements[pi as usize];
            out.entry(pl.origin).or_insert_with(|| "A part in it cuts into another part.".into());
            p = pl.parent;
        }
    }
    out
}

/// A row that opens: a step, a helper or a submodel line.
#[derive(Debug, Clone, PartialEq, Eq, Hash)]
enum Key {
    Step(u32, u32, usize),
    /// A helper by its file and its first line.
    Helper((u32, u32), u32),
    Sub(At),
}

impl Key {
    /// Steps start open; helpers and submodels closed.
    fn default_open(&self) -> bool {
        matches!(self, Key::Step(..))
    }
}

/// The pane's state between frames.
#[derive(Debug, Default)]
pub struct PartsUi {
    pub filter: String,
    /// The view shown (set each frame from the workspace's layout).
    pub view: View,
    bodies: crate::parts_bodies::BodiesUi,
    /// Where a Shift+click range starts.
    anchor: Option<Pick>,
    /// Build's colour warnings, as last worked out.
    odd: Option<OddColours>,
    /// The selection last frame (rows scroll into view when it changes).
    shown: BTreeSet<At>,
    /// Frames left in which a new selection came from a click in the list itself: the list stays
    /// where it is scrolled (the row clicked is in view already).
    picked: u8,
    /// Rows opened or closed by hand (the rest stand as [`Key::default_open`]).
    open: HashMap<Key, bool>,
}

impl PartsUi {
    fn is_open(&self, k: &Key) -> bool {
        self.open.get(k).copied().unwrap_or_else(|| k.default_open())
    }
}

impl Eye {
    /// The eye of `lines`; a click hides what is still showing, or shows them when none is.
    pub fn of(hidden: &HashMap<At, (u32, u32)>, lines: &[At]) -> Eye {
        let (mut on, mut off) = (false, false);
        for at in lines {
            match hidden.get(at) {
                Some(&(all, hid)) => {
                    on |= hid < all;
                    off |= hid > 0;
                }
                None => on = true,
            }
        }
        match (on, off) {
            (_, false) => Eye::Shown,
            (true, true) => Eye::Mixed,
            (false, true) => Eye::Hidden,
        }
    }
}

/// A part line's name: its description, else its file name. A part the library has moved is
/// named as the part it moved to, with its old number (`~Moved to` is no name).
pub(crate) fn label(lib: &Library, file: &kb_ldraw::PartName) -> String {
    let mut at = file;
    for _ in 0..8 {
        match lib.entry(at).and_then(|e| e.moved_to.as_ref()) {
            Some(next) if lib.entry(next).is_some() => at = next,
            _ => break,
        }
    }
    if at != file {
        let old = file.as_str().trim_end_matches(".dat");
        return format!("{} (old number {old})", label(lib, at));
    }
    match lib.entry(file) {
        Some(e) if !e.description.is_empty() => e.description.split_whitespace().collect::<Vec<_>>().join(" "),
        _ => file.to_string(),
    }
}

/// One row of the flattened tree.
#[derive(Debug)]
struct Item {
    kind: Kind,
    depth: usize,
    /// The line it selects (none for a step).
    at: Option<At>,
    /// The lines its eye covers.
    lines: Vec<At>,
    key: Option<Key>,
    /// Open (a row with a key; a step with no parts never is).
    open: bool,
    /// The colour a part line draws in (16 resolved through the submodel that places it, as first
    /// met in the tree).
    colour: Option<ColorCode>,
}

#[derive(Debug)]
enum Kind {
    Step {
        k: usize,
    },
    /// A helper's row (an index into [`Tree::helpers`]).
    Helper(usize),
    /// A part line; a submodel's places this file.
    Line {
        sub: Option<(u32, u32)>,
    },
}

/// The tree as it stands this frame.
struct Tree<'a> {
    m: &'a ModelView,
    selected: &'a BTreeSet<At>,
    /// The file each submodel line places.
    placed: HashMap<At, (u32, u32)>,
    helpers: Vec<(helpers::Block, Vec<At>)>,
    items: Vec<Item>,
    /// Open the step that holds the selection (it changed).
    reveal: bool,
    /// While revealing: the submodel lines with only some of their parts selected. They open to
    /// show the selected ones (a wholly selected submodel stays shut).
    partial: BTreeSet<At>,
    /// The Flat view: no step rows.
    flat: bool,
}

impl Tree<'_> {
    /// A file's steps (the main model) or its lines (a submodel, `nest` > 0).
    fn file(&mut self, st: &mut PartsUi, (d, f): (u32, u32), depth: usize, nest: usize, inherit: ColorCode) {
        let doc = self.m.model.editor.doc();
        let steps = model_lines::steps(doc, d, f);
        let first = self.helpers.len();
        self.helpers.extend(helpers::blocks(doc, d, f).into_iter().filter(|b| b.intact(doc)).map(|b| {
            let parts = b.part_lines(doc);
            (b, parts)
        }));
        let hs = first..self.helpers.len();
        // One step (no `0 STEP` lines) needs no step rows, nor does the Flat view.
        if steps.len() == 1 || nest > 0 || self.flat {
            for l in steps.concat() {
                self.line(st, hs.clone(), (d, f, l), depth, nest, inherit);
            }
            return;
        }
        let last = steps.len() - 1;
        for (k, lines) in steps.iter().enumerate() {
            let parts: Vec<At> =
                lines.iter().map(|&l| (d, f, l)).filter(|&at| matches!(doc.entry(at).map(|e| &e.line), Some(Line::Ref { .. }))).collect();
            // A file ending in `0 STEP` has an empty last step only while parts may go there.
            if k == last && parts.is_empty() && !self.m.build {
                continue;
            }
            let key = Key::Step(d, f, k);
            if self.reveal && parts.iter().any(|at| self.selected.contains(at)) {
                st.open.insert(key.clone(), true);
            }
            let open = !parts.is_empty() && st.is_open(&key);
            self.items.push(Item { kind: Kind::Step { k }, depth, at: None, lines: parts, key: Some(key), open, colour: None });
            if open {
                for &l in lines {
                    self.line(st, hs.clone(), (d, f, l), depth + 1, nest, inherit);
                }
            }
        }
    }

    /// A line's row: a helper's generated parts show as one row for the helper, at its first
    /// part; its other lines get none.
    fn line(&mut self, st: &mut PartsUi, hs: std::ops::Range<usize>, at: At, depth: usize, nest: usize, inherit: ColorCode) {
        let Some(h) = hs.clone().find(|&h| {
            let b = &self.helpers[h].0;
            b.span.0 <= at.2 && at.2 < b.span.1
        }) else {
            self.part(st, at, depth, nest, inherit);
            return;
        };
        let parts = self.helpers[h].1.clone();
        if parts.first() != Some(&at) {
            return;
        }
        let key = Key::Helper((at.0, at.1), at.2);
        if self.reveal && parts.iter().any(|p| self.selected.contains(p)) && !parts.iter().all(|p| self.selected.contains(p)) {
            st.open.insert(key.clone(), true);
        }
        let open = st.is_open(&key);
        let colour = Some(self.colour_of(at, inherit));
        self.items.push(Item { kind: Kind::Helper(h), depth, at: Some(at), lines: parts.clone(), key: Some(key), open, colour });
        if open {
            for p in parts {
                self.part(st, p, depth + 1, nest, inherit);
            }
        }
    }

    /// A part line's row; a submodel's opens to its lines. Other lines get none.
    fn part(&mut self, st: &mut PartsUi, at: At, depth: usize, nest: usize, inherit: ColorCode) {
        let doc = self.m.model.editor.doc();
        if !matches!(doc.entry(at).map(|e| &e.line), Some(Line::Ref { .. })) {
            return;
        }
        let sub = self.placed.get(&at).copied().filter(|_| nest < 16);
        let key = sub.map(|_| Key::Sub(at));
        if let Some(k) = &key
            && self.reveal
            && self.partial.contains(&at)
        {
            st.open.insert(k.clone(), true);
        }
        let open = key.as_ref().is_some_and(|k| st.is_open(k));
        let colour = self.colour_of(at, inherit);
        self.items.push(Item { kind: Kind::Line { sub }, depth, at: Some(at), lines: vec![at], key, open, colour: Some(colour) });
        if let (Some(file), true) = (sub, open) {
            self.file(st, file, depth + 1, nest + 1, colour);
        }
    }

    /// The colour a part line draws in: its own, or for 16 (and 24) the one it inherits.
    fn colour_of(&self, at: At, inherit: ColorCode) -> ColorCode {
        match self.m.model.editor.doc().entry(at).map(|e| &e.line) {
            Some(Line::Ref { color, .. }) if color.0 != 16 && color.0 != 24 => *color,
            _ => inherit,
        }
    }
}

/// What a frame's clicks asked for.
#[derive(Default)]
struct Clicks {
    toggle: Option<Key>,
    eye: Option<(Vec<At>, bool)>,
    /// A row clicked, with the lines it places.
    select: Option<(Pick, Vec<At>, egui::Modifiers)>,
    /// A row's right-click menu, and the lines the row places.
    menu: Option<(RowPick, Vec<At>)>,
}

/// What a row's right-click menu chose.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum RowPick {
    /// Hide every other part.
    Only,
    /// Hide every part but the selection (a row of a selection of several).
    OnlySelected,
    /// A body row: the body and the bodies it is joined to.
    OnlyJoined,
    /// Hide (`true`) or show the row's parts.
    Hide(bool),
    ShowAll,
    Select,
    /// Open the palette at the part's category.
    Reveal,
}

/// A row's right-click menu: show only it, hide or show it, show everything, select it. `joined`:
/// a body row, which can also show what it is joined to. `many`: the row is part of a selection
/// of several parts, so *Show only selected* takes *Show only this*'s place. `reveal`: a part's
/// row with a palette, which offers *Show in palette* (with its category, when known).
pub(crate) fn row_menu(
    ui: &mut egui::Ui,
    eye: Eye,
    any_hidden: bool,
    joined: bool,
    many: bool,
    reveal: Option<Option<String>>,
) -> Option<RowPick> {
    kit::menu_setup(ui);
    let mut pick = None;
    let mut item = |ui: &mut egui::Ui, p: RowPick, item: kit::MenuItem| {
        if item.show(ui).clicked() {
            pick = Some(p);
            ui.close();
        }
    };
    if many {
        item(
            ui,
            RowPick::OnlySelected,
            kit::MenuItem::new("Show only selected")
                .icon(icon::FRAME)
                .tip("Hide every part but the selected ones (Alt+H shows them again)"),
        );
    } else {
        item(
            ui,
            RowPick::Only,
            kit::MenuItem::new("Show only this").icon(icon::FRAME).tip("Hide every other part (Alt+H shows them again)"),
        );
    }
    if joined {
        item(
            ui,
            RowPick::OnlyJoined,
            kit::MenuItem::new("Show only this and what it's joined to").tip("This body and the bodies it turns, slides or meshes with"),
        );
    }
    if eye == Eye::Hidden {
        item(ui, RowPick::Hide(false), kit::MenuItem::new("Show").icon(icon::EYE));
    } else {
        item(ui, RowPick::Hide(true), kit::MenuItem::new("Hide").icon(icon::EYE_SLASH));
    }
    item(ui, RowPick::ShowAll, kit::MenuItem::new("Show everything").enabled(any_hidden).why("Nothing is hidden").key("Alt+H"));
    kit::menu_sep(ui);
    item(ui, RowPick::Select, kit::MenuItem::new("Select"));
    if let Some(cat) = reveal
        && crate::palette_ui::reveal_item(ui, cat.as_deref())
    {
        pick = Some(RowPick::Reveal);
        ui.close();
    }
    pick
}

/// The part a line places, if it is a part (not a submodel).
fn part_at(m: &ModelView, at: At) -> Option<kb_ldraw::PartName> {
    let placed = m.model.loaded.scene.placements.iter().any(|p| p.origin == at);
    match m.model.editor.doc().entry(at).map(|e| &e.line) {
        Some(Line::Ref { file, .. }) if !placed => Some(file.clone()),
        _ => None,
    }
}

/// `body_colours`: the view shows the Bodies overlay, so body rows take its colours. `colours`:
/// the colours each part comes in (Build): parts in another colour are marked, and nothing else
/// is. Without it (Simulate), parts in a problem are marked.
#[allow(clippy::too_many_arguments)]
pub fn pane(
    ui: &mut egui::Ui,
    st: &mut PartsUi,
    m: &ModelView,
    lib: &Library,
    body_colours: bool,
    cat: Category,
    colours: Option<&CommonColours>,
    act: &mut Actions,
) {
    const VIEWS: [View; 3] = [View::File, View::Flat, View::Bodies];
    let at = VIEWS.iter().position(|v| *v == st.view).unwrap_or(0);
    let resp = ui.scope(|ui| kit::segmented(ui, "parts-view", &[("File", None), ("Flat", None), ("Bodies", None)], at, true));
    resp.response.help("parts-view");
    if let Some(i) = resp.inner {
        let v = VIEWS[i];
        if v != st.view {
            st.view = v;
            act.view = Some(v);
        }
    }
    ui.add_space(kit_gap_small());
    kit::search(ui, &mut st.filter, "Search parts").help("parts-pane");
    ui.add_space(kit_gap_small());
    // Build marks parts in a colour that part doesn't come in, and nothing else.
    match (m.build, colours) {
        (true, Some(cc)) => {
            if st.odd.as_ref().is_none_or(|o| o.key != OddColours::key(m, cc)) {
                st.odd = Some(OddColours::find(m, lib, cc));
            }
        }
        _ => st.odd = None,
    }
    let odd = st.odd.take();
    if st.view == View::Bodies {
        let filter = st.filter.trim().to_lowercase();
        crate::parts_bodies::view(ui, &mut st.bodies, m, lib, &filter, body_colours, cat, odd.as_ref().map(|o| &o.by_inst), act);
    } else {
        file_view(ui, st, m, lib, cat, odd.as_ref().map(|o| &o.by_line), act);
    }
    st.odd = odd;
}

/// The File and Flat views (and a search through them).
fn file_view(
    ui: &mut egui::Ui,
    st: &mut PartsUi,
    m: &ModelView,
    lib: &Library,
    cat: Category,
    odd: Option<&BTreeMap<At, String>>,
    act: &mut Actions,
) {
    let scene = &m.model.loaded.scene;
    let selected = model_lines::lines_of_instances(scene, m.selection.iter().copied());
    // Lines of parts in a problem, with the problems they are in (Simulate).
    let mut flagged: BTreeMap<At, Vec<usize>> = BTreeMap::new();
    if !m.build
        && let Some(c) = &m.model.conn
    {
        for (k, p) in m.model.problems.iter().enumerate() {
            let insts = p.culprits.iter().filter_map(|&p| c.inst_of.get(p as usize).map(|&i| i as usize));
            for at in model_lines::lines_of_instances(scene, insts) {
                flagged.entry(at).or_default().push(k);
            }
        }
    }
    let flags = Flags { problems: flagged, colours: odd, missing: &m.missing, overlaps: overlap_tips(m, lib) };
    // A selection made elsewhere (the view, a search) scrolls its row into view; one clicked
    // here leaves the list where it is.
    let changed = selected != st.shown;
    let reveal = changed && st.picked == 0;
    st.picked = if changed { 0 } else { st.picked.saturating_sub(1) };
    // (The first placement of a line, as a search through them finds it.)
    let placed: HashMap<At, (u32, u32)> = scene.placements.iter().rev().map(|p| (p.origin, p.file)).collect();
    let hidden = model_lines::hidden_by_line(scene, &m.hidden);
    let filter = st.filter.trim().to_lowercase();
    let mut clicks = Clicks::default();
    if filter.is_empty() {
        let partial = if reveal { partly_selected(scene, &m.selection) } else { BTreeSet::new() };
        let flat = st.view == View::Flat;
        let mut tree = Tree { m, selected: &selected, placed, helpers: Vec::new(), items: Vec::new(), reveal, partial, flat };
        tree.file(st, (0, 0), 0, 0, ColorCode(16));
        // How many times each submodel is placed.
        let mut copies: HashMap<(u32, u32), usize> = HashMap::new();
        for p in &scene.placements {
            *copies.entry(p.file).or_default() += 1;
        }
        let footer = if m.build && !flat { 30.0 } else { 0.0 };
        // The first selected row that isn't a submodel opened to show it.
        let target = reveal
            .then(|| tree.items.iter().position(|it| it.at.is_some_and(|a| selected.contains(&a) && !tree.partial.contains(&a))))
            .flatten();
        rows(ui, "parts_tree", tree.items.len(), target, footer, |ui, i| {
            let it = &tree.items[i];
            tree_row(ui, &tree, it, lib, &hidden, &flags, &copies, !m.hidden.is_empty(), cat, &mut clicks);
        });
        if m.build && !flat {
            add_step(ui, m, act);
        }
        // Each row a click can select, with the lines it places: a closed step's or helper's
        // parts are in its own entry, so a range runs through them too.
        let order: Vec<(Pick, Vec<At>)> = tree
            .items
            .iter()
            .filter_map(|it| match (&it.kind, &it.key, it.at) {
                (Kind::Step { .. }, Some(Key::Step(d, f, k)), _) => Some((Pick::Step(*d, *f, *k), it.lines.clone())),
                (_, _, Some(at)) => Some((Pick::Line(at), it.lines.clone())),
                _ => None,
            })
            .collect();
        finish(st, m, act, clicks, &order);
    } else {
        let found = matches(m, lib, &placed, &filter);
        let n = found.len();
        if n == 0 {
            kit::empty(
                ui,
                icon::SEARCH,
                &format!("No part matches \u{201c}{}\u{201d}", st.filter.trim()),
                "Search looks at names and file names.",
            );
        } else {
            let s = if n == 1 { "" } else { "s" };
            kit::text(ui, format!("{n} part{s} match"), crate::theme::P.text_weak);
            ui.add_space(2.0);
            let target = reveal.then(|| found.iter().position(|f| selected.contains(&f.at))).flatten();
            rows(ui, "parts_found", n, target, 0.0, |ui, i| {
                let f = &found[i];
                let mut r = TreeRow::new(&f.name);
                r.mark = f.mark;
                r.lead = swatch(lib, f.colour).unwrap_or(Lead::None);
                r.trailing = Some(f.place.clone());
                r.selected = selected.contains(&f.at);
                (r.warn, r.tip) = flags.mark(m, &[f.at], Some(f.tip.clone()));
                r.eye = Some(Eye::of(&hidden, &[f.at]));
                let many = r.selected && m.selection.len() > 1;
                let resp = r.show(ui);
                if resp.eye {
                    clicks.eye = Some((vec![f.at], Eye::of(&hidden, &[f.at]) != Eye::Hidden));
                } else if resp.row.clicked() {
                    clicks.select = Some((Pick::Line(f.at), vec![f.at], ui.input(|i| i.modifiers)));
                }
                resp.row.context_menu(|ui| {
                    let reveal = cat.zip(part_at(m, f.at)).map(|(c, n)| c(&n));
                    if let Some(p) = row_menu(ui, Eye::of(&hidden, &[f.at]), !m.hidden.is_empty(), false, many, reveal) {
                        clicks.menu = Some((p, vec![f.at]));
                    }
                });
            });
        }
        let order: Vec<(Pick, Vec<At>)> = found.iter().map(|f| (Pick::Line(f.at), vec![f.at])).collect();
        finish(st, m, act, clicks, &order);
    }
    if changed {
        st.shown = selected;
    }
}

/// The space between the view switch, the search and the list.
fn kit_gap_small() -> f32 {
    crate::theme::space::M
}

/// `n` rows of [`kit::TREE_ROW`], only those on screen drawn; `target` is scrolled to the middle.
pub(crate) fn rows(ui: &mut egui::Ui, salt: &str, n: usize, target: Option<usize>, footer: f32, mut row: impl FnMut(&mut egui::Ui, usize)) {
    let gap = 1.0;
    let height = (ui.available_height() - footer).max(60.0);
    let mut area = egui::ScrollArea::vertical().id_salt(salt).auto_shrink([false, false]).max_height(height);
    if let Some(i) = target {
        area = area.vertical_scroll_offset((i as f32 * (kit::TREE_ROW + gap) - height / 2.0).max(0.0));
    }
    ui.scope(|ui| {
        ui.spacing_mut().item_spacing.y = gap;
        area.show_rows(ui, kit::TREE_ROW, n, |ui, range| {
            ui.spacing_mut().item_spacing.y = gap;
            for i in range {
                row(ui, i);
            }
        });
    });
}

/// A part colour's swatch (none for a colour the library doesn't know, or 16 in the main model).
pub(crate) fn swatch(lib: &Library, colour: Option<ColorCode>) -> Option<Lead<'static>> {
    colour.and_then(|c| lib.colours().rgba(c)).map(Lead::Swatch)
}

/// One row of the file tree.
#[allow(clippy::too_many_arguments)]
fn tree_row(
    ui: &mut egui::Ui,
    tree: &Tree,
    it: &Item,
    lib: &Library,
    hidden: &HashMap<At, (u32, u32)>,
    flags: &Flags,
    copies: &HashMap<(u32, u32), usize>,
    any_hidden: bool,
    cat: Category,
    clicks: &mut Clicks,
) {
    let doc = tree.m.model.editor.doc();
    let eye = Eye::of(hidden, &it.lines);
    let (warn, warn_tip) = flags.mark(tree.m, &it.lines, None);
    let open = it.key.as_ref().map(|_| it.open);
    let name;
    let mut r = match &it.kind {
        Kind::Step { k } => {
            name = format!("Step {}", k + 1);
            let mut r = TreeRow::new(&name);
            r.strong = true;
            if it.lines.is_empty() {
                r.count = Some("· empty".into());
                r.open = None;
            } else {
                r.count = Some(format!("· {}", it.lines.len()));
                r.open = open;
                r.eye = Some(eye);
                r.warn = warn && open == Some(false);
                r.selected = it.lines.iter().all(|p| tree.selected.contains(p));
                r.tip = Some("Click: select its parts (Shift: a range, Ctrl: add or take out); the arrow opens or closes it".into());
            }
            r
        }
        Kind::Helper(h) => {
            let (b, parts) = &tree.helpers[*h];
            name = helper_title(tree.m, lib, b, parts);
            let mut r = TreeRow::new(&name);
            r.strong = true;
            r.lead = swatch(lib, it.colour).unwrap_or(Lead::Icon(icon::LINK_SIMPLE));
            r.open = open;
            r.eye = Some(eye);
            r.warn = warn;
            r.selected = parts.iter().all(|p| tree.selected.contains(p));
            r.tip = Some("A helper's parts: they select, move and delete together (Detach makes them plain parts)".into());
            r
        }
        Kind::Line { sub } => {
            let at = it.at.expect("a line row has its line");
            let Some(Line::Ref { file, .. }) = doc.entry(at).map(|e| &e.line) else { return };
            name = match sub {
                Some(_) => file.to_string(),
                None => label(lib, file),
            };
            let mut r = TreeRow::new(&name);
            if let Some(f) = sub {
                r.italic = true;
                r.lead = Lead::Icon(icon::CUBE);
                r.open = open;
                let n = copies.get(f).copied().unwrap_or(1);
                if n > 1 {
                    r.count = Some(format!("· {n} copies"));
                }
            }
            if sub.is_none() {
                r.lead = swatch(lib, it.colour).unwrap_or(Lead::None);
            }
            r.eye = Some(eye);
            r.warn = warn;
            r.selected = tree.selected.contains(&at);
            r.tip = Some(format!("{file} · line {}", at.2 + 1));
            r
        }
    };
    r.depth = it.depth;
    if r.warn
        && let Some(w) = warn_tip
    {
        r.tip = Some(match r.tip.take() {
            Some(t) => format!("{t}\n\n{w}"),
            None => w,
        });
    }
    let many = r.selected && tree.m.selection.len() > 1;
    let resp = r.show(ui);
    let pick = match (&it.key, it.at) {
        (_, Some(at)) => Some(Pick::Line(at)),
        (Some(Key::Step(d, f, k)), None) => Some(Pick::Step(*d, *f, *k)),
        _ => None,
    };
    if resp.eye {
        clicks.eye = Some((it.lines.clone(), eye != Eye::Hidden));
    } else if resp.toggle {
        clicks.toggle = it.key.clone();
    } else if resp.row.clicked() {
        // A step selects its parts (an empty one has none).
        match pick {
            Some(p) if !it.lines.is_empty() => clicks.select = Some((p, it.lines.clone(), ui.input(|i| i.modifiers))),
            _ => clicks.toggle = it.key.clone(),
        }
    }
    // An empty step has nothing to show or hide.
    if !it.lines.is_empty() {
        resp.row.context_menu(|ui| {
            let part = match it.kind {
                Kind::Line { sub: None } => it.at.and_then(|at| part_at(tree.m, at)),
                _ => None,
            };
            let reveal = cat.zip(part).map(|(c, n)| c(&n));
            if let Some(p) = row_menu(ui, eye, any_hidden, false, many, reveal) {
                clicks.menu = Some((p, it.lines.clone()));
            }
        });
    }
}

/// Applies a frame's clicks: open or close a row, an eye, a selection (Shift: the range of rows
/// from the last click, in `order`, steps and all; Ctrl+Shift adds the range).
fn finish(st: &mut PartsUi, m: &ModelView, act: &mut Actions, clicks: Clicks, order: &[(Pick, Vec<At>)]) {
    if let Some(k) = clicks.toggle {
        let now = st.is_open(&k);
        st.open.insert(k, !now);
    }
    act.hide = clicks.eye.or(act.hide.take());
    match clicks.menu {
        Some((RowPick::Only | RowPick::OnlyJoined, lines)) => act.isolate = Some(lines),
        Some((RowPick::OnlySelected, _)) => act.isolate_insts = Some(m.selection.iter().copied().collect()),
        Some((RowPick::Hide(h), lines)) => act.hide = Some((lines, h)),
        Some((RowPick::ShowAll, _)) => act.show_all = true,
        Some((RowPick::Reveal, lines)) => act.reveal = lines.first().and_then(|&at| part_at(m, at)),
        Some((RowPick::Select, lines)) => {
            let lines = helpers::group_lines(m.model.editor.doc(), &lines.into_iter().collect()).into_iter().collect();
            act.select = Some((lines, SelectMode::Replace));
            st.picked = 3;
        }
        None => {}
    }
    if let Some((pick, lines, mods)) = clicks.select {
        let (lines, mode) = match range(order, st.anchor.filter(|_| mods.shift), pick) {
            Some(r) => (r, if mods.command { SelectMode::Add } else { SelectMode::Replace }),
            None => {
                st.anchor = Some(pick);
                (lines.into_iter().collect(), if mods.command { SelectMode::Toggle } else { SelectMode::Replace })
            }
        };
        act.pick_bodies = Some(false);
        // A helper's parts select together, as in the view.
        let lines = helpers::group_lines(m.model.editor.doc(), &lines).into_iter().collect();
        act.select = Some((lines, mode));
        st.picked = 3;
    }
}

/// The lines of every row from `anchor` to `to` in `order`, both ends' included (none without
/// an anchor, or when either end is not listed).
fn range(order: &[(Pick, Vec<At>)], anchor: Option<Pick>, to: Pick) -> Option<BTreeSet<At>> {
    let pos = |x: Pick| order.iter().position(|(p, _)| *p == x);
    let (i, j) = (pos(anchor?)?, pos(to)?);
    Some(order[i.min(j)..=i.max(j)].iter().flat_map(|(_, l)| l.iter().copied()).collect())
}

/// The Add step button under the tree (Build).
fn add_step(ui: &mut egui::Ui, m: &ModelView, act: &mut Actions) {
    // A last step without parts is where new parts go already.
    let doc = m.model.editor.doc();
    let open = model_lines::steps(doc, 0, 0)
        .last()
        .is_some_and(|s| s.iter().any(|&l| matches!(doc.entry((0, 0, l)).map(|e| &e.line), Some(Line::Ref { .. }))));
    let tip = if open { "Parts added next go in a new step" } else { "The last step has no parts yet: new parts go there" };
    ui.add_space(crate::theme::space::S);
    if ui.add_enabled(open, Btn::ghost("Add step").icon(icon::PLUS).small()).on_hover_text(tip).on_disabled_hover_text(tip).clicked() {
        act.add_step = Some((0, 0));
    }
}

/// "Chain f1 · 30 × Technic Chain Link": the helper's kind, id and what it is made of.
fn helper_title(m: &ModelView, lib: &Library, b: &helpers::Block, parts: &[At]) -> String {
    let doc = m.model.editor.doc();
    let kind = match kb_editor::chain::Chain::parse(&b.intent(doc)) {
        Some(c) if b.word.eq_ignore_ascii_case(kb_editor::chain::WORD) => {
            let tread =
                m.model.flex.as_deref().and_then(|cat| cat.get(&c.family)).is_some_and(|f| f.kind == kb_partdata::flex::FlexKind::Tread);
            if tread { "Tread" } else { "Chain" }.to_string()
        }
        _ if b.word.is_empty() => "Generated".to_string(),
        _ => {
            let w = b.word.to_lowercase();
            w[..1].to_uppercase() + &w[1..]
        }
    };
    let id = b.id.as_deref().map(|i| format!(" {i}")).unwrap_or_default();
    // A band is its belt part, stretched (its generated shape has no library name).
    if b.word.eq_ignore_ascii_case(kb_editor::band::WORD)
        && let Some(band) = kb_editor::band::Band::parse(&b.intent(doc))
    {
        return format!("{kind}{id} · {}", label(lib, &kb_ldraw::PartName::new(&format!("{}.dat", band.part))));
    }
    // A shock is its complete part, fitted between its pins.
    if b.word.eq_ignore_ascii_case(kb_editor::shock::WORD)
        && let Some(s) = kb_editor::shock::Shock::parse(&b.intent(doc))
    {
        let kind = if s.screw.is_some() { "Actuator" } else { "Shock" };
        return format!("{kind}{id} · {}", label(lib, &kb_ldraw::PartName::new(&format!("{}.dat", s.part))));
    }
    // A flexible part is its library part, bent (a cut one: to the length its shape has).
    if b.word.eq_ignore_ascii_case(kb_editor::curve::WORD)
        && let Some(c) = kb_editor::curve::Curve::parse(&b.intent(doc))
        && let Some(h) = m.model.flex.as_deref().and_then(|cat| kb_editor::curve::CurveHelper::new(c, cat))
    {
        let part = |name: &str| label(lib, &kb_ldraw::PartName::new(&format!("{name}.dat")));
        let noun = match h.family.fit {
            _ if h.family.transmits => "Flexible axle",
            kb_partdata::flex::EndFit::Plug(_) => "Cable",
            _ => "Hose",
        };
        return match h.family.length {
            kb_partdata::flex::PathLength::Fixed => format!("{noun}{id} · {}", part(&h.curve.part)),
            kb_partdata::flex::PathLength::Cut => {
                let (d, f) = b.file;
                let length =
                    kb_editor::helpers::anchor_poses(doc, d, f, &h).ok().and_then(|p| h.curve.layout(&h.family, &p).ok()).map(|p| p.length);
                match length.and_then(|l| Some((l, kb_editor::curve::Curve::stock(&h.family, l)?))) {
                    Some((l, stock)) => format!("{noun}{id} · {l:.0} LDU cut from {}", part(&stock.part)),
                    None => match length {
                        Some(l) => format!("{noun}{id} · {l:.0} LDU"),
                        None => format!("{noun}{id}"),
                    },
                }
            }
        };
    }
    let mut names: Vec<String> = parts
        .iter()
        .filter_map(|&p| match doc.entry(p).map(|e| &e.line) {
            Some(Line::Ref { file, .. }) => Some(label(lib, file)),
            _ => None,
        })
        .collect();
    names.dedup();
    match names.as_slice() {
        [one] => format!("{kind}{id} · {} × {one}", parts.len()),
        _ => format!("{kind}{id} · {} parts", parts.len()),
    }
}

/// A search match: the part line, its name with the match marked, and where it sits.
struct Found {
    at: At,
    name: String,
    mark: Option<(usize, usize)>,
    place: String,
    tip: String,
    /// The colour it draws in (16 resolved through the submodels above it).
    colour: Option<ColorCode>,
}

/// Searching: every part line of the model whose description or file name matches, flat, with
/// where each sits ("Step 2", "Step 2 › lifter").
fn matches(m: &ModelView, lib: &Library, placed: &HashMap<At, (u32, u32)>, filter: &str) -> Vec<Found> {
    let doc = m.model.editor.doc();
    // The step of each main-file line, and the line placing each submodel file.
    let steps = model_lines::steps(doc, 0, 0);
    let step_of: HashMap<u32, usize> = steps.iter().enumerate().flat_map(|(k, ls)| ls.iter().map(move |&l| (l, k))).collect();
    let many = steps.len() > 1;
    let mut parent: HashMap<(u32, u32), At> = HashMap::new();
    let mut seen = BTreeSet::new();
    let mut todo = vec![(0u32, 0u32)];
    let mut out = Vec::new();
    while let Some((d, f)) = todo.pop() {
        if !seen.insert((d, f)) {
            continue;
        }
        for l in 0..doc.file_len(d, f).unwrap_or(0) {
            let at = (d, f, l);
            let Some(Line::Ref { file, .. }) = doc.entry(at).map(|e| &e.line) else { continue };
            if let Some(&sub) = placed.get(&at) {
                parent.entry(sub).or_insert(at);
                todo.push(sub);
            }
            let name = label(lib, file);
            let lower = name.to_lowercase();
            let hit = lower.contains(filter) || file.to_string().to_lowercase().contains(filter);
            if !hit {
                continue;
            }
            // Byte offsets of the lower-cased name match the name's only for ASCII.
            let mark = lower.find(filter).filter(|_| name.is_ascii()).map(|a| (a, a + filter.len()));
            out.push(Found { at, name, mark, place: String::new(), tip: format!("{file} · line {}", l + 1), colour: None });
        }
    }
    // Where each sits: the step of the main-file line it is under, and the submodel it is in.
    let file_name = |d: u32, f: u32| {
        m.model.loaded.scene.doc_file(d, f).and_then(|(_, file)| file.name.as_ref()).map(|n| n.to_string()).unwrap_or_default()
    };
    let own = |at: At| match doc.entry(at).map(|e| &e.line) {
        Some(Line::Ref { color, .. }) if color.0 != 16 && color.0 != 24 => Some(*color),
        _ => None,
    };
    for found in &mut out {
        let (d, f, l) = found.at;
        let mut up = found.at;
        found.colour = loop {
            if let Some(c) = own(up) {
                break Some(c);
            }
            match parent.get(&(up.0, up.1)) {
                Some(&p) if (up.0, up.1) != (0, 0) => up = p,
                _ => break None,
            }
        };
        let mut top = (d, f, l);
        let mut inner = None;
        while (top.0, top.1) != (0, 0) {
            inner.get_or_insert_with(|| file_name(top.0, top.1));
            match parent.get(&(top.0, top.1)) {
                Some(&p) => top = p,
                None => break,
            }
        }
        let step = step_of.get(&top.2).filter(|_| many && (top.0, top.1) == (0, 0)).map(|k| format!("Step {}", k + 1));
        found.place = match (step, inner) {
            (Some(s), Some(i)) => format!("{s} › {i}"),
            (Some(s), None) => s,
            (None, Some(i)) => i,
            (None, None) => String::new(),
        };
    }
    out
}

/// A row's tooltip with the problems its parts are in (the warning mark's reason) added: up to
/// three titles, then how many more, and where they are listed.
pub fn with_problems(m: &ModelView, probs: &BTreeSet<usize>, base: Option<String>) -> Option<String> {
    let mut titles: Vec<&str> = Vec::new();
    for &k in probs {
        let Some(p) = m.model.problems.get(k) else { continue };
        if !titles.contains(&p.title.as_str()) {
            titles.push(&p.title);
        }
    }
    if titles.is_empty() {
        return base;
    }
    let head = if titles.len() == 1 { "In a problem:" } else { "In these problems:" };
    let mut out = match base {
        Some(b) => format!("{b}\n\n{head}"),
        None => head.to_string(),
    };
    for t in titles.iter().take(3) {
        out.push_str(&format!("\n\u{2022} {t}"));
    }
    if titles.len() > 3 {
        out.push_str(&format!("\n\u{2026}and {} more", titles.len() - 3));
    }
    out.push_str("\nMechanics \u{203a} Checks lists them with their fixes.");
    Some(out)
}

/// The submodel lines that place some, but not all, of the selected parts.
fn partly_selected(scene: &kb_mesh::Scene, selection: &BTreeSet<usize>) -> BTreeSet<At> {
    if selection.is_empty() {
        return BTreeSet::new();
    }
    // Per placing line: parts under it, and how many of them are selected.
    let mut count: HashMap<At, (u32, u32)> = HashMap::new();
    for (i, inst) in scene.instances.iter().enumerate() {
        let on = u32::from(selection.contains(&i));
        let mut p = inst.parent;
        while let Some(pi) = p {
            let pl = &scene.placements[pi as usize];
            let c = count.entry(pl.origin).or_default();
            c.0 += 1;
            c.1 += on;
            p = pl.parent;
        }
    }
    count.into_iter().filter(|&(_, (all, on))| on > 0 && on < all).map(|(at, _)| at).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_eye_shows_what_its_lines_place() {
        let (a, b, c) = ((0, 0, 1), (0, 0, 2), (0, 0, 3));
        // `a` places one part, hidden; `b` is a submodel with one of its two parts hidden.
        let hidden: HashMap<At, (u32, u32)> = [(a, (1, 1)), (b, (2, 1))].into();
        assert_eq!(Eye::of(&hidden, &[c]), Eye::Shown);
        assert_eq!(Eye::of(&hidden, &[a]), Eye::Hidden);
        assert_eq!(Eye::of(&hidden, &[b]), Eye::Mixed);
        assert_eq!(Eye::of(&hidden, &[a, c]), Eye::Mixed, "a step with a hidden part");
        assert_eq!(Eye::of(&HashMap::new(), &[a, b]), Eye::Shown);
    }

    #[test]
    fn a_range_runs_from_a_step_through_closed_steps() {
        let (a, b, c, d) = ((0, 0, 1), (0, 0, 2), (0, 0, 4), (0, 0, 5));
        // Step 1 open (its row, then its part `a`), step 2 closed (holding `b` and `c`), then `d`.
        let order = vec![
            (Pick::Step(0, 0, 0), vec![a]),
            (Pick::Line(a), vec![a]),
            (Pick::Step(0, 0, 1), vec![b, c]),
            (Pick::Step(0, 0, 2), vec![d]),
            (Pick::Line(d), vec![d]),
        ];
        let all: BTreeSet<At> = [a, b, c, d].into();
        assert_eq!(range(&order, Some(Pick::Step(0, 0, 0)), Pick::Line(d)), Some(all.clone()));
        assert_eq!(range(&order, Some(Pick::Line(d)), Pick::Line(a)), Some(all), "backwards too");
        assert_eq!(range(&order, Some(Pick::Line(a)), Pick::Step(0, 0, 1)), Some([a, b, c].into()));
        assert_eq!(range(&order, None, Pick::Line(d)), None);
        assert_eq!(range(&order, Some(Pick::Line((0, 0, 9))), Pick::Line(d)), None, "an anchor no longer listed");
    }

    #[test]
    fn steps_start_open_and_the_rest_closed() {
        let st = PartsUi::default();
        assert!(st.is_open(&Key::Step(0, 0, 3)));
        assert!(!st.is_open(&Key::Sub((0, 0, 4))));
        assert!(!st.is_open(&Key::Helper((0, 0), 7)));
    }
}

//! Dockable panes for Build and Simulate (egui_tiles), as in the FS25 editor
//! (`fs25_editor/crates/editor-app/src/dock.rs`): the default layouts, the tab bar look, reopening
//! closed panes and the layouts saved in `layouts.json` next to `settings.ron`.

use std::path::PathBuf;
use std::time::{Duration, Instant};

use egui_tiles::{Container, Linear, LinearDir, SimplificationOptions, Tile, TileId, Tiles, Tree, UiResponse};
use serde::{Deserialize, Serialize};

use crate::theme;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum Pane {
    /// The 3D view.
    Viewport,
    /// The part palette and the colour strip.
    Palette,
    /// The model's lines as a tree: steps, parts, submodels.
    Parts,
    /// The model's LDraw text, editable.
    Source,
    /// What is selected, and the edits for it.
    Selection,
    /// The model's state: loading, connectivity, problems, placement.
    Model,
    /// The old Mechanism pane, now the Mechanics pane's Physics tab (balls are on the Play pane):
    /// no workspace has it, so a saved layout drops it.
    Mechanism,
    /// Simulate: play, the play head and a speed track per driven motor and part.
    Timeline,
    /// Connections, limits and checks, a tab each (`mechanics_ui.rs`). Layouts saved with the
    /// old Limits pane open this in its place.
    #[serde(alias = "Limits")]
    Mechanics,
    /// Parts: the library search and the open model's parts without data.
    PartList,
    /// Parts: the connector inspector of the part shown.
    Connectors,
    /// The app's recent messages (`messages.rs`). Closed until opened from the Window menu or
    /// the status bar's message.
    Console,
    /// A programmable hub's Pybricks program (`program_ui.rs`). Closed until a hub is
    /// programmed or it is opened from the Window menu.
    Program,
    /// A pane saved by another version; dropped on load.
    #[serde(other)]
    Unknown,
}

impl Pane {
    pub fn title(self) -> &'static str {
        match self {
            Pane::Viewport => "Viewport",
            Pane::Palette => "Palette",
            Pane::Parts => "Parts",
            Pane::Source => "Source",
            Pane::Selection => "Selection",
            Pane::Model => "Model",
            Pane::Mechanism => "Mechanism",
            Pane::Timeline => "Play",
            Pane::Mechanics => "Mechanics",
            Pane::PartList => "Parts",
            Pane::Connectors => "Connectors",
            Pane::Console => "Console",
            Pane::Program => "Program",
            Pane::Unknown => "Unknown",
        }
    }

    /// Whether the pane brings its own scroll area.
    fn scrolls_itself(self) -> bool {
        matches!(
            self,
            Pane::Viewport | Pane::Palette | Pane::Parts | Pane::Source | Pane::PartList | Pane::Timeline | Pane::Console | Pane::Program
        )
    }

    /// Whether the pane is in the default layouts (and added to saved ones made before it was).
    /// The others open from the Window menu.
    fn opens_by_default(self) -> bool {
        !matches!(self, Pane::Console | Pane::Program)
    }
}

/// Which mode a dock belongs to: each has its own layout.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Workspace {
    Build,
    Simulate,
    /// The connector editor: one library part at a time.
    Parts,
}

/// Where a pane goes by default; reopened panes go back there.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Group {
    Left,
    Centre,
    /// Under the viewport.
    Bottom,
    Right,
}

impl Workspace {
    /// As menus name it.
    pub fn title(self) -> &'static str {
        match self {
            Workspace::Build => "Build",
            Workspace::Simulate => "Simulate",
            Workspace::Parts => "Connector editor",
        }
    }

    fn key(self) -> &'static str {
        match self {
            Workspace::Build => "build",
            Workspace::Simulate => "simulate",
            Workspace::Parts => "parts",
        }
    }

    /// The workspace's panes and their default groups, in tab order.
    fn panes(self) -> &'static [(Pane, Group)] {
        use Group::*;
        match self {
            Workspace::Build => &[
                (Pane::Parts, Left),
                (Pane::Source, Left),
                (Pane::Viewport, Centre),
                (Pane::Palette, Bottom),
                (Pane::Selection, Right),
                (Pane::Model, Right),
                (Pane::Console, Bottom),
                (Pane::Program, Left),
            ],
            Workspace::Simulate => &[
                (Pane::Parts, Left),
                (Pane::Viewport, Centre),
                (Pane::Timeline, Bottom),
                (Pane::Selection, Right),
                (Pane::Model, Right),
                (Pane::Console, Bottom),
                (Pane::Program, Left),
            ],
            Workspace::Parts => &[
                (Pane::PartList, Left),
                (Pane::Viewport, Centre),
                (Pane::Palette, Bottom),
                (Pane::Connectors, Right),
                (Pane::Console, Bottom),
            ],
        }
    }

    pub fn pane_list(self) -> impl Iterator<Item = Pane> {
        self.panes().iter().map(|(p, _)| *p)
    }

    fn group_of(self, pane: Pane) -> Option<Group> {
        self.panes().iter().find(|(p, _)| *p == pane).map(|(_, g)| *g)
    }

    /// Left · (viewport over bottom) · right; groups without panes are left out.
    pub fn default_tree(self) -> Tree<Pane> {
        let mut tiles = Tiles::default();
        let group = |tiles: &mut Tiles<Pane>, g: Group| {
            let panes: Vec<TileId> =
                self.panes().iter().filter(|(p, pg)| *pg == g && p.opens_by_default()).map(|(p, _)| tiles.insert_pane(*p)).collect();
            (!panes.is_empty()).then(|| tiles.insert_tab_tile(panes))
        };
        let left = group(&mut tiles, Group::Left);
        let centre = group(&mut tiles, Group::Centre).expect("every workspace has the viewport");
        let bottom = group(&mut tiles, Group::Bottom);
        let right = group(&mut tiles, Group::Right);
        let column = match bottom {
            Some(bottom) => {
                let mut column = Linear::new(LinearDir::Vertical, vec![centre, bottom]);
                // The Timeline wants room for a few tracks; the palette less.
                let share = if self == Workspace::Simulate { 0.34 } else { 0.28 };
                column.shares.set_share(centre, 1.0 - share);
                column.shares.set_share(bottom, share);
                tiles.insert_container(Container::Linear(column))
            }
            None => centre,
        };
        let mut children = Vec::new();
        children.extend(left);
        children.push(column);
        children.extend(right);
        let mut row = Linear::new(LinearDir::Horizontal, children);
        if let Some(l) = left {
            row.shares.set_share(l, 0.2);
        }
        row.shares.set_share(column, 0.58);
        if let Some(r) = right {
            row.shares.set_share(r, 0.22);
        }
        let root = tiles.insert_container(Container::Linear(row));
        Tree::new(self.tree_id(), root, tiles)
    }

    fn tree_id(self) -> egui::Id {
        egui::Id::unique(("dock", self.key()))
    }
}

/// One workspace's layout.
pub struct Dock {
    pub workspace: Workspace,
    pub tree: Tree<Pane>,
    /// How the Parts pane lists the parts here.
    pub parts_view: crate::parts_ui::View,
    /// Changed since it was last saved.
    dirty: Option<Instant>,
    /// While Build plays: a copy of the layout with the Play pane under the viewport, as in
    /// Simulate. It is drawn instead of the layout and dropped when play stops, so the layout
    /// itself (and what is saved) never has it.
    play: Option<Tree<Pane>>,
}

impl Dock {
    pub fn new(workspace: Workspace) -> Self {
        Self { workspace, tree: workspace.default_tree(), parts_view: Default::default(), dirty: None, play: None }
    }

    /// The root row (left · centre · right), when the layout still has one.
    fn row(&self) -> Option<&Linear> {
        match self.tree.tiles.get(self.tree.root?)? {
            Tile::Container(Container::Linear(l)) if l.dir == LinearDir::Horizontal && l.children.len() >= 3 => Some(l),
            _ => None,
        }
    }

    /// The left and right columns' widths, as fractions of the row.
    fn side_widths(&self) -> Option<(f32, f32)> {
        let l = self.row()?;
        let total: f32 = l.children.iter().map(|c| l.shares[*c]).sum();
        let (first, last) = (l.children[0], *l.children.last()?);
        (total > 0.0).then(|| (l.shares[first] / total, l.shares[last] / total))
    }

    /// Sets the left and right columns' widths (fractions of the row); what is between keeps its
    /// proportions. Returns whether anything changed.
    fn set_side_widths(&mut self, (left, right): (f32, f32)) -> bool {
        let Some(root) = self.tree.root else { return false };
        let Some(Tile::Container(Container::Linear(l))) = self.tree.tiles.get_mut(root) else { return false };
        if l.dir != LinearDir::Horizontal || l.children.len() < 3 {
            return false;
        }
        let total: f32 = l.children.iter().map(|c| l.shares[*c]).sum();
        let (first, last) = (l.children[0], l.children[l.children.len() - 1]);
        let middle = &l.children[1..l.children.len() - 1];
        let middle_total: f32 = middle.iter().map(|c| l.shares[*c]).sum();
        if total <= 0.0 || middle_total <= 0.0 {
            return false;
        }
        let before = (l.shares[first] / total, l.shares[last] / total);
        if (before.0 - left).abs() < 1e-4 && (before.1 - right).abs() < 1e-4 {
            return false;
        }
        let scale = (1.0 - left - right).max(0.1) * total / middle_total;
        for &c in middle {
            let s = l.shares[c] * scale;
            l.shares.set_share(c, s);
        }
        l.shares.set_share(first, left * total);
        l.shares.set_share(last, right * total);
        true
    }

    /// Draws the panes; `show` draws one pane's contents.
    pub fn ui(&mut self, ui: &mut egui::Ui, show: &mut dyn FnMut(&mut egui::Ui, Pane)) {
        let tree = self.play.as_mut().unwrap_or(&mut self.tree);
        // Tab containers are out of `tiles` while they are drawn, so which tabs are active is
        // taken before.
        let active = tree.active_tiles();
        let mut behavior = Behavior { show, edited: false, active };
        tree.ui(&mut behavior, ui);
        // What is moved in the Play copy goes with it.
        if behavior.edited && self.play.is_none() {
            self.dirty = Some(Instant::now());
        }
    }

    /// Build playing (`on`): the Play pane shows in a copy of the layout, in front, where
    /// Simulate has it (beside the Console under the viewport, or under the viewport on its own).
    /// Off: the layout as it was.
    pub fn set_play_pane(&mut self, on: bool) {
        match (on, self.play.is_some()) {
            (true, false) => {
                let mut tree = self.tree.clone();
                if tree.tiles.find_pane(&Pane::Timeline).is_none() {
                    // A tab beside what is under the viewport here (the Palette, the Console).
                    let under = [Pane::Palette, Pane::Console]
                        .into_iter()
                        .filter_map(|p| tree.tiles.find_pane(&p))
                        .find_map(|id| tree.tiles.parent_of(id))
                        .filter(|&tabs| matches!(tree.tiles.get(tabs), Some(Tile::Container(Container::Tabs(_)))));
                    match under {
                        Some(tabs) => {
                            let new = tree.tiles.insert_pane(Pane::Timeline);
                            if let Some(Tile::Container(c)) = tree.tiles.get_mut(tabs) {
                                c.add_child(new);
                            }
                        }
                        None => insert(&mut tree, Workspace::Simulate, Pane::Timeline),
                    }
                }
                tree.make_active(|_, tile| matches!(tile, Tile::Pane(Pane::Timeline)));
                self.play = Some(tree);
            }
            (false, true) => self.play = None,
            _ => {}
        }
    }

    /// Whether `pane` is open (has a tab).
    pub fn is_open(&self, pane: Pane) -> bool {
        self.tree.tiles.find_pane(&pane).is_some()
    }

    /// Opens `pane` in its default group, or brings its tab to the front.
    pub fn show(&mut self, pane: Pane) {
        if !self.is_open(pane) {
            insert(&mut self.tree, self.workspace, pane);
        }
        self.tree.make_active(|_, tile| matches!(tile, Tile::Pane(p) if *p == pane));
        self.dirty = Some(Instant::now());
    }

    /// Closes `pane` (the Viewport stays).
    pub fn hide(&mut self, pane: Pane) {
        if pane == Pane::Viewport {
            return;
        }
        if let Some(id) = self.tree.tiles.find_pane(&pane) {
            self.tree.remove_recursively(id);
            self.tree.simplify(&simplification());
            self.dirty = Some(Instant::now());
        }
    }

    pub fn reset(&mut self) {
        self.tree = self.workspace.default_tree();
        self.dirty = Some(Instant::now());
    }

    /// Shows the Parts pane's `view` here (saved with the layout).
    pub fn set_parts_view(&mut self, view: crate::parts_ui::View) {
        if self.parts_view != view {
            self.parts_view = view;
            self.dirty = Some(Instant::now());
        }
    }

    /// The layout changed more than `quiet` ago and is not saved yet.
    fn due(&self, quiet: Duration) -> bool {
        self.dirty.is_some_and(|t| t.elapsed() >= quiet)
    }
}

/// Adds `pane` to the tab group holding its default neighbours, else next to the root.
fn insert(tree: &mut Tree<Pane>, workspace: Workspace, pane: Pane) {
    let group = workspace.group_of(pane);
    let neighbour = tree.tiles.iter().find_map(|(id, tile)| match tile {
        Tile::Pane(p) if *p != pane && group.is_some() && workspace.group_of(*p) == group => Some(*id),
        _ => None,
    });
    let new = tree.tiles.insert_pane(pane);
    if let Some(parent) = neighbour.and_then(|n| tree.tiles.parent_of(n))
        && let Some(Tile::Container(c)) = tree.tiles.get_mut(parent)
    {
        c.add_child(new);
        // The editor's palette is how a part is picked: not left behind the console's tab.
        if workspace == Workspace::Parts
            && pane == Pane::Palette
            && let Container::Tabs(t) = c
        {
            t.set_active(new);
        }
        return;
    }
    let tabs = tree.tiles.insert_tab_tile(vec![new]);
    // A lone bottom pane goes under the viewport.
    if group == Some(Group::Bottom)
        && let Some(view) = tree.tiles.find_pane(&Pane::Viewport)
        && let Some(view_tabs) = tree.tiles.parent_of(view)
        && let Some(parent) = tree.tiles.parent_of(view_tabs)
    {
        let column = tree.tiles.insert_vertical_tile(vec![view_tabs, tabs]);
        if let Some(Tile::Container(c)) = tree.tiles.get_mut(parent) {
            replace_child(c, view_tabs, column);
        }
        return;
    }
    match tree.root {
        Some(root) if matches!(tree.tiles.get(root), Some(Tile::Container(Container::Linear(_)))) => {
            if let Some(Tile::Container(c)) = tree.tiles.get_mut(root) {
                c.add_child(tabs);
            }
        }
        Some(root) => {
            let row = tree.tiles.insert_horizontal_tile(vec![root, tabs]);
            tree.root = Some(row);
        }
        None => tree.root = Some(tabs),
    }
}

fn replace_child(c: &mut Container, old: TileId, new: TileId) {
    match c {
        Container::Tabs(t) => t.children.iter_mut().filter(|x| **x == old).for_each(|x| *x = new),
        Container::Linear(l) => {
            let share = l.shares[old];
            l.children.iter_mut().filter(|x| **x == old).for_each(|x| *x = new);
            l.shares.set_share(new, share);
        }
        Container::Grid(g) => {
            let i = g.children().position(|x| *x == old);
            if let Some(i) = i {
                let _ = g.replace_at(i, new);
            }
        }
    }
}

/// Makes a loaded layout fit the workspace: drops unknown, foreign and duplicate panes, adds the
/// missing ones in their default groups. Returns whether anything was repaired.
#[cfg(test)]
fn repair(tree: &mut Tree<Pane>, workspace: Workspace) -> bool {
    repair_with(tree, workspace, &|_| true)
}

/// [`repair`], adding back only the missing panes `add` picks: a saved layout's closed panes stay
/// closed, and only panes the app has gained since it was saved are added.
fn repair_with(tree: &mut Tree<Pane>, workspace: Workspace, add: &dyn Fn(Pane) -> bool) -> bool {
    let mut seen = Vec::new();
    let mut drop = Vec::new();
    for (id, tile) in tree.tiles.iter() {
        if let Tile::Pane(p) = tile {
            if workspace.group_of(*p).is_none() || seen.contains(p) {
                drop.push(*id);
            } else {
                seen.push(*p);
            }
        }
    }
    let mut repaired = !drop.is_empty();
    for id in drop {
        tree.remove_recursively(id);
    }
    tree.simplify(&simplification());
    // The viewport can't be closed: without it the layout is not this app's.
    if !seen.contains(&Pane::Viewport) {
        *tree = workspace.default_tree();
        return true;
    }
    for pane in workspace.pane_list().filter(|p| add(*p) && p.opens_by_default()) {
        if !seen.contains(&pane) {
            insert(tree, workspace, pane);
            repaired = true;
        }
    }
    repaired
}

fn simplification() -> SimplificationOptions {
    SimplificationOptions { all_panes_must_have_tabs: true, ..Default::default() }
}

struct Behavior<'a> {
    show: &'a mut dyn FnMut(&mut egui::Ui, Pane),
    edited: bool,
    active: Vec<TileId>,
}

impl egui_tiles::Behavior<Pane> for Behavior<'_> {
    fn pane_ui(&mut self, ui: &mut egui::Ui, _tile_id: TileId, pane: &mut Pane) -> UiResponse {
        let pane = *pane;
        if pane == Pane::Viewport {
            // The scene is drawn under the UI: nothing may cover it.
            (self.show)(ui, pane);
            return UiResponse::None;
        }
        // Panes get the panel colour and a margin; the gap shows the background.
        let rect = ui.max_rect();
        ui.painter().rect_filled(rect, 0.0, theme::P.panel);
        egui::Frame::new().inner_margin(egui::Margin::symmetric(10, 8)).show(ui, |ui| {
            ui.set_min_size(ui.available_size());
            if pane.scrolls_itself() {
                (self.show)(ui, pane);
            } else {
                egui::ScrollArea::vertical().auto_shrink(false).show(ui, |ui| (self.show)(ui, pane));
            }
        });
        UiResponse::None
    }

    fn tab_title_for_pane(&mut self, pane: &Pane) -> egui::WidgetText {
        pane.title().into()
    }

    /// The active tab only (keeps the tab bars short); never the viewport.
    fn is_tab_closable(&self, tiles: &Tiles<Pane>, tile_id: TileId) -> bool {
        self.active.contains(&tile_id) && !matches!(tiles.get(tile_id), Some(Tile::Pane(Pane::Viewport)))
    }

    fn on_tab_close(&mut self, _tiles: &mut Tiles<Pane>, _tile_id: TileId) -> bool {
        self.edited = true;
        true
    }

    fn on_edit(&mut self, action: egui_tiles::EditAction) {
        if action != egui_tiles::EditAction::TabSelected {
            self.edited = true;
        }
    }

    fn simplification_options(&self) -> SimplificationOptions {
        simplification()
    }

    fn tab_bar_height(&self, _style: &egui::Style) -> f32 {
        28.0
    }

    fn gap_width(&self, _style: &egui::Style) -> f32 {
        2.0
    }

    fn tab_bar_color(&self, _visuals: &egui::Visuals) -> egui::Color32 {
        theme::P.bg
    }

    fn tab_bg_color(
        &self,
        _visuals: &egui::Visuals,
        _tiles: &Tiles<Pane>,
        _tile_id: TileId,
        state: &egui_tiles::TabState,
    ) -> egui::Color32 {
        if state.active { theme::P.panel } else { theme::P.bg }
    }

    fn tab_outline_stroke(
        &self,
        _visuals: &egui::Visuals,
        _tiles: &Tiles<Pane>,
        _tile_id: TileId,
        _state: &egui_tiles::TabState,
    ) -> egui::Stroke {
        egui::Stroke::NONE
    }

    fn tab_bar_hline_stroke(&self, _visuals: &egui::Visuals) -> egui::Stroke {
        egui::Stroke::NONE
    }

    fn tab_text_color(
        &self,
        _visuals: &egui::Visuals,
        _tiles: &Tiles<Pane>,
        _tile_id: TileId,
        state: &egui_tiles::TabState,
    ) -> egui::Color32 {
        if state.active { theme::P.text } else { theme::P.text_weak }
    }

    fn resize_stroke(&self, _style: &egui::Style, state: egui_tiles::ResizeState) -> egui::Stroke {
        match state {
            egui_tiles::ResizeState::Idle => egui::Stroke::NONE,
            egui_tiles::ResizeState::Hovering => egui::Stroke::new(2.0, theme::P.accent),
            egui_tiles::ResizeState::Dragging => egui::Stroke::new(2.0, theme::P.accent_hover),
        }
    }

    fn drag_preview_color(&self, _visuals: &egui::Visuals) -> egui::Color32 {
        theme::P.accent.gamma_multiply(0.25)
    }

    fn drag_preview_stroke(&self, _visuals: &egui::Visuals) -> egui::Stroke {
        egui::Stroke::new(1.0, theme::P.accent)
    }
}

/// A layout saved under a name (Window › Layouts › Save layout as…), for one workspace.
#[derive(Clone, Serialize, Deserialize)]
pub struct Named {
    /// The workspace's key ("build", "simulate", "parts").
    pub workspace: String,
    pub name: String,
    pub tree: Tree<Pane>,
    #[serde(default)]
    pub parts_view: crate::parts_ui::View,
}

/// The Build and Simulate layouts, saved as one JSON file.
pub struct Layouts {
    pub build: Dock,
    pub simulate: Dock,
    pub parts: Dock,
    /// Layouts saved by name, in the order saved.
    pub named: Vec<Named>,
    /// The named layouts changed since they were last saved.
    named_dirty: Option<Instant>,
    /// The workspace shown last frame (see [`Layouts::track`]).
    shown: Option<Workspace>,
}

/// The Build, Simulate and Parts layouts read from the file.
type SavedTrees = (Option<Tree<Pane>>, Option<Tree<Pane>>, Option<Tree<Pane>>);

#[derive(Serialize, Deserialize)]
struct Saved {
    #[serde(default)]
    build: Option<Tree<Pane>>,
    #[serde(default)]
    simulate: Option<Tree<Pane>>,
    #[serde(default)]
    parts: Option<Tree<Pane>>,
    /// The Parts pane's view in each workspace, by its key.
    #[serde(default)]
    parts_view: std::collections::BTreeMap<String, crate::parts_ui::View>,
    #[serde(default)]
    named: Vec<Named>,
    /// The panes each workspace had when the file was saved (by key): one missing from its layout
    /// was closed and stays closed; a pane not listed is new and is added. Older files have none:
    /// every missing pane is added.
    #[serde(default)]
    known: std::collections::BTreeMap<String, Vec<Pane>>,
}

impl Layouts {
    fn file() -> PathBuf {
        crate::settings::path().with_file_name("layouts.json")
    }

    /// The default layouts, nothing loaded.
    pub fn defaults() -> Self {
        Self {
            build: Dock::new(Workspace::Build),
            simulate: Dock::new(Workspace::Simulate),
            parts: Dock::new(Workspace::Parts),
            named: Vec::new(),
            named_dirty: None,
            shown: None,
        }
    }

    /// The names of the layouts saved for `workspace`.
    pub fn names(&self, workspace: Workspace) -> Vec<String> {
        self.named.iter().filter(|n| n.workspace == workspace.key()).map(|n| n.name.clone()).collect()
    }

    /// Saves `workspace`'s layout as it is now under `name` (replacing one of that name).
    pub fn save_named(&mut self, workspace: Workspace, name: &str) {
        let name = name.trim();
        if name.is_empty() {
            return;
        }
        let dock = self.get(workspace);
        let named =
            Named { workspace: workspace.key().to_string(), name: name.to_string(), tree: dock.tree.clone(), parts_view: dock.parts_view };
        match self.named.iter_mut().find(|n| n.workspace == named.workspace && n.name == named.name) {
            Some(n) => *n = named,
            None => self.named.push(named),
        }
        self.named_dirty = Some(Instant::now());
    }

    /// Puts the layout saved as `name` in `workspace` (repaired, like one read from the file).
    pub fn apply_named(&mut self, workspace: Workspace, name: &str) -> bool {
        let Some(n) = self.named.iter().find(|n| n.workspace == workspace.key() && n.name == name).cloned() else { return false };
        let mut tree = n.tree;
        tree = Tree::new(workspace.tree_id(), tree.root.unwrap_or_else(|| tree.tiles.insert_tab_tile(Vec::new())), tree.tiles);
        repair_with(&mut tree, workspace, &|_| false);
        let dock = self.get(workspace);
        dock.tree = tree;
        dock.parts_view = n.parts_view;
        dock.dirty = Some(Instant::now());
        true
    }

    pub fn delete_named(&mut self, workspace: Workspace, name: &str) {
        self.named.retain(|n| !(n.workspace == workspace.key() && n.name == name));
        self.named_dirty = Some(Instant::now());
    }

    /// Loads the saved layouts (the defaults if there are none or they can't be read).
    pub fn load() -> Self {
        let mut layouts = Self::defaults();
        let Ok(text) = std::fs::read_to_string(Self::file()) else { return layouts };
        match Self::parse(&text) {
            Ok((build, simulate, parts)) => {
                for (dock, tree) in [(&mut layouts.build, build), (&mut layouts.simulate, simulate), (&mut layouts.parts, parts)] {
                    if let Some(tree) = tree {
                        dock.tree = tree;
                    }
                }
            }
            Err(e) => eprintln!("layouts: {}: {e}; using the default layout", Self::file().display()),
        }
        layouts.named = serde_json::from_str::<Saved>(&text).map(|s| s.named).unwrap_or_default();
        for (key, view) in Self::parse_views(&text) {
            for dock in [&mut layouts.build, &mut layouts.simulate, &mut layouts.parts] {
                if dock.workspace.key() == key {
                    dock.parts_view = view;
                }
            }
        }
        layouts
    }

    /// Parses and repairs saved layouts.
    fn parse(text: &str) -> Result<SavedTrees, serde_json::Error> {
        let saved: Saved = serde_json::from_str(text)?;
        let fix = |tree: Option<Tree<Pane>>, workspace: Workspace| {
            let known = saved.known.get(workspace.key());
            tree.map(|mut t| {
                // Ids are per workspace whatever the file says.
                t = Tree::new(workspace.tree_id(), t.root.unwrap_or_else(|| t.tiles.insert_tab_tile(Vec::new())), t.tiles);
                repair_with(&mut t, workspace, &|p| known.is_none_or(|k| !k.contains(&p)));
                t
            })
        };
        Ok((fix(saved.build, Workspace::Build), fix(saved.simulate, Workspace::Simulate), fix(saved.parts, Workspace::Parts)))
    }

    /// The Parts pane's view in each workspace (none when the file can't be read).
    fn parse_views(text: &str) -> std::collections::BTreeMap<String, crate::parts_ui::View> {
        serde_json::from_str::<Saved>(text).map(|s| s.parts_view).unwrap_or_default()
    }

    /// Called each frame with the workspace on screen: switching between Build and Simulate
    /// carries the side columns' widths over, so the view does not jump.
    pub fn track(&mut self, workspace: Workspace) {
        let from = self.shown.replace(workspace);
        let pair = |w| matches!(w, Some(Workspace::Build | Workspace::Simulate));
        if from == Some(workspace) || !pair(from) || !pair(Some(workspace)) {
            return;
        }
        let Some(widths) = self.get(from.expect("checked above")).side_widths() else { return };
        let to = self.get(workspace);
        if to.set_side_widths(widths) {
            to.dirty.get_or_insert_with(Instant::now);
        }
    }

    pub fn get(&mut self, workspace: Workspace) -> &mut Dock {
        match workspace {
            Workspace::Build => &mut self.build,
            Workspace::Simulate => &mut self.simulate,
            Workspace::Parts => &mut self.parts,
        }
    }

    /// Saves when a layout changed a second ago or more, or at once with `now` (closing).
    pub fn save_if_changed(&mut self, now: bool) {
        let quiet = if now { Duration::ZERO } else { Duration::from_secs(1) };
        let named_due = self.named_dirty.is_some_and(|t| t.elapsed() >= quiet);
        if !(self.build.due(quiet) || self.simulate.due(quiet) || self.parts.due(quiet) || named_due) {
            return;
        }
        let parts_view = [&self.build, &self.simulate, &self.parts].map(|d| (d.workspace.key(), d.parts_view)).into_iter().collect();
        let saved = SavedRef {
            build: &self.build.tree,
            simulate: &self.simulate.tree,
            parts: &self.parts.tree,
            parts_view,
            named: &self.named,
            known: known_panes(),
        };
        let written = serde_json::to_string(&saved).map_err(|e| e.to_string()).and_then(|text| {
            let file = Self::file();
            if let Some(dir) = file.parent() {
                std::fs::create_dir_all(dir).map_err(|e| e.to_string())?;
            }
            std::fs::write(&file, text).map_err(|e| e.to_string())
        });
        if let Err(e) = written {
            eprintln!("layouts: saving the panel layout: {e}");
        }
        self.build.dirty = None;
        self.simulate.dirty = None;
        self.parts.dirty = None;
        self.named_dirty = None;
    }
}

#[derive(Serialize)]
struct SavedRef<'a> {
    build: &'a Tree<Pane>,
    simulate: &'a Tree<Pane>,
    parts: &'a Tree<Pane>,
    parts_view: std::collections::BTreeMap<&'static str, crate::parts_ui::View>,
    named: &'a [Named],
    known: std::collections::BTreeMap<&'static str, Vec<Pane>>,
}

/// Every workspace's panes, as [`Saved::known`] lists them.
fn known_panes() -> std::collections::BTreeMap<&'static str, Vec<Pane>> {
    [Workspace::Build, Workspace::Simulate, Workspace::Parts].map(|w| (w.key(), w.pane_list().collect())).into_iter().collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_saved_editor_layout_gains_the_palette_in_front() {
        let mut tree = Workspace::Parts.default_tree();
        let palette = tree.tiles.find_pane(&Pane::Palette).unwrap();
        tree.remove_recursively(palette);
        tree.simplify(&simplification());
        assert!(repair(&mut tree, Workspace::Parts));
        let palette = tree.tiles.find_pane(&Pane::Palette).unwrap();
        assert!(tree.active_tiles().contains(&palette));
    }

    fn panes(tree: &Tree<Pane>) -> Vec<Pane> {
        let mut v: Vec<Pane> = tree.tiles.tiles().filter_map(|t| if let Tile::Pane(p) = t { Some(*p) } else { None }).collect();
        v.sort_by_key(|p| format!("{p:?}"));
        v
    }

    fn sorted(workspace: Workspace) -> Vec<Pane> {
        let mut v: Vec<Pane> = workspace.pane_list().filter(|p| p.opens_by_default()).collect();
        v.sort_by_key(|p| format!("{p:?}"));
        v
    }

    #[test]
    fn switching_carries_the_side_widths_over() {
        let mut layouts = Layouts::defaults();
        layouts.track(Workspace::Build);
        assert!(layouts.build.set_side_widths((0.3, 0.15)));
        layouts.track(Workspace::Simulate);
        let (l, r) = layouts.simulate.side_widths().expect("a row");
        assert!((l - 0.3).abs() < 1e-4 && (r - 0.15).abs() < 1e-4, "{l} {r}");
        // The Parts workspace keeps its own.
        layouts.track(Workspace::Parts);
        assert_ne!(layouts.parts.side_widths(), Some((0.3, 0.15)));
    }

    #[test]
    fn default_trees_hold_every_pane_once() {
        for w in [Workspace::Build, Workspace::Simulate, Workspace::Parts] {
            assert_eq!(panes(&w.default_tree()), sorted(w), "{w:?}");
        }
    }

    #[test]
    fn round_trip() {
        let saved = SavedRef {
            build: &Workspace::Build.default_tree(),
            simulate: &Workspace::Simulate.default_tree(),
            parts: &Workspace::Parts.default_tree(),
            parts_view: Default::default(),
            named: &[],
            known: Default::default(),
        };
        let text = serde_json::to_string(&saved).unwrap();
        let (b, s, p) = Layouts::parse(&text).unwrap();
        assert_eq!(panes(&b.unwrap()), sorted(Workspace::Build));
        assert_eq!(panes(&s.unwrap()), sorted(Workspace::Simulate));
        assert_eq!(panes(&p.unwrap()), sorted(Workspace::Parts));
    }

    #[test]
    fn missing_panes_are_added_to_their_group() {
        let mut tree = Workspace::Build.default_tree();
        let id = tree.tiles.find_pane(&Pane::Source).unwrap();
        tree.remove_recursively(id);
        assert!(repair(&mut tree, Workspace::Build));
        let source = tree.tiles.find_pane(&Pane::Source).unwrap();
        let parts = tree.tiles.find_pane(&Pane::Parts).unwrap();
        assert_eq!(tree.tiles.parent_of(source), tree.tiles.parent_of(parts));
    }

    #[test]
    fn lone_palette_goes_back_under_the_viewport() {
        let mut dock = Dock::new(Workspace::Build);
        let id = dock.tree.tiles.find_pane(&Pane::Palette).unwrap();
        dock.tree.remove_recursively(id);
        dock.tree.simplify(&simplification());
        assert!(!dock.is_open(Pane::Palette));
        dock.show(Pane::Palette);
        let view_tabs = dock.tree.tiles.parent_of(dock.tree.tiles.find_pane(&Pane::Viewport).unwrap()).unwrap();
        let pal_tabs = dock.tree.tiles.parent_of(dock.tree.tiles.find_pane(&Pane::Palette).unwrap()).unwrap();
        let column = dock.tree.tiles.parent_of(view_tabs).unwrap();
        assert_eq!(dock.tree.tiles.parent_of(pal_tabs), Some(column));
        assert!(matches!(dock.tree.tiles.get(column), Some(Tile::Container(Container::Linear(l))) if l.dir == LinearDir::Vertical));
    }

    #[test]
    fn unknown_foreign_and_duplicate_panes_are_dropped() {
        let mut tree = Workspace::Simulate.default_tree();
        let root = tree.root.unwrap();
        for p in [Pane::Unknown, Pane::Palette, Pane::Model] {
            let id = tree.tiles.insert_pane(p);
            let tabs = tree.tiles.insert_tab_tile(vec![id]);
            if let Some(Tile::Container(c)) = tree.tiles.get_mut(root) {
                c.add_child(tabs);
            }
        }
        assert!(repair(&mut tree, Workspace::Simulate));
        assert_eq!(panes(&tree), sorted(Workspace::Simulate));
    }

    #[test]
    fn unknown_pane_names_parse() {
        let text = serde_json::to_string(&SavedRef {
            build: &Workspace::Build.default_tree(),
            simulate: &Workspace::Simulate.default_tree(),
            parts: &Workspace::Parts.default_tree(),
            parts_view: Default::default(),
            named: &[],
            known: Default::default(),
        })
        .unwrap();
        let text = text.replace("\"Source\"", "\"SomethingNew\"");
        let (b, _, _) = Layouts::parse(&text).unwrap();
        assert_eq!(panes(&b.unwrap()), sorted(Workspace::Build));
    }

    #[test]
    fn the_parts_view_is_kept_per_workspace() {
        use crate::parts_ui::View;
        let text = serde_json::to_string(&SavedRef {
            build: &Workspace::Build.default_tree(),
            simulate: &Workspace::Simulate.default_tree(),
            parts: &Workspace::Parts.default_tree(),
            parts_view: [("simulate", View::Bodies)].into(),
            named: &[],
            known: Default::default(),
        })
        .unwrap();
        let views = Layouts::parse_views(&text);
        assert_eq!(views.get("simulate"), Some(&View::Bodies));
        assert_eq!(views.get("build"), None, "the File view unless saved otherwise");
        // A file from before the view was saved.
        let old = text.replace(r#","parts_view":{"simulate":"Bodies"}"#, "");
        assert_ne!(old, text);
        assert!(Layouts::parse_views(&old).is_empty());
    }

    #[test]
    fn a_named_layout_is_saved_applied_and_deleted() {
        let mut layouts = Layouts::defaults();
        layouts.build.hide(Pane::Source);
        assert!(!layouts.build.is_open(Pane::Source));
        layouts.save_named(Workspace::Build, " Small screen ");
        assert_eq!(layouts.names(Workspace::Build), ["Small screen"]);
        assert!(layouts.names(Workspace::Simulate).is_empty(), "per workspace");
        layouts.build.reset();
        assert!(layouts.build.is_open(Pane::Source));
        assert!(layouts.apply_named(Workspace::Build, "Small screen"));
        assert!(!layouts.build.is_open(Pane::Source));
        assert!(!layouts.apply_named(Workspace::Simulate, "Small screen"));
        // Through the file.
        let text = serde_json::to_string(&SavedRef {
            build: &layouts.build.tree,
            simulate: &layouts.simulate.tree,
            parts: &layouts.parts.tree,
            parts_view: Default::default(),
            named: &layouts.named,
            known: known_panes(),
        })
        .unwrap();
        let back: Saved = serde_json::from_str(&text).unwrap();
        assert_eq!(back.named.len(), 1);
        layouts.delete_named(Workspace::Build, "Small screen");
        assert!(layouts.names(Workspace::Build).is_empty());
    }

    #[test]
    fn a_closed_pane_stays_closed_and_a_new_one_is_added() {
        let mut build = Workspace::Build.default_tree();
        let id = build.tiles.find_pane(&Pane::Source).unwrap();
        build.remove_recursively(id);
        let text = |known| {
            serde_json::to_string(&SavedRef {
                build: &build,
                simulate: &Workspace::Simulate.default_tree(),
                parts: &Workspace::Parts.default_tree(),
                parts_view: Default::default(),
                named: &[],
                known,
            })
            .unwrap()
        };
        // Closed when saved: stays closed.
        let (b, _, _) = Layouts::parse(&text(known_panes())).unwrap();
        assert!(b.unwrap().tiles.find_pane(&Pane::Source).is_none());
        // Not known when saved (a newer pane): added.
        let mut older = known_panes();
        older.get_mut("build").unwrap().retain(|p| *p != Pane::Source);
        let (b, _, _) = Layouts::parse(&text(older)).unwrap();
        assert!(b.unwrap().tiles.find_pane(&Pane::Source).is_some());
        // A file from before: every pane comes back.
        let (b, _, _) = Layouts::parse(&text(Default::default())).unwrap();
        assert!(b.unwrap().tiles.find_pane(&Pane::Source).is_some());
    }

    #[test]
    fn the_viewport_cannot_be_hidden() {
        let mut dock = Dock::new(Workspace::Build);
        dock.hide(Pane::Viewport);
        assert!(dock.is_open(Pane::Viewport));
    }

    #[test]
    fn corrupt_file_is_an_error() {
        assert!(Layouts::parse("{ not json").is_err());
    }
}

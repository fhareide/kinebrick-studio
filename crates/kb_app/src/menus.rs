//! What is in the menus: one list, shown by the window's own menu bar ([`show`]) or, on a Mac, by the
//! system's at the top of the screen ([`to_system`]). Choosing an entry gives its [`Pick`].

use crate::dock::{self, Pane, Workspace};
use crate::keymap::{Chord, Cmd, Keymap};
use crate::kit::{self, MenuItem, icon};
use crate::view::{self, ModelView};
use crate::{UiActions, UiData, examples, follow_cam, help, path_draw, settings, short_folder, tour, tutorial_editor};
use help::HelpExt;
use std::path::PathBuf;
use std::rc::Rc;

/// What a menu entry does.
#[derive(Debug, Clone, PartialEq)]
pub enum Pick {
    New,
    Open,
    CloseTab,
    Recent(PathBuf),
    ClearRecent,
    Example(PathBuf),
    Append,
    Save,
    SaveAs,
    SaveExample,
    ExportClean,
    Compare,
    Undo,
    Redo,
    Drive,
    KeepPose,
    Freeze,
    Settings,
    SnapTuning,
    UiScale(f32),
    FrameSelected,
    FrameAll,
    FullScreen,
    Follow(follow_cam::Act),
    Path(path_draw::Act),
    PartsMode(bool),
    Pane(Pane),
    Layout(String),
    SaveLayout,
    DeleteLayout(String),
    ResetLayout,
    Render,
    Manual,
    Shortcuts,
    Tutorial(String),
    NewTutorial,
    EditTutorial(String),
    Report,
    Updates,
    About,
}

impl Pick {
    /// Does it, by what the frame's end carries out; the layouts change at once.
    pub fn run(self, ctx: &egui::Context, act: &mut UiActions, layouts: &mut dock::Layouts, workspace: Workspace) {
        match self {
            Pick::Pane(p) => {
                let dock = layouts.get(workspace);
                if dock.is_open(p) {
                    dock.hide(p);
                } else {
                    dock.show(p);
                }
            }
            Pick::Layout(name) => {
                layouts.apply_named(workspace, &name);
            }
            Pick::SaveLayout => {
                ctx.data_mut(|d| d.insert_temp(crate::layout_name_id(), String::new()));
            }
            Pick::DeleteLayout(name) => {
                layouts.delete_named(workspace, &name);
            }
            Pick::ResetLayout => layouts.get(workspace).reset(),
            other => other.act(act),
        }
    }

    /// The same for the entries that need no layouts (the others do nothing).
    pub fn act(self, act: &mut UiActions) {
        match self {
            Pick::New => act.new_model = true,
            Pick::Open => act.open_dialog = true,
            Pick::CloseTab => act.tab_close_front = true,
            Pick::Recent(p) => act.open_recent = Some(p),
            Pick::ClearRecent => act.clear_recent = true,
            Pick::Example(p) => act.open_example = Some(p),
            Pick::Append => act.append_dialog = true,
            Pick::Save => act.save = true,
            Pick::SaveAs => act.save_as = true,
            Pick::SaveExample => act.save_example = true,
            Pick::ExportClean => act.export_clean = true,
            Pick::Compare => act.compare_dialog = true,
            Pick::Undo => act.undo = true,
            Pick::Redo => act.redo = true,
            Pick::Drive => act.toggle_drive = true,
            Pick::KeepPose => act.keep_pose = true,
            Pick::Freeze => act.freeze_model = true,
            Pick::Settings => act.open_settings = true,
            Pick::SnapTuning => act.toggle_snap_tuning = true,
            Pick::UiScale(s) => act.set_ui_scale = Some(s),
            Pick::FrameSelected => act.frame_selected = true,
            Pick::FrameAll => act.frame_all = true,
            Pick::FullScreen => act.full_screen = true,
            Pick::Follow(a) => act.follow = Some(a),
            Pick::Path(a) => act.path = Some(a),
            Pick::PartsMode(on) => act.parts_mode = Some(on),
            Pick::Render => act.open_render = true,
            Pick::Manual => help::open(None),
            Pick::Shortcuts => help::open(Some(help::SHORTCUTS)),
            Pick::Tutorial(id) => act.start_tutorial = Some(id),
            Pick::NewTutorial => act.new_tutorial = true,
            Pick::EditTutorial(id) => act.edit_tutorial = Some(id),
            Pick::Report => act.report_problem = true,
            Pick::Updates => act.check_updates = true,
            Pick::About => act.about = true,
            Pick::Pane(_) | Pick::Layout(_) | Pick::SaveLayout | Pick::DeleteLayout(_) | Pick::ResetLayout => {}
        }
    }
}

#[derive(Debug, Clone)]
pub enum Entry {
    Item(Item),
    Line,
    /// A small title over the entries below it.
    Head(String),
    /// A submenu: its row, and what is in it.
    Sub(Row, Vec<Entry>),
}

#[derive(Debug, Clone)]
pub struct Item {
    pick: Pick,
    row: Row,
    key: Option<Cmd>,
    check: Option<bool>,
}

/// How an entry reads.
#[derive(Debug, Clone, Default)]
pub struct Row {
    label: String,
    icon: Option<&'static str>,
    /// Weak text after the label.
    weak: Option<String>,
    /// Why it can't be chosen now (`None`: it can).
    off: Option<String>,
    tip: Option<String>,
    /// Its page in the manual.
    help: Option<&'static str>,
}

impl Row {
    fn new(label: impl Into<String>) -> Self {
        Self { label: label.into(), ..Self::default() }
    }
    fn icon(mut self, icon: &'static str) -> Self {
        self.icon = Some(icon);
        self
    }
    fn enabled(mut self, on: bool, why: impl Into<String>) -> Self {
        self.off = (!on).then(|| why.into());
        self
    }
    fn tip(mut self, tip: impl Into<String>) -> Self {
        self.tip = Some(tip.into());
        self
    }
    fn sub(self, entries: Vec<Entry>) -> Entry {
        Entry::Sub(self, entries)
    }
    fn widget(&self) -> MenuItem<'static> {
        let mut m = MenuItem::new(self.label.clone()).enabled(self.off.is_none());
        if let Some(i) = self.icon {
            m = m.icon(i);
        }
        if let Some(w) = &self.weak {
            m = m.weak(w.clone());
        }
        if let Some(w) = &self.off {
            m = m.why(w.clone());
        }
        if let Some(t) = &self.tip {
            m = m.tip(t.clone());
        }
        m
    }
}

fn item(pick: Pick, label: impl Into<String>) -> Item {
    Item { pick, row: Row::new(label), key: None, check: None }
}

impl Item {
    fn icon(mut self, icon: &'static str) -> Self {
        self.row = self.row.icon(icon);
        self
    }
    fn key(mut self, cmd: Cmd) -> Self {
        self.key = Some(cmd);
        self
    }
    fn check(mut self, on: bool) -> Self {
        self.check = Some(on);
        self
    }
    fn weak(mut self, text: impl Into<String>) -> Self {
        self.row.weak = Some(text.into());
        self
    }
    fn enabled(mut self, on: bool, why: impl Into<String>) -> Self {
        self.row = self.row.enabled(on, why);
        self
    }
    fn tip(mut self, tip: impl Into<String>) -> Self {
        self.row = self.row.tip(tip);
        self
    }
    fn help(mut self, topic: &'static str) -> Self {
        self.row.help = Some(topic);
        self
    }
}

impl From<Item> for Entry {
    fn from(i: Item) -> Self {
        Entry::Item(i)
    }
}

/// The menus of the bar, in their order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Menu {
    File,
    Edit,
    View,
    Window,
    Render,
    Help,
}

impl Menu {
    pub const ALL: [Menu; 6] = [Menu::File, Menu::Edit, Menu::View, Menu::Window, Menu::Render, Menu::Help];

    pub const fn name(self) -> &'static str {
        match self {
            Menu::File => "File",
            Menu::Edit => "Edit",
            Menu::View => "View",
            Menu::Window => "Window",
            Menu::Render => "Render",
            Menu::Help => "Help",
        }
    }
}

/// What the entries depend on.
pub struct Now<'a> {
    pub d: &'a UiData,
    pub model: Option<&'a ModelView>,
    pub parts_mode: bool,
    pub drive_mode: bool,
    /// Undo and redo step through the drives.
    pub driving: bool,
    pub unsaved: bool,
    pub can_drive: bool,
    pub can_undo: bool,
    pub can_redo: bool,
    pub can_keep: bool,
    pub workspace: Workspace,
    /// The workspace's panes, and whether each is open.
    pub panes: Vec<(Pane, bool)>,
    /// The layouts saved for the workspace.
    pub layouts: Vec<String>,
}

const NO_MODEL: &str = "Open a model first";

impl Now<'_> {
    pub fn entries(&self, menu: Menu) -> Vec<Entry> {
        match menu {
            Menu::File => self.file(),
            Menu::Edit => self.edit(),
            Menu::View => self.view(),
            Menu::Window => self.window(),
            Menu::Render => {
                vec![item(Pick::Render, "Render…").icon(icon::IMAGE).enabled(self.model.is_some(), NO_MODEL).help("render").into()]
            }
            Menu::Help => self.help(),
        }
    }

    fn file(&self) -> Vec<Entry> {
        let open = self.model.is_some();
        let mut out = vec![
            item(Pick::New, "New").icon(icon::FILE_PLUS).key(Cmd::New).help("open-save").into(),
            item(Pick::Open, "Open…").icon(icon::FOLDER_OPEN).key(Cmd::Open).into(),
            item(Pick::CloseTab, "Close tab").icon(icon::X).key(Cmd::CloseTab).help("open-save").into(),
            self.recent(),
            self.examples(),
            item(Pick::Append, "Append model…")
                .icon(icon::APPEND)
                .enabled(open, NO_MODEL)
                .tip("Add another model's parts to this one, where they were built; they come selected, so G moves them")
                .help("open-save")
                .into(),
            Entry::Line,
            item(Pick::Save, "Save")
                .icon(icon::FLOPPY_DISK)
                .key(Cmd::Save)
                .enabled(self.unsaved, if open { "No changes to save" } else { NO_MODEL })
                .tip("Write the changes into the model file")
                .into(),
            item(Pick::SaveAs, "Save as…")
                .key(Cmd::SaveAs)
                .enabled(open, NO_MODEL)
                .tip("Save under a new name; the model then goes by it")
                .into(),
        ];
        if self.d.developer && examples::source_folder().is_some() {
            out.push(
                item(Pick::SaveExample, "Save as example…")
                    .enabled(open, NO_MODEL)
                    .tip("Developer mode: save into data/examples in the checkout, over the example this is a copy of")
                    .help("open-save")
                    .into(),
            );
        }
        out.extend([
            item(Pick::ExportClean, "Export clean LDraw…").icon(icon::EXPORT).enabled(open, NO_MODEL).help("export-clean").into(),
            Entry::Line,
            item(Pick::Compare, "Compare with…").icon(icon::DIFF).enabled(open, NO_MODEL).help("compare").into(),
        ]);
        out
    }

    fn recent(&self) -> Entry {
        let file = |path: &PathBuf| -> Entry {
            let name = path.file_name().map_or_else(|| path.display().to_string(), |n| n.to_string_lossy().into_owned());
            // The folder shortened from the front (the whole path is the tip), so a deep one leaves
            // the name room on one line.
            let folder = path.parent().map(|p| short_folder(p, 40)).unwrap_or_default();
            item(Pick::Recent(path.clone()), name)
                .weak(folder)
                .enabled(path.exists(), format!("{} (not found)", path.display()))
                .tip(path.display().to_string())
                .into()
        };
        let mut list: Vec<Entry> = self.d.recent.iter().map(file).collect();
        list.extend([Entry::Line, item(Pick::ClearRecent, "Clear the list").into()]);
        Row::new("Open recent").icon(icon::RECENT).enabled(!self.d.recent.is_empty(), "No models opened yet").sub(list)
    }

    fn examples(&self) -> Entry {
        let rows = |list: &[examples::Example]| -> Vec<Entry> {
            list.iter().map(|e| item(Pick::Example(e.path.clone()), &e.label).tip(&e.about).into()).collect()
        };
        let mut list = rows(&examples::list());
        let mechanisms = rows(&examples::mechanisms_list());
        let ours = if self.d.developer { rows(&examples::developer_list()) } else { Vec::new() };
        let any = !list.is_empty() || !ours.is_empty();
        if !mechanisms.is_empty() {
            list.push(Row::new("Mechanisms").tip("One small model per kind of mechanism the app simulates").sub(mechanisms));
        }
        if !ours.is_empty() {
            list.extend([Entry::Line, Entry::Head("Developer".into())]);
            list.extend(ours);
        }
        Row::new("Examples")
            .enabled(any, "No examples were installed with the app")
            .tip("Small models to open and run; each opens as a copy of its own")
            .sub(list)
    }

    fn edit(&self) -> Vec<Entry> {
        let step = |what: &str, label: Option<String>| match label {
            _ if self.driving => format!("{what} drive"),
            Some(l) => format!("{what} {l}"),
            None => what.to_string(),
        };
        let undo = step("Undo", self.model.and_then(|m| m.model.editor.undo_label()).map(|l| l.to_string()));
        let redo = step("Redo", self.model.and_then(|m| m.model.editor.redo_label()).map(|l| l.to_string()));
        let mut out = vec![
            item(Pick::Undo, undo).icon(icon::UNDO).key(Cmd::Undo).enabled(self.can_undo, "Nothing to undo").into(),
            item(Pick::Redo, redo).icon(icon::REDO).key(Cmd::Redo).enabled(self.can_redo, "Nothing to redo").into(),
            Entry::Line,
            item(Pick::Drive, "Drive mode")
                .icon(icon::DRIVE)
                .check(self.drive_mode)
                .key(Cmd::Drive)
                .enabled(self.can_drive, "Nothing to drive: the model has no motor or crank that turns")
                .help("drive-mode")
                .into(),
            item(Pick::KeepPose, "Keep pose")
                .key(Cmd::KeepPose)
                .enabled(self.can_keep, "Drive the model to a pose first")
                .help("drive-mode")
                .into(),
            item(Pick::Freeze, "Freeze model")
                .key(Cmd::FreezeModel)
                .enabled(self.model.is_some_and(view::ModelView::can_freeze), "Simulate balls or play the model first")
                .tip("Keep the model as it is now: every part where it has moved to, and the running balls as parts (one undo step)")
                .help("freeze-model")
                .into(),
            Entry::Line,
            item(Pick::Settings, "Settings…").icon(icon::GEAR).help("settings").into(),
        ];
        if self.d.developer {
            out.push(item(Pick::SnapTuning, "Snap tuning").tip("Developer mode: adjust snapping live").into());
        }
        out
    }

    /// The UI's zoom, framing the model and, in developer mode (or while it is open, to leave it),
    /// the connector editor.
    fn view(&self) -> Vec<Entry> {
        let scale = self.d.ui_scale;
        let (min, max) = (settings::UI_SCALES[0], settings::UI_SCALES[settings::UI_SCALES.len() - 1]);
        let mut out = vec![
            item(Pick::UiScale(settings::ui_scale_step(scale, true)), "Zoom UI in")
                .icon(icon::ZOOM_IN)
                .key(Cmd::UiBigger)
                .enabled(scale < max - 0.001, "The UI is at its largest")
                .help("ui-size")
                .into(),
            item(Pick::UiScale(settings::ui_scale_step(scale, false)), "Zoom UI out")
                .icon(icon::ZOOM_OUT)
                .key(Cmd::UiSmaller)
                .enabled(scale > min + 0.001, "The UI is at its smallest")
                .help("ui-size")
                .into(),
            item(Pick::UiScale(1.0), format!("Reset UI zoom ({:.0}%)", scale * 100.0))
                .key(Cmd::UiScaleReset)
                .enabled((scale - 1.0).abs() > 0.001, "The UI is at 100%")
                .help("ui-size")
                .into(),
            Entry::Line,
            item(Pick::FrameSelected, "Frame selected")
                .icon(icon::FRAME)
                .key(Cmd::FrameAll)
                .enabled(self.model.is_some_and(|m| !m.selection.is_empty()), "Select the parts first")
                .tip("Brings the selected parts to the middle of the view, and the view then turns round them")
                .help("view-camera")
                .into(),
            item(Pick::FrameAll, "Frame all").icon(icon::FRAME).key(Cmd::FrameAll).help("view-camera").into(),
        ];
        out.insert(3, item(Pick::FullScreen, "Full screen").key(Cmd::FullScreen).check(self.d.full_screen).help("workspace").into());
        if self.model.is_some() && !self.parts_mode {
            out.extend(camera(self.model, self.d));
        }
        if self.d.developer || self.parts_mode {
            out.push(Entry::Line);
            out.push(
                item(Pick::PartsMode(!self.parts_mode), "Connector editor")
                    .icon(icon::CODE)
                    .check(self.parts_mode)
                    .help("connector-editor")
                    .into(),
            );
        }
        out
    }

    /// The workspace's panes, ticked while open (the Viewport always is, so it is not listed), and
    /// its layouts: the ones saved by name, Save layout as…, Delete and Reset to default.
    fn window(&self) -> Vec<Entry> {
        let mut out = vec![Entry::Head(format!("Panes · {}", self.workspace.title()))];
        let panes = self.panes.iter().filter(|(p, _)| *p != Pane::Viewport);
        out.extend(panes.map(|&(p, open)| item(Pick::Pane(p), p.title()).check(open).help("workspace").into()));
        out.extend([Entry::Line, Entry::Head("Layouts".into())]);
        out.extend(
            self.layouts
                .iter()
                .map(|n| item(Pick::Layout(n.clone()), n).icon(icon::LAYOUT).tip("Use this layout").help("workspace").into()),
        );
        out.extend([
            item(Pick::SaveLayout, "Save layout as…").help("workspace").into(),
            Row::new("Delete")
                .enabled(!self.layouts.is_empty(), "No layouts saved yet")
                .sub(self.layouts.iter().map(|n| item(Pick::DeleteLayout(n.clone()), n).into()).collect()),
            item(Pick::ResetLayout, "Reset to default").icon(icon::UNDO).help("workspace").into(),
        ]);
        out
    }

    fn help(&self) -> Vec<Entry> {
        let tutorials = tour::Tour::list();
        let author = tutorial_editor::available();
        let mut list: Vec<Entry> = tutorials
            .iter()
            .map(|(id, r)| item(Pick::Tutorial(id.clone()), tour::name(&r.title)).tip(&r.summary).help("tutorials").into())
            .collect();
        // Making tutorials: for the app's authors, in a source checkout.
        if author {
            let edit = tutorials
                .iter()
                .map(|(id, r)| item(Pick::EditTutorial(id.clone()), tour::name(&r.title)).tip(format!("data/tutorials/{id}.ron")).into());
            list.extend([
                Entry::Line,
                item(Pick::NewTutorial, "New tutorial…")
                    .icon(icon::RECORD)
                    .enabled(self.model.is_some(), "Open the model it starts from first")
                    .tip("A tutorial starting from this model as it is now, made by doing it")
                    .into(),
                Row::new("Edit tutorial").enabled(!tutorials.is_empty(), "No tutorials in data/tutorials").sub(edit.collect()),
            ]);
        }
        vec![
            item(Pick::Manual, "Manual").icon(icon::BOOK).key(Cmd::Manual).into(),
            item(Pick::Shortcuts, "Keyboard shortcuts").icon(icon::KEYBOARD).into(),
            Row::new("Tutorials").icon(icon::PLAY).enabled(!tutorials.is_empty() || author, "No tutorials in data/tutorials").sub(list),
            item(Pick::Report, "Report a problem…").icon(icon::BUG).help("report-problem").into(),
            item(Pick::Updates, "Check for updates").icon(icon::ARROW_UP).help("updates").into(),
            Entry::Line,
            item(Pick::About, "About Kinebrick Studio").icon(icon::INFO).into(),
        ]
    }
}

/// The follow camera's entries, and the floor path tool: in the View menu and the view's own.
pub fn camera(model: Option<&ModelView>, d: &UiData) -> Vec<Entry> {
    use follow_cam::Act;
    let following = d.follow.as_ref();
    let one = model.is_some_and(|m| m.selected.is_some());
    let label = following.map_or("Follow selected part".to_string(), |(name, _)| format!("Following {name}"));
    let turn = following.is_some_and(|f| f.1);
    let drawing = model.is_some_and(|m| m.path_draw.is_some());
    vec![
        Entry::Head("Camera".into()),
        item(Pick::Follow(if following.is_some() { Act::Off } else { Act::Toggle }), label)
            .key(Cmd::Follow)
            .check(following.is_some())
            .enabled(following.is_some() || one, "Select the part to follow first")
            .tip("The camera goes along with the part while the model plays. Orbit, pan and zoom still work. Click again to stop.")
            .help("follow-camera")
            .into(),
        item(Pick::Follow(Act::Turn(!turn)), "Turn with it")
            .check(turn)
            .enabled(following.is_some(), "Follow a part first")
            .tip("The view also turns as the part turns, so it stays behind a car going round a bend")
            .help("follow-camera")
            .into(),
        item(Pick::Path(path_draw::Act::Draw(!drawing)), "Draw floor path")
            .check(drawing)
            .enabled(model.is_some_and(|m| m.model.conn.is_some()), NO_MODEL)
            .tip("Click points on the floor for a vehicle on the floor to keep to: drag one to move it, right-click to take it away")
            .help("floor")
            .into(),
    ]
}

/// These entries in a menu of the window. Gives the one clicked.
pub fn show(ui: &mut egui::Ui, entries: &[Entry], keys: &Keymap) -> Option<Pick> {
    let mut picked = None;
    for e in entries {
        match e {
            Entry::Line => kit::menu_sep(ui),
            Entry::Head(t) => kit::menu_header(ui, t),
            Entry::Sub(row, entries) => {
                row.widget().submenu(ui, |ui| picked = show(ui, entries, keys).or(picked.take()));
            }
            Entry::Item(i) => {
                let mut m = i.row.widget().key(i.key.map(|c| keys.label(c).unwrap_or_default()).unwrap_or_default());
                if let Some(on) = i.check {
                    m = m.check(on);
                }
                let resp = m.show(ui);
                let resp = match i.row.help {
                    Some(topic) => resp.help(topic),
                    None => resp,
                };
                if resp.clicked() {
                    picked = Some(i.pick.clone());
                }
            }
        }
    }
    picked
}

/// The same entries for the Mac's menu bar; `off`: none can be chosen (a dialog is in front).
pub fn to_system(entries: Vec<Entry>, keys: &Keymap, off: bool) -> Vec<kb_mac_menu::Entry> {
    use kb_mac_menu::Entry as Sys;
    let entry = |e: Entry| match e {
        Entry::Line => Sys::Line,
        Entry::Head(t) => Sys::Head(t),
        Entry::Sub(row, entries) => {
            Sys::Sub { label: row.label, enabled: !off && row.off.is_none(), entries: to_system(entries, keys, off) }
        }
        Entry::Item(i) => Sys::Item(kb_mac_menu::Item {
            pick: Rc::new(i.pick),
            label: i.row.label,
            key: i.key.and_then(|c| keys.keys(c).first()).and_then(system_key),
            enabled: !off && i.row.off.is_none(),
            checked: i.check == Some(true),
            tip: i.row.off.or(i.row.tip),
        }),
    };
    entries.into_iter().map(entry).collect()
}

/// A key as the Mac's menus name it (`None`: one they can't show).
fn system_key(c: &Chord) -> Option<kb_mac_menu::Key> {
    use egui::Key;
    let key = match c.key {
        Key::ArrowUp => '\u{f700}',
        Key::ArrowDown => '\u{f701}',
        Key::ArrowLeft => '\u{f702}',
        Key::ArrowRight => '\u{f703}',
        Key::Delete => '\u{f728}',
        Key::Home => '\u{f729}',
        Key::End => '\u{f72b}',
        Key::PageUp => '\u{f72c}',
        Key::PageDown => '\u{f72d}',
        Key::Backspace => '\u{8}',
        Key::Tab => '\t',
        Key::Enter => '\r',
        Key::Escape => '\u{1b}',
        Key::Space => ' ',
        Key::Minus => '-',
        k => {
            let name = k.symbol_or_name();
            let mut chars = name.chars();
            match (chars.next()?, chars.as_str()) {
                (one, "") => one.to_ascii_lowercase(),
                // F1 to F35 follow each other.
                ('F', n) => char::from_u32(0xf703 + n.parse::<u32>().ok()?)?,
                _ => return None,
            }
        }
    };
    Some(kb_mac_menu::Key { key, cmd: c.ctrl, shift: c.shift, alt: c.alt })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_are_named_as_the_mac_does() {
        let key = |text: &str| system_key(&Chord::parse(text).unwrap()).map(|k| (k.key, k.cmd, k.shift, k.alt));
        assert_eq!(key("Ctrl+Shift+S"), Some(('s', true, true, false)));
        assert_eq!(key("Ctrl+0"), Some(('0', true, false, false)));
        assert_eq!(key("Ctrl++"), Some(('+', true, false, false)));
        assert_eq!(system_key(&Chord::ctrl(egui::Key::Minus)).map(|k| k.key), Some('-'));
        assert_eq!(key("Alt+F"), Some(('f', false, false, true)));
        assert_eq!(key("F1"), Some(('\u{f704}', false, false, false)));
    }

    #[test]
    fn system_entries_keep_state_and_pick() {
        let keys = Keymap::default();
        let list = || {
            vec![
                item(Pick::Save, "Save").key(Cmd::Save).enabled(false, "No changes to save").tip("Write").into(),
                Row::new("Panes").sub(vec![item(Pick::Drive, "Drive").check(true).into()]),
            ]
        };
        let sys = to_system(list(), &keys, false);
        let [kb_mac_menu::Entry::Item(save), kb_mac_menu::Entry::Sub { enabled: true, entries, .. }] = sys.as_slice() else {
            panic!("{sys:?}")
        };
        assert!(!save.enabled && !save.checked);
        assert_eq!(save.tip.as_deref(), Some("No changes to save"));
        assert_eq!(save.pick.downcast_ref::<Pick>(), Some(&Pick::Save));
        assert!(matches!(entries.as_slice(), [kb_mac_menu::Entry::Item(i)] if i.enabled && i.checked));
        // With a dialog in front nothing can be chosen, in submenus either.
        let sys = to_system(list(), &keys, true);
        assert!(matches!(&sys[1], kb_mac_menu::Entry::Sub { enabled: false, entries, .. }
            if matches!(entries.as_slice(), [kb_mac_menu::Entry::Item(i)] if !i.enabled)));
    }
}

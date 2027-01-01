//! The keymap (S12 §8): which keys run the app's commands and pick its tools, rebindable in
//! Settings. The default is Studio-like (Studio's file and edit keys: Ctrl+N/O/S, Ctrl+Z/Y,
//! Ctrl+C/X/V, Ctrl+D, Del, Ctrl+A; F frames), with Blender's G for moving, R for turning on the joint, and
//! its H, Shift+H and Alt+H for hiding, and its select-linked keys: L and Shift+L over a part
//! add and remove it with everything linked to it, Ctrl+L grows the selection that way. X-ray is Alt+X because plain X locks the axis in a G.
//! `keymap.ron`, beside `settings.ron`, holds only the commands whose keys were changed: each takes
//! the keys listed (`[]` unbinds it), the rest keep the default, so a newer default reaches the
//! commands not touched.
//!
//! Not in the keymap: the keys inside a running G or tool drag (X Y Z, digits, `[ ]`, C, P), placing (Tab,
//! the arrows), Enter and Esc to keep or put back, and the clipboard (the system's own keys).

use std::collections::BTreeMap;

/// A key with the modifiers that must be held with it (exactly: Ctrl+S is not Ctrl+Shift+S). Ctrl
/// is the command key (Cmd on macOS).
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub struct Chord {
    pub ctrl: bool,
    pub shift: bool,
    pub alt: bool,
    pub key: egui::Key,
}

impl Chord {
    pub const fn new(key: egui::Key) -> Self {
        Self { ctrl: false, shift: false, alt: false, key }
    }
    pub const fn ctrl(key: egui::Key) -> Self {
        Self { ctrl: true, ..Self::new(key) }
    }
    pub const fn shift(key: egui::Key) -> Self {
        Self { shift: true, ..Self::new(key) }
    }
    pub const fn alt(key: egui::Key) -> Self {
        Self { alt: true, ..Self::new(key) }
    }
    pub const fn ctrl_shift(key: egui::Key) -> Self {
        Self { ctrl: true, shift: true, ..Self::new(key) }
    }

    /// Reads "Ctrl+Shift+S", "Del", "]" (key names as egui has them).
    pub fn parse(text: &str) -> Option<Self> {
        let mut c = Self::new(egui::Key::A);
        let parts: Vec<&str> = text.split('+').map(str::trim).collect();
        // "Ctrl++" is Ctrl and the plus key.
        let (mods, key) = match parts.as_slice() {
            [.., "", ""] => (&parts[..parts.len() - 2], "+"),
            [mods @ .., key] => (mods, *key),
            [] => return None,
        };
        for m in mods {
            match m.to_ascii_lowercase().as_str() {
                "ctrl" | "cmd" | "command" => c.ctrl = true,
                "shift" => c.shift = true,
                "alt" | "option" => c.alt = true,
                _ => return None,
            }
        }
        c.key = egui::Key::from_name(key).or_else(|| match key.to_ascii_lowercase().as_str() {
            "del" => Some(egui::Key::Delete),
            "esc" => Some(egui::Key::Escape),
            _ => None,
        })?;
        Some(c)
    }

    /// As shown and saved: "Ctrl+Shift+S", "]".
    pub fn label(&self) -> String {
        let mut s = String::new();
        for (on, name) in [(self.ctrl, "Ctrl+"), (self.shift, "Shift+"), (self.alt, "Alt+")] {
            if on {
                s.push_str(name);
            }
        }
        s.push_str(match self.key {
            egui::Key::Delete => "Del",
            egui::Key::Escape => "Esc",
            k => k.symbol_or_name(),
        });
        s
    }

    /// Pressed this frame, with exactly its modifiers. A key typed with Shift on some keyboards
    /// (`+` on a US one) also counts with Shift held, unless Shift is part of the chord.
    pub fn pressed(&self, i: &egui::InputState) -> bool {
        let shifted = !self.shift && matches!(self.key, egui::Key::Plus);
        i.key_pressed(self.key)
            && i.modifiers.command == self.ctrl
            && (i.modifiers.shift == self.shift || shifted)
            && i.modifiers.alt == self.alt
    }
}

macro_rules! commands {
    ($($cmd:ident, $id:literal, $group:literal, $label:literal, [$($chord:expr),*];)*) => {
        /// What a key can run.
        #[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash)]
        pub enum Cmd {
            $($cmd,)*
        }

        impl Cmd {
            pub const ALL: &[Cmd] = &[$(Cmd::$cmd,)*];

            /// The name in `keymap.ron`.
            pub fn id(self) -> &'static str {
                match self {
                    $(Cmd::$cmd => $id,)*
                }
            }

            /// Where it is listed in Settings, and what it reads as there.
            pub fn group(self) -> &'static str {
                match self {
                    $(Cmd::$cmd => $group,)*
                }
            }

            pub fn label(self) -> &'static str {
                match self {
                    $(Cmd::$cmd => $label,)*
                }
            }

            fn default_keys(self) -> Vec<Chord> {
                use egui::Key::*;
                #[allow(unused_imports)]
                use Chord as C;
                match self {
                    $(Cmd::$cmd => vec![$($chord),*],)*
                }
            }

            pub fn from_id(id: &str) -> Option<Cmd> {
                Cmd::ALL.iter().copied().find(|c| c.id() == id)
            }
        }
    };
}

commands! {
    New, "new", "File", "New model", [C::ctrl(N)];
    Open, "open", "File", "Open…", [C::ctrl(O)];
    Save, "save", "File", "Save", [C::ctrl(S)];
    SaveAs, "save_as", "File", "Save as…", [C::ctrl_shift(S)];
    NextTab, "next_tab", "File", "Next tab", [C::ctrl(PageDown)];
    PreviousTab, "previous_tab", "File", "Previous tab", [C::ctrl(PageUp)];
    CloseTab, "close_tab", "File", "Close tab", [C::ctrl(W)];
    Undo, "undo", "Edit", "Undo", [C::ctrl(Z)];
    Redo, "redo", "Edit", "Redo", [C::ctrl(Y), C::ctrl_shift(Z)];
    Delete, "delete", "Edit", "Delete", [C::new(Delete), C::new(Backspace)];
    Duplicate, "duplicate", "Edit", "Duplicate", [C::ctrl(D)];
    MakeSubmodel, "make_submodel", "Edit", "Make submodel", [C::ctrl(G)];
    ReleaseSubmodel, "release_submodel", "Edit", "Release submodel", [C::ctrl(U)];
    Replace, "replace", "Edit", "Replace the selected part with the palette's", [C::shift(R)];
    SelectAll, "select_all", "Select", "Select all", [C::ctrl(A)];
    SelectNone, "select_none", "Select", "Select none", [C::new(Escape)];
    SelectAttached, "select_attached", "Select", "Attached (rigidly)", [C::new(A)];
    SelectAttachedAll, "select_attached_all", "Select", "Connected (through every joint)", [C::shift(A), C::ctrl(L)];
    SelectLinked, "select_linked", "Select", "Add the part under the pointer, and all linked to it", [C::new(L)];
    DeselectLinked, "deselect_linked", "Select", "Remove the part under the pointer, and all linked to it", [C::shift(L)];
    SelectHanging, "select_hanging", "Select", "What hangs from the part under the pointer", [C::alt(L)];
    SelectSamePart, "select_same_part", "Select", "Same part as the selection", [C::shift(G)];
    SelectSamePartColour, "select_same_part_colour", "Select", "Same part and colour as the selection", [C::ctrl_shift(G)];
    SelectSameColour, "select_same_colour", "Select", "Same colour as the selection", [C::alt(G)];
    ToggleSelectParts, "toggle_select_parts", "Select", "A click takes the part or its whole submodel", [C::new(Q)];
    TogglePickBodies, "toggle_pick_bodies", "Select", "A click takes the part or its whole body", [C::shift(Q)];
    ToolSelect, "tool_select", "Tools", "Select tool", [C::new(V)];
    ToolMove, "tool_move", "Tools", "Move tool", [C::new(M)];
    ToolRotate, "tool_rotate", "Tools", "Rotate tool", [C::new(T)];
    ToolSwing, "tool_swing", "Tools", "Swing tool", [];
    ToolConnect, "tool_connect", "Tools", "Connect tool", [C::new(S)];
    Grab, "grab", "Tools", "Move freely (G)", [C::new(G)];
    TurnPivot, "turn_pivot", "Edit", "Turn on pivot (R)", [C::new(R)];
    GridNext, "grid_next", "Tools", "Next grid preset", [C::new(CloseBracket)];
    GridPrev, "grid_prev", "Tools", "Previous grid preset", [C::new(OpenBracket)];
    ToggleOverlap, "toggle_overlap", "Tools", "Overlap check on or off", [C::new(O)];
    CommandPalette, "command_palette", "Tools", "Command palette", [C::ctrl(K)];
    ToggleAgents, "toggle_agents", "Tools", "Let AI agents reach this window, on or off", [C::ctrl_shift(A)];
    Detach, "detach", "Helpers", "Detach generated parts", [C::shift(D)];
    WrapChain, "wrap_chain", "Helpers", "Wrap a chain", [C::new(W)];
    AddBand, "add_band", "Helpers", "Add a rubber band", [C::new(B)];
    AddString, "add_string", "Helpers", "Add a string", [C::shift(B)];
    FitShock, "fit_shock", "Helpers", "Fit a shock absorber", [C::new(K)];
    AddFlexAxle, "add_flex_axle", "Helpers", "Add a flexible axle", [C::new(J)];
    AddHose, "add_hose", "Helpers", "Add a hose", [C::ctrl(H)];
    AddTube, "add_tube", "Helpers", "Add a pneumatic tube", [C::shift(J)];
    AddCable, "add_cable", "Helpers", "Add a cable (Power Functions, 9V, Powered Up)", [C::shift(C)];
    ConvertLdcadCables, "convert_ldcad_cables", "Helpers", "Make the model's LDCad cables editable", [];
    SplitValve, "split_valve", "Helpers", "Split a valve into box and lever", [C::shift(V)];
    EditCurve, "edit_curve", "Helpers", "Edit a hose's or tube's points", [C::new(E)];
    NewPoint, "new_point", "Helpers", "Add a point to the hose or tube being edited", [C::new(N)];
    RelaxCurve, "relax_curve", "Helpers", "Relax the hose, tube or cable being edited (hold)", [C::new(X)];
    FrameAll, "frame_all", "View", "Frame the selected parts, or all (again: all)", [C::new(F)];
    XRay, "x_ray", "View", "X-ray", [C::alt(X)];
    Drive, "drive", "View", "Drive mode", [C::new(D)];
    Follow, "follow", "View", "Follow the selected part with the camera (again to stop)", [C::shift(F)];
    KeepPose, "keep_pose", "View", "Keep pose", [C::new(P)];
    FreezeModel, "freeze_model", "View", "Freeze model: the parts where they have moved, the balls as parts", [];
    HideSelected, "hide_selected", "View", "Hide selected", [C::new(H)];
    HideOthers, "hide_others", "View", "Hide the rest", [C::shift(H)];
    ShowHidden, "show_hidden", "View", "Show hidden", [C::alt(H)];
    EditConnections, "edit_connections", "View", "Edit connections", [C::new(C)];
    Play, "play", "View", "Play / pause (in Build: play with editing locked; again to stop)", [C::new(Space)];
    FullScreen, "full_screen", "View", "Full screen", [C::new(F11)];
    UiBigger, "ui_bigger", "View", "Zoom UI in", [C::ctrl(Plus), C::ctrl(Equals)];
    UiSmaller, "ui_smaller", "View", "Zoom UI out", [C::ctrl(Minus)];
    UiScaleReset, "ui_scale_reset", "View", "Reset UI zoom", [C::ctrl(Num0)];
    Manual, "manual", "Help", "Manual (over a control: its page)", [C::new(F1)];
}

/// The keys of every command.
#[derive(Debug, Clone, PartialEq)]
pub struct Keymap {
    keys: BTreeMap<Cmd, Vec<Chord>>,
}

impl Default for Keymap {
    fn default() -> Self {
        Self { keys: Cmd::ALL.iter().map(|&c| (c, c.default_keys())).collect() }
    }
}

/// Commands taken out since (Drive mode's *Relax hoses and tubes* and *Wires rest on the floor*,
/// now *Relax* while editing a part's points): a keys file naming them reads without a warning.
const RETIRED: &[&str] = &["relax_curves", "wires_drop"];

/// Where the changed keys are saved: beside `settings.ron`.
pub fn path() -> std::path::PathBuf {
    crate::settings::path().with_file_name("keymap.ron")
}

impl Keymap {
    pub fn keys(&self, cmd: Cmd) -> &[Chord] {
        self.keys.get(&cmd).map_or(&[], Vec::as_slice)
    }

    pub fn set(&mut self, cmd: Cmd, chords: Vec<Chord>) {
        self.keys.insert(cmd, chords);
    }

    /// The first key, as shown in hints and menus.
    pub fn label(&self, cmd: Cmd) -> Option<String> {
        self.keys(cmd).first().map(Chord::label)
    }

    /// Every key, as shown in the shortcut bar ("Ctrl+Y / Ctrl+Shift+Z").
    pub fn labels(&self, cmd: Cmd) -> String {
        self.keys(cmd).iter().map(Chord::label).collect::<Vec<_>>().join(" / ")
    }

    /// One of the command's keys is held down now, with exactly its modifiers (a command held,
    /// as Relax is).
    pub fn down(&self, i: &egui::InputState, cmd: Cmd) -> bool {
        self.keys(cmd)
            .iter()
            .any(|c| i.key_down(c.key) && i.modifiers.command == c.ctrl && i.modifiers.shift == c.shift && i.modifiers.alt == c.alt)
    }

    /// One of the command's keys was pressed this frame.
    pub fn pressed(&self, i: &egui::InputState, cmd: Cmd) -> bool {
        let pressed = self.keys(cmd).iter().any(|c| c.pressed(i));
        // The guided tour's `cmd:` checks.
        if pressed {
            crate::tour::fired(cmd);
            crate::step_log::fired(cmd);
        }
        pressed
    }

    /// Commands sharing a key with `cmd` (shown as a warning in Settings).
    pub fn clashes(&self, cmd: Cmd) -> Vec<Cmd> {
        let mine = self.keys(cmd);
        self.keys.iter().filter(|(c, k)| **c != cmd && k.iter().any(|x| mine.contains(x))).map(|(c, _)| *c).collect()
    }

    /// The commands whose keys differ from the default, as `keymap.ron` holds them.
    pub fn to_ron(&self) -> String {
        let d = Keymap::default();
        let mut s = String::from(
            "// Keys changed from Kinebrick Studio's default. Each command listed takes these keys ([] unbinds it);\n\
             // the others keep the default. Edited in Settings › Keys.\n{\n",
        );
        for (c, k) in &self.keys {
            if d.keys(*c) != k.as_slice() {
                let ks: Vec<String> = k.iter().map(|x| format!("{:?}", x.label())).collect();
                s.push_str(&format!("    {:?}: [{}],\n", c.id(), ks.join(", ")));
            }
        }
        s.push_str("}\n");
        s
    }

    /// The default with the file's changes over it. Unknown commands and keys are skipped (each
    /// with a warning in the returned list).
    pub fn from_ron(text: &str) -> (Self, Vec<String>) {
        let mut out = Keymap::default();
        let mut warnings = Vec::new();
        let map: BTreeMap<String, Vec<String>> = match ron::from_str(text) {
            Ok(m) => m,
            Err(e) => return (out, vec![format!("unreadable ({e}); using the default keys")]),
        };
        for (id, keys) in map {
            let Some(cmd) = Cmd::from_id(&id) else {
                // Commands since taken out need no warning.
                if !RETIRED.contains(&id.as_str()) {
                    warnings.push(format!("no command {id:?}"));
                }
                continue;
            };
            let chords = keys
                .iter()
                .filter_map(|k| {
                    let c = Chord::parse(k);
                    if c.is_none() {
                        warnings.push(format!("{id}: no key {k:?}"));
                    }
                    c
                })
                .collect();
            out.set(cmd, chords);
        }
        (out, warnings)
    }

    /// The saved keymap, or the default.
    pub fn load() -> Self {
        let p = path();
        let Ok(text) = std::fs::read_to_string(&p) else { return Self::default() };
        let (k, warnings) = Self::from_ron(&text);
        for w in warnings {
            eprintln!("keymap: {}: {w}", p.display());
        }
        k
    }

    /// Writes the changed keys (or removes the file when nothing differs from the default).
    pub fn save(&self) -> Result<(), String> {
        let p = path();
        if *self == Keymap::default() {
            return match std::fs::remove_file(&p) {
                Err(e) if e.kind() != std::io::ErrorKind::NotFound => Err(format!("{}: {e}", p.display())),
                _ => Ok(()),
            };
        }
        if let Some(dir) = p.parent() {
            std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        }
        crate::settings::write_whole(&p, &self.to_ron())
    }
}

/// Whether `cmd` is listed while Settings is searched for `filter` (lower case; empty lists all):
/// every word is in its name or its group.
pub fn matches(cmd: Cmd, filter: &str) -> bool {
    let text = format!("{} {}", cmd.label(), cmd.group()).to_lowercase();
    filter.split_whitespace().all(|w| text.contains(w))
}

/// Settings › Keys: every command with its keys, in its group's card (only those matching
/// `filter`, see [`matches`]). Click a key to change it (the next key pressed, with its modifiers;
/// Esc cancels), × to remove it, + to add one. Returns whether a key is being captured or was this
/// frame (so the Esc that cancels it does not close the window).
pub fn editor(ui: &mut egui::Ui, keys: &mut Keymap, filter: &str) -> bool {
    use crate::theme::{P, radius, space};
    let capture_id = egui::Id::unique("keymap capture");
    // (command, which of its keys; its count when adding one)
    let mut capture: Option<(Cmd, usize)> = ui.data(|d| d.get_temp(capture_id));
    let was_capturing = capture.is_some();
    if let Some((cmd, at)) = capture {
        // Taken from the input, so the key does not also run what it is bound to.
        let got = ui.input_mut(|i| {
            let got = i.events.iter().find_map(|e| match e {
                egui::Event::Key { key, pressed: true, modifiers, .. } => Some((*key, *modifiers)),
                _ => None,
            });
            if let Some((key, m)) = got {
                i.consume_key(m, key);
            }
            got
        });
        if let Some((key, m)) = got {
            if key == egui::Key::Escape && !m.any() {
                capture = None;
            } else {
                let chord = Chord { ctrl: m.command, shift: m.shift, alt: m.alt, key };
                let mut list = keys.keys(cmd).to_vec();
                if at < list.len() {
                    list[at] = chord;
                } else if !list.contains(&chord) {
                    list.push(chord);
                }
                keys.set(cmd, list);
                capture = None;
            }
        }
    }
    let defaults = Keymap::default();
    let mut groups: Vec<&'static str> = Vec::new();
    for &cmd in Cmd::ALL {
        if !groups.contains(&cmd.group()) {
            groups.push(cmd.group());
        }
    }
    for group in groups {
        let cmds: Vec<Cmd> = Cmd::ALL.iter().copied().filter(|c| c.group() == group && matches(*c, filter)).collect();
        if cmds.is_empty() {
            continue;
        }
        crate::kit::section(ui, group, Some(&cmds.len().to_string()), |_| {});
        ui.add_space(space::M);
        egui::Frame::new().fill(P.card).stroke(egui::Stroke::new(1.0, P.border_weak)).corner_radius(radius::CARD).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 0.0;
            for (n, cmd) in cmds.into_iter().enumerate() {
                if n > 0 {
                    let y = ui.cursor().top();
                    ui.painter().hline(ui.max_rect().x_range(), y, egui::Stroke::new(1.0, P.border_weak));
                }
                egui::Frame::new().inner_margin(egui::Margin::symmetric(12, 4)).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    key_row(ui, keys, &defaults, cmd, &mut capture);
                });
            }
        });
        ui.add_space(14.0);
    }
    ui.data_mut(|d| match capture {
        Some(c) => {
            d.insert_temp(capture_id, c);
        }
        None => {
            d.remove::<(Cmd, usize)>(capture_id);
        }
    });
    was_capturing || capture.is_some()
}

/// One command's row: its name, then at the right its keys, + and (when changed) Default.
fn key_row(ui: &mut egui::Ui, keys: &mut Keymap, defaults: &Keymap, cmd: Cmd, capture: &mut Option<(Cmd, usize)>) {
    let row = egui::vec2(ui.available_width(), 24.0);
    ui.allocate_ui_with_layout(row, egui::Layout::right_to_left(egui::Align::Center), |ui| {
        let clashes = keys.clashes(cmd);
        if keys.keys(cmd) != defaults.keys(cmd)
            && ui.small_button("Default").on_hover_text(format!("Back to {}", defaults.labels(cmd))).clicked()
        {
            keys.set(cmd, defaults.keys(cmd).to_vec());
        }
        let list = keys.keys(cmd).to_vec();
        let adding = *capture == Some((cmd, list.len()));
        if ui.small_button(if adding { "Press a key…" } else { "+" }).on_hover_text("Add a key").clicked() {
            *capture = Some((cmd, list.len()));
        }
        let mut remove = None;
        // Right to left: the last key first, so they read in order.
        for (k, chord) in list.iter().enumerate().rev() {
            if ui.small_button("×").on_hover_text("Remove this key").clicked() {
                remove = Some(k);
            }
            let setting = *capture == Some((cmd, k));
            let text = if setting { "Press a key…".to_string() } else { chord.label() };
            let shared = list.len() == 1 && !clashes.is_empty() || clashes.iter().any(|c| keys.keys(*c).contains(chord));
            let colour = if setting {
                crate::theme::P.accent
            } else if shared {
                ui.visuals().warn_fg_color
            } else {
                crate::theme::P.text
            };
            let text = egui::RichText::new(text).font(crate::kit::mono(11.5)).color(colour);
            if ui.button(text).on_hover_text("Click, then press the new key").clicked() {
                *capture = Some((cmd, k));
            }
        }
        if let Some(k) = remove {
            let mut l = list.clone();
            l.remove(k);
            keys.set(cmd, l);
        }
        let label =
            ui.with_layout(egui::Layout::left_to_right(egui::Align::Center), |ui| ui.add(egui::Label::new(cmd.label()).truncate())).inner;
        if !clashes.is_empty() {
            label.on_hover_text(format!("Shares a key with {}", clashes.iter().map(|c| c.label()).collect::<Vec<_>>().join(", ")));
        }
    });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chords_read_and_print() {
        for s in ["Ctrl+Shift+S", "Del", "]", "Shift+A", "Alt+F4", "Space", "Ctrl+K", "Esc"] {
            assert_eq!(Chord::parse(s).map(|c| c.label()).as_deref(), Some(s), "{s}");
        }
        assert_eq!(Chord::parse("ctrl+s"), Some(Chord::ctrl(egui::Key::S)));
        assert_eq!(Chord::parse("Delete"), Some(Chord::new(egui::Key::Delete)));
        assert_eq!(Chord::parse("Hyper+S"), None);
        assert_eq!(Chord::parse("Ctrl+Nope"), None);
    }

    #[test]
    fn the_file_holds_only_what_changed() {
        let mut k = Keymap::default();
        assert_eq!(Keymap::from_ron(&k.to_ron()).0, k);
        k.set(Cmd::Save, vec![Chord::ctrl(egui::Key::W)]);
        k.set(Cmd::Drive, vec![]);
        let text = k.to_ron();
        assert_eq!(text.lines().filter(|l| l.contains(':')).count(), 2, "{text}");
        let (back, warnings) = Keymap::from_ron(&text);
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(back, k);
        assert!(back.keys(Cmd::Drive).is_empty());
        assert_eq!(back.label(Cmd::Undo).as_deref(), Some("Ctrl+Z"), "the rest keep the default");
    }

    #[test]
    fn unknown_commands_and_keys_are_skipped() {
        let (k, warnings) = Keymap::from_ron(r#"{ "save": ["Ctrl+W", "Ctrl+Bogus"], "launch_rocket": ["X"] }"#);
        assert_eq!(k.keys(Cmd::Save), [Chord::ctrl(egui::Key::W)]);
        assert_eq!(warnings.len(), 2, "{warnings:?}");
        assert_eq!(Keymap::from_ron("not ron").0, Keymap::default());
    }

    #[test]
    fn the_default_has_no_clashes_and_unique_ids() {
        let k = Keymap::default();
        for &c in Cmd::ALL {
            assert!(k.clashes(c).is_empty(), "{c:?} clashes with {:?}", k.clashes(c));
            assert_eq!(Cmd::from_id(c.id()), Some(c));
        }
    }

    fn press(key: egui::Key, modifiers: egui::Modifiers) -> egui::InputState {
        let mut i = egui::InputState::default();
        i.keys_down.insert(key);
        i.events.push(egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers });
        i.modifiers = modifiers;
        i
    }

    #[test]
    fn the_ui_size_keys_are_the_browsers() {
        let k = Keymap::default();
        assert!(k.pressed(&press(egui::Key::Plus, egui::Modifiers::COMMAND), Cmd::UiBigger));
        assert!(k.pressed(&press(egui::Key::Plus, egui::Modifiers::COMMAND | egui::Modifiers::SHIFT), Cmd::UiBigger), "+ typed with Shift");
        assert!(k.pressed(&press(egui::Key::Equals, egui::Modifiers::COMMAND), Cmd::UiBigger));
        assert!(k.pressed(&press(egui::Key::Minus, egui::Modifiers::COMMAND), Cmd::UiSmaller));
        assert!(k.pressed(&press(egui::Key::Num0, egui::Modifiers::COMMAND), Cmd::UiScaleReset));
        assert!(!k.pressed(&press(egui::Key::Minus, egui::Modifiers::NONE), Cmd::UiSmaller));
        // Saved and read back.
        for &cmd in &[Cmd::UiBigger, Cmd::UiSmaller, Cmd::UiScaleReset] {
            for c in k.keys(cmd) {
                assert_eq!(Chord::parse(&c.label()), Some(*c), "{}", c.label());
            }
        }
        assert_eq!(Chord::parse("Ctrl+-"), Some(Chord::ctrl(egui::Key::Minus)));
    }

    #[test]
    fn modifiers_must_match_exactly() {
        let i = press(egui::Key::S, egui::Modifiers::COMMAND | egui::Modifiers::SHIFT);
        let k = Keymap::default();
        assert!(k.pressed(&i, Cmd::SaveAs));
        assert!(!k.pressed(&i, Cmd::Save));
    }

    #[test]
    fn x_ray_is_alt_x_and_leaves_plain_x_to_the_axis_keys() {
        let k = Keymap::default();
        assert_eq!(k.label(Cmd::XRay).as_deref(), Some("Alt+X"));
        assert!(k.pressed(&press(egui::Key::X, egui::Modifiers::ALT), Cmd::XRay));
        assert!(!k.pressed(&press(egui::Key::X, egui::Modifiers::NONE), Cmd::XRay));
        // AltGr arrives as Ctrl+Alt on Windows: not this key.
        assert!(!k.pressed(&press(egui::Key::X, egui::Modifiers::COMMAND | egui::Modifiers::ALT), Cmd::XRay));
    }

    #[test]
    fn a_saved_x_ray_key_stays_and_an_unsaved_one_takes_the_new_default() {
        let (k, warnings) = Keymap::from_ron(r#"{ "x_ray": ["X"] }"#);
        assert!(warnings.is_empty(), "{warnings:?}");
        assert_eq!(k.keys(Cmd::XRay), [Chord::new(egui::Key::X)]);
        let (k, _) = Keymap::from_ron(r#"{ "save": ["Ctrl+W"] }"#);
        assert_eq!(k.keys(Cmd::XRay), [Chord::alt(egui::Key::X)]);
    }

    #[test]
    fn select_linked_keys_are_blenders() {
        let k = Keymap::default();
        let l = |m| press(egui::Key::L, m);
        assert!(k.pressed(&l(egui::Modifiers::NONE), Cmd::SelectLinked));
        assert!(k.pressed(&l(egui::Modifiers::SHIFT), Cmd::DeselectLinked));
        assert!(k.pressed(&l(egui::Modifiers::COMMAND), Cmd::SelectAttachedAll), "Ctrl+L grows the selection");
        assert!(k.pressed(&press(egui::Key::A, egui::Modifiers::SHIFT), Cmd::SelectAttachedAll), "Shift+A still does");
        assert!(k.pressed(&l(egui::Modifiers::ALT), Cmd::SelectHanging));
        assert!(!k.pressed(&l(egui::Modifiers::SHIFT), Cmd::SelectLinked));
        assert_eq!(k.labels(Cmd::SelectAttachedAll), "Shift+A / Ctrl+L");
    }
}

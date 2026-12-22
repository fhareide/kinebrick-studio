//! Parts a model names that the parts library doesn't have: which files, on which lines, and
//! whether BrickLink Studio's own parts folder (read where it is installed, nothing of it copied)
//! would supply them. The model opens without them, so the app says so: a message on opening, a
//! warning on their rows in the Parts pane, and a list under Checks that offers to add Studio's
//! parts or to pick parts to use instead ([`crate::bin_resolve`]).

use kb_editor::At;
use kb_ldraw::{Line, PartName};
use std::path::PathBuf;

/// File names listed in the message at most.
const NAMED: usize = 4;

/// One part file the library lacks.
#[derive(Debug, Clone, PartialEq)]
pub struct Missing {
    pub name: PartName,
    /// The lines that place it, in file order.
    pub lines: Vec<At>,
    /// The colour of the first of them.
    pub colour: u32,
}

/// BrickLink Studio's parts folder, when it holds some of the missing files.
#[derive(Debug, Clone, PartialEq)]
pub struct Studio {
    /// The folder to add as extra parts.
    pub folder: PathBuf,
    /// How many of the missing files it has.
    pub found: usize,
}

/// A model's missing parts.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct Info {
    pub parts: Vec<Missing>,
    pub studio: Option<Studio>,
}

impl Info {
    /// What `scene` names that nothing resolved, by the lines that name it. Files only a part
    /// refers to (no line of the model places them) are left to the Model pane's list.
    pub fn of(scene: &kb_mesh::Scene) -> Self {
        if scene.missing.is_empty() {
            return Self::default();
        }
        let parts = find(scene);
        let studio = crate::palette_sources::studio_install().and_then(|root| studio_in(&root, &parts));
        Self { parts, studio }
    }

    pub fn is_empty(&self) -> bool {
        self.parts.is_empty()
    }

    /// How many parts of the model are missing (each line once).
    pub fn count(&self) -> usize {
        self.parts.iter().map(|p| p.lines.len()).sum()
    }

    /// The message on opening: how many, and which files.
    pub fn note(&self) -> Option<String> {
        if self.parts.is_empty() {
            return None;
        }
        let (n, k) = (self.count(), self.parts.len());
        let mut names: Vec<String> = self.parts.iter().take(NAMED).map(|p| p.name.to_string()).collect();
        if k > NAMED {
            names.push(format!("{} more", k - NAMED));
        }
        let list = match names.split_last() {
            Some((last, rest)) if !rest.is_empty() => format!("{} and {last}", rest.join(", ")),
            _ => names.join(""),
        };
        let parts = if n == 1 { "1 part is".to_string() } else { format!("{n} parts are") };
        Some(format!(
            "Parts missing: {parts} not in the parts library and not drawn ({list}). Checks, in the Selection pane, says what to do."
        ))
    }

    /// The Parts pane's tooltip for rows whose lines `lines` place missing parts.
    pub fn tip(&self, lines: &[At]) -> Option<String> {
        let mut hit = self.parts.iter().filter(|p| p.lines.iter().any(|a| lines.contains(a)));
        let first = hit.next()?;
        let more = hit.count();
        Some(if more == 0 && lines.len() == 1 {
            format!("{} is not in the parts library, so it is not drawn. Checks, in the Selection pane, says what to do.", first.name)
        } else {
            let n = self.parts.iter().flat_map(|p| &p.lines).filter(|a| lines.contains(a)).count();
            format!("{n} part{} here {} not in the parts library.", if n == 1 { "" } else { "s" }, if n == 1 { "is" } else { "are" })
        })
    }
}

/// What the Checks list's buttons ask for.
#[derive(Debug, Default)]
pub struct Asked {
    /// Add this folder (Studio's parts) to the library as extra parts.
    pub add_studio: Option<PathBuf>,
    /// Open the window that picks parts to use instead.
    pub resolve: bool,
}

/// The Checks list's part: the missing files with how many of each, the offer to add BrickLink
/// Studio's parts when it has them, and the way to pick other parts.
pub fn checks(ui: &mut egui::Ui, info: &Info) -> Asked {
    use crate::help::HelpExt;
    use crate::kit::{self, Btn, Tone};
    let mut asked = Asked::default();
    if info.is_empty() {
        return asked;
    }
    kit::gap(ui);
    let (n, k) = (info.count(), info.parts.len());
    kit::section(ui, "Missing parts", Some(&n.to_string()), |ui| {
        if ui
            .add(Btn::ghost("Use other parts…").small())
            .on_hover_text("Pick a part of the library to use for each missing one")
            .help("missing-parts")
            .clicked()
        {
            asked.resolve = true;
        }
    });
    let text = if n == 1 {
        "1 part is not in the parts library: it is not drawn and takes no part in the simulation.".to_string()
    } else {
        format!("{n} parts are not in the parts library: they are not drawn and take no part in the simulation.")
    };
    kit::note(ui, Tone::Warn, &text, None);
    ui.add_space(crate::theme::space::S);
    egui::ScrollArea::vertical().id_salt("missing-parts").max_height(180.0).show(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        for p in &info.parts {
            let title = format!("{}  ×{}", p.name, p.lines.len());
            kit::row2(ui, kit::icon::WARNING, crate::theme::P.warn, &title, "", false)
                .on_hover_text("The file is in none of the library's folders. Its row in the Parts pane has the same warning.");
        }
    });
    if let Some(s) = &info.studio {
        ui.add_space(crate::theme::space::S);
        let which = if s.found == k {
            if k == 1 { "it".to_string() } else { "all of them".to_string() }
        } else {
            format!("{} of the {k} files", s.found)
        };
        let text = format!(
            "BrickLink Studio is installed here and has {which}. Add Studio's parts adds its parts folder to the library as extra parts (Settings, Parts library, takes it out again); the model then opens again with them."
        );
        kit::note(ui, Tone::Plain, &text, None);
        ui.add_space(crate::theme::space::S);
        if ui
            .add(Btn::secondary("Add Studio's parts"))
            .on_hover_text(format!("Adds {} as extra parts", s.folder.display()))
            .help("missing-parts")
            .clicked()
        {
            asked.add_studio = Some(s.folder.clone());
        }
    }
    asked
}

fn find(scene: &kb_mesh::Scene) -> Vec<Missing> {
    let mut parts: Vec<Missing> = Vec::new();
    for (d, doc) in scene.docs.iter().enumerate() {
        for (f, file) in doc.files.iter().enumerate() {
            for (l, e) in file.lines.iter().enumerate() {
                let Line::Ref { file: name, color, .. } = &e.line else { continue };
                if scene.missing.binary_search(&name.to_string()).is_err() || doc.files.iter().any(|x| x.name.as_ref() == Some(name)) {
                    continue;
                }
                let at = (d as u32, f as u32, l as u32);
                match parts.iter_mut().find(|p| p.name == *name) {
                    Some(p) => p.lines.push(at),
                    None => parts.push(Missing { name: name.clone(), lines: vec![at], colour: color.0 }),
                }
            }
        }
    }
    parts
}

/// Studio's unofficial parts under install folder `root`, when some of `parts` are there.
fn studio_in(root: &std::path::Path, parts: &[Missing]) -> Option<Studio> {
    let folder = root.join("ldraw").join("UnOfficial");
    let found = parts.iter().filter(|p| folder.join("parts").join(p.name.as_str()).is_file()).count();
    (found > 0).then_some(Studio { folder, found })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(name: &str, lines: &[At]) -> Missing {
        Missing { name: PartName::new(name), lines: lines.to_vec(), colour: 4 }
    }

    #[test]
    fn the_note_counts_parts_and_names_the_files() {
        let one = Info { parts: vec![part("bb0959c01.dat", &[(0, 0, 3)])], studio: None };
        let note = one.note().unwrap();
        assert!(note.starts_with("Parts missing: 1 part is not in the parts library"), "{note}");
        assert!(note.contains("(bb0959c01.dat)"), "{note}");
        let names = ["a.dat", "b.dat", "c.dat", "d.dat", "e.dat", "f.dat"];
        let many = Info {
            parts: names.iter().enumerate().map(|(i, n)| part(n, &[(0, 0, i as u32), (0, 0, 9 + i as u32)])).collect(),
            studio: None,
        };
        let note = many.note().unwrap();
        assert!(note.contains("12 parts are"), "{note}");
        assert!(note.contains("(a.dat, b.dat, c.dat, d.dat and 2 more)"), "{note}");
        assert_eq!(Info::default().note(), None);
        assert_eq!(crate::messages::Level::of(&note), crate::messages::Level::Warning);
    }

    #[test]
    fn a_row_says_which_file_and_a_group_how_many() {
        let info = Info { parts: vec![part("a.dat", &[(0, 0, 1), (0, 0, 5)]), part("b.dat", &[(0, 0, 2)])], studio: None };
        assert!(info.tip(&[(0, 0, 1)]).unwrap().starts_with("a.dat is not in the parts library"));
        assert_eq!(info.tip(&[(0, 0, 1), (0, 0, 2), (0, 0, 3)]).unwrap(), "2 parts here are not in the parts library.");
        assert_eq!(info.tip(&[(0, 0, 3)]), None);
        assert_eq!(info.count(), 3);
    }

    #[test]
    fn studios_folder_is_offered_only_when_it_has_some() {
        let dir = tempfile::tempdir().unwrap();
        let parts_dir = dir.path().join("ldraw").join("UnOfficial").join("parts");
        std::fs::create_dir_all(&parts_dir).unwrap();
        std::fs::write(parts_dir.join("bb0959c01.dat"), "0 x\n").unwrap();
        let parts = [part("bb0959c01.dat", &[(0, 0, 1)]), part("nowhere.dat", &[(0, 0, 2)])];
        let s = studio_in(dir.path(), &parts).unwrap();
        assert_eq!((s.found, s.folder), (1, dir.path().join("ldraw").join("UnOfficial")));
        assert_eq!(studio_in(dir.path(), &parts[1..]), None);
    }

    #[test]
    fn lines_naming_a_missing_file_are_found() {
        let text = b"1 4 0 0 0 1 0 0 0 1 0 0 0 1 gone.dat\n1 2 0 0 0 1 0 0 0 1 0 0 0 1 other.dat\n1 15 0 0 0 1 0 0 0 1 0 0 0 1 gone.dat\n";
        let (doc, _) = kb_ldraw::parse_document(text);
        let scene = kb_mesh::Scene {
            docs: vec![std::sync::Arc::new(doc)],
            paths: vec![None],
            missing: vec!["gone.dat".into()],
            ..Default::default()
        };
        assert_eq!(find(&scene), [part("gone.dat", &[(0, 0, 0), (0, 0, 2)])]);
    }
}

//! Parts a model names by a number the LDraw library has since moved (`~Moved to 3648b`): the
//! old file is only a stub that draws the new part. The model works as it is, but the parts show
//! by the stub's title and have only the data of the new number, so the Checks list offers to
//! put the new numbers in the model, where each part is and turned as it was (one undo step).

use glam::DAffine3;
use kb_editor::At;
use kb_ldraw::{Library, Line, PartName};

/// Stubs followed at most, for a stub that points to another stub.
const CHAIN: usize = 8;

/// One part file the library has moved, and the lines that place it.
#[derive(Debug, Clone, PartialEq)]
pub struct Moved {
    pub from: PartName,
    pub to: PartName,
    /// Where the stub puts the new part in its own frame (nearly always the identity).
    pub xform: DAffine3,
    /// The lines that place it, in file order.
    pub lines: Vec<At>,
}

/// The new part `name` stands for, with where the stubs put it; `None` if it hasn't moved.
pub fn target(lib: &Library, name: &PartName) -> Option<(PartName, DAffine3)> {
    let mut at = name.clone();
    let mut xform = DAffine3::IDENTITY;
    for _ in 0..CHAIN {
        let Some(next) = lib.entry(&at).and_then(|e| e.moved_to.clone()) else { break };
        // The stub's own reference: its file and how it places it.
        let doc = lib.load(&at).ok()?;
        let placed = doc.preamble.iter().chain(doc.files.iter().flat_map(|f| f.lines.iter())).find_map(|e| match &e.line {
            Line::Ref { file, xform, .. } => Some((file.clone(), *xform)),
            _ => None,
        });
        let (file, s) = placed.unwrap_or((next, DAffine3::IDENTITY));
        xform *= s;
        at = file;
    }
    (at != *name && lib.entry(&at).is_some()).then_some((at, xform))
}

/// The moved parts `scene` places, by the lines that name them. Lines in the model's own
/// submodels only; a part that names a stub is the library's business.
pub fn find(scene: &kb_mesh::Scene, lib: &Library) -> Vec<Moved> {
    let mut found: Vec<Moved> = Vec::new();
    let mut gone: Vec<PartName> = Vec::new();
    for (d, doc) in scene.docs.iter().enumerate() {
        for (f, file) in doc.files.iter().enumerate() {
            for (l, e) in file.lines.iter().enumerate() {
                let Line::Ref { file: name, .. } = &e.line else { continue };
                if gone.contains(name) || doc.files.iter().any(|x| x.name.as_ref() == Some(name)) {
                    continue;
                }
                let at = (d as u32, f as u32, l as u32);
                if let Some(m) = found.iter_mut().find(|m| m.from == *name) {
                    m.lines.push(at);
                    continue;
                }
                match lib.entry(name).filter(|e| e.moved_to.is_some()).and_then(|_| target(lib, name)) {
                    Some((to, xform)) => found.push(Moved { from: name.clone(), to, xform, lines: vec![at] }),
                    None => gone.push(name.clone()),
                }
            }
        }
    }
    found
}

/// How many lines place moved parts.
pub fn count(moved: &[Moved]) -> usize {
    moved.iter().map(|m| m.lines.len()).sum()
}

/// The message on opening, when parts have moved.
pub fn note(moved: &[Moved]) -> Option<String> {
    let n = count(moved);
    (n > 0).then(|| {
        let parts = if n == 1 { "1 part has".to_string() } else { format!("{n} parts have") };
        format!("{parts} a new number in the parts library. Checks, in the Selection pane, offers to use the new numbers.")
    })
}

/// The Checks list's part: the moved files, old and new, and the button that updates them.
/// True when it was clicked.
pub fn checks(ui: &mut egui::Ui, moved: &[Moved]) -> bool {
    use crate::help::HelpExt;
    use crate::kit::{self, Btn, Tone};
    if moved.is_empty() {
        return false;
    }
    let mut clicked = false;
    kit::gap(ui);
    let n = count(moved);
    kit::section(ui, "Moved parts", Some(&n.to_string()), |ui| {
        if ui
            .add(Btn::ghost("Use the new numbers").small())
            .on_hover_text("Each part becomes the library's new number for it, where it is and turned as it is (one undo step)")
            .help("moved-parts")
            .clicked()
        {
            clicked = true;
        }
    });
    let text = if n == 1 {
        "1 part names an old number: the library only keeps it as a pointer to the new one.".to_string()
    } else {
        format!("{n} parts name old numbers: the library only keeps them as pointers to the new ones.")
    };
    kit::note(ui, Tone::Plain, &text, None);
    ui.add_space(crate::theme::space::S);
    egui::ScrollArea::vertical().id_salt("moved-parts").max_height(180.0).show(ui, |ui| {
        ui.spacing_mut().item_spacing.y = 1.0;
        for m in moved {
            let title = format!("{} → {}  ×{}", m.from, m.to, m.lines.len());
            kit::row2(ui, kit::icon::ARROW_RIGHT, crate::theme::P.text_weak, &title, "", false);
        }
    });
    clicked
}

#[cfg(test)]
mod tests {
    use super::*;
    use kb_ldraw::{LibraryConfig, LibraryRoot, RootKind, RootSource};

    fn lib(parts: &[(&str, &str)]) -> (tempfile::TempDir, Library) {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("parts");
        std::fs::create_dir_all(&p).unwrap();
        for (name, text) in parts {
            std::fs::write(p.join(name), text).unwrap();
        }
        let cfg = LibraryConfig { roots: vec![LibraryRoot { source: RootSource::Dir(dir.path().into()), kind: RootKind::Official }] };
        let l = Library::open(cfg, None).unwrap();
        (dir, l)
    }

    #[test]
    fn a_stub_leads_to_its_part_through_a_chain_with_its_turn() {
        let (_d, l) = lib(&[
            ("old.dat", "0 ~Moved to mid\r\n1 16 0 0 0 -1 0 0 0 1 0 0 0 -1 mid.dat\r\n"),
            ("mid.dat", "0 ~Moved to new\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 new.dat\r\n"),
            ("new.dat", "0 Brick 1 x 2\r\n0 !LDRAW_ORG Part UPDATE 2004-01\r\n3 16 0 0 0 1 0 0 0 1 0\r\n"),
        ]);
        let (to, xform) = target(&l, &PartName::new("old.dat")).expect("moved");
        assert_eq!(to, PartName::new("new.dat"));
        assert!((xform.matrix3.x_axis.x + 1.0).abs() < 1e-9, "the half turn of the first stub: {xform:?}");
        assert_eq!(target(&l, &PartName::new("new.dat")), None, "a part that hasn't moved");
    }

    #[test]
    fn a_stub_to_a_part_the_library_lacks_is_left_alone() {
        let (_d, l) = lib(&[("old.dat", "0 ~Moved to gone\r\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 gone.dat\r\n")]);
        assert_eq!(target(&l, &PartName::new("old.dat")), None);
    }
}

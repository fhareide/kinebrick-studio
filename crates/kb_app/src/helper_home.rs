//! Where a band or chain goes (plan `build-helpers.md`): the file its pulleys or wheels are placed
//! in. A helper names its anchors by their ids in its own file, so they must all be in one file:
//! the main model, or one submodel. In a submodel the helper goes round those parts in every copy
//! of it (the simulation reads it for each copy).

use crate::view::ModelView;
use glam::DAffine3;

/// A file of the model's own document and the copy of it the parts were picked in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Home {
    /// (document, file): always document 0, the opened model.
    pub file: (u32, u32),
    /// The placement of the copy (`None`: the main model itself).
    pub within: Option<u32>,
}

impl Home {
    /// Model space from the file's frame, in the picked copy.
    pub fn frame(&self, m: &ModelView) -> DAffine3 {
        self.within.and_then(|p| m.model.loaded.scene.placements.get(p as usize)).map_or(DAffine3::IDENTITY, |p| p.xform)
    }

    /// The scene instance line `at` of this file places in the picked copy.
    pub fn instance(&self, m: &ModelView, at: kb_editor::At) -> Option<usize> {
        m.model.loaded.scene.instances.iter().position(|i| i.origin == at && i.parent == self.within)
    }
}

/// The `0 FILE` name of file `f` of the model (`main model` for the first).
fn file_name(m: &ModelView, (d, f): (u32, u32)) -> String {
    if (d, f) == (0, 0) {
        return "the main model".into();
    }
    m.model
        .editor
        .doc()
        .docs()
        .get(d as usize)
        .and_then(|x| x.files.get(f as usize))
        .and_then(|x| x.name.as_ref())
        .map_or_else(|| format!("file {f}"), |n| format!("submodel {}", n.as_str().trim_end_matches(".ldr").trim_end_matches(".LDR")))
}

/// Where a helper round instances `insts` goes. `what` names them for the message
/// (`the pulleys`). An error says why they can't share one.
pub fn of(m: &ModelView, insts: &[usize], what: &str) -> Result<Home, String> {
    let scene = &m.model.loaded.scene;
    let homes = insts.iter().map(|&i| {
        let inst = &scene.instances[i];
        Home { file: (inst.origin.0, inst.origin.1), within: inst.parent }
    });
    shared(homes, what, |f| file_name(m, f))
}

/// The one home of parts placed at `homes`, or why there is none. `name` names a file.
fn shared(homes: impl IntoIterator<Item = Home>, what: &str, name: impl Fn((u32, u32)) -> String) -> Result<Home, String> {
    let mut home: Option<Home> = None;
    for here in homes {
        if here.file.0 != 0 {
            return Err(format!("{what} are in a separate file ({}): open it to add one there", name(here.file)));
        }
        match home {
            None => home = Some(here),
            Some(h) if h == here => {}
            Some(h) if h.file == here.file => {
                return Err(format!("{what} are in two copies of {}: pick them in one copy", name(h.file)));
            }
            Some(h) => {
                return Err(format!(
                    "{what} are in different files ({} and {}): it goes in the file they are in, so move them into one \
                     (or release the submodel, Ctrl+U)",
                    name(h.file),
                    name(here.file)
                ));
            }
        }
    }
    home.ok_or_else(|| format!("select {what}"))
}

/// The copy of file `file` a session opened on a helper there works in: the entered one when it
/// is a copy of that file, else the first.
pub fn copy_of(m: &ModelView, file: (u32, u32)) -> Home {
    if file == (0, 0) {
        return Home { file, within: None };
    }
    let scene = &m.model.loaded.scene;
    let entered = m.within().filter(|&p| scene.placements.get(p as usize).is_some_and(|x| x.file == file));
    let within = entered.or_else(|| scene.placements.iter().position(|p| p.file == file).map(|p| p as u32));
    Home { file, within }
}

/// True when instance `i` sits directly in the file shown now: the main model, or the entered
/// submodel (a double-click on a band or chain there opens it; deeper, it enters the submodel).
pub fn at_this_level(m: &ModelView, i: usize) -> bool {
    m.model.loaded.scene.instances.get(i).is_some_and(|inst| inst.origin.0 == 0 && inst.parent == m.within())
}

#[cfg(test)]
mod tests {
    use super::{Home, shared};

    fn name(f: (u32, u32)) -> String {
        format!("file {}", f.1)
    }
    const MAIN: Home = Home { file: (0, 0), within: None };
    const ARM: Home = Home { file: (0, 2), within: Some(4) };

    #[test]
    fn parts_of_one_file_put_the_helper_there() {
        assert_eq!(shared([MAIN, MAIN], "the pulleys", name), Ok(MAIN));
        // A submodel's own parts: the helper goes in the submodel, in every copy of it.
        assert_eq!(shared([ARM, ARM, ARM], "the pulleys", name), Ok(ARM));
    }

    #[test]
    fn parts_of_different_files_or_copies_say_why() {
        let e = shared([MAIN, ARM], "the pulleys", name).unwrap_err();
        assert!(e.contains("different files") && e.contains("file 0") && e.contains("file 2"), "{e}");
        let other_copy = Home { within: Some(7), ..ARM };
        assert!(shared([ARM, other_copy], "the wheels", name).unwrap_err().contains("two copies"));
        let library = Home { file: (1, 0), within: Some(1) };
        assert!(shared([library], "the wheels", name).unwrap_err().contains("separate file"));
        assert!(shared([], "the wheels", name).is_err());
    }
}

//! `--edit-script <file.ron>`: runs edit commands on the model headless (see
//! `kb_editor::script`) and writes the script's `save` file. With `--screenshot` the commands run
//! on the loaded view, the way the app applies edits (new parts' meshes bake, instances are
//! carried over), and the edited model is rendered.

use crate::view::ModelView;
use kb_editor::script::Script;
use kb_editor::{EditDoc, Editor};
use kb_ldraw::Library;
use kb_mesh::{MeshCache, Scene};
use kb_partdata::PartDataStore;
use kb_render::Renderer;
use std::path::Path;
use std::sync::Arc;

fn parse(script: &Path) -> Result<Script, String> {
    let text = std::fs::read_to_string(script).map_err(|e| format!("{}: {e}", script.display()))?;
    kb_editor::script::parse(&text)
}

fn run_logged(ed: &mut Editor, s: &Script) -> Result<(), String> {
    for line in kb_editor::script::run(ed, s)? {
        println!("edit {line}");
    }
    Ok(())
}

/// Writes the script's `save` file (relative to the script): the edited model.
fn save(ed: &Editor, scene: &Scene, s: &Script, script: &Path) -> Result<(), String> {
    let Some(out) = &s.save else { return Ok(()) };
    let out = script.parent().unwrap_or(Path::new(".")).join(out);
    let docs = ed.edited().iter().map(|&d| (d, &*ed.docs()[d as usize]));
    let written = kb_mesh::edit::write_docs(scene, docs, &out, false)?;
    println!("saved {}", written.iter().map(|p| p.display().to_string()).collect::<Vec<_>>().join(", "));
    Ok(())
}

/// Without a window or GPU: load, edit, save.
pub fn run(lib: &Library, model: &Path, script: &Path) -> Result<(), String> {
    let store = crate::load_store();
    let loaded = crate::loader::load_scene(lib, &store, model)?;
    let s = parse(script)?;
    let mut ed = Editor::new(EditDoc::new(loaded.scene.docs.clone()));
    run_logged(&mut ed, &s)?;
    let scene = kb_mesh::reflatten_scene(lib, ed.docs().to_vec(), loaded.scene.paths.clone(), &|n| store.is_assembly(n));
    println!("edited: {} parts (was {}), {} file(s) changed", scene.instances.len(), loaded.scene.instances.len(), ed.edited().len());
    save(&ed, &scene, &s, script)
}

/// On a loaded view (meshes baked): edit, rebuild as the app does, wait for new meshes, save.
pub fn run_in_view(
    view: &mut ModelView,
    renderer: &mut Renderer,
    lib: &Arc<Library>,
    cache: &Arc<MeshCache>,
    store: &Arc<PartDataStore>,
    script: &Path,
) -> Result<(), String> {
    let s = parse(script)?;
    let before = view.model.loaded.scene.instances.len();
    run_logged(&mut view.model.editor, &s)?;
    let map = view.reload_from_editor(renderer, lib, cache, store);
    let kept = map.iter().flatten().count();
    let n = view.model.loaded.scene.instances.len();
    println!(
        "edited: {n} parts (was {before}): {kept} carried over, {} removed, {} new; {} file(s) changed",
        before - kept,
        n - kept,
        view.model.edited().len()
    );
    while view.model.meshes_pending() {
        view.poll_meshes(renderer);
        std::thread::sleep(std::time::Duration::from_millis(5));
    }
    save(&view.model.editor, &view.model.loaded.scene, &s, script)
}

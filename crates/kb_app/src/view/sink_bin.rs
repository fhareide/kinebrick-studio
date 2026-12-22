//! The bin the ball run's sink is shown as, in the view: its parts drawn after the model's while
//! the boxes are adjusted and while the balls run, the sink box fitted to it, and the search for
//! where balls leave the module ([`kb_sim::ball_run::find_outfeed`]).

use super::ModelView;
use kb_ldraw::Library;
use kb_physics::{SinkBin, Zone};
use kb_render::{Instance, Renderer};
use kb_sim::sink_bin::BinModel;
use std::path::PathBuf;
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError, channel};

type Search = (Receiver<Option<[f64; 2]>>, Arc<AtomicBool>);

#[derive(Default)]
pub struct State {
    /// The bin last asked for, by its file.
    loaded: Option<(PathBuf, Result<Arc<BinModel>, String>)>,
    /// Its parts as drawn now, after the model's.
    pub(super) instances: Vec<Instance>,
    drawn: Option<(PathBuf, glam::DVec3, bool)>,
    /// The outfeed is to be looked for, once the bin is in.
    seek: bool,
    /// The bin is to be moved clear of the module, once it is in.
    clear: bool,
    search: Option<Search>,
    /// The draft's bin has a wall through the module where it is now.
    overlapping: bool,
}

impl State {
    /// The trial run looking for the outfeed is going.
    pub fn searching(&self) -> bool {
        self.seek || self.search.is_some()
    }

    /// The bin has been moved (or loaded) where a wall goes through the module.
    pub fn overlapping(&self) -> bool {
        self.overlapping
    }

    fn stop_search(&mut self) {
        self.seek = false;
        if let Some((_, cancel)) = self.search.take() {
            cancel.store(true, Ordering::Relaxed);
        }
    }
}

impl ModelView {
    /// The draft's sink is shown as `bin` (`None`: as a box only), and a bin newly chosen is put
    /// where balls leave the module.
    pub fn set_pour_bin(&mut self, bin: Option<SinkBin>) {
        let Some(d) = self.model.pour.as_mut().and_then(|p| p.draft.as_mut()) else { return };
        let new = bin.as_ref().is_some_and(|b| d.bin.as_ref().is_none_or(|old| old.file != b.file));
        let none = bin.is_none();
        d.bin = bin;
        if new || none {
            self.sink_bin.stop_search();
            self.sink_bin.seek = new;
            self.sink_bin.clear = new;
        }
    }

    /// Looks for the outfeed again.
    pub fn seek_outfeed(&mut self) {
        self.sink_bin.stop_search();
        self.sink_bin.seek = true;
    }

    /// Each frame: the bin the draft or the run asks for is drawn under its sink, the draft's sink
    /// fitted to it, and a finished outfeed search moves both.
    pub fn sync_sink_bin(
        &mut self,
        renderer: &mut Renderer,
        lib: &Arc<Library>,
        cache: &Arc<kb_mesh::MeshCache>,
        store: &kb_partdata::PartDataStore,
    ) {
        let draft = self.model.pour.as_ref().and_then(|p| p.draft.as_ref());
        let shown = draft.or_else(|| self.model.balls.as_ref().and_then(|r| r.setup.as_ref()).map(|s| &s.setup));
        let wanted: Option<(SinkBin, Zone)> = shown.and_then(|s| Some((s.bin.clone()?, *s.sinks.first()?)));
        if draft.is_none() {
            self.sink_bin.stop_search();
        }
        let Some((bin, mut sink)) = wanted else {
            self.sink_bin.overlapping = false;
            if !self.sink_bin.instances.is_empty() {
                self.sink_bin.instances.clear();
                self.sink_bin.drawn = None;
                self.rebuild_instances(renderer);
            }
            return;
        };
        let Some(path) = kb_sim::sink_bin::path(&bin, &self.model.loaded.path) else { return };
        if self.sink_bin.loaded.as_ref().is_none_or(|(p, _)| *p != path) {
            let model = kb_sim::sink_bin::load(lib, cache, store, &path).map(Arc::new);
            if let Err(e) = &model {
                self.model.ball_note = Some(format!("The bin could not be loaded: {e}"));
            }
            self.sink_bin.loaded = Some((path.clone(), model));
        }
        let Some(Ok(model)) = self.sink_bin.loaded.as_ref().map(|(_, m)| m.clone()) else {
            self.sink_bin.stop_search();
            return;
        };
        if let Some(pour) = &mut self.model.pour
            && let Some(d) = &mut pour.draft
        {
            let (meshes, bottom) = (&pour.prep.input.meshes, pour.prep.bottom);
            // A bin newly chosen stands clear of the module while the outfeed is looked for.
            if std::mem::take(&mut self.sink_bin.clear) {
                let c = d.sinks[0].center();
                d.sinks[0] = model.sink_at(meshes, bottom, [c[0], c[2]]).0;
            }
            if std::mem::take(&mut self.sink_bin.seek) {
                let (tx, rx) = channel();
                let cancel = Arc::new(AtomicBool::new(false));
                let (prep, setup, timeline, stop) = (pour.prep.clone(), d.clone(), self.model.timeline.clone(), cancel.clone());
                std::thread::spawn(move || {
                    let _ = tx.send(kb_sim::ball_run::find_outfeed(prep, setup, Some(timeline), &stop));
                });
                self.sink_bin.search = Some((rx, cancel));
            }
            let found = self.sink_bin.search.as_ref().map(|(rx, _)| rx.try_recv());
            match found {
                Some(Ok(Some(at))) => {
                    let (sink, clear) = model.sink_at(meshes, bottom, at);
                    d.sinks[0] = sink;
                    pour.selected = super::Pour::SINK;
                    self.sink_bin.search = None;
                    self.model.ball_note = Some(
                        if clear {
                            "Put the bin where balls leave the module. Move it if that is not right."
                        } else {
                            "No room for the bin where balls leave the module: its walls overlap. Move it by hand."
                        }
                        .into(),
                    );
                }
                Some(Ok(None) | Err(TryRecvError::Disconnected)) => {
                    self.sink_bin.search = None;
                    self.model.ball_note = Some("No ball left the module in the trial run: move the bin by hand.".into());
                }
                Some(Err(TryRecvError::Empty)) | None => {}
            }
            if bin.fit {
                d.sinks[0] = model.fitted(&d.sinks[0]);
            }
            sink = d.sinks[0];
        }
        let offset = model.offset(&sink);
        let draft = self.model.pour.as_ref().filter(|p| p.draft.is_some());
        let editing = draft.is_some();
        if self.sink_bin.drawn.as_ref().is_some_and(|(p, o, e)| *p == path && *e == editing && o.distance(offset) < 0.01) {
            return;
        }
        self.sink_bin.overlapping = draft.is_some_and(|p| model.overlaps(&p.prep.input.meshes, &sink));
        let mut new_keys = Vec::new();
        let keys: Vec<u32> = model.parts.iter().map(|(file, ..)| self.mesh_key(renderer, file, &mut new_keys)).collect();
        if !new_keys.is_empty() {
            self.model.bake_new(lib, cache, new_keys);
        }
        self.sink_bin.instances = keys
            .iter()
            .zip(&model.parts)
            .map(|(&k, (_, c, xform))| {
                let (color, edge) = super::colours_of(lib, *c);
                let mut x = *xform;
                x.translation += offset;
                Instance { slot: self.slots[k as usize], model: glam::DMat4::from(x).as_mat4(), color, edge, pick: 0, flags: 0 }
            })
            .collect();
        self.sink_bin.drawn = Some((path, offset, editing));
        self.rebuild_instances(renderer);
    }

    /// The instance list again after the bin changed, with a run's ball pool after it.
    fn rebuild_instances(&mut self, renderer: &mut Renderer) {
        // A comparison has its own instances after the model's.
        if self.diff.is_some() {
            return;
        }
        let mut list = self.renderer_instances();
        if self.model.balls.is_some()
            && let Some(bv) = &mut self.ball_view
        {
            bv.base = list.len();
            bv.shown = 0;
            for k in 0..bv.cap {
                let (slot, color, edge) = bv.kinds[k % bv.kinds.len()];
                list.push(Instance { slot, model: glam::Mat4::IDENTITY, color, edge, pick: 0, flags: kb_render::INST_HIDDEN });
            }
        }
        renderer.set_instances(&list);
        self.restore_flags(renderer);
    }
}

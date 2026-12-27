//! Agents' changes to the open window's model (`docs/plans/agent-tools.md`, phase 4): each is one
//! undo step labelled `Agent: …`, refused while the builder is in the middle of something. The
//! answer waits for connectivity and the mechanism to rebuild, then says what changed. A run
//! (`simulate`) plays in the window and puts every part back after.

use kb_sim::agent_edit::{Change, Plan};
use serde_json::{Value, json};
use std::sync::mpsc::Sender;
use std::time::{Duration, Instant};

/// The longest an answer waits for the model to rebuild.
const REBUILD_WAIT: Duration = Duration::from_secs(90);
/// The longest an answer waits for the parts that cut into each other to be found.
const OVERLAP_WAIT: Duration = Duration::from_secs(30);
/// The longest a run's answer waits in all, cams measured first included: under the server's own
/// wait for the window ([`crate::live`]'s `ANSWER_WAIT`, 180 s).
const RUN_WAIT: Duration = Duration::from_secs(170);
/// Overlaps one answer lists.
const OVERLAPS_LISTED: usize = 60;

/// Pairs of parts that cut into each other, by handle, the lesser first.
type Cuts = std::collections::BTreeSet<(String, String)>;

fn cut(a: &str, b: &str) -> (String, String) {
    if a <= b { (a.to_string(), b.to_string()) } else { (b.to_string(), a.to_string()) }
}

/// Puts the parts that cut into each other in an answer: all of them under `overlaps`, or with
/// `before` (the pairs there before a change) only the new ones, under `overlaps_new`.
fn put_overlaps(v: &mut Value, m: &kb_sim::model::Model, found: Option<&[kb_sim::interference::Overlap]>, before: Option<&Cuts>) {
    let Some(found) = found else {
        v["overlaps_note"] = json!("the parts that cut into each other are not found yet: live_check lists them in a moment");
        return;
    };
    let h = kb_sim::handles::Handles::new(m);
    let mut list = kb_sim::agent::overlaps(m, &h, found);
    let key = if let Some(before) = before {
        list.retain(|o| !before.contains(&cut(o["part"].as_str().unwrap_or(""), o["into"].as_str().unwrap_or(""))));
        "overlaps_new"
    } else {
        "overlaps"
    };
    if list.len() > OVERLAPS_LISTED {
        v[format!("{key}_count")] = json!(list.len());
        list.truncate(OVERLAPS_LISTED);
    }
    v[key] = json!(list);
}
/// The longest run an agent may ask for (model seconds).
pub const MAX_RUN: f64 = 300.0;
/// Runs longer than this play as fast as they compute, unless asked otherwise (model seconds).
const RUSH_OVER: f64 = 30.0;
/// Pictures one run may take.
pub const MAX_SHOTS: usize = 6;

/// A request answered once the window has caught up.
pub struct Waiting {
    reply: Sender<Result<Value, String>>,
    /// The check before the change, and the handles then.
    before: Value,
    handles: kb_sim::handles::Handles,
    since: Instant,
    /// The parts that cut into each other before the change, when they were known.
    cuts: Option<Cuts>,
    /// A run's: when its clock began, once the cams were measured
    /// ([`kb_sim::model::Model::finding_cams`]), as the model waits for them before it moves.
    began: Option<Instant>,
    what: Wait,
}

enum Wait {
    /// An edit (or an undo): `did` says what, `undo` the label to undo it by.
    Rebuild { did: String, label: String, unsaved: usize, extra: Value },
    /// A run of `seconds` model time; `q0` each coordinate at the start; `build` it plays in
    /// Build (Space) rather than in Simulate.
    /// `shots`: model times to take a picture at, with `picture`; `pngs` those taken.
    Run {
        seconds: f64,
        q0: Vec<f64>,
        build: bool,
        shots: Vec<f64>,
        picture: crate::live_picture::Picture,
        pngs: Vec<(f64, String)>,
        /// Parts to explain as it ends.
        explain: Vec<String>,
        /// How each body has moved so far (`None`: no mechanism yet).
        motion: Option<Box<crate::live_motion::Motion>>,
    },
    /// **Find cams** is looking; what it finds is saved as one step.
    Cams,
    /// Answered as it stands (nothing was changed).
    Done(Value),
    /// `live_check`, answered once the parts that cut into each other are found.
    Check,
    /// `open_model`, answered once the model has loaded.
    Open(std::path::PathBuf),
}

impl Waiting {
    /// `open_model` is loading `path`.
    pub(crate) fn opening(reply: Sender<Result<Value, String>>, path: std::path::PathBuf) -> Self {
        let handles = kb_sim::handles::Handles::default();
        Waiting { reply, before: Value::Null, handles, since: Instant::now(), began: None, cuts: None, what: Wait::Open(path) }
    }

    /// An agent's cam search is under way: what it finds is the agent's step to save.
    pub(crate) fn finds_cams(&self) -> bool {
        matches!(self.what, Wait::Cams)
    }
}

/// What `hub_program` asks: the hub (none: every hub), its new program text, its file's name,
/// and parts to put on its ports (`A` to `F`, by handle; `""` takes a port's part off).
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct HubRequest {
    pub hub: Option<String>,
    pub program: Option<String>,
    pub file: Option<String>,
    #[serde(default)]
    pub ports: std::collections::BTreeMap<String, String>,
}

/// A program file's name: a plain `.py` name, in the model's folder.
fn program_file_ok(name: &str) -> bool {
    name.ends_with(".py") && name.len() > 3 && !name.contains(['/', '\\', ':', '"']) && !name.starts_with('.')
}

/// The most handles `live_status` and `select` list for the selection.
/// Rewrites the main file's `!KINEBRICK` lines as `meta` says: the dropped kinds go, the new lines
/// come in above the first part, and a lock wraps every part line in one `LOCKED` block.
pub(crate) fn write_meta(tx: &mut kb_editor::Tx, meta: &kb_sim::agent_edit::MetaLines) -> Result<(), kb_editor::EditError> {
    use kb_ldraw::{Line, Meta};
    let kind = |l: &Line| match l {
        Line::Meta(Meta::Kinebrick(t)) => t.split_whitespace().next().map(|w| w.to_ascii_uppercase()),
        _ => None,
    };
    let len = |tx: &kb_editor::Tx| tx.doc().file_len(0, 0).unwrap_or(0);
    for l in (0..len(tx)).rev() {
        let gone = tx.doc().entry((0, 0, l)).and_then(|e| kind(&e.line)).is_some_and(|k| meta.drop.contains(&k.as_str()));
        if gone {
            tx.remove((0, 0, l), 1)?;
        }
    }
    let parts: Vec<u32> = (0..len(tx)).filter(|&l| tx.doc().entry((0, 0, l)).is_some_and(|e| matches!(e.line, Line::Ref { .. }))).collect();
    if meta.lock
        && let (Some(&first), Some(&last)) = (parts.first(), parts.last())
    {
        tx.insert((0, 0, last + 1), ["0 !KINEBRICK LOCKED END".to_string()])?;
        tx.insert((0, 0, first), ["0 !KINEBRICK LOCKED BEGIN".to_string()])?;
    }
    let at = parts.first().copied().unwrap_or(len(tx));
    tx.insert((0, 0, at), meta.lines.iter().map(|t| format!("0 !KINEBRICK {t}")))
}

pub(crate) const SELECTION_LISTED: usize = 100;

/// The helpers `add_helper` fits.
const HELPER_KINDS: [&str; 8] = ["chain", "band", "string", "flexible_axle", "hose", "tube", "cable", "shock"];

impl std::fmt::Debug for Waiting {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("Waiting")
    }
}

impl crate::App {
    /// Why an agent may not change the model now, in words the builder would use.
    pub(crate) fn edit_blocked(&self) -> Result<(), String> {
        let m = self.model.as_ref().ok_or("no model is open")?;
        if let Some(t) = m.tool_in_progress() {
            return Err(format!("the builder is in the middle of a {t}: ask them to finish or cancel it (Enter or Esc) first"));
        }
        if m.model.drag.is_some() {
            return Err("the builder is dragging a part; try again when they let go".into());
        }
        let running = if m.model.balls.is_some() || m.model.ball_prep.is_some() {
            Some("a ball run is out")
        } else if m.build_play {
            Some("the model is playing in Build")
        } else if m.model.playing {
            Some("the model is playing")
        } else {
            None
        };
        if let Some(r) = running {
            return Err(format!("{r}: set_mode `stop` (or `build`) stops it, as the builder's Space or Esc does"));
        }
        if self.live_waiting.iter().any(|w| !matches!(w.what, Wait::Check)) {
            return Err("the last change is still being rebuilt; ask again in a moment".into());
        }
        if !m.all_ready() || m.model.conn_busy() || m.model.mech.is_none() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        Ok(())
    }

    /// The pairs of parts that cut into each other now, when they are known (asking starts the
    /// search for them).
    fn cuts_known(&mut self) -> Option<Cuts> {
        let m = self.model.as_mut()?;
        if !m.all_ready() || m.model.conn_busy() {
            return None;
        }
        let found = m.model.overlaps()?;
        let h = kb_sim::handles::Handles::new(&m.model);
        Some(found.iter().filter_map(|o| Some(cut(h.of_part(&m.model, o.a)?, h.of_part(&m.model, o.b)?))).collect())
    }

    /// The model as it stands in the window, with unsaved changes and the parts that cut into
    /// each other. It does not simulate. The answer waits for the overlaps to be found.
    pub(crate) fn live_check(&mut self, reply: Sender<Result<Value, String>>) {
        let Some(m) = self.model.as_mut() else { return drop(reply.send(Err("no model is open".into()))) };
        if !m.all_ready() || m.model.conn_busy() {
            return drop(reply.send(Err("the model is still loading or being rebuilt; ask again in a moment".into())));
        }
        m.model.overlaps();
        let handles = kb_sim::handles::Handles::new(&m.model);
        let w = Waiting { reply, before: Value::Null, handles, since: Instant::now(), began: None, cuts: None, what: Wait::Check };
        match self.try_answer(&w) {
            Some(answer) => drop(w.reply.send(answer)),
            None => self.live_waiting.push(w),
        }
    }

    /// A change: refused, or made as one undo step and answered once the model has rebuilt.
    pub(crate) fn live_edit(&mut self, change: &Change, reply: Sender<Result<Value, String>>) {
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            self.edit_blocked()?;
            let m = self.model.as_ref().ok_or("no model is open")?;
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            // Placing a part on a connector checks what each pose cuts into.
            let placing = matches!(change, Change::AddPart { on: Some(_), .. } | Change::SeatPart { .. });
            let collide = if placing { self.model.as_mut().and_then(|m| m.model.interference_world_now()) } else { None };
            let m = self.model.as_ref().ok_or("no model is open")?;
            let lib = self.lib.as_ref().map_err(|e| format!("the parts library is not open: {e}"))?;
            let libs = kb_sim::agent_edit::Libs { lib, store: &self.store, cache: &self.cache, collide: collide.as_ref() };
            let ready = kb_sim::agent_edit::prepare(&m.model, libs, change)?;
            let (Some(g), Ok(lib), Some(m)) = (self.gfx.as_mut(), self.lib.as_ref(), self.model.as_mut()) else {
                return Err("the window is not ready".into());
            };
            let unsaved = match ready.plan {
                Plan::Connections(ov) => m.set_connections_as(&mut g.renderer, lib, &self.cache, &self.store, &ov, &ready.label)?.len(),
                Plan::Add(lines) => {
                    m.paste_at(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, &lines, glam::DVec3::ZERO)?;
                    0
                }
                Plan::RemoveHelper(id) => {
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, |tx| {
                        let docs = tx.doc().docs().len() as u32;
                        let b = (0..docs)
                            .find_map(|d| kb_editor::helpers::find_block(tx.doc(), d, &id))
                            .ok_or_else(|| kb_editor::EditError::Helper("it is gone".into()))?;
                        kb_editor::helpers::remove(tx, &b)
                    })?;
                    0
                }
                Plan::Remove(lines) => {
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, |tx| kb_editor::ops::delete(tx, &lines))?;
                    0
                }
                Plan::Colour(lines, code) => {
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, |tx| {
                        for &at in &lines {
                            let cmd = kb_editor::lines::set_colour(tx.doc(), at, code)?;
                            tx.apply(cmd)?;
                        }
                        Ok(())
                    })?;
                    0
                }
                Plan::Replace(lines, file) => {
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, |tx| {
                        for &(at, colour) in &lines {
                            let cmd = kb_editor::lines::set_part(tx.doc(), at, &file, colour)?;
                            tx.apply(cmd)?;
                        }
                        Ok(())
                    })?;
                    0
                }
                Plan::Meta(meta) => {
                    if m.within().is_some() {
                        return Err("the builder is editing a submodel: the ball run and level lines go in the main model".into());
                    }
                    m.edit(&mut g.renderer, lib, &self.cache, &self.store, &ready.label, |tx| write_meta(tx, &meta))?;
                    0
                }
                Plan::Transform(turns) => {
                    m.turn_parts_as(&mut g.renderer, lib, &self.cache, &self.store, &turns, &ready.label)?;
                    0
                }
                Plan::Timeline(tl) => {
                    m.set_timeline(&mut g.renderer, lib, &self.cache, &self.store, tl, &ready.label)?;
                    0
                }
            };
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Rebuild { did: ready.did, label: ready.label, unsaved, extra: ready.extra },
            })
        };
        match start() {
            Ok(w) => {
                self.applied_overlay = None;
                self.live_waiting.push(w);
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// A helper fitted on `parts` by the tool the builder's own key runs, with the app's choice
    /// of size (`resize` steps from it), kept at once: one undo step.
    pub(crate) fn live_helper(&mut self, kind: &str, parts: &[String], resize: i32, reply: Sender<Result<Value, String>>) {
        use kb_editor::curve::CurveKind;
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            if !HELPER_KINDS.contains(&kind) {
                return Err(format!("unknown helper {kind:?}: {}", HELPER_KINDS.join(", ")));
            }
            if !(-40..=40).contains(&resize) {
                return Err("resize must be from -40 to 40 steps".into());
            }
            self.edit_blocked()?;
            let m = self.model.as_ref().ok_or("no model is open")?;
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            let mut set = std::collections::BTreeSet::new();
            for p in parts {
                if kb_editor::helpers::piece_id(p.split('@').next().unwrap_or(p)).is_some() {
                    return Err(format!("{p} is a piece of a helper: name the parts the new helper goes on"));
                }
                set.extend(handles.resolve(p)?);
            }
            if set.is_empty() {
                return Err("name the parts it goes on (the guide's `mechanisms` says which, for each helper)".into());
            }
            let (Some(g), Ok(lib), Some(m)) = (self.gfx.as_mut(), self.lib.as_ref(), self.model.as_mut()) else {
                return Err("the window is not ready".into());
            };
            let (r, cache, store) = (&mut g.renderer, &self.cache, &self.store);
            if m.within().is_some() && !matches!(kind, "chain" | "band") {
                return Err(
                    "strings, hoses, flexible axles, tubes, cables and shocks start in the main model: its parts, not a submodel's".into(),
                );
            }
            let depth = m.model.editor.undo_depth();
            // The tools work on the selection. A helper that does not go in leaves the
            // builder's own selection as it was.
            let theirs = (m.selection.clone(), m.selected);
            let primary = set.iter().next().copied();
            m.set_selection(r, set, primary);
            let mut extra = json!({});
            // Each tool as its key runs it; one that opens a session to adjust is kept as Enter does.
            let mut fit_it = || -> Result<String, String> {
                Ok(match kind {
                    "chain" => {
                        crate::chain_ui::wrap(m, r, lib, cache, store).map_err(|e| format!("could not wrap a chain: {e}"))?;
                        if resize != 0
                            && let Err(e) = crate::chain_ui::resize(m, r, lib, cache, store, resize)
                        {
                            crate::chain_ui::cancel(m, r, lib, cache, store);
                            return Err(format!("could not change the chain's length: {e}"));
                        }
                        let s = m.chain.clone().ok_or("the chain did not go in")?;
                        extra["helper"] = json!(s.id);
                        extra["link_parts"] = s.choices.iter().map(|(p, t)| json!({"part": p, "title": t})).collect();
                        if !s.notes.is_empty() {
                            extra["notes"] = json!(s.notes);
                        }
                        if let Some(p) = &s.problem {
                            extra["warning"] = json!(p);
                        }
                        let text = crate::chain_ui::banner(&s);
                        crate::chain_ui::keep(m, r);
                        text
                    }
                    "band" => {
                        crate::band_ui::add(m, r, lib, cache, store).map_err(|e| format!("could not add a band: {e}"))?;
                        if resize != 0
                            && let Err(e) = crate::band_ui::resize(m, r, lib, cache, store, resize)
                        {
                            crate::band_ui::cancel(m, r, lib, cache, store);
                            return Err(format!("could not change the band's size: {e}"));
                        }
                        let s = m.band.clone().ok_or("the band did not go in")?;
                        let sizes = crate::band_ui::choices(m);
                        extra["helper"] = json!(s.id);
                        extra["sizes"] = sizes.iter().enumerate().map(|(k, (p, t))| json!({"size": k, "part": p, "title": t})).collect();
                        extra["size"] = json!(s.size);
                        if let Some(p) = &s.problem {
                            extra["warning"] = json!(p);
                        }
                        let belt = sizes.get(s.size).map_or_else(String::new, |(p, t)| format!("{p} {t}"));
                        let text = format!("Band {belt}: {}", crate::band_ui::fit_text(m, &s));
                        crate::band_ui::keep(m, r);
                        text
                    }
                    "string" => crate::string_ui::add(m, r, lib, cache, store).map_err(|e| format!("could not add a string: {e}"))?,
                    "shock" => crate::shock_ui::fit(m, r, lib, cache, store).map_err(|e| format!("could not fit the shock: {e}"))?,
                    _ => {
                        let curve = match kind {
                            "flexible_axle" => CurveKind::Axle,
                            "hose" => CurveKind::Hose,
                            "cable" => CurveKind::CABLE,
                            _ => CurveKind::Tube,
                        };
                        crate::curve_ui::add(m, r, lib, cache, store, curve).map_err(|e| format!("could not bend it in: {e}"))?;
                        if resize != 0
                            && let Err(e) = crate::curve_ui::resize(m, r, lib, cache, store, resize)
                        {
                            crate::curve_ui::cancel(m, r, lib, cache, store);
                            return Err(format!("could not change its length: {e}"));
                        }
                        let s = m.curve.clone().ok_or("it did not go in")?;
                        extra["helper"] = json!(s.id);
                        if let Some(p) = &s.problem {
                            extra["warning"] = json!(p);
                        }
                        let text = crate::curve_ui::banner(&s);
                        crate::curve_ui::keep(m, r);
                        text
                    }
                })
            };
            let fit = match fit_it() {
                Ok(fit) if m.model.editor.undo_depth() > depth => fit,
                refused => {
                    m.set_selection(r, theirs.0, theirs.1);
                    return Err(refused.err().unwrap_or_else(|| "nothing was added".into()));
                }
            };
            let label = format!("Agent: add {} on {}", kind.replace('_', " "), parts.join(", "));
            m.model.editor.relabel(&label);
            m.model.editor.seal();
            // The banner's text without its hints for the keys and the pointer.
            let fit = [" · U / I", " Drag an end"].iter().fold(fit.as_str(), |f, cut| f.split(cut).next().unwrap_or(f)).trim().to_string();
            extra["fit"] = json!(fit);
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Rebuild {
                    did: format!("added a {} on {}", kind.replace('_', " "), parts.join(", ")),
                    label,
                    unsaved: 0,
                    extra,
                },
            })
        };
        match start() {
            Ok(w) => {
                self.applied_overlay = None;
                self.live_waiting.push(w);
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// The builder's selection, by handle (each part once, at most `SELECTION_LISTED`).
    pub(crate) fn selection_handles(m: &crate::view::ModelView) -> Value {
        let h = kb_sim::handles::Handles::new(&m.model);
        let mut seen = std::collections::BTreeSet::new();
        let list: Vec<&str> = m.selection.iter().filter_map(|&i| h.get(i)).filter(|s| seen.insert(*s)).collect();
        let mut v = json!({"selected": list.iter().take(SELECTION_LISTED).collect::<Vec<_>>(), "selected_count": list.len()});
        if let Some(p) = m.selected.and_then(|i| h.get(i)) {
            v["primary"] = json!(p);
        }
        v
    }

    /// The model's controllers (battery boxes, speed regulators), each with its setting and the
    /// motors wired to it.
    fn controllers(m: &crate::view::ModelView) -> Value {
        let h = kb_sim::handles::Handles::new(&m.model);
        let mech = m.model.mech.as_deref();
        m.model
            .controls
            .list
            .iter()
            .map(|c| {
                let motor = |k: &usize| mech.and_then(|x| x.motors.get(*k)).and_then(|mo| h.of_part(&m.model, mo.part));
                let free = |k: &usize| mech.and_then(|x| x.unconnected_motors.get(*k)).and_then(|mo| h.of_part(&m.model, mo.part));
                let mut motors: Vec<&str> = c.motors.iter().filter_map(motor).collect();
                motors.extend(c.free.iter().filter_map(|(k, _)| free(k)));
                let n = c.kind.steps() as i32;
                json!({
                    "part": h.of_part(&m.model, c.part),
                    "name": c.name,
                    "setting": c.setting,
                    "setting_text": crate::controller_ui::setting_text(c, c.setting),
                    "settings": format!("{} to {n}: 0 is off, negative runs the motors backward", -n),
                    "motors": motors,
                })
            })
            .collect()
    }

    /// Sets a controller's switch or dial (`part` names it, or one of its motors), as the
    /// builder's click does: not an undo step and not saved, like playing. With no setting it
    /// only answers with the controllers.
    pub(crate) fn live_controller(&mut self, part: Option<&str>, setting: Option<i32>) -> Result<Value, String> {
        let m = self.model.as_mut().ok_or("no model is open")?;
        if !m.all_ready() || m.model.conn_busy() || m.model.mech.is_none() {
            return Err("the model is still loading or being rebuilt; ask again in a moment".into());
        }
        if m.model.controls.list.is_empty() {
            return Err("the model has no battery box or speed regulator wired to anything (add_helper `cable` wires one)".into());
        }
        let Some(setting) = setting else { return Ok(json!({"controllers": Self::controllers(m)})) };
        let part = part.ok_or("name the controller (`part`), or a motor wired to it")?;
        let h = kb_sim::handles::Handles::new(&m.model);
        let insts = h.resolve(part)?;
        let c = m.model.conn.as_ref().ok_or("connectivity is not built yet")?;
        let parts: Vec<u32> = insts.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
        let mech = m.model.mech.as_deref();
        let wired_to = |ctl: &kb_sim::controls::Controller| {
            parts.contains(&ctl.part)
                || ctl.motors.iter().any(|k| mech.and_then(|x| x.motors.get(*k)).is_some_and(|mo| parts.contains(&mo.part)))
                || ctl.free.iter().any(|(k, _)| mech.and_then(|x| x.unconnected_motors.get(*k)).is_some_and(|mo| parts.contains(&mo.part)))
        };
        let k =
            m.model.controls.list.iter().position(wired_to).ok_or_else(|| format!("{part} is no controller, nor a motor wired to one"))?;
        let n = m.model.controls.list[k].kind.steps() as i32;
        if !(-n..=n).contains(&setting) {
            return Err(format!("this controller's settings are {} to {n}", -n));
        }
        m.set_control(k, setting)?;
        let c = &m.model.controls.list[k];
        Ok(json!({
            "did": format!("set {} to {}", c.name, crate::controller_ui::setting_text(c, setting)),
            "controllers": Self::controllers(m),
            "note": "not saved and not an undo step: every controller opens off. simulate plays with it",
        }))
    }

    /// *Real motors* on or off, as the Selection pane's fold: motors slow under load and draw
    /// current from their power. Not saved and not an undo step.
    pub(crate) fn live_real_motors(&mut self, on: bool) -> Result<Value, String> {
        self.edit_blocked()?;
        let lib = self.lib.as_ref().map_err(|e| format!("the parts library is not open: {e}"))?;
        let m = self.model.as_mut().ok_or("no model is open")?;
        if on == m.model.real.is_some() {
            return Err(format!("real motors are already {}", if on { "on" } else { "off" }));
        }
        let playing = m.model.playing;
        let warnings = crate::controls_ui::apply(m, lib, &self.cache, &crate::controls_ui::Act { real: Some((on, None)), command: None });
        // The builder's switch plays the model at once; here simulate plays it.
        m.model.playing = playing;
        if on && m.model.real.is_none() {
            return Err(if warnings.is_empty() { "real motors could not start".into() } else { warnings.join("; ") });
        }
        let mut v = json!({
            "did": format!("real motors {}", if on { "on: motors slow under load, from their power" } else { "off: motors run at their set speed" }),
            "note": "not saved and not an undo step: a model opens with real motors off",
        });
        if !warnings.is_empty() {
            v["warnings"] = json!(warnings);
        }
        Ok(v)
    }

    /// A hub's program (Pybricks): read it, or write it and the hub's setup. The program is a file
    /// beside the saved model; the setup (which file, which parts on which ports) is a `PROGRAM`
    /// line in the model, one undo step. The programs start again from the top.
    pub(crate) fn live_hub(&mut self, q: crate::live_edit::HubRequest, reply: Sender<Result<Value, String>>) {
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            let lib = self.lib.as_ref().map_err(|e| format!("the parts library is not open: {e}"))?.clone();
            let m = self.model.as_ref().ok_or("no model is open")?;
            if !m.all_ready() || m.model.conn_busy() {
                return Err("the model is still loading or being rebuilt; ask again in a moment".into());
            }
            let handles = kb_sim::handles::Handles::new(&m.model);
            let scene = &m.model.loaded.scene;
            let doc = m.model.editor.doc();
            // Every hub in the model, by handle, with its part line.
            let mut hubs: Vec<(String, kb_editor::At)> = Vec::new();
            for i in 0..scene.instances.len() {
                if let (Some(at), Some(h)) = (crate::program_ui::hub_line(m, &lib, i), handles.get(i))
                    && !hubs.iter().any(|x| x.1 == at)
                {
                    hubs.push((h.to_string(), at));
                }
            }
            let running = hubs_report(&m.model, 40);
            let Some(name) = &q.hub else {
                if q.program.is_some() || q.file.is_some() || !q.ports.is_empty() {
                    return Err("name the hub (`hub`)".into());
                }
                let list: Vec<&str> = hubs.iter().map(|x| x.0.as_str()).collect();
                return Ok(self.done(json!({"hubs": list, "programs": running}), reply.clone()));
            };
            let insts = handles.resolve(name)?;
            let hub = insts
                .iter()
                .find_map(|&i| crate::program_ui::hub_line(m, &lib, i))
                .ok_or_else(|| format!("{name} is not a programmable hub"))?;
            let (d, f, _) = hub;
            // Its PROGRAM line now, if it has one.
            let now = kb_sim::hubs::lines(scene).into_iter().find(|l| kb_editor::helpers::find_id(doc, d, f, &l.hub) == Some(hub));
            let dir = {
                let p = &m.model.loaded.path;
                p.is_file().then(|| p.parent().map(std::path::Path::to_path_buf)).flatten()
            };
            let file = q.file.clone().or_else(|| now.as_ref().map(|l| l.file.clone())).unwrap_or_else(|| format!("{name}.py"));
            if !program_file_ok(&file) {
                return Err(format!("{file:?} is no program file name: a name ending in .py, without a folder"));
            }
            let path = dir.as_ref().map(|d| d.join(&file));
            let mut answer = json!({"hub": name, "file": file});
            if let Some(p) = &path {
                answer["path"] = json!(p.display().to_string());
            }
            if let Some(l) = &now {
                let port = |id: &Option<String>| id.as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id));
                let on: serde_json::Map<String, Value> = l
                    .ports
                    .iter()
                    .enumerate()
                    .filter_map(|(k, id)| {
                        let at = port(id)?;
                        let i = scene.instances.iter().position(|x| x.origin == at)?;
                        Some((((b'A' + k as u8) as char).to_string(), json!(handles.get(i))))
                    })
                    .collect();
                answer["ports"] = Value::Object(on);
            }
            answer["running"] = json!(
                running.as_array().map(|a| a
                    .iter()
                    .filter(|x| x["hub"] == json!(now.as_ref().map(|l| &l.hub)))
                    .cloned()
                    .collect::<Vec<_>>())
            );
            let reading = q.program.is_none() && q.file.is_none() && q.ports.is_empty();
            if reading {
                if let Some(p) = path.as_ref().filter(|_| now.is_some()) {
                    answer["program"] = json!(std::fs::read_to_string(p).map(|t| t.replace("\r\n", "\n")).unwrap_or_default());
                } else if now.is_none() {
                    answer["note"] = json!("this hub has no program yet: give `program` (and `ports`) to set one up");
                }
                return Ok(self.done(answer, reply.clone()));
            }
            self.edit_blocked()?;
            let m = self.model.as_ref().ok_or("no model is open")?;
            let path = match (path, dir) {
                (Some(p), Some(_)) => p,
                _ => {
                    return Err(
                        "the model has not been saved yet: its hub programs are files beside it, so ask the builder to save it first"
                            .into(),
                    );
                }
            };
            // The ports: as the line has them, then as asked.
            let doc = m.model.editor.doc();
            let mut ports: [Option<kb_editor::At>; kb_hub::PORTS] = Default::default();
            let mut pf: [Option<kb_editor::At>; kb_sim::hubs::PF] = Default::default();
            if let Some(l) = &now {
                for (k, id) in l.ports.iter().enumerate() {
                    ports[k] = id.as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id));
                }
                for (k, id) in l.pf.iter().enumerate() {
                    pf[k] = id.as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id));
                }
            }
            for (letter, part) in &q.ports {
                let key = letter.trim().to_ascii_uppercase();
                let slot = match key.as_bytes() {
                    [c] if (b'A'..b'A' + kb_hub::PORTS as u8).contains(c) => &mut ports[(c - b'A') as usize],
                    _ => match (0..kb_sim::hubs::PF).find(|&i| kb_sim::hubs::pf_key(i) == key) {
                        Some(i) => &mut pf[i],
                        None => {
                            return Err(format!(
                                "{letter:?} is no port: A to {}, or PF1R to PF4B for a Power Functions motor",
                                (b'A' + kb_hub::PORTS as u8 - 1) as char
                            ));
                        }
                    },
                };
                *slot = if part.trim().is_empty() {
                    None
                } else {
                    let i = *handles.resolve(part)?.first().ok_or("no such part")?;
                    let at = m.model.loaded.scene.instances[i].origin;
                    if (at.0, at.1) != (d, f) {
                        return Err(format!("{part} is not in the same file as the hub: a port's part must be"));
                    }
                    Some(at)
                };
            }
            if let Some(text) = &q.program {
                std::fs::write(&path, text).map_err(|e| format!("could not write {}: {e}", path.display()))?;
                answer["wrote"] = json!(path.display().to_string());
                if let Some(Err(e)) = kb_hub::mpy_cross().map(|_| kb_hub::package(&path)) {
                    let e = kb_sim::hubs::parse_error(&e);
                    answer["check_error"] = json!({"message": e.message, "line": e.line, "file": e.file});
                }
            }
            let setup = crate::program_ui::Setup { hub, file: file.clone(), ports, pf };
            let same = now.as_ref().is_some_and(|l| {
                l.file == file
                    && (0..kb_hub::PORTS)
                        .all(|k| l.ports[k].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id)) == setup.ports[k])
                    && (0..kb_sim::hubs::PF)
                        .all(|k| l.pf[k].as_ref().and_then(|id| kb_editor::helpers::find_id(doc, d, f, id)) == setup.pf[k])
            });
            let (Some(g), Some(m)) = (self.gfx.as_mut(), self.model.as_mut()) else { return Err("the window is not ready".into()) };
            if same {
                // Only the program changed: the hubs start it again.
                if let Some(hubs) = &m.model.hubs {
                    hubs.restart();
                }
                answer["did"] = json!(format!("wrote {name}'s program; it starts again from the top"));
                answer["saved"] = json!("the program file is written; the model itself is unchanged");
                return Ok(self.done(answer, reply.clone()));
            }
            let before = kb_sim::agent::check(&m.model)?;
            let label = format!("Agent: program hub {name}");
            m.edit(&mut g.renderer, &lib, &self.cache, &self.store, &label, |tx| crate::program_ui::write_setup(tx, &setup).map(|_| ()))?;
            if let Some(hubs) = &m.model.hubs {
                hubs.restart();
            }
            answer.as_object_mut().map(|o| o.remove("running"));
            answer["note"] = json!("the program file is written beside the model; the PROGRAM line is an unsaved change in the model");
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Rebuild { did: format!("set up {name} to run {file}"), label, unsaved: 0, extra: answer },
            })
        };
        match start() {
            Ok(w) => self.live_waiting.push(w),
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// A request answered as it stands, through the queue (as an edit's answer is).
    fn done(&self, v: Value, reply: Sender<Result<Value, String>>) -> Waiting {
        Waiting {
            reply,
            before: Value::Null,
            handles: kb_sim::handles::Handles::default(),
            since: Instant::now(),
            began: None,
            cuts: None,
            what: Wait::Done(v),
        }
    }

    /// Selects parts in the window, as the builder's clicks do (no undo step): empty selects none.
    pub(crate) fn live_select(&mut self, parts: &[String]) -> Result<Value, String> {
        let (Some(g), Some(m)) = (self.gfx.as_mut(), self.model.as_mut()) else { return Err("no model is open".into()) };
        if m.placing.is_some() || m.tool_in_progress().is_some() || m.model.drag.is_some() {
            return Err("the builder is in the middle of something: try again when they are done".into());
        }
        let h = kb_sim::handles::Handles::new(&m.model);
        let mut set = std::collections::BTreeSet::new();
        let mut primary = None;
        for p in parts {
            let hits = h.resolve(p)?;
            primary = primary.or(hits.first().copied());
            set.extend(hits);
        }
        m.set_selection(&mut g.renderer, set, primary);
        Ok(Self::selection_handles(m))
    }

    /// *Make submodel* on `parts` (named `name`, else the app's suggestion), or *Release
    /// submodel* on the submodels they are in: one undo step each, as the builder's keys do.
    pub(crate) fn live_submodel(&mut self, parts: &[String], name: Option<&str>, release: bool, reply: Sender<Result<Value, String>>) {
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            self.edit_blocked()?;
            let m = self.model.as_ref().ok_or("no model is open")?;
            if m.within().is_some() {
                return Err("the builder is editing inside a submodel: ask them to leave it (Esc) first".into());
            }
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            let mut set = std::collections::BTreeSet::new();
            for p in parts {
                set.extend(handles.resolve(p)?);
            }
            if set.is_empty() {
                return Err("name at least one part".into());
            }
            let (Some(g), Ok(lib), Some(m)) = (self.gfx.as_mut(), self.lib.as_ref(), self.model.as_mut()) else {
                return Err("the window is not ready".into());
            };
            let (r, cache, store) = (&mut g.renderer, &self.cache, &self.store);
            // The builder's commands work on the selection; one that fails leaves theirs as it was.
            let theirs = (m.selection.clone(), m.selected);
            let primary = set.iter().next().copied();
            m.set_selection(r, set, primary);
            let done = if release {
                match m.release_submodel(r, lib, cache, store) {
                    Ok(Some((kept, n))) => Ok((
                        format!("released {n} submodel(s) holding {}: their parts are loose parts now", parts.join(", ")),
                        if kept > 0 { json!({"note": format!("{kept} other placed cop(ies) of it stay a submodel")}) } else { json!({}) },
                        format!("Agent: release submodel of {}", parts.join(", ")),
                    )),
                    Ok(None) => Err(format!("{} is in no submodel of this model", parts.join(", "))),
                    Err(e) => Err(e),
                }
            } else {
                match m.cannot_make_submodel() {
                    Some(why) => Err(why),
                    None => {
                        let name = name.map_or_else(|| m.suggest_submodel_name(), str::to_string);
                        m.make_submodel(r, lib, cache, store, &name).map(|(n, extra)| {
                            let with = if extra > 0 { format!(", {extra} of them going with a helper") } else { String::new() };
                            let file = kb_editor::submodel::file_name(&name).unwrap_or_else(|| name.clone());
                            (
                                format!("made {n} part(s) a submodel, {file}{with}"),
                                json!({"submodel": file}),
                                format!("Agent: make submodel {file}"),
                            )
                        })
                    }
                }
            };
            let (did, extra, label) = match done {
                Ok(d) => d,
                Err(e) => {
                    m.set_selection(r, theirs.0, theirs.1);
                    return Err(e);
                }
            };
            m.model.editor.relabel(&label);
            m.model.editor.seal();
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Rebuild { did, label, unsaved: 0, extra },
            })
        };
        match start() {
            Ok(w) => {
                self.applied_overlay = None;
                self.live_waiting.push(w);
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// **Find cams**: the search runs on its worker; what it finds is saved as one undo step.
    pub(crate) fn live_find_cams(&mut self, reply: Sender<Result<Value, String>>) {
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            self.edit_blocked()?;
            let m = self.model.as_mut().ok_or("no model is open")?;
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            m.model.find_cams();
            Ok(Waiting { reply: reply.clone(), before, handles, since: Instant::now(), began: None, cuts: cuts.clone(), what: Wait::Cams })
        };
        match start() {
            Ok(w) => self.live_waiting.push(w),
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// The cams an agent's search found: saved as its step (then the model rebuilds), or said to
    /// be none.
    fn save_cams(&mut self, w: &mut Waiting) {
        if !w.finds_cams() {
            return;
        }
        let (Some(g), Ok(lib), Some(m)) = (self.gfx.as_mut(), self.lib.as_ref(), self.model.as_mut()) else { return };
        let Some(found) = m.model.cams_to_save.take() else { return };
        let Some(c) = &m.model.conn else {
            w.what = Wait::Done(json!({"did": "no cams found", "cams_new": [], "saved": false}));
            return;
        };
        // A cam already saved or switched off is left as it is, whichever of its bodies' parts
        // name it.
        let cl = &c.graph.cluster_of;
        let bodies = |(a, b): (u32, u32)| (cl.get(a as usize).copied(), cl.get(b as usize).copied());
        let mut ov = c.overrides.clone();
        let new: Vec<(u32, u32)> = found
            .into_iter()
            .filter(|&p| {
                let (x, y) = bodies(p);
                !ov.cams.iter().chain(&ov.cams_off).any(|&q| bodies(q) == (x, y) || bodies(q) == (y, x))
            })
            .collect();
        let h = kb_sim::handles::Handles::new(&m.model);
        let pair = |&(a, b): &(u32, u32)| json!({"cam": h.of_part(&m.model, a), "follower": h.of_part(&m.model, b)});
        let already: Vec<Value> = ov.cams.iter().map(pair).collect();
        if new.is_empty() {
            w.what = Wait::Done(json!({"did": "no new cams found", "cams_new": [], "cams_already_saved": already, "saved": false}));
            return;
        }
        let cams: Vec<Value> = new.iter().map(pair).collect();
        ov.cams.extend(new);
        let label = "Agent: find cams".to_string();
        w.what = match m.set_connections_as(&mut g.renderer, lib, &self.cache, &self.store, &ov, &label) {
            Ok(unsaved) => Wait::Rebuild {
                did: format!("found {} cam(s): saved in the model", cams.len()),
                label,
                unsaved: unsaved.len(),
                extra: json!({"cams_new": cams, "cams_already_saved": already}),
            },
            Err(e) => Wait::Done(json!({"did": format!("found {} cam(s) but could not save them: {e}", cams.len()), "cams_new": cams})),
        };
        w.since = Instant::now();
        self.applied_overlay = None;
    }

    /// Undoes (or redoes) the step on top, when an agent made it.
    pub(crate) fn live_undo(&mut self, redo: bool, reply: Sender<Result<Value, String>>) {
        let cuts = self.cuts_known();
        let mut start = || -> Result<Waiting, String> {
            self.edit_blocked()?;
            let m = self.model.as_ref().ok_or("no model is open")?;
            let top = if redo { m.model.editor.redo_label() } else { m.model.editor.undo_label() };
            let word = if redo { "redo" } else { "undo" };
            let label = match top {
                Some(l) if l.starts_with("Agent:") => l.to_string(),
                Some(l) => return Err(format!("the step to {word} is the builder's own ({l}); an agent only takes back its own steps")),
                None => return Err(format!("there is nothing to {word}")),
            };
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            let (Some(g), Ok(lib), Some(m)) = (self.gfx.as_mut(), self.lib.as_ref(), self.model.as_mut()) else {
                return Err("the window is not ready".into());
            };
            let done = if redo {
                m.redo(&mut g.renderer, lib, &self.cache, &self.store)
            } else {
                m.undo(&mut g.renderer, lib, &self.cache, &self.store)
            };
            if !done {
                return Err(format!("nothing to {word}"));
            }
            let did = format!("{}: {}", if redo { "redid" } else { "undid" }, label.trim_start_matches("Agent:").trim());
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Rebuild { did, label, unsaved: 0, extra: Value::Null },
            })
        };
        match start() {
            Ok(w) => {
                self.applied_overlay = None;
                self.live_waiting.push(w);
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// Plays the model for `seconds`, then answers with what moved and puts it back.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn live_simulate(
        &mut self,
        seconds: f64,
        fast: Option<bool>,
        pictures: usize,
        picture: crate::live_picture::Picture,
        valves: &[(String, i8)],
        explain: &[String],
        reply: Sender<Result<Value, String>>,
    ) {
        let cuts: Option<Cuts> = None;
        let mut start = || -> Result<Waiting, String> {
            if !(0.1..=MAX_RUN).contains(&seconds) {
                return Err(format!("seconds must be from 0.1 to {MAX_RUN}"));
            }
            if pictures > MAX_SHOTS {
                return Err(format!("at most {MAX_SHOTS} pictures a run"));
            }
            if !crate::mcp::SIZES.contains(&picture.width) || !crate::mcp::SIZES.contains(&picture.height) {
                return Err(format!("width and height must be from {} to {}", crate::mcp::SIZES.start(), crate::mcp::SIZES.end()));
            }
            // Evenly through the run, the last at its end.
            let shots: Vec<f64> = (1..=pictures).map(|k| seconds * k as f64 / pictures as f64).collect();
            self.edit_blocked()?;
            let (Some(g), Some(m)) = (self.gfx.as_mut(), self.model.as_mut()) else { return Err("the window is not ready".into()) };
            let before = kb_sim::agent::check(&m.model)?;
            let handles = kb_sim::handles::Handles::new(&m.model);
            if explain.len() > crate::live_explain::MAX_EXPLAINED {
                return Err(format!("explain at most {} parts a run", crate::live_explain::MAX_EXPLAINED));
            }
            for p in explain {
                kb_sim::agent_edit::part(&m.model, &handles, p)?;
            }
            let build = m.build;
            if build {
                m.start_build_play(&mut g.renderer)?;
            } else {
                m.reset_sim(&mut g.renderer);
                m.model.playing = true;
            }
            // Valves set as the run starts, as the builder flips them.
            for (part, position) in valves {
                if let Err(e) = set_valve(m, &mut g.renderer, part, *position) {
                    if build {
                        m.stop_build_play(&mut g.renderer);
                    } else {
                        m.model.playing = false;
                        m.reset_sim(&mut g.renderer);
                    }
                    return Err(e);
                }
            }
            m.model.rushed.clear();
            let rush = fast.unwrap_or(seconds > RUSH_OVER);
            m.model.rush = rush.then(|| rush_to(&shots, seconds));
            let q0 = m.model.mech.as_ref().map(|x| x.q.clone()).unwrap_or_default();
            let motion = m.model.mech.as_deref().map(|x| Box::new(crate::live_motion::Motion::new(x)));
            Ok(Waiting {
                reply: reply.clone(),
                before,
                handles,
                since: Instant::now(),
                began: None,
                cuts: cuts.clone(),
                what: Wait::Run {
                    seconds,
                    q0,
                    build,
                    shots,
                    picture: picture.clone(),
                    pngs: Vec::new(),
                    explain: explain.to_vec(),
                    motion,
                },
            })
        };
        match start() {
            Ok(w) => {
                self.drive_mode = false;
                self.live_waiting.push(w);
            }
            Err(e) => drop(reply.send(Err(e))),
        }
    }

    /// Ends the requests still waiting with `why`: their model is no longer in front.
    pub(crate) fn drop_waiting(&mut self, why: &str) {
        for w in std::mem::take(&mut self.live_waiting) {
            let _ = w.reply.send(Err(why.into()));
        }
    }

    /// Each frame: answers the requests the window has caught up with.
    pub(crate) fn pump_live(&mut self) {
        if self.live_waiting.is_empty() {
            return;
        }
        for mut w in std::mem::take(&mut self.live_waiting) {
            if matches!(w.what, Wait::Run { .. }) && w.began.is_none() && self.model.as_ref().is_some_and(|m| !m.model.finding_cams()) {
                w.began = Some(Instant::now());
            }
            self.take_shots(&mut w);
            self.save_cams(&mut w);
            match self.try_answer(&w) {
                Some(answer) => drop(w.reply.send(answer)),
                None => self.live_waiting.push(w),
            }
        }
    }

    /// During a run: the pictures whose time has come.
    fn take_shots(&mut self, w: &mut Waiting) {
        let Wait::Run { seconds, shots, picture, pngs, motion, .. } = &mut w.what else { return };
        // What a rushed run passed over since the last frame: a swing is followed through it.
        if let Some(m) = self.model.as_mut().filter(|m| !m.model.rushed.is_empty()) {
            let passed = std::mem::take(&mut m.model.rushed);
            if let (Some(mo), Some(mut mech)) = (motion.as_mut(), m.model.mech.as_deref().cloned()) {
                let n = mech.q.len();
                for (t, q) in passed.into_iter().filter(|(_, q)| q.len() == n) {
                    (mech.t, mech.q) = (t, q);
                    mech.update_poses();
                    mo.sample(&mech);
                }
            }
        }
        if let (Some(mo), Some(mech)) = (motion.as_mut(), self.model.as_ref().and_then(|m| m.model.mech.as_deref())) {
            mo.sample(mech);
        }
        let t = self.model.as_ref().and_then(|m| m.model.mech.as_ref()).map_or(0.0, |x| x.t);
        while shots.first().is_some_and(|&s| t >= s - 1e-6) {
            shots.remove(0);
            if let Ok(v) = self.live_picture(picture)
                && let Some(png) = v["pngs"][0].as_str()
            {
                pngs.push((t, png.to_string()));
            }
        }
        if let Some(rush) = self.model.as_mut().and_then(|m| m.model.rush.as_mut()) {
            *rush = rush_to(shots, *seconds);
        }
    }

    /// The answer to `w`, or `None` while it is not ready.
    fn try_answer(&mut self, w: &Waiting) -> Option<Result<Value, String>> {
        if let Wait::Open(path) = &w.what {
            return self.opened(path, w.since);
        }
        let Some(m) = self.model.as_mut() else { return Some(Err("the model was closed".into())) };
        match &w.what {
            // Answered above.
            Wait::Open(_) => None,
            Wait::Rebuild { did, label, unsaved, extra } => {
                let ready = m.all_ready() && !m.model.conn_busy() && m.model.mech.is_some();
                if !ready {
                    return (w.since.elapsed() > REBUILD_WAIT).then(|| {
                        Ok(json!({"did": did, "undo_label": label, "note": "the model is still rebuilding: check again in a moment"}))
                    });
                }
                // What the change left cutting into another part: found on a worker.
                let found = m.model.overlaps();
                if found.is_none() && w.since.elapsed() < OVERLAP_WAIT {
                    return None;
                }
                let after = kb_sim::agent::check(&m.model).ok()?;
                // Parts the edit gave an id are compared under their new handles.
                let now = kb_sim::handles::Handles::new(&m.model);
                let renames = kb_sim::handles::renames(&w.handles, &now);
                let cuts = w.cuts.as_ref().map(|c| {
                    let new = |h: &String| renames.iter().find(|(was, _)| was == h).map_or_else(|| h.clone(), |(_, now)| now.clone());
                    c.iter().map(|(a, b)| cut(&new(a), &new(b))).collect::<Cuts>()
                });
                let added = kb_sim::handles::added(&w.handles, &now);
                let mut before = w.before.clone();
                kb_sim::agent_edit::rename(&mut before, &renames);
                let mut v = json!({
                    "did": did,
                    "undo_label": label,
                    "changes": kb_sim::agent_edit::changes(&before, &after),
                    "saved": false,
                });
                if let Value::Object(o) = extra {
                    for (k, x) in o {
                        v[k] = x.clone();
                    }
                }
                if !added.is_empty() {
                    v["added"] = json!(added);
                }
                if !renames.is_empty() {
                    v["renamed"] = renames.iter().map(|(o, n)| json!({"was": o, "now": n})).collect();
                }
                put_overlaps(&mut v, &m.model, found.as_deref().map(Vec::as_slice), cuts.as_ref());
                if *unsaved > 0 {
                    v["note"] = json!(format!(
                        "{unsaved} link(s) name one copy of a repeated submodel and would read back as another copy's: they apply now but are not written"
                    ));
                }
                Some(Ok(v))
            }
            Wait::Done(v) => Some(Ok(v.clone())),
            Wait::Check => {
                let late = w.since.elapsed() > OVERLAP_WAIT;
                if !m.all_ready() || m.model.conn_busy() {
                    return late.then(|| Err("the model is still loading or being rebuilt; ask again in a moment".into()));
                }
                let found = m.model.overlaps();
                if found.is_none() && !late {
                    return None;
                }
                Some(kb_sim::agent::check(&m.model).map(|mut v| {
                    put_overlaps(&mut v, &m.model, found.as_deref().map(Vec::as_slice), None);
                    v
                }))
            }
            Wait::Cams => (w.since.elapsed() > REBUILD_WAIT)
                .then(|| Ok(json!({"note": "still looking for cams: what it finds is saved when it is done; check again in a moment"}))),
            Wait::Run { seconds, q0, build, pngs, explain, motion, .. } => {
                let began = w.began;
                let playing = if *build { m.build_play } else { m.model.playing };
                let t = m.model.mech.as_ref().map_or(0.0, |x| x.t);
                // The run's own time counts from when the cams were in; the whole wait has a cap.
                let run_limit = Duration::from_secs_f64((seconds * 4.0 + 30.0).min(150.0));
                let timed_out = began.is_some_and(|b| b.elapsed() > run_limit) || w.since.elapsed() > RUN_WAIT;
                if playing && t < *seconds && !timed_out {
                    return None;
                }
                let stopped_early = t < *seconds;
                let report = run_report(&m.model, &w.before, q0, t, motion.as_deref()).map(|mut r| {
                    crate::live_explain::run_why(&m.model, explain, &mut r);
                    r
                });
                m.model.rush = None;
                m.model.rushed.clear();
                let Some(g) = self.gfx.as_mut() else { return Some(report) };
                if *build {
                    m.stop_build_play(&mut g.renderer);
                } else {
                    m.model.playing = false;
                    m.reset_sim(&mut g.renderer);
                }
                Some(report.map(|mut r| {
                    r["pictures"] = pngs.iter().map(|(t, png)| json!({"t": (t * 100.0).round() / 100.0, "png": png})).collect();
                    if stopped_early {
                        r["note"] = json!(run_note(timed_out, began.is_some(), t, *seconds, w.since.elapsed()));
                    }
                    r
                }))
            }
        }
    }
}

/// How far a rushed run may play on: to the next picture, else its end, and the frame after it.
fn rush_to(shots: &[f64], seconds: f64) -> f64 {
    shots.first().copied().unwrap_or(seconds).min(seconds) + kb_sim::play_run::FRAME_DT
}

/// Why a run stopped before its `seconds`: it waited too long for the cams to be measured (it had
/// not started), took too long, or the builder (or the timeline's end) stopped it at `t`.
fn run_note(timed_out: bool, began: bool, t: f64, seconds: f64, waited: Duration) -> String {
    if timed_out && !began {
        format!(
            "the cams were still being measured after {:.0} s, so the run had not started: simulate again in a moment (the measuring goes on)",
            waited.as_secs_f64()
        )
    } else if timed_out {
        format!("the run took too long and was stopped at {t:.2} s")
    } else {
        format!("stopped at {t:.2} s, before {seconds} s: the builder (or the timeline's end) stopped it")
    }
}

/// How far past straight a valve's lever is put, to be well over its throw (10°) either way.
const VALVE_SET_DEGREES: f64 = 25.0;

/// Puts the valve `handle` names (its box or its lever) at `position` (+1, 0, −1) by turning its
/// lever, as a drag does. A valve drawn in one position (a single part) can't be worked.
fn set_valve(m: &mut crate::view::ModelView, r: &mut kb_render::Renderer, handle: &str, position: i8) -> Result<(), String> {
    if !(-1..=1).contains(&position) {
        return Err("a valve's position is 1, 0 (closed) or -1".into());
    }
    let h = kb_sim::handles::Handles::new(&m.model);
    let insts = h.resolve(handle)?;
    let (lever, coord, sign) = {
        let c = m.model.conn.as_ref().ok_or("connectivity is not built yet")?;
        let mech = m.model.mech.as_deref().ok_or("the mechanism is not built yet")?;
        let air = mech.air.as_ref().ok_or("the model has no pneumatics")?;
        let parts: Vec<u32> = insts.iter().filter_map(|&i| c.part_of.get(i).copied().flatten()).collect();
        let lever_body = |coord: usize| mech.coord_body.get(coord).copied();
        let v = air
            .valves
            .iter()
            .find(|v| {
                parts.contains(&v.part)
                    || matches!(v.setting, kb_mech::air::Setting::Lever { coord, .. }
                        if lever_body(coord).is_some_and(|b| mech.bodies[b as usize].parts.iter().any(|p| parts.contains(p))))
            })
            .ok_or_else(|| format!("{handle} is no valve, nor a valve's lever"))?;
        let kb_mech::air::Setting::Lever { coord, sign } = v.setting else {
            return Err(format!(
                "{handle} is drawn in one position as a single part: the builder splits it into box and lever first (select it, Shift+V)"
            ));
        };
        let body = lever_body(coord).ok_or("the valve's lever has no body")?;
        let part = *mech.bodies[body as usize].parts.first().ok_or("the valve's lever has no part")?;
        let inst = *c.inst_of.get(part as usize).ok_or("the valve's lever is not drawn")? as usize;
        (inst, coord, sign)
    };
    let now =
        |m: &crate::view::ModelView| m.model.mech.as_deref().map_or(0.0, |x| (sign * x.q.get(coord).copied().unwrap_or(0.0)).to_degrees());
    let want = f64::from(position) * VALVE_SET_DEGREES;
    // The lever's turn about its axis and its coordinate may run opposite ways: turn, and back the
    // other way when it went wrong.
    let first = want - now(m);
    m.turn_instance(r, lever, first)?;
    if (now(m) - want).abs() > 2.0 {
        m.turn_instance(r, lever, -2.0 * first)?;
    }
    let got = now(m);
    if (got - want).abs() > 5.0 {
        return Err(format!("the valve's lever stopped at {got:.0}° (it was to go to {want:.0}°): something holds it"));
    }
    Ok(())
}

/// The hubs' programs: what each runs, its state and its last lines of output.
fn hubs_report(m: &kb_sim::model::Model, lines: usize) -> Value {
    let Some(hubs) = &m.hubs else { return json!([]) };
    hubs.info()
        .iter()
        .map(|i| {
            let state = match &i.state {
                kb_sim::hubs::HubState::Waiting => json!("waiting"),
                kb_sim::hubs::HubState::Running(s) => json!(format!("running {s:.1} s")),
                kb_sim::hubs::HubState::Ended => json!("ended"),
                kb_sim::hubs::HubState::Failed(why) => json!(format!("failed: {why}")),
            };
            let skip = i.recent.len().saturating_sub(lines);
            let mut v = json!({
                "hub": i.hub,
                "name": i.name,
                "program": i.program,
                "ports": i.ports.iter().map(|(p, what)| json!({"port": p.to_string(), "device": what})).collect::<Vec<_>>(),
                "state": state,
                "output": i.recent[skip..],
            });
            if let Some(e) = &i.error {
                v["error"] = json!({"message": e.message, "line": e.line, "file": e.file});
            }
            v
        })
        .collect()
}

/// After a run: each motor's speed now, what moved and how far, the groups' states, and the
/// problems the run found.
fn run_report(
    m: &kb_sim::model::Model,
    before: &Value,
    q0: &[f64],
    t: f64,
    motion: Option<&crate::live_motion::Motion>,
) -> Result<Value, String> {
    let mech = m.mech.as_ref().ok_or("the mechanism is gone")?;
    let after = kb_sim::agent::check(m)?;
    let h = kb_sim::handles::Handles::new(m);
    let rpm = |k: usize| mech.qd.get(k).map_or(0.0, |w| w * 60.0 / std::f64::consts::TAU);
    let r1 = |x: f64| (x * 10.0).round() / 10.0 + 0.0;
    let motors: Vec<Value> = mech
        .motors
        .iter()
        .map(|mo| {
            let body = &mech.bodies[mo.output as usize];
            let mut v = json!({"part": h.of_part(m, mo.part), "rated_rpm": r1(mo.rpm)});
            if let Some(k) = body.coord {
                v["rpm_now"] = json!(r1(rpm(k)));
                v["turns"] = json!(r1((mech.q[k] - q0.get(k).copied().unwrap_or(0.0)) / std::f64::consts::TAU));
            }
            v
        })
        .collect();
    let mut moved: Vec<(f64, Value)> = Vec::new();
    for (b, body) in mech.bodies.iter().enumerate() {
        if b as u32 == mech.ground {
            continue;
        }
        let mut v = json!({"parts": kb_sim::agent::named(m, &h, body.parts.iter().copied())});
        let mut size = 0.0;
        // A body that turns on the frame (a crank on a loop too) is measured against the frame,
        // followed through the run; others against the body they are mounted on.
        let on_frame = motion.is_some_and(|mo| mo.on_frame(b));
        // A plain slide (a `slide` joint, no axis) has its one coordinate in LDU, not radians.
        let plain_slide = body.axis.is_none() && body.slide.is_some();
        if let Some(k) = body.coord.filter(|_| !on_frame && !plain_slide) {
            let d = (mech.q[k] - q0.get(k).copied().unwrap_or(0.0)).to_degrees();
            if d.abs() > 1.0 {
                v["turned_degrees"] = json!(r1(d));
                v["rpm_now"] = json!(r1(rpm(k)));
                // What the angle is about: positive is right-handed about `dir`, against the
                // body it is mounted on.
                if let Some(l) = body.axis {
                    let r3 = |x: f64| (x * 1000.0).round() / 1000.0 + 0.0;
                    v["axis"] =
                        json!({"at": [r1(l.point.x), r1(l.point.y), r1(l.point.z)], "dir": [r3(l.dir.x), r3(l.dir.y), r3(l.dir.z)]});
                }
                if let Some(parent) = body.parent.filter(|&p| p != mech.ground) {
                    v["mounted_on"] = kb_sim::agent::named(m, &h, mech.bodies[parent as usize].parts.iter().copied().take(3));
                }
                size += d.abs() / 10.0;
            }
        }
        if let Some(k) = body.slide_coord.or(body.coord.filter(|_| plain_slide)) {
            let d = mech.q[k] - q0.get(k).copied().unwrap_or(0.0);
            if d.abs() > 0.5 {
                v["slid_ldu"] = json!(r1(d));
                if let Some(s) = body.slide.or(body.axis.map(|l| l.dir)) {
                    let r3 = |x: f64| (x * 1000.0).round() / 1000.0 + 0.0;
                    v["slide_dir"] = json!([r3(s.x), r3(s.y), r3(s.z)]);
                }
                size += d.abs();
            }
        }
        if let Some(mo) = motion {
            let (more, s) = mo.report(b);
            if let (Some(o), Value::Object(more)) = (v.as_object_mut(), more) {
                o.extend(more);
            }
            size = f64::max(size, s);
        }
        if size > 0.0 {
            moved.push((size, v));
        }
    }
    let moved_count = moved.len();
    moved.sort_by(|a, b| b.0.total_cmp(&a.0));
    let moved: Vec<Value> = moved.into_iter().take(40).map(|(_, v)| v).collect();
    let mut v = json!({
        "ran_seconds": (t * 100.0).round() / 100.0,
        "motors": motors,
        "moved": moved,
        "moved_count": moved_count,
        "groups": after["groups"],
        "changes": kb_sim::agent_edit::changes(before, &after),
        "after": "every part is back where it was before the run",
    });
    let hubs = hubs_report(m, if t > RUSH_OVER { 100 } else { 20 });
    if hubs.as_array().is_some_and(|a| !a.is_empty()) {
        v["hubs"] = hubs;
    }
    if let Some(air) = &mech.air {
        let r2 = |x: f64| (x * 100.0).round() / 100.0 + 0.0;
        v["air"] = json!({
            "valves": air.valves.iter().enumerate().map(|(k, va)| json!({"part": h.of_part(m, va.part), "position": air.valve_position(mech, k)})).collect::<Vec<_>>(),
            "most_pressure_bar": r2(air.nodes.iter().map(|n| n.pressure).fold(0.0, f64::max)),
        });
    }
    Ok(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rushed_run_stops_at_each_picture_and_at_its_end() {
        let frame = kb_sim::play_run::FRAME_DT;
        assert_eq!(rush_to(&[20.0, 40.0], 40.0), 20.0 + frame);
        assert_eq!(rush_to(&[], 40.0), 40.0 + frame);
    }

    #[test]
    fn a_run_still_waiting_for_its_cams_says_so_not_that_it_took_too_long() {
        let n = run_note(true, false, 0.0, 2.0, Duration::from_secs(170));
        assert!(n.contains("cams were still being measured after 170 s") && !n.contains("too long"), "{n}");
        let n = run_note(true, true, 0.8, 2.0, Duration::from_secs(60));
        assert_eq!(n, "the run took too long and was stopped at 0.80 s");
        let n = run_note(false, true, 1.5, 2.0, Duration::from_secs(3));
        assert!(n.starts_with("stopped at 1.50 s, before 2 s"), "{n}");
    }
}

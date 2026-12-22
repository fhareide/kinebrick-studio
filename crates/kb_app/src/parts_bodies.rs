//! The Parts pane's Bodies view: the model's parts by body ([`kb_sim::body_list`]), each body a
//! row that opens to its parts, in the order the joints reach them from the frame. It shows what
//! the connections make of the model and changes nothing in the file. A row selects its parts
//! (`Shift`: a range of part rows, `Ctrl`: toggle) and its eye hides them.

use crate::kit::{self, Lead, TreeRow, icon};
use crate::parts_ui::{Actions, Eye, label};
use crate::theme;
use crate::view::{ModelView, SelectMode};
use kb_editor::helpers;
use kb_ldraw::{Library, Line};
use kb_sim::body_list::{BodyList, Entry};
use kb_sim::conn_view::ConnView;
use std::collections::{BTreeMap, BTreeSet};
use std::hash::{Hash, Hasher};

/// The view's state between frames.
#[derive(Debug, Default)]
pub struct BodiesUi {
    /// The list, and the connections it was made from (see [`key`]).
    cache: Option<(u64, BodyList)>,
    /// Where a Shift+click range starts (a scene instance).
    anchor: Option<usize>,
    /// Groups opened or closed by hand (the rest stand closed).
    open: std::collections::HashMap<Group, bool>,
    /// The selection last frame (rows open and scroll into view when it changes).
    shown: BTreeSet<usize>,
    /// Frames left in which a new selection came from a click in the list: it stays scrolled.
    picked: u8,
}

/// What the list is made from: the bodies, the links between them, the frame and which scene
/// instance each graph part is. Hashed each frame (cheap next to building it), so the list is
/// made again only when the connections change.
fn key(c: &ConnView, frame: Option<u32>, mech: Option<&kb_mech::Mechanism>) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    // Which turn-and-slide joints only turn comes with the mechanism's limits.
    mech.map(|m| m.limits.iter().filter(|l| m.limit_is_play(l)).map(|l| l.body).collect::<Vec<_>>()).hash(&mut h);
    c.graph.cluster_of.hash(&mut h);
    c.inst_of.hash(&mut h);
    frame.hash(&mut h);
    for &(a, b, k) in &c.graph.relations {
        (a, b, kb_sim::body_list::LinkKind::of(k)).hash(&mut h);
    }
    for m in &c.graph.meshes {
        (m.a.0, m.b.0, matches!(m.kind, kb_connect::MeshKind::Chain(_))).hash(&mut h);
    }
    for r in &c.graph.racks {
        (r.gear.0, r.racks.iter().map(|r| r.0).collect::<Vec<_>>()).hash(&mut h);
    }
    h.finish()
}

/// The frame's cluster: the mechanism's ground body, else the one the overrides name.
fn frame(m: &ModelView, c: &ConnView) -> Option<u32> {
    let mech = m.model.mech.as_deref().and_then(|mech| mech.bodies.get(mech.ground as usize)?.parts.first().copied());
    mech.or_else(|| c.graph.frame_parts.first().copied()).and_then(|p| c.graph.cluster_of.get(p as usize).copied()).or(c.graph.ground)
}

/// A body's title: "Frame · 12 parts", "Body 3 · 1 part".
fn title(i: usize, b: &Entry) -> String {
    let n = b.parts.len();
    let parts = format!("{n} part{}", if n == 1 { "" } else { "s" });
    if b.frame { format!("Frame · {parts}") } else { format!("Body {} · {parts}", i + 1) }
}

/// A body by its name in the list.
fn name(list: &BodyList, i: usize) -> String {
    if list.bodies[i].frame { "the frame".to_string() } else { format!("Body {}", i + 1) }
}

/// What a body is joined to: "turns on the frame" (what it hangs from), then its other links
/// from their side: "Body 4 turns on it".
fn links_text(list: &BodyList, i: usize) -> (Option<String>, Vec<String>) {
    let b = &list.bodies[i];
    let parent = b.parent.map(|(p, k)| format!("{} {}", k.verb(), name(list, p)));
    let others = b.links.iter().map(|&(o, k)| format!("{} {} it", capital(&name(list, o)), k.verb())).collect();
    (parent, others)
}

/// The eye of a set of scene instances.
fn eye_of(hidden: &BTreeSet<usize>, insts: &[usize]) -> Eye {
    let off = insts.iter().filter(|i| hidden.contains(i)).count();
    match off {
        0 => Eye::Shown,
        n if n == insts.len() => Eye::Hidden,
        _ => Eye::Mixed,
    }
}

/// A group of the list: a body, or one of the two groups of parts that need a look.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
enum Group {
    Body(usize),
    Loose,
    Unknown,
}

/// One row of the flattened list.
enum Item {
    /// A group: its parts (all of them, for the eye and selecting), and whether it is open.
    Group {
        g: Group,
        all: Vec<usize>,
        shown: Vec<usize>,
        open: bool,
    },
    /// The header over the groups that need a look.
    Header(usize),
    Part(usize, usize),
}

/// What one frame of the view needs.
struct Ctx<'a> {
    m: &'a ModelView,
    lib: &'a Library,
    c: &'a ConnView,
    filter: &'a str,
    /// Graph parts in a problem, with the problems they are in (Simulate).
    flagged: BTreeMap<u32, Vec<usize>>,
    /// Build: the scene instances in a colour their part doesn't come in, with why.
    odd: Option<&'a BTreeMap<usize, String>>,
}

impl Ctx<'_> {
    fn inst(&self, p: u32) -> Option<usize> {
        self.c.inst_of.get(p as usize).map(|&i| i as usize).filter(|&i| i < self.m.model.loaded.scene.instances.len())
    }

    /// The part's name, and its file and line for the tooltip.
    fn part_name(&self, i: usize) -> (String, String) {
        let at = self.m.model.loaded.scene.instances[i].origin;
        let doc = self.m.model.editor.doc();
        match doc.entry(at).map(|e| &e.line) {
            Some(Line::Ref { file, .. }) => {
                let place = if (at.0, at.1) == (0, 0) { String::new() } else { format!(" · in {}", file_name(self.m, at)) };
                (label(self.lib, file), format!("{file} · line {}{place}", at.2 + 1))
            }
            _ => (format!("Part {i}"), String::new()),
        }
    }

    /// Graph parts as scene instances.
    fn insts(&self, parts: &[u32]) -> Vec<usize> {
        parts.iter().filter_map(|&p| self.inst(p)).collect()
    }

    /// The problems scene instances `insts` are in.
    fn problems(&self, insts: &[usize]) -> BTreeSet<usize> {
        insts
            .iter()
            .filter_map(|&i| self.c.part_of.get(i).copied().flatten())
            .filter_map(|p| self.flagged.get(&p))
            .flatten()
            .copied()
            .collect()
    }

    /// Whether instances `insts` carry a warning, and the tooltip `tip` with the reason added: the
    /// problems they are in (Simulate), or a colour their part doesn't come in (Build).
    fn mark(&self, insts: &[usize], tip: String) -> (bool, Option<String>) {
        let probs = self.problems(insts);
        if !probs.is_empty() {
            return (true, crate::parts_ui::with_problems(self.m, &probs, Some(tip)));
        }
        let odd: Vec<&String> = self.odd.map(|o| insts.iter().filter_map(|i| o.get(i)).collect()).unwrap_or_default();
        let why = match odd.as_slice() {
            [] => return (false, Some(tip)),
            [one] => one.to_string(),
            many => format!("{} parts in a colour that part doesn't come in.", many.len()),
        };
        (true, Some(format!("{tip}\n\n{why}")))
    }

    /// The instances of `all` that pass the search.
    fn shown(&self, all: &[usize]) -> Vec<usize> {
        all.iter()
            .copied()
            .filter(|&i| {
                self.filter.is_empty() || {
                    let (n, file) = self.part_name(i);
                    n.to_lowercase().contains(self.filter) || file.to_lowercase().contains(self.filter)
                }
            })
            .collect()
    }
}

/// The name of the submodel file a line is in.
fn file_name(m: &ModelView, (d, f, _): (u32, u32, u32)) -> String {
    m.model
        .loaded
        .scene
        .doc_file(d, f)
        .and_then(|(_, file)| file.name.as_ref())
        .map(|n| n.to_string())
        .unwrap_or_else(|| "a submodel".to_string())
}

/// The colour most of the parts have (the first of them on a tie): a body's swatch, so the row
/// reads as the body looks in the view.
fn main_colour(colours: impl IntoIterator<Item = kb_ldraw::ColorCode>) -> Option<kb_ldraw::ColorCode> {
    let mut counts: Vec<(kb_ldraw::ColorCode, usize)> = Vec::new();
    for c in colours {
        match counts.iter_mut().find(|(k, _)| *k == c) {
            Some((_, n)) => *n += 1,
            None => counts.push((c, 1)),
        }
    }
    // `max_by_key` keeps the last of equals: reversed, that is the first seen.
    counts.into_iter().rev().max_by_key(|(_, n)| *n).map(|(c, _)| c)
}

/// `overlay`: the view shows the Bodies overlay; body rows then take its colours, else their parts'.
#[allow(clippy::too_many_arguments)]
pub fn view(
    ui: &mut egui::Ui,
    st: &mut BodiesUi,
    m: &ModelView,
    lib: &Library,
    filter: &str,
    overlay: bool,
    cat: crate::parts_ui::Category,
    odd: Option<&BTreeMap<usize, String>>,
    act: &mut Actions,
) {
    let Some(c) = m.model.conn.as_ref() else {
        kit::empty(ui, icon::CUBE, "Working out the bodies…", "They show once the connections are found.");
        return;
    };
    let frame = frame(m, c);
    let mech = m.model.mech.as_deref();
    let k = key(c, frame, mech);
    if st.cache.as_ref().is_none_or(|(at, _)| *at != k) {
        let play = |a: u32, b: u32| mech.is_some_and(|x| x.slide_is_play(a, b));
        st.cache = Some((k, BodyList::build(&c.graph, frame, &play)));
    }
    let list = &st.cache.as_ref().expect("made above").1;
    // Selected elsewhere: its row opens and scrolls into view; clicked here: the list stays put.
    let changed = m.selection != st.shown;
    let reveal = changed && st.picked == 0;
    st.picked = if changed { 0 } else { st.picked.saturating_sub(1) };
    // Build marks parts in a colour that part doesn't come in, not the mechanism's problems.
    let mut flagged: BTreeMap<u32, Vec<usize>> = BTreeMap::new();
    for (k, p) in m.model.problems.iter().enumerate().filter(|_| !m.build) {
        for &q in &p.culprits {
            flagged.entry(q).or_default().push(k);
        }
    }
    let cx = Ctx { m, lib, c, filter, flagged, odd };
    // The groups, then each open one's parts.
    let mut groups: Vec<(Group, Vec<usize>)> = (0..list.bodies.len()).map(|i| (Group::Body(i), cx.insts(&list.bodies[i].parts))).collect();
    let loose = cx.insts(&list.loose);
    let unknown: Vec<usize> = (0..m.model.loaded.scene.instances.len()).filter(|&i| c.part_of.get(i).is_none_or(|p| p.is_none())).collect();
    let look = usize::from(!loose.is_empty()) + usize::from(!unknown.is_empty());
    let parts: usize = groups.iter().map(|(_, a)| a.len()).sum::<usize>() + loose.len() + unknown.len();
    if !loose.is_empty() {
        groups.push((Group::Loose, loose));
    }
    if !unknown.is_empty() {
        groups.push((Group::Unknown, unknown));
    }
    let mut items = Vec::new();
    for (g, all) in groups {
        let shown = cx.shown(&all);
        if shown.is_empty() {
            continue;
        }
        if matches!(g, Group::Loose | Group::Unknown) && !items.iter().any(|it| matches!(it, Item::Header(_))) {
            items.push(Item::Header(look));
        }
        let some = shown.iter().any(|i| m.selection.contains(i));
        let on = all.iter().all(|i| m.selection.contains(i));
        if reveal && some && !on {
            st.open.insert(g, true);
        }
        let open = !filter.is_empty() || st.open.get(&g).copied().unwrap_or(false);
        let n = items.len();
        items.push(Item::Group { g, all, shown: Vec::new(), open });
        if open {
            items.extend(shown.iter().map(|&i| Item::Part(i, n)));
        }
        if let Item::Group { shown: s, .. } = &mut items[n] {
            *s = shown;
        }
    }
    if items.is_empty() {
        if filter.is_empty() {
            kit::empty(ui, icon::CUBE, "The model has no parts", "");
        } else {
            kit::empty(ui, icon::SEARCH, "No part matches", "Search looks at names and file names.");
        }
        return;
    }
    let bodies = list.bodies.len();
    let summary = format!(
        "{bodies} bod{} · {parts} parts{}",
        if bodies == 1 { "y" } else { "ies" },
        if look > 0 { " · some need a look" } else { "" }
    );
    kit::text(ui, &summary, theme::P.text_weak);
    ui.add_space(2.0);
    let target = reveal
        .then(|| {
            items.iter().position(|it| match it {
                Item::Part(i, _) => m.selection.contains(i),
                Item::Group { all, .. } => all.iter().all(|i| m.selection.contains(i)) && !m.selection.is_empty(),
                Item::Header(_) => false,
            })
        })
        .flatten();
    let mut toggle = None;
    let mut eye = None;
    let mut clicked: Option<(Vec<usize>, Option<usize>, egui::Modifiers)> = None;
    // The clicked row is a body's own.
    let mut on_body = false;
    let mut menu: Option<(crate::parts_ui::RowPick, Vec<usize>)> = None;
    let any_hidden = !m.hidden.is_empty();
    crate::parts_ui::rows(ui, "parts_bodies", items.len(), target, 0.0, |ui, i| match &items[i] {
        Item::Header(n) => {
            // A section label, not a row: it neither hovers nor clicks.
            let (rect, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), kit::TREE_ROW), egui::Sense::hover());
            let text = format!("NEED A LOOK · {n}");
            let f = egui::FontId::proportional(theme::size::LABEL);
            ui.painter().text(rect.left_bottom() + egui::vec2(6.0, -5.0), egui::Align2::LEFT_BOTTOM, text, f, theme::P.text_weak);
        }
        Item::Group { g, all, shown, open } => {
            let state = eye_of(&m.hidden, all);
            let (name, lead, trailing, tip) = group_text(list, *g, all.len());
            // A body's weight and contacts, where they are not as the app sets them.
            let badge = match g {
                Group::Body(b) => physics_badge(c, list.bodies[*b].cluster),
                _ => None,
            };
            let tip = match &badge {
                Some(b) => format!("{tip}\n· Set by hand: {b}"),
                None => tip,
            };
            // The row is narrow: what was set by hand stands in for the link (the tooltip has both).
            let trailing = badge.or(trailing);
            let mut r = TreeRow::new(&name);
            r.strong = true;
            r.lead = match g {
                // A body: as it looks in the view, in the Bodies overlay's colour or its parts'.
                Group::Body(b) if overlay => {
                    let [r, g, b] = c.cluster_rgb(list.bodies[*b].cluster, m.model.mech.as_deref().map(|x| x.ground));
                    Lead::Swatch([r, g, b, 255])
                }
                Group::Body(_) => {
                    let scene = &m.model.loaded.scene;
                    crate::parts_ui::swatch(lib, main_colour(all.iter().filter_map(|&i| scene.instances.get(i).map(|x| x.color))))
                        .unwrap_or(lead)
                }
                _ => lead,
            };
            r.open = Some(*open);
            r.count = Some(format!("· {}", shown.len()));
            r.trailing = trailing;
            r.eye = Some(state);
            (r.warn, r.tip) = if matches!(g, Group::Body(_)) { cx.mark(all, tip) } else { (false, Some(tip)) };
            r.selected = !all.is_empty() && all.iter().all(|i| m.selection.contains(i));
            r.depth = match g {
                Group::Body(b) => list.bodies[*b].depth.min(4),
                _ => 0,
            };
            // More than this body is selected.
            let many = r.selected && m.selection.len() > all.len();
            let resp = r.show(ui);
            if resp.eye {
                eye = Some((all.clone(), state != Eye::Hidden));
            } else if resp.toggle {
                toggle = Some(*g);
            } else if resp.row.clicked() {
                clicked = Some((all.clone(), None, ui.input(|i| i.modifiers)));
                on_body = matches!(g, Group::Body(_));
            }
            let body = match g {
                Group::Body(b) => Some(*b),
                _ => None,
            };
            resp.row.context_menu(|ui| {
                let Some(p) = crate::parts_ui::row_menu(ui, state, any_hidden, body.is_some(), many, None) else { return };
                let insts = match (p, body) {
                    // The body and every body it is linked to, either way.
                    (crate::parts_ui::RowPick::OnlyJoined, Some(b)) => {
                        let e = &list.bodies[b];
                        let mut v = all.clone();
                        for o in e.parent.iter().map(|&(o, _)| o).chain(e.links.iter().map(|&(o, _)| o)) {
                            v.extend(cx.insts(&list.bodies[o].parts));
                        }
                        v
                    }
                    _ => all.clone(),
                };
                menu = Some((p, insts));
            });
        }
        Item::Part(p, gi) => {
            let (name, tip) = cx.part_name(*p);
            let depth = match &items[*gi] {
                Item::Group { g: Group::Body(b), .. } => list.bodies[*b].depth.min(4) + 1,
                _ => 1,
            };
            let state = eye_of(&m.hidden, &[*p]);
            let mut r = TreeRow::new(&name);
            r.depth = depth;
            r.lead = crate::parts_ui::swatch(lib, Some(m.model.loaded.scene.instances[*p].color)).unwrap_or(Lead::None);
            r.eye = Some(state);
            (r.warn, r.tip) = cx.mark(&[*p], tip);
            r.selected = m.selection.contains(p);
            let many = r.selected && m.selection.len() > 1;
            let resp = r.show(ui);
            if resp.eye {
                eye = Some((vec![*p], state != Eye::Hidden));
            } else if resp.row.clicked() {
                clicked = Some((vec![*p], Some(*p), ui.input(|i| i.modifiers)));
            }
            resp.row.context_menu(|ui| {
                let reveal = cat.zip(library_part(m, *p)).map(|(c, n)| c(&n));
                if let Some(pick) = crate::parts_ui::row_menu(ui, state, any_hidden, false, many, reveal) {
                    menu = Some((pick, vec![*p]));
                }
            });
        }
    });
    if changed {
        st.shown = m.selection.clone();
    }
    if let Some(g) = toggle {
        let now = st.open.get(&g).copied().unwrap_or(false);
        st.open.insert(g, !now);
    }
    if let Some(e) = eye {
        act.hide_insts = Some(e);
    }
    {
        use crate::parts_ui::RowPick;
        match menu {
            Some((RowPick::Only | RowPick::OnlyJoined, insts)) => act.isolate_insts = Some(with_helpers(m, insts).into_iter().collect()),
            Some((RowPick::OnlySelected, _)) => act.isolate_insts = Some(m.selection.iter().copied().collect()),
            Some((RowPick::Hide(h), insts)) => act.hide_insts = Some((insts, h)),
            Some((RowPick::ShowAll, _)) => act.show_all = true,
            Some((RowPick::Reveal, insts)) => act.reveal = insts.first().and_then(|&i| library_part(m, i)),
            Some((RowPick::Select, insts)) => {
                act.select_insts = Some((with_helpers(m, insts), SelectMode::Replace));
                st.picked = 3;
            }
            None => {}
        }
    }
    if let Some((insts, row, mods)) = clicked {
        let order: Vec<usize> = items.iter().filter_map(|it| if let Item::Part(i, _) = it { Some(*i) } else { None }).collect();
        let mode = if mods.command { SelectMode::Toggle } else { SelectMode::Replace };
        let pos = |x: usize| order.iter().position(|y| *y == x);
        let range = row.zip(st.anchor.filter(|_| mods.shift)).and_then(|(r, a)| Some((pos(a)?, pos(r)?)));
        let insts = match range {
            Some((a, b)) => order[a.min(b)..=a.max(b)].to_vec(),
            None => {
                st.anchor = row;
                insts
            }
        };
        act.select_insts = Some((with_helpers(m, insts), mode));
        // A body's row: clicks take bodies from now, and the Selection pane shows the body. A
        // part's row: parts.
        if on_body || row.is_some() {
            act.pick_bodies = Some(on_body);
        }
        st.picked = 3;
    }
}

/// A body's weight and contacts where they were set by hand ("weight always · contacts off 2/5"),
/// with gravity (and contacts) on.
fn physics_badge(c: &kb_sim::conn_view::ConnView, body: u32) -> Option<String> {
    let ov = &c.overrides;
    ov.gravity?;
    let mine = |q: u32| c.graph.cluster_of.get(q as usize) == Some(&body);
    let mut out = Vec::new();
    match ov.weights.iter().rev().find(|&&(q, _)| mine(q)) {
        Some(&(_, true)) => out.push("weight always".to_string()),
        Some(&(_, false)) => out.push("weight never".to_string()),
        None => {}
    }
    let off = ov.no_contacts.iter().filter(|&&q| mine(q)).count();
    if ov.contacts_live && off > 0 {
        let n = c.graph.cluster_of.iter().filter(|&&x| x == body).count();
        out.push(if off == n { "contacts off".to_string() } else { format!("contacts off {off}/{n}") });
    }
    // Both: shorter, so the narrow row shows them ("always · contacts off 2/5").
    if let [w, c] = &out[..] {
        return Some(format!("{} · {c}", w.trim_start_matches("weight ")));
    }
    out.pop()
}

/// A group's name, what stands before it, its first link (weak, at the end) and its tooltip.
fn group_text(list: &BodyList, g: Group, n: usize) -> (String, Lead<'static>, Option<String>, String) {
    match g {
        Group::Body(i) => {
            let b = &list.bodies[i];
            let (parent, others) = links_text(list, i);
            // Stands in when the parts' colour can't be shown.
            let lead = if b.frame { Lead::Icon(icon::ANCHOR) } else { Lead::Dot(kit::Dot::Fill(theme::K.rigid)) };
            let mut links = parent.iter().chain(&others);
            let trailing = links.next().map(|first| {
                let rest = links.count();
                if rest == 0 { first.clone() } else { format!("{first} +{rest}") }
            });
            let mut tip = format!("{}. Parts that move as one: click to select them all", title(i, b));
            for l in parent.iter().chain(&others) {
                tip.push_str("\n· ");
                tip.push_str(&capital(l));
            }
            (capital(&name(list, i)), lead, trailing, tip)
        }
        Group::Loose => (
            "Not connected".into(),
            Lead::Warn,
            None,
            format!("{n} part{} joined to no other part. Click to select them all", if n == 1 { "" } else { "s" }),
        ),
        Group::Unknown => (
            "No connector data".into(),
            Lead::Warn,
            None,
            "Parts the app has no connector data for, so it can't tell what they join. Click to select them all".into(),
        ),
    }
}

/// `insts` and the other parts of any helper they are in: a helper's parts select together, as
/// in the view.
/// The library part scene instance `i` draws (none for a part embedded in the model file).
pub(crate) fn library_part(m: &ModelView, i: usize) -> Option<kb_ldraw::PartName> {
    match &m.model.loaded.scene.instances.get(i)?.mesh {
        kb_mesh::MeshKey::Library(n) => Some(n.clone()),
        _ => None,
    }
}

fn with_helpers(m: &ModelView, insts: Vec<usize>) -> BTreeSet<usize> {
    let scene = &m.model.loaded.scene;
    let lines: BTreeSet<_> = insts.iter().filter_map(|&i| scene.instances.get(i)).map(|i| i.origin).collect();
    let grouped = helpers::group_lines(m.model.editor.doc(), &lines);
    let mut out: BTreeSet<usize> = insts.into_iter().collect();
    for at in grouped.difference(&lines) {
        out.extend(kb_sim::model_lines::instances_of_line(scene, *at));
    }
    out
}

fn capital(s: &str) -> String {
    let mut c = s.chars();
    c.next().map(|f| f.to_uppercase().chain(c).collect()).unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_eye_counts_the_hidden_instances() {
        let hidden: BTreeSet<usize> = [1, 2].into();
        assert_eq!(eye_of(&hidden, &[0, 3]), Eye::Shown);
        assert_eq!(eye_of(&hidden, &[1, 2]), Eye::Hidden);
        assert_eq!(eye_of(&hidden, &[0, 1]), Eye::Mixed);
    }

    #[test]
    fn a_body_says_how_it_is_joined() {
        use kb_sim::body_list::LinkKind;
        let e = |frame, parent, links| Entry { cluster: 0, parts: vec![0], depth: 0, parent, links, frame };
        let list = BodyList {
            bodies: vec![
                e(true, None, vec![(1, LinkKind::Turns)]),
                e(false, Some((0, LinkKind::Turns)), vec![(2, LinkKind::Gear)]),
                e(false, None, vec![]),
            ],
            loose: vec![],
        };
        assert_eq!(links_text(&list, 0), (None, vec!["Body 2 turns on it".to_string()]));
        assert_eq!(links_text(&list, 1), (Some("turns on the frame".to_string()), vec!["Body 3 meshes with it".to_string()]));
    }

    #[test]
    fn a_body_takes_the_colour_most_of_its_parts_have() {
        use kb_ldraw::ColorCode as C;
        assert_eq!(main_colour([C(1), C(72), C(72)]), Some(C(72)));
        assert_eq!(main_colour([C(4), C(1)]), Some(C(4)));
        assert_eq!(main_colour([]), None);
    }

    #[test]
    fn a_body_reads_as_its_number_and_size() {
        let b = Entry { cluster: 0, parts: vec![0, 1, 2], depth: 0, parent: None, links: vec![], frame: false };
        assert_eq!(title(2, &b), "Body 3 · 3 parts");
        assert_eq!(title(0, &Entry { frame: true, parts: vec![4], ..b }), "Frame · 1 part");
    }
}

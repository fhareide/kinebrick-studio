//! Parts riding a chain's links: fittings built onto a link (a pin in a link with a bar, a ball
//! cup, and what is built on those) follow it when the chain is laid out again, as a wheel moves
//! or links are added, taken off or swapped.
//!
//! What rides a link is what is joined to it (rigidly or on joints of its own), and to that,
//! short of the other links. A link joined through to the chain's wheels (a frame) carries
//! nothing. Nothing is written for it: it is found from the model as it is before each edit.
//! After the edit, each link that moved carries its riders by the same move, unless the edit
//! moved them itself.

use crate::model::Model;
use glam::DAffine3;
use kb_editor::helpers::IdStr as SmolStr;
use kb_editor::{At, EditDoc, LineId, helpers};
use std::collections::{BTreeSet, HashMap, HashSet};

/// The riders of one chain helper (in the main model's main file).
#[derive(Debug, Clone, Default, PartialEq)]
pub struct ChainRiders {
    /// The helper's id (`f1`).
    pub id: SmolStr,
    /// Per link, by index along the chain: the main-file lines riding it.
    pub links: Vec<Vec<LineId>>,
}

impl Model {
    /// What rides each link of every intact chain in the main file, from the connections as they
    /// are (empty while connectivity is out of date or not built).
    pub fn chain_riders(&self) -> Vec<ChainRiders> {
        let Some(c) = &self.conn else { return Vec::new() };
        let scene = &self.loaded.scene;
        if self.conn_busy() || c.part_of.len() != scene.instances.len() {
            return Vec::new();
        }
        let doc = self.editor.doc();
        let chains: Vec<(SmolStr, Vec<At>)> = helpers::blocks(doc, 0, 0)
            .into_iter()
            .filter(|b| b.word.eq_ignore_ascii_case(kb_editor::chain::WORD) && b.intact(doc))
            .filter_map(|b| Some((b.id.clone()?, b.part_lines(doc))))
            .collect();
        if chains.is_empty() {
            return Vec::new();
        }
        // Main-file top-level lines and their instances; generated lines ride nothing.
        let generated: HashSet<At> = helpers::blocks(doc, 0, 0).iter().flat_map(|b| b.part_lines(doc)).collect();
        let inst_at: HashMap<At, usize> = scene
            .instances
            .iter()
            .enumerate()
            .filter(|(_, i)| i.parent.is_none() && i.assembly.is_none() && (i.origin.0, i.origin.1) == (0, 0))
            .map(|(k, i)| (i.origin, k))
            .collect();
        let body_of = |inst: usize| c.part_of.get(inst).copied().flatten().map(|p| c.graph.cluster_of[p as usize]);
        // Every chain link's body: riders stop at them.
        let link_bodies: HashSet<u32> = chains.iter().flat_map(|(_, ls)| ls.iter().filter_map(|at| body_of(*inst_at.get(at)?))).collect();
        // Bodies holding a chain's wheels: a link joined to one of them (through a frame, say) is
        // part of the machine, and nothing on that side rides it.
        let wheel_bodies: HashSet<u32> =
            c.graph.conveyors.iter().flat_map(|v| v.wheels.iter().filter_map(|w| w.part)).map(|p| c.graph.cluster_of[p as usize]).collect();
        let mut joined: HashMap<u32, Vec<u32>> = HashMap::new();
        for &(a, b, _) in &c.graph.relations {
            joined.entry(a).or_default().push(b);
            joined.entry(b).or_default().push(a);
        }
        // What each link body carries: the bodies joined to it, and to those, short of other
        // links (whichever way the mechanism's tree hangs them).
        let carried = |link: u32| -> Vec<u32> {
            let (mut seen, mut todo) = (HashSet::from([link]), vec![link]);
            while let Some(x) = todo.pop() {
                for &y in joined.get(&x).into_iter().flatten() {
                    if link_bodies.contains(&y) || !seen.insert(y) {
                        continue;
                    }
                    if wheel_bodies.contains(&y) {
                        return Vec::new();
                    }
                    todo.push(y);
                }
            }
            seen.into_iter().collect()
        };
        // The link body each body rides (the first link to reach it).
        let mut owner: HashMap<u32, u32> = HashMap::new();
        for (_, ls) in &chains {
            for l in ls.iter().filter_map(|at| body_of(*inst_at.get(at)?)) {
                for b in carried(l) {
                    owner.entry(b).or_insert(l);
                }
            }
        }
        // The riding lines of each link body.
        let mut rides: HashMap<u32, Vec<LineId>> = HashMap::new();
        for (&at, &inst) in &inst_at {
            if generated.contains(&at) {
                continue;
            }
            let Some(b) = body_of(inst) else { continue };
            if let (Some(o), Some(id)) = (owner.get(&b), doc.line_id(at)) {
                rides.entry(*o).or_default().push(id);
            }
        }
        // Links joined rigidly (a part across two of them) share a body: its riders ride the
        // first of them only, so they move once.
        let mut taken: HashSet<u32> = HashSet::new();
        chains
            .into_iter()
            .map(|(id, lines)| ChainRiders {
                id,
                links: lines
                    .iter()
                    .map(|at| {
                        let b = inst_at.get(at).and_then(|&i| body_of(i)).filter(|&b| taken.insert(b));
                        let mut v = b.and_then(|b| rides.get(&b)).cloned().unwrap_or_default();
                        v.sort_unstable();
                        v
                    })
                    .collect(),
            })
            .collect()
    }
}

impl Model {
    /// [`Model::chain_riders`] when connectivity is up to date, else what was last found.
    pub fn riders(&self) -> Vec<ChainRiders> {
        if !self.conn_busy() && self.conn.is_some() { self.chain_riders() } else { self.riders_seen.clone() }
    }
}

/// Each chain's link transforms now, by helper id (main file).
pub fn link_poses(doc: &EditDoc, riders: &[ChainRiders]) -> HashMap<SmolStr, Vec<DAffine3>> {
    riders
        .iter()
        .filter_map(|r| {
            let b = helpers::find_block(doc, 0, &r.id).filter(|b| b.file == (0, 0))?;
            let poses = b.part_lines(doc).into_iter().map(|at| kb_editor::lines::transform(doc, at).ok()).collect::<Option<Vec<_>>>()?;
            Some((r.id.clone(), poses))
        })
        .collect()
}

/// Moves the riders of every link that moved from `before` to where it is now by the link's own
/// move. Lines in `skip` (moved by the edit itself) stay. Riders of links past the chain's end
/// stay where they are. Returns how many lines moved.
pub fn carry(
    tx: &mut kb_editor::Tx,
    riders: &[ChainRiders],
    before: &HashMap<SmolStr, Vec<DAffine3>>,
    skip: &BTreeSet<LineId>,
) -> Result<usize, kb_editor::EditError> {
    let after = link_poses(tx.doc(), riders);
    let mut moved = 0;
    for r in riders {
        let (Some(old), Some(new)) = (before.get(&r.id), after.get(&r.id)) else { continue };
        for (k, lines) in r.links.iter().enumerate() {
            let (Some(o), Some(n)) = (old.get(k), new.get(k)) else { continue };
            let delta = *n * o.inverse();
            if delta.abs_diff_eq(DAffine3::IDENTITY, 1e-7) {
                continue;
            }
            for id in lines.iter().filter(|id| !skip.contains(id)) {
                let Some(at) = tx.doc().find(*id) else { continue };
                let x = kb_editor::lines::transform(tx.doc(), at)?;
                let cmd = kb_editor::lines::set_transform(tx.doc(), at, delta * x)?;
                tx.apply(cmd)?;
                moved += 1;
            }
        }
    }
    Ok(moved)
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::DVec3;
    use kb_editor::chain::{Chain, ChainWheel, Side, Teeth};
    use kb_editor::{EditDoc, Editor};
    use kb_ldraw::parse_document;
    use std::sync::Arc;

    /// A 16T and a 24T gear 160 LDU apart with a Technic chain round them, and a part at the
    /// end of the file (a fitting).
    fn model() -> (Editor, Chain) {
        let text = "0 FILE main.ldr\r\n0 Main\r\n0 !KINEBRICK ID g0\r\n1 7 0 0 0 1 0 0 0 1 0 0 0 1 gear16.dat\r\n\
                    0 !KINEBRICK ID g1\r\n1 7 160 0 0 1 0 0 0 1 0 0 0 1 gear24.dat\r\n1 4 0 0 0 1 0 0 0 1 0 0 0 1 3673.dat\r\n0 NOFILE\r\n";
        let mut ed = Editor::new(EditDoc::new(vec![Arc::new(parse_document(text.as_bytes()).0)]));
        let wheel = |id: &str, teeth: u32| ChainWheel {
            id: id.into(),
            n: teeth / 2,
            at: DVec3::ZERO,
            axis: DVec3::Z,
            side: Side::In,
            teeth: Some(Teeth { count: teeth, tip_deg: 0.0, ref_dir: DVec3::X }),
        };
        let c = Chain {
            family: "technic_chain".into(),
            part: "3711".into(),
            colour: 0,
            pitch: 16.0,
            rear: DVec3::ZERO,
            front: DVec3::new(0.0, 0.0, 16.0),
            link_axis: DVec3::X,
            wheels: vec![wheel("g0", 16), wheel("g1", 24)],
            links: None,
            swaps: Vec::new(),
        };
        ed.run("Wrap", |tx| {
            let end = tx.doc().end_of(0, 0).unwrap();
            helpers::insert(tx, (0, 0), end, "f1", &c).map(|_| ())
        })
        .unwrap();
        (ed, c)
    }

    fn kinds() -> kb_editor::helpers::Kinds {
        kb_editor::helpers::Kinds::default().with(kb_editor::chain::WORD, kb_editor::chain::parse)
    }

    /// The fitting's line, and riders with it on link `k`.
    fn riding(ed: &Editor, k: usize) -> (LineId, Vec<ChainRiders>) {
        let doc = ed.doc();
        let fit = (0..doc.docs()[0].files[0].lines.len() as u32)
            .find(|&l| matches!(&doc.entry((0, 0, l)).unwrap().line, kb_ldraw::Line::Ref { file, .. } if file.stem() == "3673"))
            .and_then(|l| doc.line_id((0, 0, l)))
            .unwrap();
        let n = helpers::find_block(doc, 0, "f1").unwrap().part_lines(doc).len();
        let mut links = vec![Vec::new(); n];
        links[k] = vec![fit];
        (fit, vec![ChainRiders { id: "f1".into(), links }])
    }

    fn pose(ed: &Editor, id: LineId) -> DAffine3 {
        kb_editor::lines::transform(ed.doc(), ed.doc().find(id).unwrap()).unwrap()
    }

    /// Moves wheel g1 along X by `dx`, with the fitting too when `with_fit`.
    fn move_wheel(ed: &mut Editor, riders: &[ChainRiders], dx: f64, with_fit: Option<LineId>) {
        let kinds = kinds();
        ed.run("Move", |tx| {
            crate::model::follow(tx, &kinds, riders, &[], |tx| {
                let mut lines = vec![helpers::find_id(tx.doc(), 0, 0, "g1").unwrap()];
                lines.extend(with_fit.and_then(|id| tx.doc().find(id)));
                for at in lines {
                    let x = kb_editor::lines::transform(tx.doc(), at)?;
                    let cmd = kb_editor::lines::set_transform(tx.doc(), at, DAffine3::from_translation(DVec3::X * dx) * x)?;
                    tx.apply(cmd)?;
                }
                Ok(())
            })
        })
        .unwrap();
    }

    #[test]
    fn a_fitting_moves_with_its_link_when_the_chain_is_laid_out_again() {
        let (mut ed, _) = model();
        let k = 3;
        let (fit, riders) = riding(&ed, k);
        let link_before = link_poses(ed.doc(), &riders)["f1"][k];
        let fit_before = pose(&ed, fit);
        move_wheel(&mut ed, &riders, 48.0, None);
        let link_after = link_poses(ed.doc(), &riders)["f1"][k];
        assert!(!link_after.abs_diff_eq(link_before, 1e-3), "the link moved");
        let want = link_after * link_before.inverse() * fit_before;
        assert!(pose(&ed, fit).abs_diff_eq(want, 1e-3), "{:?} vs {:?}", pose(&ed, fit), want);
        // One undo puts both back.
        ed.undo().unwrap();
        assert!(pose(&ed, fit).abs_diff_eq(fit_before, 1e-9));
    }

    #[test]
    fn a_fitting_the_edit_moved_itself_is_not_moved_again() {
        let (mut ed, _) = model();
        let (fit, riders) = riding(&ed, 3);
        let fit_before = pose(&ed, fit);
        move_wheel(&mut ed, &riders, 48.0, Some(fit));
        assert!(pose(&ed, fit).abs_diff_eq(DAffine3::from_translation(DVec3::X * 48.0) * fit_before, 1e-9));
    }

    #[test]
    fn a_fitting_on_a_link_past_the_new_end_stays() {
        let (mut ed, _) = model();
        let n = helpers::find_block(ed.doc(), 0, "f1").unwrap().part_lines(ed.doc()).len();
        let (fit, riders) = riding(&ed, n - 1);
        let fit_before = pose(&ed, fit);
        // The wheels closer: fewer links, the last one gone.
        move_wheel(&mut ed, &riders, -64.0, None);
        assert!(helpers::find_block(ed.doc(), 0, "f1").unwrap().part_lines(ed.doc()).len() < n);
        assert!(pose(&ed, fit).abs_diff_eq(fit_before, 1e-9));
    }
}

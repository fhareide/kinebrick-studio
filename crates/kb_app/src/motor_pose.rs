//! Motors drawn with their output piece turned ([`kb_sim::rotors`]): a PF motor's orange hub
//! turns as it runs, with or without an axle in it. As for controllers' switches
//! ([`crate::control_pose`]) the part is baked again with that piece turned, here at one of
//! [`STEPS`] angles round, each into a slot of its own shared by every motor of that part; a
//! running motor's instance draws with the slot nearest its angle.

use crate::view::ModelView;
use glam::{DAffine3, DQuat, DVec3};
use kb_ldraw::{Library, PartName};
use kb_mesh::{BakeSettings, Lod, MeshKey, PartMesh};
use kb_render::{Renderer, SlotId};
use std::collections::HashMap;

/// Angles a turn is drawn at (15° apart).
pub const STEPS: u32 = 24;

/// New angles baked per frame: a motor starting shows its first angles at once and the rest
/// fill in over the next frames (meanwhile the nearest baked one is drawn).
const BAKES_PER_FRAME: usize = 2;

/// What one part's turned meshes may take of a vertex buffer, all angles together (bytes). A
/// part over it (a motor drawn with its coiled cable) is baked at the Low level of detail.
const PART_BUDGET: u64 = 32 << 20;

/// What all turned meshes together may take of a vertex buffer (bytes): the buffers also hold
/// the model, and the graphics card allows 256 MB each. Past it no more angles are baked, and
/// the motors left draw at the nearest angle they have (or as they stand).
const BUDGET: u64 = 96 << 20;

/// The room a turned mesh takes in the fullest of the vertex buffers: it is uploaded once per
/// level of detail.
fn cost(mesh: &PartMesh) -> u64 {
    let bytes =
        [std::mem::size_of_val(&mesh.vertices[..]), std::mem::size_of_val(&mesh.edges[..]), std::mem::size_of_val(&mesh.cond_edges[..])];
    3 * bytes.into_iter().max().unwrap_or(0) as u64
}

/// The turned motors shown, and the meshes baked for them.
#[derive(Debug, Default)]
pub struct Rotors {
    /// What the baked meshes take ([`cost`]), and what one angle of each part file takes.
    used: u64,
    per_angle: HashMap<String, u64>,
    /// Part files baked at the Low level of detail ([`PART_BUDGET`]).
    coarse: std::collections::HashSet<String>,
    /// (part file, rotor file, step) → its slot (`None`: the piece is not in the part).
    slots: HashMap<(String, String, u32), Option<SlotId>>,
    /// Each instance drawn turned → (part file, its slot).
    shown: HashMap<usize, (String, SlotId)>,
}

impl ModelView {
    /// The slot instance `i` draws with while its motor's output is turned.
    pub(crate) fn rotor_slot(&self, i: usize) -> Option<SlotId> {
        let (file, slot) = self.rotors.shown.get(&i)?;
        // The instance may have become another part since (an edit): only the part it was.
        let inst = self.model.loaded.scene.instances.get(i)?;
        let MeshKey::Library(name) = &inst.mesh else { return None };
        (inst.assembly.is_none() && name.as_str().eq_ignore_ascii_case(file)).then_some(*slot)
    }
}

/// Each frame: motors whose output has turned draw with their piece turned; at rest, as they are.
pub fn sync(m: &mut ModelView, r: &mut Renderer, lib: &Library) {
    let mut want: HashMap<usize, (String, String, u32)> = HashMap::new();
    let mut baked = 0;
    if let (Some(mech), Some(conn)) = (&m.model.mech, &m.model.conn) {
        for rotor in kb_sim::rotors::rotors(mech, &conn.parts) {
            let step = (rotor.angle / std::f64::consts::TAU * f64::from(STEPS)).round().rem_euclid(f64::from(STEPS)) as u32;
            let Some(&inst) = conn.inst_of.get(rotor.part as usize) else { continue };
            let Some(si) = m.model.loaded.scene.instances.get(inst as usize) else { continue };
            let MeshKey::Library(name) = &si.mesh else { continue };
            if step == 0 || si.assembly.is_some() {
                continue;
            }
            let file = name.as_str().to_ascii_lowercase();
            // Bake what is missing, a few a frame.
            let key = (file.clone(), rotor.file.to_string(), step);
            let room = m.rotors.used + m.rotors.per_angle.get(&file).copied().unwrap_or(0) <= BUDGET;
            if !m.rotors.slots.contains_key(&key) && baked < BAKES_PER_FRAME && room {
                let coarse = m.rotors.coarse.contains(&file);
                let mut mesh = bake(lib, &file, &rotor, step, if coarse { Lod::Low } else { Lod::Normal });
                if !coarse && mesh.as_ref().is_some_and(|m| cost(m) * u64::from(STEPS) > PART_BUDGET) {
                    m.rotors.coarse.insert(file.clone());
                    mesh = bake(lib, &file, &rotor, step, Lod::Low);
                }
                if let Some(mesh) = &mesh {
                    m.rotors.used += cost(mesh);
                    m.rotors.per_angle.insert(file.clone(), cost(mesh));
                }
                let slot = mesh.map(|mesh| {
                    let slot = r.create_slot();
                    for lod in [Lod::Low, Lod::Normal, Lod::High] {
                        r.set_slot_lod(slot, lod, &mesh);
                    }
                    slot
                });
                m.rotors.slots.insert(key.clone(), slot);
                baked += 1;
            }
            want.insert(inst as usize, key);
        }
    }
    // The slot for each: its own angle, else the nearest baked one, else the part as it is.
    let mut shown = HashMap::new();
    for (inst, (file, rotor, step)) in want {
        let nearest = (0..=STEPS / 2).find_map(|d| {
            [(step + d) % STEPS, (step + STEPS - d) % STEPS]
                .into_iter()
                .find_map(|s| m.rotors.slots.get(&(file.clone(), rotor.clone(), s)).copied().flatten())
        });
        if let Some(slot) = nearest {
            shown.insert(inst, (file, slot));
        }
    }
    if shown == m.rotors.shown {
        return;
    }
    let old = std::mem::replace(&mut m.rotors.shown, shown);
    let n = m.model.loaded.scene.instances.len();
    for &i in old.keys().chain(m.rotors.shown.keys()) {
        if i < n && old.get(&i) != m.rotors.shown.get(&i) {
            let slot = m.rotor_slot(i).or_else(|| m.posed_slot(i)).unwrap_or_else(|| m.slot_of(i));
            r.set_instance_slot(i, slot);
        }
    }
}

/// Part `file` with its output piece turned to `step` of [`STEPS`] round, baked (`None`: the
/// piece is not on the output in it).
fn bake(lib: &Library, file: &str, rotor: &kb_sim::rotors::Rotor, step: u32, lod: Lod) -> Option<PartMesh> {
    let text = String::from_utf8_lossy(&lib.read(&PartName::new(file)).ok()?).into_owned();
    let angle = f64::from(step) / f64::from(STEPS) * std::f64::consts::TAU;
    let (turned, moved) = turned_text(&text, &rotor.file, rotor.point, rotor.axis, angle);
    if !moved {
        return None;
    }
    let all = as_document(file, &turned);
    let (doc, _) = kb_ldraw::parse_document(all.as_bytes());
    let main = doc.main()?;
    Some(kb_mesh::bake_file(lib, &doc, main, &BakeSettings { lod, ..Default::default() }))
}

/// A part's text as a document whose main file is the part. A part file that opens with a
/// `0 FILE` line of its own (BrickLink Studio's do) is one already: a second such line before it
/// would make an empty main file, and the part would draw as nothing.
fn as_document(file: &str, text: &str) -> String {
    let own = text.lines().find(|l| !l.trim().is_empty()).is_some_and(|l| {
        let mut words = l.split_whitespace();
        words.next() == Some("0") && words.next().is_some_and(|w| w.eq_ignore_ascii_case("FILE"))
    });
    if own { text.to_owned() } else { format!("0 FILE turned-{file}\n{text}") }
}

/// `text` (an LDraw part) with the lines placing `piece` on the line through `point` along `axis`
/// turned `angle` about it, and whether any were. A piece of that file elsewhere (a second
/// output's hub) stays.
pub fn turned_text(text: &str, piece: &str, point: DVec3, axis: DVec3, angle: f64) -> (String, bool) {
    let axis = axis.normalize_or(DVec3::Z);
    let turn =
        DAffine3::from_translation(point) * DAffine3::from_quat(DQuat::from_axis_angle(axis, angle)) * DAffine3::from_translation(-point);
    let mut out = String::with_capacity(text.len());
    let mut moved = false;
    for line in text.lines() {
        match crate::control_pose::line_placing(line, piece).filter(|at| (at.translation - point).reject_from(axis).length() < 1.0) {
            Some(at) => {
                out.push_str(&crate::control_pose::placed_line(line, turn * at));
                moved = true;
            }
            None => {
                out.push_str(line);
                out.push('\n');
            }
        }
    }
    (out, moved)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_hub_on_the_output_turns_about_it_and_the_rest_stays() {
        // 58120's lines: the housing, the hub at the origin, the output axis along Z.
        let text =
            "0 Electric Power Functions Medium Motor\n1 72 0 0 0 1 0 0 0 1 0 0 0 1 59143.dat\n1 25 0 0 0 1 0 0 0 1 0 0 0 1 47157.dat\n";
        let (out, moved) = turned_text(text, "47157.dat", DVec3::new(0.0, 0.0, 10.0), DVec3::Z, std::f64::consts::FRAC_PI_2);
        assert!(moved);
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[1], "1 72 0 0 0 1 0 0 0 1 0 0 0 1 59143.dat");
        let n: Vec<f64> = lines[2].split_whitespace().skip(2).take(12).map(|v| v.parse().unwrap()).collect();
        // A quarter turn about Z in place: X goes to Y.
        assert!(n[..3].iter().all(|v| v.abs() < 1e-9), "{n:?}");
        assert!((n[3]).abs() < 1e-9 && (n[6] - 1.0).abs() < 1e-9, "{n:?}");
    }

    #[test]
    fn a_part_file_with_its_own_file_line_still_has_its_lines_in_the_main_file() {
        // BrickLink Studio's part files open with `0 FILE`; LDraw's do not.
        for text in [
            "0 FILE bb0959c01.dat\n0 Motor\n1 4 0 0 -10 1 0 0 0 1 0 0 0 1 47157.dat\n",
            "0 Motor\n1 4 0 0 -10 1 0 0 0 1 0 0 0 1 47157.dat\n",
        ] {
            let all = as_document("bb0959c01.dat", text);
            let (doc, _) = kb_ldraw::parse_document(all.as_bytes());
            let main = doc.main().unwrap();
            assert!(format!("{main:?}").contains("47157"), "{all}");
        }
    }

    #[test]
    fn a_hub_off_the_output_stays() {
        // 42908: two hubs, the output through the one at x = −40 only.
        let text = "1 4 0 0 40 1 0 0 0 1 0 0 0 1 991.dat\n1 4 -40 0 40 1 0 0 0 1 0 0 0 1 991.dat\n";
        let (out, _) = turned_text(text, "991.dat", DVec3::new(-40.0, 0.0, 40.0), DVec3::Z, 1.0);
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[0], "1 4 0 0 40 1 0 0 0 1 0 0 0 1 991.dat");
        assert_ne!(lines[1], "1 4 -40 0 40 1 0 0 0 1 0 0 0 1 991.dat");
    }
}

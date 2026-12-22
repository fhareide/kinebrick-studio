//! A controller's own switch or dial drawn at its setting: a battery box with its switch slid
//! over, a regulator with its dial turned. The part is baked again with that piece moved
//! ([`kb_partdata::power::PieceMotion`]) into a slot of its own, shared by every box at that
//! setting; the box's instances draw with it while it is on.

use crate::view::ModelView;
use kb_ldraw::{Library, PartName};
use kb_mesh::{BakeSettings, Lod, MeshKey, PartMesh};
use kb_partdata::power::ControlPiece;
use kb_render::{Renderer, SlotId};
use kb_sim::overrides::Origin;
use std::collections::{BTreeMap, HashMap};

/// The posed controllers shown, and the meshes baked for them.
#[derive(Debug, Default)]
pub struct Poses {
    /// (part file, setting) → its slot.
    slots: HashMap<(String, i32), SlotId>,
    /// Each controller line drawn posed → (part file, setting).
    shown: BTreeMap<Origin, (String, i32)>,
    /// Each controller part's worked piece: where it sits and its bounds (`None`: not found).
    pieces: HashMap<String, Option<PieceAt>>,
}

/// Where a controller's switch or dial sits in its part, at setting 0, and its bounds there.
#[derive(Debug, Clone, Copy)]
pub struct PieceAt {
    pub line: glam::DAffine3,
    pub lo: glam::DVec3,
    pub hi: glam::DVec3,
}

impl Poses {
    /// Part `file`'s switch or dial, once [`sync`] has looked it up.
    pub fn piece(&self, file: &str) -> Option<PieceAt> {
        self.pieces.get(file).copied().flatten()
    }
}

impl ModelView {
    /// The slot instance `i` draws with when its controller is posed.
    pub(crate) fn posed_slot(&self, i: usize) -> Option<SlotId> {
        let inst = self.model.loaded.scene.instances.get(i)?;
        let (file, s) = self.poses.shown.get(&inst.origin)?;
        // The line may have changed since (an edit): only the part it was.
        let MeshKey::Library(name) = &inst.mesh else { return None };
        if inst.assembly.is_some() || !name.as_str().eq_ignore_ascii_case(file) {
            return None;
        }
        self.poses.slots.get(&(file.clone(), *s)).copied()
    }
}

/// Each frame: controllers switched on draw with their piece moved; off, the part as it is.
pub fn sync(m: &mut ModelView, r: &mut Renderer, lib: &Library) {
    let mut want = BTreeMap::new();
    let mut pieces = HashMap::new();
    for c in &m.model.controls.list {
        if let Some(piece) = &c.piece
            && !m.poses.pieces.contains_key(&c.file)
        {
            m.poses.pieces.insert(c.file.clone(), piece_at(lib, &c.file, piece));
        }
        if let (Some(origin), Some(piece)) = (c.origin, &c.piece)
            && c.setting != 0
        {
            want.insert(origin, (c.file.clone(), c.setting));
            pieces.insert(c.file.clone(), piece.clone());
        }
    }
    if want == m.poses.shown {
        return;
    }
    for (file, s) in want.values() {
        let key = (file.clone(), *s);
        if m.poses.slots.contains_key(&key) {
            continue;
        }
        let Some(mesh) = pieces.get(file).and_then(|p| bake(lib, file, p, *s)) else { continue };
        let slot = r.create_slot();
        for lod in [Lod::Low, Lod::Normal, Lod::High] {
            r.set_slot_lod(slot, lod, &mesh);
        }
        m.poses.slots.insert(key, slot);
    }
    let old = std::mem::replace(&mut m.poses.shown, want);
    for i in 0..m.model.loaded.scene.instances.len() {
        let o = m.model.loaded.scene.instances[i].origin;
        if old.contains_key(&o) || m.poses.shown.contains_key(&o) {
            let slot = m.posed_slot(i).unwrap_or_else(|| m.slot_of(i));
            r.set_instance_slot(i, slot);
        }
    }
}

/// Where `piece` sits in part `file`, and its bounds.
fn piece_at(lib: &Library, file: &str, piece: &ControlPiece) -> Option<PieceAt> {
    let text = String::from_utf8_lossy(&lib.read(&PartName::new(file)).ok()?).into_owned();
    let line = text.lines().find_map(|l| piece_line(l, piece))?;
    let mesh = kb_mesh::bake(lib, &PartName::new(&piece.file), &BakeSettings { lod: Lod::Low, ..Default::default() })?;
    let lo = mesh.vertices.iter().fold(glam::DVec3::splat(f64::MAX), |a, v| a.min(glam::Vec3::from(v.pos).as_dvec3()));
    let hi = mesh.vertices.iter().fold(glam::DVec3::splat(f64::MIN), |a, v| a.max(glam::Vec3::from(v.pos).as_dvec3()));
    (lo.x <= hi.x).then_some(PieceAt { line, lo, hi })
}

/// The transform of `line` if it places `piece`.
fn piece_line(line: &str, piece: &ControlPiece) -> Option<glam::DAffine3> {
    line_placing(line, &piece.file)
}

/// The transform of `line` if it places file `file`.
pub(crate) fn line_placing(line: &str, file: &str) -> Option<glam::DAffine3> {
    let f: Vec<&str> = line.split_whitespace().collect();
    if f.len() < 15 || f[0] != "1" || !f[14..].join(" ").replace('\\', "/").eq_ignore_ascii_case(file) {
        return None;
    }
    let n: Vec<f64> = f[2..14].iter().map(|v| v.parse().ok()).collect::<Option<_>>()?;
    Some(glam::DAffine3 {
        matrix3: glam::DMat3::from_cols(
            glam::DVec3::new(n[3], n[6], n[9]),
            glam::DVec3::new(n[4], n[7], n[10]),
            glam::DVec3::new(n[5], n[8], n[11]),
        ),
        translation: glam::DVec3::new(n[0], n[1], n[2]),
    })
}

/// Type-1 `line` (one [`line_placing`] read) placing its file at `at` instead, with its newline.
pub(crate) fn placed_line(line: &str, at: glam::DAffine3) -> String {
    let (a, t) = (at.matrix3, at.translation);
    let f: Vec<&str> = line.split_whitespace().collect();
    format!(
        "1 {} {} {} {} {} {} {} {} {} {} {} {} {} {}\n",
        f[1],
        t.x,
        t.y,
        t.z,
        a.x_axis.x,
        a.y_axis.x,
        a.z_axis.x,
        a.x_axis.y,
        a.y_axis.y,
        a.z_axis.y,
        a.x_axis.z,
        a.y_axis.z,
        a.z_axis.z,
        f[14..].join(" ")
    )
}

/// Part `file` with `piece` moved to setting `s`, baked.
pub fn bake(lib: &Library, file: &str, piece: &ControlPiece, s: i32) -> Option<PartMesh> {
    let text = String::from_utf8_lossy(&lib.read(&PartName::new(file)).ok()?).into_owned();
    let (posed, moved) = posed_text(&text, piece, s);
    if !moved {
        return None;
    }
    let all = format!("0 FILE posed-{file}\n{posed}");
    let (doc, _) = kb_ldraw::parse_document(all.as_bytes());
    let main = doc.main()?;
    Some(kb_mesh::bake_file(lib, &doc, main, &BakeSettings { lod: Lod::Normal, ..Default::default() }))
}

/// `text` (an LDraw part) with the lines placing `piece` moved to setting `s`, and whether any did.
pub fn posed_text(text: &str, piece: &ControlPiece, s: i32) -> (String, bool) {
    let motion = piece.motion.at(s);
    let mut out = String::with_capacity(text.len());
    let mut moved = false;
    for line in text.lines() {
        match piece_line(line, piece) {
            Some(at) => {
                out.push_str(&placed_line(line, at * motion));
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
    use kb_partdata::power::PieceMotion;

    #[test]
    fn the_switch_line_slides_and_the_rest_stays() {
        let text = "0 Battery Box\n1 16 0 0 0 1 0 0 0 1 0 0 0 1 box.dat\n1 25 20 -70 -10 0 0 -1 0 1 0 1 0 0 920.dat\n";
        let piece = ControlPiece { file: "920.dat".into(), motion: PieceMotion::Slide { axis: (0.0, 0.0, 1.0), step: 6.5 } };
        let (out, moved) = posed_text(text, &piece, 1);
        assert!(moved);
        let lines: Vec<&str> = out.lines().collect();
        assert_eq!(lines[1], "1 16 0 0 0 1 0 0 0 1 0 0 0 1 box.dat");
        // Its local Z is the box's −X.
        assert_eq!(lines[2], "1 25 13.5 -70 -10 0 0 -1 0 1 0 1 0 0 920.dat");
        let (_, moved) = posed_text(text, &ControlPiece { file: "x.dat".into(), ..piece }, 1);
        assert!(!moved);
    }

    #[test]
    fn the_dial_turns_about_its_own_axis() {
        let text = "1 14 120 58.75 -145 1 0 0 0 1 0 0 0 1 2870.dat\n";
        let piece = ControlPiece { file: "2870.dat".into(), motion: PieceMotion::Turn { axis: (0.0, 1.0, 0.0), step: 90.0 } };
        let (out, _) = posed_text(text, &piece, 1);
        let n: Vec<f64> = out.split_whitespace().skip(2).take(12).map(|v| v.parse().unwrap()).collect();
        // Turned about Y in place: the centre stays, X goes to −Z.
        assert_eq!(&n[..3], &[120.0, 58.75, -145.0]);
        assert!((n[3]).abs() < 1e-9 && (n[9] + 1.0).abs() < 1e-9, "{n:?}");
    }
}

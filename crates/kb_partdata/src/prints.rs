//! Printed parts. LDraw names one after its plain part (`3818pdg4` is `3818` with a print, and
//! `3626cp01` is `3626c`), draws it on the same origin, and seldom from the same subparts, so the
//! plain part's connection data doesn't reach it: a printed arm had no hole for its hand.

use crate::{PartDataStore, ResolvedPart, Surface};
use glam::DVec3;
use kb_ldraw::{Library, PartName};
use std::sync::Arc;

type Bounds = (DVec3, DVec3);

/// How far a printed part's box may be off its plain part's (LDU).
const SAME_BOX: f64 = 0.6;

/// The plain part a printed part's name says it is: the number and mould letter before the `p`.
pub fn plain_name(name: &PartName) -> Option<PartName> {
    if name.as_str().contains('/') {
        return None;
    }
    let stem = name.stem();
    let digits = stem.find(|c: char| !c.is_ascii_digit()).filter(|&n| n > 0)?;
    let rest = &stem[digits..];
    let mould = usize::from(!rest.starts_with('p'));
    let print = rest.get(mould..)?.strip_prefix('p')?;
    let named = !print.is_empty() && print.chars().all(|c| c.is_ascii_alphanumeric() || c == '_');
    (rest.starts_with(|c: char| c.is_ascii_lowercase()) && named).then(|| PartName::new(&format!("{}.dat", &stem[..digits + mould])))
}

fn same_box(a: Bounds, b: Bounds) -> bool {
    a.0.abs_diff_eq(b.0, SAME_BOX) && a.1.abs_diff_eq(b.1, SAME_BOX)
}

impl PartDataStore {
    /// The plain part whose data library part `name` takes: it is a print with no data of its own,
    /// of a part that has some, and as big.
    pub(crate) fn plain_of(&self, lib: &Library, name: &PartName) -> Option<PartName> {
        let plain = plain_name(name).filter(|p| lib.entry(p).is_some())?;
        let known = |n: &PartName| self.has_own_file(lib, n, 0) || self.ldcad().is_some_and(|l| l.has_own_file(lib, n, 0));
        if self.no_geometry || known(name) || !known(&plain) {
            return None;
        }
        let bounds = Surface::of_part(lib, name)?.bounds()?;
        same_box(bounds, self.plain_bounds(lib, &plain)?).then_some(plain)
    }

    /// The data of a part inside a model whose name and `bounds` say it is a print of a library
    /// part: that part's.
    pub fn resolve_print(&self, lib: &Library, name: &PartName, bounds: Bounds) -> Option<Arc<ResolvedPart>> {
        let plain = plain_name(name).filter(|p| lib.entry(p).is_some())?;
        same_box(bounds, self.plain_bounds(lib, &plain)?).then(|| self.resolve(lib, &plain))
    }

    fn plain_bounds(&self, lib: &Library, plain: &PartName) -> Option<Bounds> {
        if let Some(b) = self.plain_boxes.read().expect("poisoned").get(plain) {
            return *b;
        }
        let b = Surface::of_part(lib, plain).and_then(|s| s.bounds());
        self.plain_boxes.write().expect("poisoned").insert(plain.clone(), b);
        b
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_prints_name_gives_its_plain_part() {
        let plain = |n: &str| plain_name(&PartName::new(n)).map(|p| p.as_str().to_string());
        for (print, of) in [
            ("3818pdg4.dat", "3818.dat"),
            ("3818p1041133_1.dat", "3818.dat"),
            ("973px1.dat", "973.dat"),
            ("3626cp1041045.dat", "3626c.dat"),
            ("3070bpb001.dat", "3070b.dat"),
        ] {
            assert_eq!(plain(print).as_deref(), Some(of), "{print}");
        }
        for other in
            ["3818.dat", "3626c.dat", "3818p.dat", "kb-b1.dat", "s/3818p01.dat", "u9110p01.dat", "2495c01.dat", "pin.dat", "2p-1.dat"]
        {
            assert_eq!(plain(other), None, "{other}");
        }
    }
}

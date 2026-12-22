# Hinge fingers (not started)

Goal: hinge plates (the interleaving knuckles of parts like `54657` and `44567b`, listed in
`docs/floating-parts.md` from TRON-Steppers) connect and turn as hinges instead of floating.

## Where things stand

- No code handles fingers yet. `kb_partdata/src/ldcad.rs` reads LDCad's shadow library and
  skips `SNAP_FGR` lines (`"SNAP_FGR" => skip(...)`, ~line 275; the module doc lists it as left out,
  and the test `studs_balls_clips_and_rotated_holes` expects it skipped).
- `kb_partdata/src/schema.rs` `Shape` has `Cyl`, `Stud`, `Ball`. No `Fingers` yet.
- Design sketches already in the docs:
  - `docs/specs/S03-part-metadata.md`: `Fingers { seq: Vec<f64>, first: Gender, radius: f64 }`.
  - `docs/specs/S04-connectivity.md` §3: an interval interleave check (fingers of one fit the
    gaps of the other) gives a free rotation contact about the barrel axis.
  - `docs/research/ldcad.md` §1.5: `SNAP_FGR` fields `seq`, `genderOfs` (M/F: first entry is a
    finger or a gap), `radius`, `group`, `pos`, `ori`; axis is the shape's local Y.
- `docs/plans/build-helpers.md` lists fingers as out of scope there.

## Plan

1. **Schema** (`kb_partdata`): add `Shape::Fingers { seq, first, radius }`. Resolve it like the
   other cylinder connectors (transform pos/axis; scaling along the axis drops it unless allowed).
   `validate.rs`: seq not empty, widths > 0, radius > 0.
2. **Shadow import** (`ldcad.rs`): map `SNAP_FGR` to `Fingers` (`genderOfs` → `first`, axis =
   `ori` · −Y as for `SNAP_CYL`, grid expanded). Decide what to do with `group` (fingers mostly
   carry one, e.g. `lckHng`): match only within the same group. Update the module doc and the test.
3. **Matching** (`kb_connect/src/matching.rs`): two finger connectors coaxial within tolerance
   (axis parallel, centre lines within ~0.5 LDU, equal radius) whose finger intervals each fall in
   a gap of the other, with at least one overlap → revolute contact about the axis.
4. **Snap** (`kb_editor/src/snap.rs`): seat a finger set on a partner along the axis so fingers
   interleave. Keep the change small and separate: build-helpers B2 (shocks) is adding a reach
   search and slide intervals to the same file, so expect a merge.
5. **Tests**: 2-finger and 3-finger pairs connect; a mismatched pair (fingers collide) does not;
   a snap test; and on TRON-Steppers the `54657` / `44567b` rows in `docs/floating-parts.md` drop.
6. **Done when**: workspace tests and clippy pass, `cargo xtask validate-data` is clean, the
   floating-parts count for those hinge plates drops.

Rule: only our own designs and code; LDCad's published shadow files and documented format are fine.

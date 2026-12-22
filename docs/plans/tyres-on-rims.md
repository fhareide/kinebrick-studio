# Tyres on rims (steps 1–7 done)

Goal: a tyre sitting on a rim is held by it and turns with it, instead of floating. Tyres are
among the most common loose parts in the benchmark models.

## Where things stand

- A fresh `cargo xtask floating` (2026-11-04, after the LDCad shadow bundling; the committed
  `docs/floating-parts.md` from 2026-10-25 predates it and is stale) gives:
  - `50951` Tyre 6/ 30 x 11: **63 loose** (CardanLift ×5, GBC-Tower-II ×50, TRON-Steppers ×8), no
    connector data.
  - `59895` Tyre 4/ 80 x 8 Single Smooth Type 2: 4 loose (GBC-Tower-II), no connector data.
  - `42610` Wheel Rim 8 x 11.2: 26 loose, but it has data (LDCad's pin hole). Its loose groups are
    rims with the pin or axle they turn on (`15462` + `3713`, `32556`, `3673`), so the cause there
    is the axle's hold on the frame, not the tyre. Out of scope; recheck after step 3.
- `cargo xtask conn-dump 50951.dat 59895.dat 3641.dat` resolves 0 connectors for all of them.
  `4624.dat` and `42610.dat` resolve only their axle or pin hole.
- LDCad marks tyre/rim fits with `SNAP_GEN [group=rimX_Y] [bounding=cyl R L]`, a male seat on the rim
  and a female bore in the tyre. The bundled shadow has only three such groups (`rim8_6`, `rim42_31`,
  `rim47_31`) on six parts (`3641`, `4624`, `32003`, `32004b`, `32019`, `32020`), and none for
  `42610`, `50951` or `59895`. `kb_partdata/src/ldcad.rs` reads `SNAP_GEN` only with a `sph`
  bounding (balls) and skips and counts the rest.
- The machinery is already there: a `Cyl` connector with a `group` matches only its own group
  (`kb_connect/src/matching.rs` `cylinder_contact`), and `ldcad::group_joint` makes keyed (`Axle`)
  sections `Locked`, which gives a rigid joint. A tyre seat is a grouped cylinder with an `Axle`
  section: no new shape or matching rule is needed.
- Reference only: SR 3D Builder's wheel-tyre fit table (RE notes, outside the repo) agrees with
  these pairs (`42610` with `50945`/`51011`/`50951`, `4624` with `59895`/`3641`/`4084`). Use it to
  check our pairs; don't ship it.

## Done (2026-11-04)

- `cargo xtask tyres` lists each tyre in the bench models with the part it sits on. Only two pairs
  occur: `50951` on `42610` (63, at the rim's origin) and `59895` on `4624` (4, turned 90° about
  the axle).
- `SNAP_GEN` cylinders in `rim*` groups import as keyed grouped cylinders (`ldcad::is_rim_group`).
- Hand data: `42610` (pin hole and seat, group `rim11_8`), `50951` (its alias `50945` follows),
  `59895` (group `rim8_6`, on LDCad's `4624` seat). The new seats and bores are symmetric about the
  part's centre, so a tyre fitted the other way round still holds. LDCad's own `3641` bore starts at
  the rim's centre, so a flipped `3641` would not; that is theirs to fix.
- Snap: ports carry their group and join only their own group (as connections do). A rim pair
  fits by its group whatever the radii, and stops where the starts or the middles meet.
- Result: `59895` left the floating list, and `50951` went from 63 loose to 26. The 26 left are
  exactly the 26 loose `42610` rims they sit on: the rim and tyre now float together, held by
  nothing on the frame. That cause is the rims' (below), not the tyres'.

## Left: the 26 loose rims are model slop (checked 2026-11-04)

`cargo xtask loose 42610 --all` shows, for each floating group with a 42610, the nearest connector
of each of its connectors and what the placement check offers. Every one of the 26 is placed off in
the model, not missing data:

- GBC-Tower-II MODULE-M05: the rims sit 1 LDU off their 3673 pins (pins at x = −44.103, rims at
  −43.103). MODULE-M09: rims 1 LDU off their 55013 axles.
- CardanLift: the rims are on their pins, but the pins and axles (3673, 32556, 15462) sit 2–2.8
  LDU off the beam and brick holes. 15462 is pulled two ways (2.77 off a 40490, 2.0 off a 3703).

The placement check (Problems and fixes) offers a move for all 24 groups, closing the gap to
0.00–0.15 LDU. Sometimes it moves the other side: in MODULE-M09 a whole loose assembly moves
onto two rims. Widening the contact tolerance to 1–3 LDU would join parts that are meant to be
apart, so nothing changes in the data or the rules. The floating report still counts slop as
loose; telling the two apart there would make its to-do list shorter and more honest.

## Plan

1. **Find the real pairs.** For each tyre instance in the bench models, find the coaxial rim it
   sits on (a one-off query, or a small `xtask tyres` report if it stays useful). That gives the set
   of tyres and rims to cover. Measure each from its geometry: the tyre's bore radius and width,
   the rim's seat radius and width, the axis, and the centre. Check the LDCad group naming
   (`rimX_Y`) against the three existing groups and name ours the same way.
2. **LDCad import** (`ldcad.rs`): map `SNAP_GEN` with a `cyl` bounding and a `rim*` group to a
   grouped `Cyl`: gender from `gender`, one `Axle` section of the bounding's radius and length,
   centred on `pos` as LDCad centres its bounding (confirm against `docs/research/ldcad.md`). Other
   `cyl` groups stay skipped and counted. Update the module doc and the test that expects skips.
3. **Hand data** in `data/parts` (provenance `measured`) for the parts from step 1. At least
   `50951` (check that its `=` alias `50945` follows), `59895`, and `42610`. A hand file replaces
   LDCad for that part, so `42610.ron` keeps its pin hole. A tyre that fits rims of several groups
   carries one seat per group. Then offer the new lines back with `cargo xtask shadow-giveback`.
4. **Connection tests** (`kb_connect`): a tyre on its rim is rigid to it; a tyre on a rim of
   another group is not held; a rim turning on a pin carries its tyre with it; a tyre seated a
   little off (within slop) still holds.
5. **Snap** (`kb_editor/src/snap.rs`): dropping a tyre near a rim seats it on the rim. Check that
   grouped cylinders already snap; if they do, this is just a test.
6. **Docs**: add a line on tyres to the connections topic in `data/help/help.ron` and its
   `.help()` text. Regenerate `docs/floating-parts.md`.
7. **Verify**: workspace tests and clippy pass, and `cargo xtask validate-data` is clean.
   `cargo xtask test-pass` shows no regressions against clean HEAD (not against the stored
   report). In the regenerated floating report, the `50951` and `59895` rows are gone. Build the
   app and put a tyre on a rim in Build, then run the model.

## Later

- `cargo xtask gen-tyres`: like `gen-gears`, write seats for library tyres and rims from their
  geometry (provenance `from-geometry`), so models outside the bench set are covered. Seats found
  only this way get a warning, as automatic detection does elsewhere.
- Tyres as wheels that roll on a surface belong to dynamics (S06), not this plan.

Rule: only our own designs, code and measurements. LDCad's published shadow files and documented
format are fine. Other programs' data is for cross-checking only.

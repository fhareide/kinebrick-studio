# Visual model diff (plan)

**Status:** approved 2026-10-25 with the recommended answers (below); T1–T6 built.

**Why.** The author keeps corrected copies next to the originals (`ZigZagStairs_fix1.ldr`,
`A18021_HockeyStickLift_fix5.ldr`) and wants to see what changed between two versions, in 3D, in
the same terms as the placement check: which line, how far, which way.

## 1. What is compared

- Both models are flattened with `flatten_scene_with`, splitting assembly parts as the app does
  (`PartDataStore::is_assembly`). Everything is compared in **model space**, so a flattened copy
  and a submodel-structured MPD still match part by part.
- Part names are normalised through `~Moved to` aliases (`Library::entry(..).moved_to`, followed
  to the end of the chain), so `3648.dat` and `3648b.dat` are the same part. Embedded/local
  part-like files compare by their file name.
- Colours compare after inheritance (colour 16 resolved down the tree).

## 2. Matching

Per normalised part name, A's and B's instances are paired:

1. **Cost** of a pair = translation distance (LDU) + 0.1 × rotation angle (degrees) + a tiny
   penalty if the colours differ, so an exact match always wins and same-colour wins ties.
2. **Greedy by cost**: all pairs within `max_move` (100 LDU) are sorted by (cost, A index,
   B index) and taken if both sides are still free. Sorting by index makes repeated identical
   parts (a row of pins) pair the same way every run.
3. A pair is **unchanged** if translation ≤ 0.01 LDU and every rotation matrix entry differs by
   ≤ 0.001 (about 0.06°, above the 6-decimal rounding of written files). Otherwise it is
   **moved**, reported as offset (LDU, vector) and rotation (degrees about an axis).
4. A matched pair with a different colour is **recoloured** (it can be moved as well).
5. Leftovers: an A leftover and a B leftover of *different* parts at the same transform (same
   tolerances) are **swapped**. Remaining A leftovers are **removed**, B leftovers **added**.

## 3. Grouping into changes (what a row in the list is)

Instances are the unit of matching; a **change** is the unit of reporting, so one edited line is
one row:

- **Moved groups.** For each moved instance in B, walk up its submodel placements
  (`SceneInstance.parent`, `Placement.parent`). The group is the *outermost* placement under which
  every instance is moved by the same model-space delta `D = x_B · x_A⁻¹`. If there is none, the
  group is the instance's own placing line (all pieces of a split assembly share it). The
  reported offset is the move of the placement's origin; the rotation is `D`'s angle.
  If B has no placement structure there (a flattened copy), A's placement tree is tried the same
  way, so a moved submodel reads as one change in either direction.
- **Added / removed groups**: the outermost placement whose instances are all added (B) or all
  removed (A); otherwise the placing line.
- Recoloured and swapped: one row per placing line.

Every change carries the source line on both sides: file name and 1-based line number in the
document (`SceneInstance.origin` → `LineEntry.number`; a placement's `Placement.origin`).

## 4. Headless

```
kinebrick-studio A.ldr --diff B.ldr
```

prints a summary (`unchanged N, moved N, recoloured N, added N, removed N, swapped N` in
changes and instances) and then one line per change, e.g.

```
moved   SubModel Group 5:16 → submodel group 12 (13 parts)   Δ 0.80 LDU (0, -0.80, 0)
moved   SubModel Group 2:14 4519.dat                         Δ 2.00 LDU (0, -2.00, 0)
```

Exit code 0 always (a diff is a report, not a check). A model diffed with itself prints only the
summary with zero changes.

## 5. Viewer (as built)

- `kinebrick-studio A.ldr --diff-view B.ldr` opens **B** compared with **A**; **Compare with…** in the
  top bar picks A for the model already open, and **Stop** in the panel ends the comparison.
  `--diff-focus N[:before]` focuses row N on start (for `--ui-screenshot` checks).
- A's instances that B no longer has in place (removed, swapped out, old places of moved parts)
  are extra renderer instances after B's, never picked. They share B's mesh slot where B has the
  same library part; A's other meshes bake on a worker thread (Normal LOD).
- Colours are theme tokens `diff_added` (green), `diff_removed` (red), `diff_moved` (the accent
  blue) and `diff_changed` (amber, recoloured and swapped):
  - added, moved, recoloured, swapped: B's parts drawn in the kind's colour;
  - removed: A's parts as red ghosts; old places of moved parts as faint blue ghosts. Ghosts that
    keep a colour use the new renderer flag `INST_GHOST_TINT` (the ghost takes the instance
    colour and alpha instead of neutral grey);
  - unchanged: grey ghosts ("Ghost unchanged parts", on by default; off when nothing changed).
- Move arrows are drawn over the 3D view (egui), from the centre of a moved group's parts before
  to after, with the distance (and angle) written on them. Moves shorter than 24 px on screen are
  drawn 24 px long so 1 LDU fixes stay visible. Depth-tested overlay lines were considered and
  dropped: the arrow runs inside the moved part.
- The **Changes since A** panel: counts per kind, a section per kind, one row per change (name,
  distance for moves; hover shows the lines). Clicking a row focuses and frames it: everything
  else turns to grey ghosts; **After** shows the change in its real colours (with A's ghost for
  moves and removals), **Before** draws it at A's transforms and colours (removed and swapped-out
  parts solid, added parts hidden). Esc or Close leaves focus. A selected part that belongs to a
  change offers **Show**. Problem and placement-check focus and the isolation views take over the
  look while they are active.

## Tasks

| # | Task | State |
|---|---|---|
| T1 | `kb_mesh::diff`: name normalisation, greedy pairing, classification, grouping, source lines; unit tests (identical, moved part, moved submodel vs flat copy, recolour, swap, add/remove, repeated identical parts, moved-to alias) | built |
| T2 | Headless `--diff`; acceptance on Zig Zag Stairs (exactly 6 moved: 2 crank-throw parts at 2 LDU, 4 step submodels at 0.8–1 LDU) and self-diff = nothing | built |
| T3 | Check on Hockey Stick Lift fix5 (flat) vs `A18020_HockeyStickLift1.ldr` (MPD); tune tolerances | built (below) |
| T4 | Load A alongside B in the `Renderer`; diff colours in `theme.rs` | built |
| T5 | Diff panel: rows by kind, focus + frame, Before/After | built |
| T6 | Move arrows; `--ui-screenshot` check; README + perf-log | built |

## Results so far (T2, T3)

- **Zig Zag Stairs** vs fix1: exactly 6 moved, nothing else: `4519.dat` and `44809.dat`
  (SubModel Group 2 lines 174, 188) 2 LDU down; submodel groups 12/16/15/14 (SubModel Group 5
  lines 244–250, 41/30/32/40 parts each) 0.8/1/1/1 LDU down. Self-diff: no changes. 0.8 ms.
- **Hockey Stick Lift 1** (Akiyuki's MPD, 1736 parts) vs **fix5** (flat, 1278 parts): 881 parts
  unchanged across the structure difference; 7 moved (a 58120 20 LDU up, four 3957a antennas
  turned 90° about their own axis, a 32524 0.47 LDU); 32 recoloured; the 12 chain submodels
  (`a18020_10.ldr`, 68 parts each) removed and 186 added changes (358 parts) in their place.
  fix4 vs fix5: 1 moved. 5 ms. The default tolerances needed no tuning: no rounding noise shows as "moved".
- Lines inside a submodel that is placed more than once are labelled with the placing line too
  (`a18020_03.ldr:289 in a18020_26.ldr:1330`), so the copies can be told apart.

- Viewer checked with `--ui-screenshot`: Zig Zag Stairs overview (6 arrows, moved groups in
  blue), row 0 and row 2 After/Before; Hockey Stick Lift overview (all kinds), a turned antenna,
  and a removed chain submodel After (red ghost) / Before (solid); self-diff (nothing ghosted).

## Decisions (author, 2026-10-25)

1. `max_move` defaults to 100 LDU (a part moved further shows as removed + added) and is a
   setting: **Settings…** → Model diff → Largest move, saved in `settings.ron` in the platform
   config folder (`%APPDATA%\Kinebrick Studio` on Windows). `--diff-max-move LDU` overrides it for one
   run; changing it while comparing compares again.
2. Grouping prefers B's (the new file's) submodel structure, falling back to A's.
3. Unchanged parts are ghosted by default in the viewer.

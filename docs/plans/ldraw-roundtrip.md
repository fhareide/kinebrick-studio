# Kinebrick data that survives other LDraw tools (plan)

**Status:** direction chosen 2026-11-07: **(a) keep the lines next to their parts, hardened, plus
an "Export clean LDraw" command (d1)**. Built 2026-11-07 (§4 says what each step became); the
round-trip test with other programs was skipped (§5).

**Why.** Kinebrick Studio stores its own data in the user's `.ldr`/`.mpd` files as `0 !KINEBRICK`
lines. Those files must stay valid and intact for LDCad, LeoCAD, Studio, LDView and LPub3D, and
what another tool does to our lines must never make the app quietly do the wrong thing.

## 1. What the app writes today

| Kind | Lines | Where | Names parts by |
|---|---|---|---|
| Attached | `ID p1`, `NOSNAP` | right above the part line | **position**: the next type-1 line in the same file (`kb_sim::overrides::ids`) |
| Model-wide | `VERSION`; `JOINT MESH RATIO GROUND LIMIT CONTACT CONTACTS CAM CLUTCH COLLIDE TEETH GRAVITY FLOOR POWER INTERFERENCE`; `TIMELINE TRACK`; `LEVEL RULE BALLSOURCE BALLSINK` | end of the main file (`VERSION` after the header) | ids; place in the file does not matter |
| Helpers | `BAND FLEX CURVE STRING SPRING STACK … BEGIN id=… / intent / GENERATED BEGIN hash=… / type-1 lines / GENERATED END / … END` | the file holding their anchors (submodels too) | anchors by id; generated pieces as `<helper>.<n>` by order in the block |
| Generated geometry | `0 FILE kb-b1.dat` members, `!LDRAW_ORG Unofficial_Part`, type 2–4 lines | embedded in the document | the generated block's part line |
| Level scenery | `LOCKED BEGIN/END` around part lines | main file | position |

Already true: a document with no Kinebrick data saves byte-identical (`kb_editor::doc`); unused
`ID`s are dropped on save and `VERSION` is written only when other lines exist
(`kb_mesh::edit::for_saving`); a helper whose hash no longer matches is plain parts until it is
regenerated; the model diff matches parts geometrically, not by id. If another tool drops every
`!KINEBRICK` line the model still *looks* right, since the generated parts are ordinary LDraw.

Wart: a plain `.ldr` gets `0 FILE` members as soon as it has a band or hose, so it is an MPD with
an `.ldr` name.

## 2. What other tools do (research 2026-11-07; V = verified, A = assumed)

- **Spec:** no rule that unknown metas must be kept or that a meta belongs to the next line (V,
  ldraw.org articles 218 and 47). Unreferenced MPD members are legal; MPD members come before the
  library (V).
- **LeoCAD:** keeps foreign `0` lines **by line index, not by part** (`lcModel::LoadLDraw` /
  `SaveLDraw`). Unedited, our `ID` stays above its part; after a step change, delete or add it can
  end up above **another** part. Parts are written in step order. Every `0 FILE` loads as a submodel
  and is kept (V).
- **LDCad:** writes its own "meta before the next line" (`GROUP_NXT`) and generated flex subfiles
  marked `0 UNOFFICIAL PART` + `!LDCAD GENERATED` (V). Whether it keeps foreign metas in place: A
  (closed source).
- **Studio 2.x:** assume all `!KINEBRICK` data is lost through import/export; its export adds
  `NOFILE`/`STEP` lines (A / second-hand). See §5.
- **LDView:** read-only. **LPub3D:** text-preserving, trims whitespace, drops blank lines (V).

The raw notes are kept outside the repository.

**The danger is mis-binding, not loss.** A lost line is a missing joint; an `ID` that drifted onto
another part applies a joint, band or track to the wrong part with no warning.

## 3. Options weighed

| | Survives round-trip | Part identity | Submodels/copies | Plain `.ldr` | Undo/diff | Migration | Effort |
|---|---|---|---|---|---|---|---|
| **(a) next to parts** | LeoCAD/LDCad/LPub3D keep it; Studio drops it | id on the part, needs a drift check | works as now | as now | unchanged | none | small |
| (b) one `0 FILE kinebrick` section | tools that keep members keep it; Studio drops it | geometric re-match every load | helpers lose "anchors in my file" | must become MPD | unchanged if merged at load/save | reader for both | medium–large |
| (c) sidecar file | untouchable | geometric re-match; out of date after outside edits | path-addressed | stays clean | unchanged | every file | large |
| (d1) Export clean | n/a (one-way copy) | n/a | n/a | clean | n/a | none | tiny |
| (d2) split on save, merge on load | as (b)/(c) | as (b)/(c) | as (b)/(c) | as (b)/(c) | unchanged | as (b)/(c) | large |

The model-wide lines are already position-independent at the end of the main file; only `ID`,
`NOSNAP`, `LOCKED` and helper blocks depend on position, and moving those away from their parts
trades a cheap, detectable failure for an identity scheme that has to guess on every load.

## 4. The build

| # | Step | Notes |
|---|---|---|
| R1 | **ID fingerprint.** `0 !KINEBRICK ID p1 part=32123a c=71`: the part name (no `.dat`) and colour of the line it names. Written on save; old lines without it read as now. | Format version stays 1: extra words are ignored by older builds (check the parser). |
| R2 | **Drift check on load.** An `ID` whose next part line does not match its fingerprint, or that is followed by no part line, is *drifted*. Re-attach it to the nearest matching part line in the same file (name + colour, nearest by position to where the wrong one was, else first unclaimed), else drop it. Report each in the Problems list ("p4 had moved to another part (LeoCAD?), re-attached to …"). | The first save writes the corrected lines; the user sees the change in the diff/history like any edit. |
| R3 | **Orphan blocks.** A helper `BEGIN` without `END` (or the reverse), or a `GENERATED` block whose lines were split, is treated as broken: report it, keep its lines as plain parts, offer *Regenerate* from its intent. A `kb-*.dat` member nothing references is dropped on save. | Generated pieces named by order (`b1.0`) are only trusted in an intact block. |
| R4 | **`kb-*.dat` header.** Write `0 UNOFFICIAL PART` (LDCad's convention, recognised by LDView) instead of `0 !LDRAW_ORG Unofficial_Part`, which signals a part meant for the official library. Keep the `kb-` prefix so no member shadows a library part. | Read both. |
| R5 | **Plain `.ldr` with members.** When a save of an `.ldr` needs `0 FILE` members, say so once and offer *Save as .mpd* (keeping `.ldr` stays allowed). | Most tools sniff content; the spec wants `.mpd`. |
| R6 | **Export clean LDraw (d1).** File menu: writes a copy without any `!KINEBRICK` line; generated parts stay as plain parts with their `kb-*.dat` members; `.ldr` with members exports as `.mpd`. Headless: `--export-clean OUT`. | For Studio users and sharing. |
| R7 | **Round-trip tests.** Fixtures saved by LeoCAD (step change, deleted part) and by Studio, checked in as test models; tests assert R2/R3 detect and repair them. | From §5. |
| R8 | Docs: help topic "Your files in other LDraw programs" (what survives where, Export clean). | Ships with R1–R6. |

Order: R1+R2 first (they remove the silent failure), then R3, R6, R4/R5, R7, R8.

### As built (2026-11-07)

- **R1:** `of=<part file> at=x,y,z` instead of `part=… c=…`. Colour is left out, so a part
  recoloured elsewhere keeps its id. The position catches an id that drifted onto a copy of its
  own part (a row of pins), which the part name alone cannot. Written in
  `kb_mesh::edit::for_saving` (`stamp_ids`), so every save writes it and the editor's own ID lines
  stay short. Ids inside a `GENERATED` block are left alone, since the block's hash covers them.
- **R2:** `kb_ldraw::ids::reattach`, run with the `!GBCW` upgrade (`kb_ldraw::upgrade_legacy`)
  on every read: the model, its MPD members and its local files. It is conservative: an id moves
  only to a line of its own part at its own position; otherwise it stays (the part was moved) or
  is left out (the part is gone). Each repair is listed under Problems, and the main document
  counts as edited so Save writes the fix. Not yet: marking a repaired *local* file as edited.
- **R3:** stray `BEGIN`/`END` markers are listed (`kb_editor::helpers::stray_markers`), and
  unplaced `kb-*` members are dropped on save. Not built: a *Regenerate* button. A changed
  helper still becomes plain parts, as before.
- **R4:** not done. `!LDRAW_ORG Unofficial_Part` is kept, because LPub3D, LeoCAD and Studio tell
  a part from a submodel by that line. With `0 UNOFFICIAL PART`, a band could become a submodel
  step in building instructions.
- **R5:** already there. Saving an `.ldr` that became an MPD asks for a name once, suggesting
  `.mpd`.
- **R6:** File › Export clean LDraw… and `--export-clean OUT` (`kb_mesh::edit::without_kinebrick`).
  Only the main document is exported; local submodel files are not inlined.
- **R7:** unit tests with a LeoCAD-style reorder (`kb_ldraw::ids`,
  `kb_mesh::edit::ids_survive_a_program_that_reorders_parts`). Not yet: fixtures saved by the real
  programs.
- **R8:** help topics `file-format` (new section "In other LDraw programs") and `export-clean`.

## 5. Round-trip test results

Sample models: `Band lever.ldr`, `Valve works a cylinder.ldr`, copied to
a folder `in` outside the repository.

Skipped for now (2026-11-07); the §2 rows marked A stay assumptions, and R7 brings the fixtures
when the build starts.

- Studio 2.x: *not run*. By hand: in
  Studio, *File → Import → LDraw* each sample, then *File → Export as → LDraw* to
  `out\studio\` beside it; then diff `in` against `out`.
- LeoCAD: not installed here; *pending*. Same steps (open, save as) into `out\leocad\`. Also save a
  second copy after moving one tagged part to another step, to catch an `ID` that drifts.
- LDCad: not installed here; *pending*. Same steps into `out\ldcad\`.

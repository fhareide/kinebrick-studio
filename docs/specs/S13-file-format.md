# S13 — File format and interop

## Purpose

Save and load **plain LDraw** (`.ldr`, `.mpd`) with our intent stored as `0 !KINEBRICK` meta lines
(decision D11). Other tools see a normal model, and Kinebrick Studio sees a machine. Import Studio
`.io`, LDCad and LSynth content. Export LDraw, glTF and video.

**This is the reference for format version 1** (frozen for the first beta, 2026-10-28): §1 says
how files are read and written, §3 lists every command a version 1 file may hold. A change to
anything in §3 is a format change (§1.2).

## 1. Principles

- **Lossless round-trip.** Unchanged lines are written back byte-identical: the S01 spans are kept,
  and foreign metas (`!LDCAD`, `!LPUB`, `!LSYNTH`, Studio comments) are preserved in place. The
  editor works on lines (S12), so a save rewrites only the lines an edit changed.
- Store **intent, not derived data**. Joints, clusters and gear meshes are recomputed, never saved,
  except as explicit user overrides. Generated geometry (helpers, §3.4) is kept as plain LDraw so
  other tools show it, stamped so it is regenerated, not trusted.
- Syntax: `0 !KINEBRICK <COMMAND> key=value key="quoted value" ...`. Commands and keys are read
  case-insensitively and written uppercase / lowercase. Positions are `at=X,Y,Z` (LDU, in the frame
  the command names: the file's, or a part's), sizes `W,H,D`, directions `X,Y,Z`; colours are
  LDraw codes written `colour=` (LDraw's spelling, as in `!COLOUR`).
- Parts are named by `ID` lines (§2), never by line number.

### 1.1 As few lines as possible

A file holds only the `!KINEBRICK` lines its model needs. A model with none is plain LDraw and is
saved as plain LDraw. Every save (`kb_mesh::edit::for_saving`):

- leaves out `ID` lines whose id no other `!KINEBRICK` line in the model names (the override or
  helper that used it is gone);
- writes `0 !KINEBRICK VERSION 1 library=2025-03` in the main file, after its header (title,
  `Name:`, `Author:`, `!LDRAW_ORG`, `!LICENSE`, `!CATEGORY`, `!KEYWORDS`, `!HISTORY`, `!HELP`,
  `BFC`), only when the document keeps other `!KINEBRICK` lines, and removes it when none are
  left. `library` is the official library's release the parts were placed with (the newest
  `!LDRAW_ORG ... UPDATE` in it, `kb_ldraw::Library::update`; the file's own when unknown), for
  §6.

The app writes overrides only for what the user changed by hand (or a suggested fix applied), and
an `ID` only on a part something refers to.

### 1.2 Versions, compatibility and upgrades

- A file without a `VERSION` line is version 1: saved before the line existed, or by another tool.
- **Adding** a command, or a key to one, keeps the version: older builds keep what they do not
  know (below), and newer builds read files without it as before.
- **Changing** what an existing line means raises the version. The new build then **upgrades**
  older files as it reads them: each version step is a function from the lines of version `n` to
  those of `n + 1`, run in order on the documents before anything else reads them, so the rest of
  the app only ever sees the current format. An upgraded model counts as edited (*Save* writes
  the new form and version), and *Problems* says what was upgraded. Files are never rewritten
  unasked: until saved, the file on disk is untouched.
  *Not built yet:* version 1 has no step; the first format change adds the hook (on load, in
  `kb_sim::loader`, before connectivity) with its step and a test that reads a version 1 file.
- Small changes are kept cheaper than that: a new spelling is read beside the old one, and only the
  new one written (`at=` beside `x= y= z=` for balls; the curve helper's version 1 keys). Those
  need no version step.
- **The old prefix**: files saved before the rename to Kinebrick Studio have `0 !GBCW …` lines.
  `kb_ldraw::read_model` (and the local files a scene reads) makes them `0 !KINEBRICK …` in the
  text before it is parsed, so only the new prefix is ever seen or written. Ids are one namespace:
  where an old `ID` line and a newer one name the same id, the newer keeps it and the old part
  gets the first free `<id>-2`, `<id>-3` …, renamed on the old lines only. *Problems* reports the
  conversion (info) and each rename (warning).
- **A file from a newer version** (its `VERSION` above this build's) opens with a warning in
  *Problems*. On save the build keeps the higher number, never claiming the file is older.
- **What is kept that a build does not understand:**
  - Unknown commands and unknown helper kinds: kept verbatim where they are, with the ids they
    name (so their `ID` lines stay too).
  - Unknown keys on the connection overrides (`JOINT`, `MESH`, `RATIO`, `GROUND`, `COLLIDE`), which the app
    rewrites as one set: carried onto the rewritten line for the same parts. Lines of that set it
    could not read are kept unchanged at the end of the set.
  - Unknown keys on any other line are kept unless the user changes that object: editing a
    helper rewrites its intent lines the way this build writes them.
- Lines the build reads but cannot use (an id that names no part, a bad number) are listed in
  *Problems* with their text, and kept.

### 1.3 Writing paths

Every save goes through the editor's documents and `Model::begin_save`. The placement check (P4S
T9.1) writes its fixes the same way: `L' = L · W⁻¹ · delta · W` on the highest line whose whole
contents move (a submodel line when the submodel moves whole); a line in a submodel used several
times moves every copy and is flagged. Rewritten lines keep their colour token, file name (spaces
included) and the file's decimals. A copy cannot carry edits to referenced local files; saving in
place writes them.

## 2. Part identity

LDraw has no part ids. When intent must reference a part (overrides, helper anchors, motor power),
the app writes an id line **immediately before** that type-1 line:

```
0 !KINEBRICK ID p17
1 71 0 -24 40 1 0 0 0 1 0 0 0 1 99499c01.dat
```

- Only referenced parts get ids (`p1`, `p2`, …; the first free number), which keeps diffs small.
- If another tool reorders lines and keeps the comment-before-part adjacency, the ids survive.
- Ids are local to their file. An override in the main file naming a part in a submodel applies to
  every placed copy of that line.
- `0 !KINEBRICK NOSNAP` before a type-1 line (with or after its `ID`) keeps the placement check
  away from that part.

## 3. Commands (version 1)

### 3.1 Header

| Command | Example | Meaning |
|---|---|---|
| `VERSION` | `0 !KINEBRICK VERSION 1 library=2025-03` | Format version (§1.2) and the official library release the parts were placed with (§1.1, §6). Only in files with other `!KINEBRICK` lines |

### 3.2 Parts

| Command | Example | Meaning |
|---|---|---|
| `ID` | `0 !KINEBRICK ID p17` | Id of the next part line (§2) |
| `NOSNAP` | `0 !KINEBRICK NOSNAP` | The placement check leaves the next part line alone |

### 3.3 Connections and the mechanism

`JOINT`, `MESH`, `RATIO`, `GROUND` and `COLLIDE` are written by the app as one set at the end of the main
file (before an MPD's `0 NOFILE`), replacing the old set (§1.2 says what survives); the parts they
name get `ID` lines. An axis is `pN:cK` (connector K of part N) or six numbers `x,y,z,dx,dy,dz`
(a point and direction in part `a`'s frame).

| Command | Example | Meaning |
|---|---|---|
| `JOINT` | `0 !KINEBRICK JOINT a=p4 b=p9 kind=turn axis=p4:c3` | Joint override (S04 §7): `kind=rigid\|turn\|slide\|turnslide\|slot\|none`; without `axis`, the inferred joint's axis. `slot`: a pin in a slot, `axis` the pin's; the slot is in the part with the longer side across the pin, along that side, ending half a stud short of its ends (a loop joint: both parts are held by other joints too). Replaces the pair's whole joint. Read too: `revolute`, `revolute slide=free`, `prismatic`, `cylindrical`, `free` |
| `MESH` | `0 !KINEBRICK MESH a=p5:0 b=p6:0 on=false` | Gear mesh override: `pN:K` is feature K of part N (`pN` alone: its first gear); `on=false` removes an inferred mesh, `on=true` adds one. Read too: `enable=` |
| `RATIO` | `0 !KINEBRICK RATIO a=p10 b=p11 ratio=-0.5 a_axis=p10:c0 b_axis=p11:c0` | A coupling the geometry can't show: `ω_b = ratio · ω_a` about the two axes |
| `GROUND` | `0 !KINEBRICK GROUND p3` | That part's body is the frame; several are merged into one. Read too: `part=p3` |
| `COLLIDE` | `0 !KINEBRICK COLLIDE p4` | That part stops where it would run into a part of another body (contact stops); on a slide, its travel each way is where it would first hit a part of the body it slides on, from its place in the file. Written by *Slides along…*. Read too: `part=p4` |
| `LIMIT` | `0 !KINEBRICK LIMIT a=p4 b=p9 min=-45 max=45 [kind=angle\|slide]` | Joint limit: degrees for a turn, LDU for a slide, relative to the pose in the file. `a` and `b` must be joined directly |
| `PLAY` | `0 !KINEBRICK PLAY a=p4 b=p9 ldu=0.4` | Play of the joint that closes a loop between `a` and `b`: how far open (LDU) it may stay before the loop binds, in place of its kind's own (`data/play.ron`) |
| `FLOOR` | `0 !KINEBRICK FLOOR` | The model stands on a flat floor under its lowest wheel instead of having a fixed frame (S05, *vehicles on a floor*): the frame is free and has weight, down +Y. `FLOOR off` reads as no line. With a part other than a wheel at the floor, the model stays on its stand |
| `REST` | `0 !KINEBRICK REST p7` | The loose group the part belongs to rests on what is under it instead of staying where it is built (S05, *resting groups*): it is free, has weight, down +Y, and lies on discs and faces. One line marks the whole group; on a part joined to the frame it does nothing (Problems says so) |
| `CONTACT` | `0 !KINEBRICK CONTACT a=p4,p5 b=p9` | Contact stops (S05): the named parts stop against each other instead of passing through; every id of `a` pairs with every id of `b` |
| `CAM` | `0 !KINEBRICK CAM a=p4 b=p9`, `… off`, `… track`, `… chain` | A cam measured when the model loads (S05): `a` is a part of the driver, `b` a part of the follower it pushes, never the other way round. Plain: `a` turns on an axle or pin. `track`: `a` stays put beside a track and `b` is on a vehicle that keeps to it; the cam is driven by the vehicle's travel. `chain`: `a` is a link of a chain that runs on its wheels (or a part on one) and `b` turns or slides beside it; the cam is driven by the chain going round, the link has a face each side, and `b` stays where it is left. A plain line whose pair is a track or chain pair is read as one. `off`: the pair is no cam (it passes through), and **Find cams** leaves it off. A `b` that slides on its guides slides freely |
| `POWER` | `0 !KINEBRICK POWER unit=pf_aa_box`, `0 !KINEBRICK POWER p17 unit=pf_aa_ir supply=1 output=0` | The power unit (`data/power.ron`) the model's motors run on, or one motor's unit, supply number and output |

### 3.4 Helpers (generated parts)

A helper is an intent wrapped round the parts generated from it (plan `build-helpers.md` §3.1):

```
0 !KINEBRICK FLEX BEGIN id=f3
0 !KINEBRICK FLEX family=technic_chain part=3711 colour=0 pitch=16 ...   (the intent)
0 !KINEBRICK GENERATED BEGIN hash=9c1e0b2a44f1d870                     (do not edit)
1 0 … 3711.dat
0 !KINEBRICK GENERATED END
0 !KINEBRICK FLEX END
```

- **The hash** is FNV-1a 64 (offset `0xcbf29ce484222325`, prime `0x100000001b3`) over each
  non-empty line between `GENERATED BEGIN` and `END`, written canonically (single spaces, numbers
  without trailing zeros: `kb_ldraw::format_line`) followed by `\n`, as 16 hex digits. A block whose
  lines still match is **intact** and regenerates when its anchors move; one edited elsewhere is
  left as plain parts. Pinned by `helper_tests::the_hash_is_fnv1a_over_the_canonical_lines`.
- **Anchors** are parts named by `ID` lines in the helper's file; ends and guide points sit in
  their frames (`on=pN at=X,Y,Z`).
- **Bent parts** are embedded MPD members (`0 FILE kb-<id>.dat`, `file=` on the intent),
  referenced from the block and rewritten with it. A model with one becomes an MPD.

| Kind | Example intent | Keys (module docs have the details) |
|---|---|---|
| `FLEX` | chains and treads: `family=technic_chain part=3711 colour=0 pitch=16 rear= front= axis=`, then `wheel=pN n=8 at= axis= side=in\|out` per wheel; `links=N`; then `link=K [part=P rear= front= axis=] [colour=C]` per link of another part or colour (K counts from the first link generated) | `kb_editor::chain` |
| `BAND` | rubber bands: `part=85545 colour=0 length= thickness= stretch= file=`, then `pulley=pN r= at= axis= side=` per pulley | `kb_editor::band` |
| `CURVE` | flexible axles, hoses, tubes, strings: `family= colour= handle= file=`, `end=a\|b [on=pN] at= axis= [hole=] [w=]`, `point [on=] at= [dir=] [in=] [out=]`, `circle at= axis= r= wind=cw\|ccw`. Version 1 of the helper (`kind=axle\|hose`, `end=<id>`, `via=`) is still read | `kb_editor::curve` |
| `SPRING` | shock absorbers: `part= colour= a= b= pin= min= max= rest=`, `piece= colour= at= follows=a\|b\|stretch [length=] [turn=]`, `end=pN at= axis= [roll=]` | `kb_editor::shock` |
| `GENERATED` | a bare generated block, with no wrapper | — |

### 3.5 Balls

| Command | Example | Meaning |
|---|---|---|
| `BALLSOURCE` | `0 !KINEBRICK BALLSOURCE at=-200,-160,0 rate=1 count=3 [batch=N] [spread=LDU]` | Where balls come in (model LDU): `rate` balls/s, `count` in all (unlimited without), `batch` at a time, scattered `spread` LDU. Read too: `x= y= z=` |
| `BALLSINK` | `0 !KINEBRICK BALLSINK at=200,-20,0 size=60,40,60` | A goal box centred on `at`, `size` W,H,D. Read too: `x= y= z=` |

Models that must not be edited get their ball setup from a sidecar (`ball-setups.ron`, S08), keyed by the
model's last three path components; the model's own lines come first.

### 3.6 Levels

A level (plan engine-split E5) is a model whose main file has, besides its balls (§3.5):

| Command | Example | Meaning |
|---|---|---|
| `LEVEL` | `0 !KINEBRICK LEVEL name="Over the wall" balls=3 time=30 hint="Build a ramp"` | `balls` (default 1) must reach a sink within `time` s (default 60) |
| `RULE` | `0 !KINEBRICK RULE parts=3001.dat:6,3647.dat budget=12 motors=0` | The parts the player may use, each with a count (`:6`) or any number; `budget` limits them all together; `motors` is the most motors among the player's parts |
| `LOCKED` | `0 !KINEBRICK LOCKED BEGIN` … `0 !KINEBRICK LOCKED END` | Scenery the player cannot move; the player's parts are every part outside these blocks |

A solution is the level with the player's parts added, so levels and solutions are plain models.

### 3.7 Reserved

Planned, not built; the names are reserved and a version 1 build keeps such lines verbatim:
`FREEZE` (never dynamic, S08 §7), `MOTOR` (motor model override), `DEVICE`, `WIRE`, `CONTROL`,
`KEYMAP`, `SCHEDULE` (controllers and live control, S07), `GBCSTD` (standard bins), `SIM`
(simulation settings), `GROUP` (named groups), `POSE` (named poses).

## 4. Import

| Source | Approach |
|---|---|
| **LDraw .ldr/.mpd** (any tool) | Native. LDCad `!LDCAD GROUP_*` becomes groups. LDCad `PATH_*`/`SPRING_*` and LSynth become flex hints (S09 §5) |
| **Studio .io** | A zip containing `.info` (JSON version), `model.ldr` (Studio colour codes), `model2.ldr` (flattened, LDraw colour codes, parts inlined), `CustomParts/` and a thumbnail. **Read `model2.ldr`** for its LDraw colours, but resolve part names against the library first. Only the inlined copies of parts missing from the library are used, and those are flagged as custom. Studio's own metas are preserved as foreign. Never written back: changes go to an LDraw copy |
| **LDD .lxf** | Out of scope for v1 |

## 5. Export

- **LDraw (clean):** an option to strip all `!KINEBRICK` lines, and to keep or strip generated flex
  geometry. When it is kept, the generated parts are left as plain parts, so other tools see the
  chain.
- **glTF 2.0:** meshes per part (deduplicated), with node hierarchy = bodies, optionally with an
  animation baked from a run.
- **Video/GIF:** the renderer captures frames from a replay at a fixed rate; the encoder is
  `ffmpeg` if found on PATH, otherwise a PNG sequence.
- **BOM/CSV:** a part list with counts, and a motor/electrics summary.

## 6. Part-origin migration

If the LDraw library changes a part's origin between releases (a known LDraw occurrence), saved
poses would shift. Studio (BrickLink's) stores a revision table of origin deltas, and the idea is
worth copying:

- `data/origin_migrations.ron` would hold entries `(part, from_update, delta_pose)`.
- Files with `!KINEBRICK` lines say which release they were made with (`VERSION … library=`).
  Plain LDraw files do not; for them the migration would assume the oldest release with a delta. On load against a newer library, the deltas would be applied, with an "upgraded N
  parts" notice. Not built.

## Tests

- Byte-identical round-trip on the regression corpus (including LDCad and Studio-exported files).
- Few lines: `kb_mesh::edit::tests::saving_writes_as_few_kinebrick_lines_as_the_model_needs`.
- Kept on rewrite: `kb_sim::overrides::tests::a_rewritten_set_keeps_what_a_newer_version_wrote`.
- Ball lines, both spellings: `kb_sim::balls::tests::ball_lines_read_at_and_the_first_spelling`.
- The helper hash: `kb_editor::helper_tests::the_hash_is_fnv1a_over_the_canonical_lines`.

## Open questions

- **Encrypted older `.io` files.** Studio files from 2016–2022 are ZIP-encrypted with a fixed
  password that is widely published in the community. Supporting them means embedding that
  password. Decision needed: support it (user's own files only, documented), or require users to
  re-save the file in a current Studio version (2.24+ writes plain zips).

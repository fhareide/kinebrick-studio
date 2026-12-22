# LDCad research: connectivity, gears, flexible parts, scripting, UX

**Sources.** These notes draw on LDCad's shipped text and data files: `LDCad.cfg`, `docs/changeLog.txt` (2585 lines, versions 1.0 to 1.7 Beta 1, 2011-2023), the user data folder (`config/main.cfg`, `templates/`, `donors/`, `partBin/`, `scripts/`, `examples/*.lua|mpd`), and the shadow library `offLibShadow.csl`. The shadow library was extracted to `scratchpad/agent_ldcad/x`. It contains 2972 `parts/*.dat` and 83 `p/*.dat` files and is a copy of github.com/RolandMelkert/LDCadShadowLibrary, licensed CC BY-SA 4.0. Quotes are kept short. Any field meaning that comes from inference rather than documentation is marked *(inferred)*.

---

## 0. The core architectural idea: a "shadow library"

LDraw has no connectivity data. LDCad adds it without touching the official library. For every official file `X.dat` there can be a file with the same name in a separate *shadow* tree. That file holds only `0 !LDCAD ...` meta lines. While loading, LDCad "appends" the shadow file to the official one before parsing (changelog 1.4: shadow files "are now appended to their master library files before those are fully parsed").

Consequences worth copying:

- **Snap info lives mostly on primitives.** Examples are `p/stud.dat`, `p/connhole.dat` (Technic pin hole), `p/axle.dat` and `p/axlehole.dat`. Every part that references those primitives inherits the connectors automatically, through the normal LDraw type-1 transform chain. This is why many gears (for example 3648 or 32270) have no shadow file, or only a tiny one. Their axle hole comes from the `axlehole.dat` primitive they already include.
- **Per-part overrides.**
  - `SNAP_CLEAR` drops inherited info, either all of it or only entries with a given `id`. Pins use this to replace the stacked inherited info with one clean description.
  - `SNAP_INCL` re-uses another file's snap info at a given transform and grid, without including its geometry.
- **Scaling-aware primitives.** `axle.dat` is declared `scale=YOnly`, so a 4L axle that references `axle.dat` scaled 4x in Y gets a 4L male axle connector for free. Non-Y scaling is rejected.
- Coverage is incremental and community driven. The `CONTRIBUTING.md` file allows only header, SNAP, MIRROR and HINTS metas in shadow files. In version 1.7 a validator/clean-up tool was added for contributors.
- Internally, snapping uses **integer 1/100 LDU** to avoid rounding drift (1.5 Alpha 1). Snap metas are written with 8 decimals (`snapMetaDecCnt=8`).

Meta usage counts across the shadow library:

| Meta | Count | Meta | Count |
|---|---|---|---|
| SNAP_CYL | 5865 | SNAP_INCL | 497 |
| MIRROR_INFO | 410 | SNAP_CLEAR | 304 |
| SNAP_GEN | 295 | SNAP_FGR | 285 |
| SNAP_CLP | 153 | HINTS | 13 |

SNAP_SPH and SNAP_RND are deprecated (see 1.6).

---

## 1. Snap / connection metadata

Syntax: `0 !LDCAD <KIND> [key=value] [key=value] ...`. Keys are case-insensitive (`ID=` and `id=` both occur).

### 1.1 Common placement fields (all shape kinds)

| Field | Meaning |
|---|---|
| `pos=x y z` | Connector origin in part space (LDU). |
| `ori=a b c d e f g h i` | 3x3 rotation. The connector's **axis is its local Y** (LDraw "down"). Cylinders, clips and fingers all run along local Y. |
| `id=name` | Name used by `SNAP_CLEAR [id=..]` in referencing parts to drop just this inherited entry (e.g. `axleHole`, `axleHole2`, `connhole`, `studC`). |
| `group=name` | Only connectors with the same group pair up. Examples: `techBallJnt`, `lckHng`, `door`, `elec`, `techTrnTbl60`, `drivingRing1`, `craneArmW20`. This acts as a "connector family" filter on top of the shape match. |
| `grid=...` | Replicates the connector on a regular array (see 1.3). |
| `mirror=none` | Do not mirror this entry when the part is mirrored. Used on left/right minifig arms. |
| `scale=YOnly / none / corX / corY / corZ` | How the entry may be scaled by a parent reference. Default is no scaling. `YOnly` means scaling along the axis is allowed (axles). `corX/Y/Z` force corrective flips for left/right inheritance (1.6d). |

### 1.2 `SNAP_CYL`: the workhorse (studs, anti-studs, pins, holes, axles, bars)

| Field | Values (count) | Meaning |
|---|---|---|
| `gender` | `M` (1588), `F` (4580) | Male = shaft/stud/pin. Female = hole/tube. |
| `caps` | `none` (975), `one` (4444), `two` (383), `A` (23), `B` (46) | Whether the cylinder is closed at its ends. This decides insertion direction and depth: a capped (blind) hole can only be entered from the open side and stops at the cap. `A`/`B` name *which* end is capped *(inferred: A = start, B = end of the section stack)*. |
| `secs` | sequence of `<shape> <radius> <length>` triples | The **radius/length profile** along the axis. Shapes: `R` round, `A` axle (+ cross), `S` square, `L_` / `_L` = round with a chamfer/flare at the start or end *(inferred: used for pin friction ridges and slotted ends)*. |
| `center` | `true` (692) / `false` | `true` centers the section stack on `pos`. Otherwise the stack runs from `pos` along +Y. |
| `slide` | `true` (1429) | The partner may slide along the axis instead of locking only at the ends. Examples: a gear on an axle, a bush, a pin in a beam. Sliding positions are quantised by the active grid "slide" step (1.3: "slide parameter ... when e.g a gear slides along an axle"). Non-sliding parts snap to the closest usable end (1.4b). |

Matching rules mentioned in the changelog:

- An axle (`A`) is accepted by an `A` hole or by a larger `R` hole.
- An axle no longer snaps into smaller pen holes (1.6c).
- A small pen fits a larger axle hole (1.5 Beta 2).
- Clips need enough uncapped section length (1.5 Beta 1a, 1.7 Beta 1).

So compatibility is computed **geometrically from the profile**, not from a type enum. Profile sections are compared per position: radius, shape and length must fit, and caps block passage.

Most common profiles:

| Profile | Count | Meaning |
|---|---|---|
| `R 6 4` | 1422 | Stud |
| `S 6 4` | 688 | Square-ish stud receptor |
| `R 8 2  R 6 16  R 8 2` | 122 | Technic pin hole: 8-radius counterbores at each face, 6-radius bore, 20 LDU total |
| `A 6 20` | 106 | 1L axle hole |

### 1.3 `grid` format

There are two forms:

- **2-axis:** `[grid=<Xcnt> <Zcnt> <Xstep> <Zstep>]`. Any count may be prefixed with `C`, meaning centered around `pos`. Examples:
  - `C 2 1 20 0`: 2 copies along X, centered, 20 LDU apart.
  - `C 2 C 2 20 20`: a 2x2 centered stud array.
  - `C 2 1 220 0`: rack holes 220 LDU apart.
- **3-axis** (Y control added in 1.5 Beta 1): `[grid=<X> <Y> <Z> <Xstep> <Ystep> <Zstep>]`, for example `1 C 2 1 0 46 0`.

This makes one meta line describe e.g. all 8 studs of a 2x4 brick, or all holes of a beam. That keeps shadow files tiny.

### 1.4 `SNAP_CLP`: clips (bar holders)

Fields: `radius`, `length`, `center`, plus the common ones. Example: `[radius=4] [length=8] [center=true]` for a flag clip. A clip is female for any **round male cylinder** of matching radius. It snaps onto bars and pins anywhere along an uncapped section that is at least as long as the clip, and it rotates freely about the bar axis.

### 1.5 `SNAP_FGR`: hinge fingers

Fields:

- `seq=w1 w2 ...`: alternating finger and gap widths along the hinge axis.
- `genderOfs=M|F`: whether the first entry is a finger or a gap.
- `radius`: radius of the hinge barrel.
- `group`, `pos`, `ori`.

Example: `[genderOfs=F] [seq=4 4 4 4 4] [radius=9.5]` for a 2-finger hinge arm. Its partner is the same sequence with `genderOfs=M`. The changelog (1.4 Beta 1) mentions dynamic pair-ups, e.g. "a three pen on a single wide slot of equal width". Matching is therefore interval logic over the finger sequence.

### 1.6 `SNAP_GEN`: generic bounding-shape connectors (ball joints and odd shapes)

Fields:

- `gender`.
- `bounding=sph r | cyl r len | box x y z | cube s`.
- `match=size|group`: partners must have an identical bounding size, or only the same group.
- `placement=free`: rotation about the connection is unconstrained, i.e. a ball joint.
- `group`.

SNAP_SPH ("sphere") was removed in 1.5 Beta 1 and is auto-upgraded to `SNAP_GEN ... bounding=sph`.

Example (Technic ball joint, 32474): `SNAP_GEN [group=techBallJnt] [gender=M] [bounding=sph 12.7] [match=size] [placement=free]`. The socket is the same with `gender=F`. Drawers use `bounding=box 36 20 38`.

### 1.7 `SNAP_INCL`, `SNAP_CLEAR`, `MIRROR_INFO`, `HINTS`

- `SNAP_INCL [ref=connhole.dat] [pos=..] [ori=..] [grid=..]` imports another file's snap info only. 2780 (pin with friction) is just `SNAP_INCL [ref=3673.dat]`.
- `SNAP_CLEAR` takes an optional `[id=..]`.
- `MIRROR_INFO` handles mirroring:
  - `baseFlip=Z|Y`: the axis to flip so the matrix stays a proper rotation.
  - `counterPart=self|<file>|auto`: the left/right twin part.
  - `oriCor=<3x3>`: an orientation correction.
  - `posCor`, `inheritable=true`.

  LDraw files must not contain mirrored (negative-determinant) matrices. LDCad therefore mirrors by **substituting the counterpart part and correcting the rotation**.
- `HINTS [binOri=..]` sets the default part-bin preview orientation. `HINTS [fakeSeam=no]` is also used.

### 1.8 Illustrative examples (paraphrased)

| Part | Shadow content (paraphrased) | Notes |
|---|---|---|
| `p/connhole.dat` (Technic pin hole) | one CYL F, caps none, profile `R8x2, R6x16, R8x2`, centered, slide | Inherited by every beam. Beam 32524 adds only extras. |
| `p/axle.dat` | CYL M, caps none, `A 6 1`, slide, pos `0 1 0`, `scale=YOnly` | 1-LDU unit axle, stretched by the parent's Y scale. |
| `p/axlehole.dat` | CYL F, caps none, `A 6 1`, slide, `scale=YOnly`, `id=axleHole` | `id` lets complex parts clear it. |
| 3673 Technic pin | CLEAR. Then CYL M with profile `L_ 6.25x2, R6x16, R8x4 (collar), R6x16, _L 6.25x2`, centered, slide. Plus a CYL F `R 4 40` (the pin's own bore). | Full pin shape, including the collar that stops insertion. |
| 32474 ball joint | `SNAP_GEN` M, sphere 12.7, `match=size`, `placement=free`, `group=techBallJnt` | A 3-DOF joint. |
| 3648b gear 24 | CLEAR. Then CYL F `A 6 20` (centre axle hole). Then CYL F `R 6 16` on a `C2 x C2` 20-LDU grid (four pin holes). | **Nothing about teeth.** |
| 32198 bevel gear 20 | CYL F profile `R 6 3, A 6 7` (round lead-in, then axle) | |
| 6539 driving ring | CYL F `A 10 11, _L 9 8, A 10 2, _L 9 8, A 10 11`, `group=drivingRing1` | Clutch notches modelled as profile sections. |
| 62821 differential | two capped CYL F (pin-hole + bigger bore), one M `R 4 10` stub | No differential semantics. |
| 18938/18939 turntable 60T | CYL M/F `R 37 16`, `group=techTrnTbl60`, caps one | The rotation joint is just a big slide-able cylinder. |
| 10090 PF L-motor case front | CLEAR. Then capped pin holes with grids (`caps=one`). | The output is in 10095 (hub): CYL F `A 6 20` caps one. |
| 2839a 9V motor shaft | CYL M `A 6 20`, caps one | The motor is a plain axle connector, with no "driver" flag. |

None of 58120, 99499, 22169 or 94925 has its own shadow file in this copy. They rely on inheritance from primitives or have no coverage.

---

## 2. Gear data, gear animation, meshing

**There is no gear data in LDCad's data files.** The shadow library has no tooth count, pitch radius, module or gear type. Gears 3648, 4019, 32198, 6589, 15457 (worm), the racks (3743, 32132) and the turntables carry only axle/pin connectors. The only gear-related grouping is `group=techTrnTbl60` and the driving-ring group, both used to stop wrong pair-ups. There is **no automatic meshing, no gear-train detection and no collision detection** anywhere in the changelog. Snapping is purely a placement aid: it does **not** create a persistent connection graph.

Gear motion is **hand-scripted in Lua**:

- `aniTools.gearDepAction(elm, ofs, len, depElm, toothCnt, depToothCnt, corToothOfs)` makes one angle element follow another. It uses `ratio = -toothCnt/depToothCnt` (the sign flips for external meshing). With `corToothOfs` it adds a half-tooth phase offset `180/toothCnt` so the teeth interleave visually. A 1.6c fix notes the ratio used to be swapped.
- `ratioDepAction` handles belts and pulleys (no sign flip). `funcDepAction` handles arbitrary functions.
- Example `8860.lua`: the drive is the main crank angle. It computes the fan as `angle*30/10` (a belt on two pulley radii) and the gearbox input as `-angle*24/8`. The pistons are solved analytically each frame as a slider-crank: law-of-cosines triangle, then the piston orientation is built from cross products.
- Gear shifts (stateful mechanics) use `stateInfo` + `stateChangeAction` + `stateInfoDepAction`. These record states at given times and integrate per state segment. A `prep()` pre-pass replays all state-change times so that **scrubbing backwards** stays correct.
- The author must know every ratio, sign and pivot (`altCen`) by hand.

**Lesson:** this is exactly the gap our editor should fill. Connectivity, plus gear metadata, plus a mechanism graph solver would replace hundreds of lines of per-model Lua.

---

## 3. Flexible parts: paths, springs, chains, hoses, bands

All flexible parts are **parametric "content" submodels**. They store control data as metas, followed by a regenerated plain-LDraw fallback, so other viewers still see the geometry.

### 3.1 PATH content (hoses, cables, chains, tracks, rubber bands, strings, flex axles)

**`0 !LDCAD CONTENT [type=path]`** header. Fields:

- `looped=true|false`: true for closed loops such as chains and bands.
- `displayKind=mm|L|links|segs`: the unit used to report length.
- `curveStep`: global path grid stepping.
- `displayLenCor`: cap length correction.
- `addFallBack=default`.

There is also an optional length constraint.

**`PATH_POINT`** fields:

- `type=bezier|circle`.
- `posOri=` (12 numbers: position + 3x3).
- `prevCPDist` / `nextCPDist`: bezier handle lengths.
- `cirR`, `cirDir=xyCW|...`: a circle point is a pulley or sprocket that the path wraps around, with radius and winding direction.
- `prevYRoll` / `nextYRoll`: twist.

Known limitation: two circle points at 180 degrees to each other render badly. Use beziers instead.

**`PATH_SKIN`** (what gets laid along the curve) fields:

- `donPart`: the "donor" segment part. Examples: `3711.dat` (Technic chain link), `ldcPnuHoseSeg.dat`, `ldcRubberBandRndSeg.dat`.
- `donCol`, `donOri`.
- `donYSize` (e.g. `400%`), `donCen=absCen|partCen`, `donCenYOfs`, `donYAlign`.
- `donPlace`, either:
  - `refsStat`: **rigid copies placed at a fixed pitch**, used for chain links and treads. `segSize=16` is the link pitch in LDU.
  - `deform`: **mesh bending of a donor segment**, used for hoses, wires and bands.
- `donFinScale=none|fitDon2Seg|segMerge`.
- `donInline`.
- `segSize` (absolute LDU or %), `segSizeTol`, `segsCnt`, `segsGrp`.
- `segsMaxMerge` / `segsMrgAng` / `segsMrgRollAng`: merge almost-straight segments to reduce the triangle count.
- `segsEdgeDelKind=keepFirstLeft`: remove duplicate edges between segments.

**`PATH_CAP`** fields: `group=start|end`, `part`, `color`, `posOri`, `extraLen=8mm` (counted in the hose length), `inlineRef`.

**Auto-grouping:** start and end caps, points and anchors are auto-grouped, so dragging a hose end moves the fitting and the first control point together (1.2).

**Snapping to flexed parts** (1.7a1) works when the donor has snap info and is placed statically. Example: a part can snap onto a chain-link pin.

**Shipped templates** (`templates/path/`): Technic chain (open and closed), tread 17/38 (plain and reinforced), bionicle chain, minifig chain, flex hose (several end types), pneumatic hose (plus an LQ variant), rigid 3 mm hose, rope, string with studs, rubber band (round and square), flex axles, flex-system cable, nylon plate hinge, and many electric cables (PF, PF2, NXT, EV3, 9V).

A closed chain template is just 2 circle points, 160 LDU apart with `cirR=51.2` (sprocket radius), skinned with link 3711 at pitch 16.

### 3.2 SPRING content (shock absorbers, pneumatic pumps)

- **`CONTENT [type=spring]`**: coil resolution (`cRes`, plus `cResLD` for low detail), coil diameter `cDia`, `cRoll`, wire resolution `wRes`/`wResLD`, wire diameter `wDia`, wire colour `wCol`, `sepMesh`.
- **`SPRING_POINT [group=start|end]`**: the two ends.
- **`SPRING_SECTION [windingCnt] [proportion]`**: e.g. 1 winding at proportion 0 (closed end), 5 windings at proportion 1 (the stretching body), then another closed end. Only proportional sections stretch.
- **`SPRING_CAP`**: the rigid parts attached to the start or end group. The rod moves with the end; the cylinder stays with the start.
- **`SPRING_ANCHOR`**: the reference frame.

Templates exist per real shock (6.5L or 9.5L, soft/hard/extra hard) and for pumps. Changing the distance between the ends regenerates the coil. **This is a geometric model, not a physical one: there is no stiffness.**

### 3.3 Regeneration and fallback

- `0 !LDCAD GENERATED [generator=..] [master=..]` marks the generated block. It carries the comment "Do not edit, any changes will be lost", plus "The path is approx N mm and exists out of K segments".
- Deformed output is tagged `UNOFFICIAL PART` and made BFC-compliant. Quads that are no longer flat after deformation are split.
- Regeneration happens in the background (`contentHandlerRegenMode=majorBG`). During animation it only runs when inputs changed (1.6c perf note).
- LSynth metas are recognised and highlighted but not generated (1.5). The `!LDRAW_ORG Flexible_Section` qualifier is supported.

---

## 4. Lua scripting / animation API design

The embedded language is Lua 5.4.6 (1.7b1). Scripts are attached per model with `0 !LDCAD SCRIPT [source=8071.lua]`. Global macro scripts live in `scripts/<set>/global`, modules in `modules` (loaded with `require`), and skeletons in `templates`.

### 4.1 Host objects (`ldc.*`)

| Object | Purpose |
|---|---|
| `ldc.subfile(name?)` | A model/part file. Methods include `getRef(name, nth)`, `getRefCount`, `addNewRef(name, col)`, `getGroup(name)`, `getBoundingBoxMin/Max`, `isLinked`, and step access. |
| ref (type-1 line) | `getName`, `getPos/setPos`, `getOri/setOri`, `getPosOri/setPosOri`, `setColor`, `setVisible`, `delete`, `getSubfile`. Only type-1 lines are scriptable; access to path/spring internals was still pending as of 1.5. |
| `ldc.group` | Named LDCad group (from `GROUP_DEF`/`GROUP_NXT` metas). Can be moved as a unit. |
| `ldc.matrix` / `ldc.vector` | Math: `setRotate(angle, axis)`, `mulAB`/`mulBA`, `mulRotateAB`, `setOriRows`, `getInverted`, `transform`, `getCross`, `getDot`, `getSignedAngle`, `getDistance(linePoint, lineDir)`. |
| `ldc.session` / `ldc.selection` / `ldc.view` / `ldc.camera` | Editor state, selection, editing plane, grid orientation and stepping, cameras. |
| `ldc.animation(name, interactive?)` | Timeline: `setLength`, `getFrameTime`, `getFPS`, `setEvent('start'|'frame', fn, table?)`, `addCamera`, `addLight`, `setOutputCamera`, `newControl()`. |
| `ldc.macro(name)` | Menu command: `setHint`, `setEvent('run', fn)`. |
| `ldc.control` / `ldc.event` / `ldc.input` | **Interactive animations** (1.7a2). A control is a clickable hotspot made of top-level parts, with `down`/`move`/`up` events. `ldc.input.startPlaneRedirect(pos, normal)` turns mouse drags into 3D points on a plane (used to turn a crank by dragging). `monitorKey('left')` and `getKeyState` handle the keyboard. |
| `snapInfo`, `renderData`, `renderGroup` | Read access to the snap metadata and to the render mesh (1.7a2). |
| `ldc.dialog.runMessage/runInput/runChoice` | Simple user interface. |

### 4.2 `aniTools` (a pure-Lua framework on top of the host API)

- **aniElm**: one animated scalar, vector or matrix with a rest value. Every element is reset to rest each frame.
- **action**: a time window (`ofs`, `len`) that writes elements. Kinds:
  - setting and morphing: `setAction`, `moveToAction`, `angleMoveToAction` (shortest-arc), `diffAction`;
  - motion: `speedAction`, `accelAction`, `freqAction` (sine);
  - dependencies: `followAction`, `ratioDepAction`, `gearDepAction`, `funcDepAction`;
  - state changes: `stateChangeAction`.
- **Dependency ordering**: dependency actions get a unique `dynLevel` and are sorted per frame by (dynamic offset, level, creation order). This evaluates a DAG of "driven" values in the right order, and is effectively a hand-built topological sort.
- **joint**: a hierarchical transform node bound to a ref or group, with an optional alternate pivot (`altCen`) and base orientation. Kinds: `angleJoint` (revolute), `moveJoint` (prismatic), `mulAxisJoint` (a chain of axes), `posOriJoint` (an arbitrary matrix computed by user code). Joints form a tree (`addJoint` on a joint makes a child). `apply()` composes local x parent transforms. Children ride on parents, like a forward-kinematics tree.
- **actor**: owns elements and joints. **sequence**: a list of actions, which can be nested and referenced (sub-animations). **story**: the root. It flattens sequences, sorts the actions, and `apply(frameTime)` evaluates them.
- Camera and light actors animate view parameters.
- Evaluation is a **pure function of time**: reset everything, then replay. That is what makes scrubbing and reverse playback work. Stateful mechanics (gear shifts) are handled by caching states at event times during `prep()`.

### 4.3 Other scripted helpers

The examples include 8071 (steering), 8848, 8860 (engine + gearbox), 8891 (interactive tow truck) and 5510/5580. The `samples.lua` script contains build/explode animations, a BOM generator and a wall generator.

---

## 5. Editing UX ideas from the changelog (about 35)

**Snapping and placement**

1. **Global part-snapping toggle** (Shift+P), usable at almost any time, with the fallback to grid snapping when parts lack info (1.3).
2. **Tab cycles the selection's pivot/centre through the part's snap points** (1.7a2). This is the quickest way to pick "rotate about this pin".
3. **Slide stepping as its own grid parameter**, so gears and bushes slide along axles in fixed increments (1.3).
4. **Non-sliding parts snap to the nearest valid end.** Offset snapping (a bush on an axle) respects the grid (1.4b).
5. **Snap visualisation** (F11, `showSnapInfo`) and a richer connector rendering in the part editor (1.5).
6. **Integer 1/100 LDU internals** for all snap math, so there is no drift (1.5a1).
7. **Snap onto statically placed flexible-part donors** (chain pins) (1.7a1).

**Grids and rotation**

8. Named **move-stepping presets** (`main.cfg`: Fine/Small/Normal/Large, plus symmetric "sym" sets for Technic) and **rotation presets**: 1, 5, 15, 22.5, 30, and "Technic 3-4-5" = `asin 0.8`. Rotation steps accept expressions such as `asin X`, `acos X` and `X/Y` (1.7a2), which is ideal for Pythagorean Technic triangles.
9. Rotation steps no longer need to sum to 360, and stepping can be disabled for eyeballing (1.7a2).
10. **Relative grid**: align the grid to a selected part or to 3 points (cross product), then move and rotate in that frame (1.3, 1.4).
11. **Automatic editing-plane switching** based on the view angle (1.2).
12. Arrow, PageUp/PageDown and Home keys rotate the part being inserted, optionally mapped to the screen (1.3/1.4).
13. **Selection info overlay**: distances and angles between selected parts, including "triangle angles" (law of cosines) for closing triangle linkages (1.3/1.4 Beta 1).
14. A manual rotation/move/centre dialog opened by a middle-click on the gizmo, with copy/paste of position and orientation between parts (1.6).

**Model structure**

15. **Nested editing**: edit parts inside submodels in place, with cross-level groups, plus exclusions (treat a minifig submodel as one part; "exclude dynamic parts") (1.2, 1.4).
16. "Move to new submodel", "inline submodel" and "move to current level" all preserve absolute pose (1.4 Beta 1).
17. **Recursive groups saved in the file** (`GROUP_DEF [GID=..] [LID=..] [name=..] [center=..]` and `GROUP_NXT`). Groups have pivot centres and global IDs that survive copying, plus "add selection to group" (1.2-1.4).
18. **Layered grouping**: several overlapping group configurations in one file (1.6a4).
19. **Mirroring** of a selection or subfile along a relative axis, using counterpart parts and orientation corrections from the shadow library. It recognises "(left)/(right)" names (1.6, 1.7b1).
20. Redirection solver: replace moved-to, alias and colour-variant parts with their true targets (1.6a4).
21. A file clean-up dialog (embed, remove unused, OMR prep) (1.6a4).

**Part bin and templates**

22. Rule-based **part bin groups** (`.pbg`: include/exclude/keep/static rules on description, category, keywords and library version). A "not" search with `!`. Dimension-agnostic search: typing "1x4" matches "1 x  4" (1.5).
23. **Count-down bins**: inventory-aware bins subtract used parts (1.7a2). A "recursive parts in the current model" bin.
24. **Templates as editable multi-part "shortcuts"**: wheel+tyre, hinge pairs, turntables, differential + bevel gear (`tech_62821+6589`), and pneumatic cylinders that stay adjustable (1.2).
25. Path and spring templates provide starting configurations for every hose, chain and cable type.
26. A per-part default bin orientation (`HINTS binOri`), and rotating previews inside the bin.
27. A `!HELP` viewer for part usage notes (1.7a2).

**Visibility and workflow**

28. **Ghosting/hiding** of parts (H, Ctrl+H, Ctrl+Shift+H) to reach buried parts. A region select box (Ctrl+RMB) whose depth is set with the wheel.
29. Source window ⇄ 3D view: drag lines between them, with step-following highlights (1.4).
30. `BUFEXCHG` and ROTSTEP property editors for building instructions.
31. Read-only view mode. Zoom to the cursor (the default) or to the selection.

**Performance**

32. A cached part inventory (`parts.inv`, 7 MB, timestamp-validated) so the library does not need rescanning at start-up.
33. Background regeneration of dynamic content. Regeneration only on change during animation. Merging of nearly-collinear path segments. Separate low-detail resolutions for springs (`cResLD`, `wResLD`).
34. Frustum culling (1.0). VBO/FBO rendering (with a fallback to full redraws). Configurable worker threads (`defThreadCount`). Faster rendering during drags "for editing larger models" (1.3).
35. Limited decimal output per category (3 digits for models, 6 for parts and generated content, 8 for snap metas) to keep files diff-friendly and stable (1.5).

---

## 6. Technic-specific helpers

- **`technic.lua` → "Piston placement helper"**: finds all piston rods (2852), heads (2851) and blocks (2850/2850a/2850b/32061) in the model. It pairs each rod with its nearest block, then solves the slider-crank geometry (rod length 40, law of cosines along the block's Y axis). It orients each rod and places each head, adding or removing heads as needed. This is a one-shot macro, not a live constraint.
- **`technic.lua` → "Universal joint(s) placement helper"**: the user selects, in order, end, centre, end and a direction helper (or a 6-part double-joint chain). The script computes the cross-piece and second-yoke orientations with signed angles about the hinge axes. It contains a hard-coded table of the centre offsets of the end pieces 62520, 3712 and 575.
- **`scripts/custom/global/linkages.lua`**: despite the name, it holds **no linkage solver**. It is a 53-line draft that sorts the model's subfiles by bounding-box volume, a precursor of `knolling.lua`, which lays parts out flat. Custom modules by David Manley include:
  - `compound_rotation.lua`: rotates nested sets of parts about rotation points that themselves move, i.e. hand-rolled forward kinematics for 4-bar linkages.
  - `align parts.lua`: rotates one or two parts so chosen connection points line up.
  - `edit_plane.lua`: works out the editing plane from the camera.

  Their existence shows that **users badly want linkage/loop solving** that LDCad lacks.
- Example animations solve linkages analytically per model: steering in 8071, a crane piston in 8891, engine pistons in 8860.
- Templates provide adjustable pneumatic cylinders, shocks and pumps (spring content), turntable pairs and differential + bevel gear combinations.

---

## 7. Takeaways for our editor

### Adopt (good ideas)

1. **A separate metadata overlay keyed by part filename, merged at load time.** Keep it out of the official LDraw files, version it, and make it community-editable. Put most connectors on **primitives** (stud, connhole, axlehole, axle) and inherit them through the type-1 transform tree. This gives broad coverage immediately. Support `clear(id)` and `include(ref, xform, grid)` overrides. Consider importing LDCad's CC BY-SA shadow library as a seed dataset, respecting attribution and share-alike. Alternatively, write a converter that reads it at run time.
2. **Profile-based cylinder connectors** (a stack of shape/radius/length sections, plus gender, caps and slide) instead of a fixed type enum. This lets pins, holes, axles, bushes, clips and collars be checked for compatibility and insertion depth with one algorithm.
3. **Grid-replicated connectors**, **group tags** to stop false pair-ups, and a **generic bounding connector** for ball joints and odd shapes with `placement=free`.
4. **Integer fixed-point connector maths** (1/100 LDU) and tolerance-based matching.
5. **Parametric flexible parts** stored as control data plus regenerated fallback LDraw. Use two skin modes: rigid links at a pitch (chains, treads) and deformed segments (hoses, bands). Circle path points act as wrap-around pulleys and sprockets. Springs have proportional sections and caps attached to the end groups.
6. **Time-pure animation evaluation** (reset, then replay from t), with a dependency-ordered DAG of driven values and a joint tree with pivots. Support interactive hotspots with drag-on-plane input. Keep a scripting layer, possibly Lua through `mlua`, or Rhai/WASM, for custom mechanisms and macros.
7. UX: Tab cycles pivots through connectors, slide stepping, the relative grid, Pythagorean rotation steps (`asin 0.8`), nested editing, groups with pivots, the triangle-angle helper, count-down bins, editable multi-part templates, ghosting, and a cached library index.

### Do differently / better

1. **Persist a connection graph.** LDCad snaps only at placement time and forgets. We should store (or recompute and cache) explicit joints: rigid, revolute (pin in hole, axle in round hole), prismatic/slide (axle through bush), cylindrical, spherical (ball), hinge (fingers), and gear mesh. Build rigid bodies as connected components joined by rigid joints. The graph drives kinematics, selection ("select attached assembly"), validation (loose parts, impossible fits) and BOM grouping.
2. **Add mechanical semantics to the metadata.** Gears need tooth count, pitch radius, module, type (spur / bevel / crown / worm with starts / rack with pitch / clutch gear / turntable internal-external), axis and face positions. Also add flags such as "clutch: slips", "free-spinning hole" (round versus axle-keyed) and differential (a 3-port planetary relation). Motors need an output connector, a driving flag, rpm and torque. LDCad has none of this and requires hand-written ratios in Lua.
3. **Automatic gear meshing detection.** Two gear features mesh when their axes are parallel (spur), intersecting (bevel/crown) or skew-perpendicular (worm), the centre distance equals the sum of pitch radii within tolerance, and the axial overlap is greater than 0. Derive the ratio, sign and tooth-phase offset automatically. LDCad's `180/toothCnt` half-tooth trick is worth keeping for the visual phase.
4. **Rotation propagation as a constraint solve over the graph.** Rotation flows through axles (keyed connections), gear meshes (ratio), chains and belts (from the path's circle points: sprocket and pulley radii, or tooth counts), and differentials (a linear relation). Detect conflicts and locked loops, and report "jammed" trains instead of animating nonsense.
5. **Real kinematics for linkages.** Use loop-closure solving (a Newton or Gauss-Seidel position solver, or a small multibody solver such as Rapier) instead of per-model analytic scripts like the piston and U-joint macros or `compound_rotation.lua`. Pistons, U-joints, 4-bars, steering and linear actuators then become automatic. Keep the analytic macros only as "snap to valid pose" helpers.
6. **Physics for GBC (ball contraptions).** A deterministic fixed-step rigid-body simulation with motor drivers, joint limits and ball (sphere) dynamics against simplified collision proxies. Generate the proxies per part, from connector metadata plus convex decomposition of the LDraw mesh, and cache them on disk. LDCad has nothing comparable.
7. **Flexible parts that participate in the mechanism.** Chains and belts should transmit motion (wrap length to tooth count), and springs should carry stiffness and rest length. Validate chain length against an integer link count (LDCad only displays "links").
8. **A metadata authoring tool from day one**: connector gizmos, auto-suggestions (detect stud/connhole primitives and gear tooth counts from geometry or descriptions), and a validator. LDCad needed years to reach coverage with "only one developer".
9. **Data model.** Use typed records (serde) for connectors, with stable IDs, plus a strict, versioned schema. Avoid free-form bracketed key/value strings with inconsistent case (`ID=` versus `id=`), and avoid deprecations like SNAP_SPH to SNAP_GEN. Keep LDraw import and export round-trippable, writing our extra data as namespaced `0 !<OURTOOL>` metas or a sidecar file.
10. **Performance.** Use instanced rendering per part and colour, a BVH for picking and snapping queries (spatial hash of connector frames), incremental regeneration of dynamic parts, an LOD (low-detail primitives, or skipping conditional lines), and a cached library index validated by timestamps. Scale to GBC modules with 10k+ parts.

*Caveat:* field semantics are taken from data patterns plus the changelog. The online meta reference (melkert.net/LDCad/tech/meta) was not consulted, so the items marked *(inferred)* should be checked there before relying on them.

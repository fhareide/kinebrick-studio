# Plan: editing joints and gear meshes (connection editor)

Status: **J0 and J1 built (2026-10-25)**; decisions A–D approved as recommended. Specs: S04 §7
(overrides, with an *As built* note), S13 (`!KINEBRICK` lines), S12 (editor).

**J0/J1 as built:**
- **Overrides in the core:** forced joints (axis optional: the inferred one), mesh on/off, ratio
  couplings, ground.
- **Tests:** eight mechanism tests:
  - rigid joins the frame;
  - an axle-in-axle-hole pair forced to turn turns;
  - *not connected*;
  - a forced turn beats rigidity through intermediates;
  - mesh off and on;
  - a 2:1 ratio coupling;
  - the axis taken from the inferred joint;
  - a named frame.
- **Lines:** read and written with `ID` lines (`kb_mesh::edit` test:
  `ids_and_connection_overrides_are_written_and_replaced`).
- **Messages** quote the failing line.
- **The editor's entry point:** `ModelView::set_connections` (in memory, with Undo; Save writes).
- **Checked on Zig Zag Stairs** (a scratch copy, the original untouched): five override lines
  read, applied (`KB_JOINT_REPORT`), written back by `--write-connections` and read again the
  same. An axis may come back as a different connector on the same line (the pin's instead of the
  hole's).

**J2 as built (2026-10-25):** the **Connections** section in the part inspector (`joint_ui.rs`).
- **Joint rows:** one per partner of the selected part, edited and moving ones first; rows past
  the first 10 fold away (a frame part has many rigid neighbours).
  - A kind drop-down: *Rigid*, *Turns*, *Slides*, *Turns and slides*, *Not connected*.
  - *edited* and **Reset** (back to what was found). Choosing the inferred kind again also drops
    the override.
- **Axis:** for a moving kind without an inferred axis (or with one chosen), an **Axis**
  drop-down lists the two parts' cylinder connector lines (shared lines first, marked *both
  parts*) and their gear axes.
- **Meshes:** gear meshes as on/off checkboxes (a forced mesh goes away when unticked; a found one
  is turned off by an override); ratio couplings with **Remove**.
- **Hover:** hovering a row or an axis choice draws the axis across the view and rings the other
  part.
- **Applying:** every change builds the model's new override set and applies it through
  `ModelView::set_connections`. **Undo** is in the section; *Save* / *Save copy* are the
  placement panel's (they write whatever was changed in memory).
- **Panel:** the left panel now scrolls, and scrolls to the inspector when a part is selected.
  `--select <instance|ID>` selects a part at start (for screenshots).
- **Checked:** a `--ui-screenshot` of the scratch copy with `--select p1` shows the edited
  turn-and-slide row with its axis, an inferred rigid row and the ratio row. Unit tests cover the
  kind mapping and one override per pair.
- **Not checked by hand:** clicking through a change and Undo in the window. It uses the same
  `set_connections` path as the headless round trip, and Undo is the placement fixes' tested
  history.

**J3 as built (2026-10-25):**
- **Connect to…** in the Connections section. The next click on the model picks the other part (a
  banner says so; Esc cancels), and the proposal is applied at once. The note says what was
  chosen and why; the new row in the list offers the other kinds and axes.
- **The proposal** (`joint_ui::propose`), in order:
  1. A connector line both parts share, within 3 LDU and 2° and overlapping along it (a near
     miss counts). It is rigid when the sections in the middle of the overlap are axle in axle,
     else it turns about that line.
  2. Gear features in mesh range (parallel axes at the pitch distance ±3 LDU, or crossed axes
     close enough): a gear mesh.
  3. The parts' boxes touch: rigid.
  4. Rigid, with a note that they don't touch.
- **Frame:** **Make this the frame** (`GROUND`) with **Reset frame**; **Fix to the frame** makes
  the part rigid to the nearest part of the frame.
- **Checked** with `KB_PROPOSE=a,b` (ids or instance numbers; `mesh0`, `turn0`):
  - a friction axle pin in a liftarm's axle hole: rigid, as inferred;
  - the first turning joint of Zig Zag Stairs and of Hockey Stick Lift: turns about the same
    line as inferred;
  - the first gear mesh: a gear mesh;
  - two parts far apart: rigid, flagged.

  A `--ui-screenshot` shows the new buttons. The click itself has not been tried by hand.

**J4 as built (2026-10-25):** suggested fixes on problems.
- **`Problem.fixes`:** connection changes (`Fix`: label, two parts, a `Proposal`). **Apply** on
  a problem makes its fixes. **Apply all suggested (N)** makes every fix in the list as one
  change (one Undo).
- **Where fixes come from:**
  - **Loose** (a new Warning): each group attached to nothing that reaches the frame.
    - The fix is the best `propose` between a group part and a part it touches (a grid of part
      boxes, 80 LDU cells): shared axis, then gear mesh, then contact, preferring partners that
      reach the frame.
    - The first 30 groups are rows; the rest are one row whose Apply makes all their fixes.
    - Parts another fix is about (a motor's output) are left out.
  - **Motor turns nothing**, with a part in its output that doesn't fit: that part turns in the
    motor about the output axis. Offered only when the part isn't already in the motor's body
    (there it would change nothing).
  - **Parts collide** while touching at rest: `propose` between the two.
- **Overrides in repeated submodels** (found on TRON-Steppers): an `ID` names a line, and a line
  in a submodel used several times is placed once per use.
  - Reading now applies each override to every copy.
  - Copies pair up when one sits inside the other's submodel (one's chain of placements starts
    with the other's); otherwise each copy of the less repeated side pairs with the nearest copy
    of the other.
  - Writing drops the duplicate lines.
  - `propose` skips pieces of one split assembly (one line, so no override can name them apart).
- **`--apply-suggested`** (headless) applies every fix and reports before and after:

  | Model | Problems | Loose parts | After *Apply all* |
  |---|---|---|---|
  | Hockey Stick Lift `fix5` | 4 | 10 | 1 problem, 1 loose |
  | CardanLift | 31 | 55 | 1 problem, 31 loose |
  | TRON-Steppers | 35 | 3581 | 27 problems, 476 loose (all 4 "motor turns nothing" fixed) |
  | GBC-Tower-II | 31 | 4706 | 13 problems, 782 loose |

  No override warnings. *Apply all* again connects more: each round attaches groups to parts
  that now reach the frame.
- **Not yet:** a locked gear train caused by a wrong rigid joint (the loop's joints from
  `diagnose`). Plain-contact suggestions can be wrong for parts meant to move: for example a tyre
  resting on a baseplate becomes rigid to it. Review the list, or Undo.

## 0. The problem

Connectivity is inferred from part data and geometry (S04). It gets most joints right, but not
all, and some never can be inferred: a part held by friction or glue in the real model, a rubber
band, a pin in the wrong hole by half a stud, a gear pair the author wants decoupled, a clip, a
hinge whose data is missing. Today the only remedy is new part data or moving parts. The user
needs to **change, remove and add connections** directly, with as little work as possible.

"As little work as possible" means, in order of preference:
1. **The app proposes the fix** where it already suspects one, and the user clicks *Apply*.
2. **One click on a part, one choice**: the app knows the candidate axes and kinds from the
   geometry, so the user picks from a short list instead of describing a joint.
3. **Never type numbers or ids**: no LDraw editing, no part ids, no axis coordinates.

## 1. What exists

- **Inference** (`kb_connect`): contacts per part pair, then a `Joint` per pair (`Rigid`,
  `Revolute { axis, friction, slides }`, `Prismatic { axis }`), rigid clusters, "rigid through
  intermediates", channel joints (rollers between beams), gear meshes (`GearMesh`), swing gears
  (`kb_mech`).
- **Overrides specified, not built:** `!KINEBRICK JOINT a= b= kind=revolute|rigid|free|none
  [slide=free]`, `!KINEBRICK MESH a=p:feat b=p:feat enable=false`, `!KINEBRICK GROUND p`, with parts named
  by `!KINEBRICK ID` lines (S13). Built: `ID`, `LIMIT` (joint limits, `kb_app::overrides`),
  `NOSNAP`.
- **Edit pipeline** (realign-break-contact): edits apply to the documents in memory,
  connectivity and the mechanism rebuild on a worker, **Undo** restores the previous documents,
  **Save** / **Save copy** write them (`kb_mesh::edit`).
- **Clues the app already has** that a connection is wrong:
  - floating parts (the floating-part report);
  - near-miss contacts (`NearMiss`: connectors that almost fit);
  - collisions between parts that already touch ("connection not recognized");
  - "motor turns nothing";
  - a locked or jammed gear train, with the loop of joints that locks it (`diagnose`);
  - "linkage binds".
- **Views:** the *Joints* overlay (axes), *Bodies* colours, the part inspector (`describe`).

## 2. Design

### 2.1 Overrides in the core (`kb_connect`)

`build_with` takes an `Overrides` value, applied to the joint list **before** rigid clustering, so
clusters, relations, gear meshes and the mechanism all see the result:

| Override | Effect |
|---|---|
| `Joint { a, b, kind }` | Replaces the inferred joint of the pair (or adds one where none was found). `kind`: `Rigid`, `Turn { axis }`, `Slide { axis }`, `TurnSlide { axis }` (cylindrical), `None` (the pair is not connected). |
| `Mesh { a, b, on }` | Turns an inferred gear mesh off, or forces one on between two gear features (the ratio from their teeth; the sign from the geometry). |
| `Ratio { a, b, ratio }` | A coupling the geometry can't show: a belt, rubber band or chain before S09 (bodies `a` and `b` turn at a fixed ratio). |
| `Ground { part }` | That part's cluster is the frame (several allowed). |

An axis is stored as a line in the model space of part `a`'s placement (so it moves with the part
if the model is edited), and is always one the app offered (§2.3), never typed.

### 2.2 In the file

As the S13 lines, with an `!KINEBRICK ID` line inserted before each part line an override names (ids
`p1`, `p2`, ... only where needed):

```
0 !KINEBRICK JOINT a=p4 b=p9 kind=turn axis=p4:conn3
0 !KINEBRICK JOINT a=p5 b=p6 kind=none
0 !KINEBRICK MESH a=p7:g1 b=p8:g1 on=false
0 !KINEBRICK RATIO a=p10 b=p11 ratio=-0.5
0 !KINEBRICK GROUND p3
```

`axis=p4:conn3` names the connector the axis runs along (its index in the part's resolved
connectors); a free axis that matches no connector is written as `axis=x,y,z,dx,dy,dz` in part
`a`'s frame. The lines go at the end of the main file. The edits ride the existing pipeline:
applied in memory, *Undo*, *Save* (in place) or *Save copy* (`_fixN`, for the author's originals).
An override whose parts or connector no longer exist is listed as a problem, like an unresolved
`LIMIT` today.

### 2.3 Editing a connection (the inspector)

Select a part. The inspector gains a **Connections** list: one row per joint and gear mesh of
the part's body.
- **Each row** shows the other part (hover highlights it), the kind, the axis on screen, and an
  *auto* or *edited* badge.
- **Kind:** a drop-down: *Rigid* / *Turns* / *Slides* / *Turns and slides* / *Not connected*. For
  *Turns* and *Slides* the axis is the inferred one if there was one. Otherwise a short list of
  candidate axes is offered: every cylinder connector line the two parts share or almost share,
  and gear axes. Each is drawn in the view; hovering a list entry highlights it.
- **Remove** (*Not connected*) and **Reset to automatic** (drop the override).
- **Gear meshes:** *on/off*.
- Every change applies at once: the mechanism rebuilds and the result shows (what moves, what
  locks), so the user sees whether it fixed things. *Undo* steps back.

### 2.4 Adding a connection

**Connect to…** on the selected part, then a click on another part. The app proposes the most
likely connection from the geometry, already applied (so the result is visible), with the
alternatives one click away:
1. the two parts share a connector line (coaxial pin and hole, axle and hole), including near
   misses: *Turns* about it (or *Rigid* for an axle in an axle hole);
2. two gear features in mesh range: a gear mesh;
3. the parts touch (bounds overlap, or a collision hit at rest): *Rigid*;
4. otherwise *Rigid*, with a note that they don't touch.

Also **Make this the frame** (ground) and **Fix to the frame** (rigid to the ground body).

### 2.5 Suggested fixes (the least work)

Problems that point at a connection get an **Apply** button with the fix the app would choose,
and *Show* to look first:

| Clue | Proposed fix |
|---|---|
| Floating part touching one other body | Rigid to it (or *Turns* if a shared axis exists) |
| Near-miss contact (a pin almost in a hole) | That connection, as if it had fitted |
| Collision between parts that touch at rest | Rigid, or *Turns* about the axis they share |
| Motor turns nothing, an axle in line with its output | Connect the output to that axle |
| Locked gear train, a rigid joint in its loop that a revolute would free | *Turns* for that joint (the loop's joints are listed by `diagnose`) |

Applying several at once (*Apply all suggested*) is one undo step.

### 2.6 Headless and the test pass

- `--report` records the overrides found and those that could not be resolved.
- The test pass shows how many models carry overrides.
- `KB_JOINT_REPORT` lists every joint with its source (inferred or override).

## 3. Decisions for the author

- **A. Where overrides live.**
  - *Lines in the model* (S13): travel with the file and are visible in any LDraw editor as
    comments. The originals are kept by saving a copy.
  - *Sidecar* (`bench/joint-overrides.ron`, keyed by model path like the ball setups): the
    original is never touched, but overrides break if the model is edited elsewhere.
  - *Recommended:* lines in the model, saved through the existing *Save copy* for originals.
- **B. First set of kinds.** Rigid, turns, slides, turns and slides, not connected, gear mesh
  on/off, ratio coupling, ground. Ball joints (S03 has ball connectors) and flexible parts (S09)
  later. *Recommended.*
- **C. Part identity.** `!KINEBRICK ID` lines inserted before named parts (S13), against matching by
  part name and position (no extra lines, but fragile when parts move). *Recommended:* ID lines.
- **D. What an override replaces.** The whole joint of the pair (all its contacts), not single
  contacts. *Recommended* (simpler, and what the user thinks in).

## 4. Tasks

| Id | Task | Done when |
|---|---|---|
| J0 | `Overrides` in `kb_connect` (joints, meshes, ratio couplings, ground) applied before clustering; `Ratio` in `kb_mech` as a coupling | unit tests: a pin forced rigid merges bodies; a rigid pair made *Turns* frees a locked train; a mesh turned off decouples; ground moves |
| J1 | Parse and write `!KINEBRICK JOINT/MESH/RATIO/GROUND` (+ `ID` insertion) through `kb_mesh::edit`; unresolved overrides as problems | round-trip test: overrides survive save and reload; byte-identical elsewhere |
| J2 | Inspector *Connections* list: kind, axis choice, remove, reset, mesh on/off; applies through the edit pipeline with *Undo* | on Hockey Stick Lift `fix5`, freeing a joint and undoing it works in a `--ui-screenshot` run |
| J3 | *Connect to…* with the proposed kind and alternatives; *Make this the frame*, *Fix to the frame* | connecting a floating part by two clicks |
| J4 | Suggested fixes on problems (§2.5), *Apply all suggested* | the floating-part benchmark models list fewer floating parts after *Apply all* (checked by eye) |
| J5 | Report and test-pass fields; S04 §7 and S13 *As built* | test pass shows override counts |

**Suggested order:** J0 → J1 → J2 → J3 → J4 → J5. J0–J2 give a usable editor; J3–J4 make it
low-effort.

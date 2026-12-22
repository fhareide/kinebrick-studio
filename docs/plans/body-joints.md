# Plan: joints between bodies (connection editing on bodies)

Status: **B1 and B2 built** 2026-12-17 (§5a, §5b); B3–B4 to do. Decisions A–C (§4) approved as recommended. Builds on the connection editor (`joint-editor.md`), the
mechanism panel (`mechanism-panel.md`), Picking bodies and the Motion card.

## 1. What and why

Setting up how a model moves is hard today. The Connections tab and the Selection pane's folds
list links **part to part**: a frame part has dozens of rigid neighbours, a beam on two pins has
two joints, and a pin is a part of its own between them. To make one thing move you read through
rigid links you never meant to touch, and pick the right two parts out of many.

But the app already thinks in **bodies**. Rigid links come from the connectors (an axle in an
axle hole, a clip on a bar, parts that touch), and every part locked to another, directly or
through others, is one body (`kb_connect::graph` clusters). Weight, drive, frame and the Motion
card already belong to the body. Every link that moves (turns, slides, gear meshes, ratios,
chains, cams, ball and CV joints) is between two bodies, never inside one.

So connection editing becomes:

- **Rigid is the app's.** Rigid links are worked out from the geometry, as now, and shown (one
  colour per body, Show body's lines), but are not edited one by one.
- **Only the special links are edited, and only between bodies.** One row per pair of bodies
  that move against each other: *Body #3 ↔ Frame · turns about Pin 3673*. A beam on two pins is
  one hinge, not two links.
- **Separating a part** (decision A) is the one way into a body: for when the app made rigid what
  should move.

Nothing changes in the solver or the file. A joint is still saved as a `!KINEBRICK` line on two
parts, since its axis comes from their connectors: the body editor picks the parts underneath.

### 1.1 Found on load, as now

The body editor is for what the app gets wrong or can't see. Everything it can work out is still
worked out on load, with no lines in the file, exactly as today:

- **Rigid** links and the bodies they make.
- **Turns**: a pin or round axle in a round hole, hinge pairs (LDCad connector groups), click
  hinges, turntables.
- **Slides**: driving rings, cylinders, actuators, crane arms.
- **Gear meshes**, gear rings, worm drives, chains and treads round their sprockets.
- **Ball joints** and **CV joints**, tyres held by their rims.

These rows show as *found* in the list. The builder only touches a row to change it, and a row
changed by hand shows as *yours*, with Reset back to what was found.

Two things are offered on load, not made: a loose step that could slide (*Make it slide*, the
Motion card) and cams (*Find what pushes it*). They change how the model moves, so the builder
says yes first, as now. Whether to make them on load as well is outside this plan.

## 2. What the builder sees

### 2.1 Bodies in the view

Edit connections (`C`) colours each body, as the **Bodies** overlay does, the frame grey. Rigid
links are not marked. Each body pair with a link gets **one** badge where they meet (the middle
of the part pair the link is saved on), coloured by kind as markers are now: blue turns, green
slides, orange gears and chains, purple a fixed ratio, pink a cam, red a link taken away. Point at
it for the sentence; click it to select the pair.

Clicks take bodies while the mode is on (Picking bodies, `Shift+Q`, turned on with `C` and back
to what it was on `Esc`). A pin or bare axle is never a body of its own here (decision C).

### 2.2 The Connections list

One row per body pair, in sentences:

- *Body #3 (Liftarm 3 x 5) ↔ Frame · turns about Pin 3673 · yours*
- *Body #5 ↔ Body #3 · gears mesh 8:24*
- *Body #7 ↔ Frame · slides up and down (Y) · found*
- *Body #9 ↔ Body #3 · not connected (taken away)*

With a body selected: its rows. With **All**: every row. The kind buttons and the search box stay.
The body's name is its root part (Show body's root), so rows read the same each time.

### 2.3 Two bodies selected

The pair's card (it takes the place of `mech_panel::pair` for bodies):

- **What is between them**, with what the app saw (*two pins in round holes on one line*).
- **The kinds** that fit, the app's suggestion first: Turns, Slides, Turns and slides, Gears mesh,
  Fixed ratio, Chain, Cam, Ball joint, Not connected. Not **Rigid** (decision B).
- **The line** it turns or slides about: the connector lines the two bodies share, the gears'
  axes. Pointing at one draws it.
- **Limit**, as the Motion card's Travel row (Find range, Edit ends).
- **Reset** to what the app found.

One choice makes one change, applied at once; **Undo** puts it back.

### 2.4 Separating a part (decision A)

On a body's card and a part's right-click menu: **Separate this part**. The part leaves its body:

- its rigid links to the body are cut (`JOINT … none`, one Undo);
- the app then proposes the joint that fits between the part and the rest of the body (a clip
  hinge turns about its bar, a pin in a round hole turns): the pair card opens with it chosen and
  **Apply** / **Leave loose**;
- a part held by a **lock** (on two lines, as two beams on two pins) lists the lines it is held
  on: the builder picks the one it turns about, and the others are cut.

**Separate with what it carries** does the same for the part and everything rigid with it on the
far side (a whole arm off its hinge), when the cut leaves two pieces.

## 3. How it is built

### 3.1 Body pairs (read-only)

`kb_sim::body_links` (new): from the graph and the mechanism, for each pair of bodies, the links
between them:

```rust
pub struct BodyLink {
    pub a: ClusterId,              // never the frame when the other is
    pub b: ClusterId,
    pub kind: BodyKind,            // Turns, Slides, TurnsSlides, Mesh, Ratio, Chain, Cam, Ball, Cv, Removed
    pub parts: Vec<(u32, u32)>,    // the part pairs it is made of (two pins: two pairs)
    pub axis: Option<Line3>,
    pub edited: bool,              // any of its part pairs carries an override
}
```

- Part-pair joints whose parts are in different bodies are grouped by body pair. Several turn
  joints on one line are one Turns link; joints on different lines are a lock and belong inside a
  body, not here.
- A still pin (`kb_mech::still_pins`) counts as part of the body it moves with: a beam on a pin
  pushed into the frame is *Beam ↔ Frame*, through the pin (decision C).
- Meshes, ratios, chains and cams come from the graph and the mechanism as `links::all_links`
  reads them now.
- Kept with the model view and worked out again when connections change (as `model_links`).

### 3.2 Writing a body-pair change

A change chosen on a body pair becomes overrides on part pairs:

- **Kind changed** on an existing link: every part pair in `parts` gets the new kind (two pins:
  both turn, or both are cut).
- **New link** between two bodies with none: `connect_to::propose` is run over the part pairs at
  the interface (the pairs that touch, or share a connector line), best first; the winner is the
  saved pair. When none touch, the parts nearest each other, flagged as set by hand.
- **Reset**: every override on `parts` goes.

All through `ModelView::set_connections`, one Undo step per choice, as now.

### 3.3 Separate this part

- The cut: `JOINT a=part b=… none` on each rigid neighbour in its body. For *with what it
  carries*: the rigid links that cross the cut only (a min cut between the part and the body's
  root over rigid links, which `show-body`'s routes already walk).
- The proposal: `connect_to::propose` between the part and each former neighbour, best first.
- A lock: the lock's joints (Show body has them) are listed; the one picked gets Turns, the rest
  `none`.

### 3.4 What goes

Once the body editor covers it (step 4):

- part-level rigid rows (`mech_panel::fixed_fold`, the lock badge's per-part list);
- the per-part badges and markers in `links::draw` (body badges replace them);
- the part pair card for two parts in one body (it says *same body: Separate this part*).

Kept: Slides along… (it picks guides, which are bodies), the Limits tab, the frame, Turn to mesh,
and the part-level view in developer mode, for checking the inference.

## 4. Decisions

**A. A way into a body.** When the app makes rigid what should move (a clip hinge, a lock), body-
only editing can't reach it. *Recommended:* **Separate this part** (§2.4), which cuts and then
proposes the joint. *Other:* keep a part-level editor for this, in All settings (two editors to
learn); or none (those models can't be fixed).

**B. Rigid between bodies.** Should the builder be able to join two bodies into one (where the
app is too loose: two parts that touch but have no connector it knows)? *Recommended:* **yes, but
not in the kinds list**: a **Fix together** button on the pair card, saved as a rigid override,
shown as an orange link in Show body. *Other:* rigid stays the app's only.

**C. Pins and bare axles.** They are parts with bodies of their own today, kept still by the
simulation. *Recommended:* **part of the body they move with** (the frame, for a pin pushed into
a frame beam): no rows and no badges of their own, and the joint they make reads *turns about Pin
3673*. A pin that is really driven (on a loop, M17) stays a body.

## 5. Steps

| Step | What | Done when |
|---|---|---|
| B1 | `body_links` (§3.1), read-only; the Connections list shows body pairs; one badge per pair | On Cam, Crank and rocker, Geneva drive and Hockey Stick Lift every moving body has its rows; no rigid link listed; the row count beside the old moving-link count in the test pass |
| B2 | The pair card: kinds, line, Reset, a new link (§2.3, §3.2) | A link made, changed and reset on Crank and rocker by body clicks only; Undo each; saved lines the same as the part editor wrote |
| B3 | Separate this part (§2.4, §3.3), and Fix together if B is yes | A clip hinge and a beam on a two-pin lock freed and made to turn, each in two clicks |
| B4 | Retire the part-level rigid rows and badges (§3.4); help topics *Connections*, *Show body*, *Picking bodies* and *Motion card* rewritten; help clips recorded again | Nothing in the pane or the view asks about a rigid link between two parts of one body |

## 5a. B1 as built

- **`kb_app::body_links`** (in the app, next to `links`, rather than `kb_sim`: it groups the app's
  `Link`s). `Bodies` maps each graph cluster to the body it is shown as; `body_links` groups
  `links::model_links` by body pair, moving kinds first; `names` and `body_name` name a body by
  its root part, with how many others are in it and its number (*4519 Technic Axle 3 + 3 #4*:
  two copies of one assembly read apart); `kinds` says what is between them (*Turns on 3673
  Technic Pin*).
- **Pins (decision C)** are folded two ways: the mechanism's still pins into their parent body,
  and a body linked to one other body only, by two links or more turning about one line (a
  friction pin through two beams of the frame). A part held once (a wheel on its axle) is not a
  pin. A turn that slides beside one that doesn't reads *Turns*.
- **The Connections list** (`mechanics_ui::all_links`): *Selected bodies* or *All*, rows *A ↔ B ·
  kinds*, grouped by kind, the Rigid chip gone. A click opens the pair's first link in the
  existing details, so changing a link works as before.
- **Markers**: one per body pair, its tip the row's words. The focused part's own badges are
  still per part (B4).
- **`KB_BODY_LINKS=1`** with `--screenshot` prints the pairs and the part links behind each.
- **Checked** on the examples: Crank and rocker 26 part links to 6 pairs, Cam 24 to 4, Seesaw 22
  to 1, Geneva drive 15 to 1, Two cranks from one motor 35 to 11, Ratchet 8 to 1. Unit tests for
  the grouping, still pins and pin folding. Not yet run over the test pass, nor on Hockey Stick
  Lift.

## 5b. B2 as built

- **The card** (`mech_panel::body_pair`), under *Between them* when two bodies are selected
  (a still or pin-shaped body counts as the body it moves with). A **Joint** fold with the kinds
  (no Rigid: decision B), what the app found, **Reset to found** and **Part links…** (the part
  editor's joint, for its line); a **Gears** fold that turns the pair's meshes on or off; ratios,
  chains and cams as rows that open the link; the **Limit** folds the two-part card has
  (`limit_folds`, shared). A joint in a linkage loop is closed by the solver, not a parent and
  child, so it takes no limit there.
- **Writing** (`body_links::with_kind`, `with_meshes`, `reset`): a kind goes on every joint of the
  pair; the found kind drops the override; the line is left to the found joint when it has one,
  as the part editor writes it (`JOINT a=p2 b=p3 kind=slide`, the same line from both editors).
- **A new link** (`body_links::suggest`): `connect_to::propose` over the part pairs in contact
  between the two bodies (else the nearest pair), the strongest basis wins. Kinds that turn or
  slide without a found line take the first line the two parts share (`candidate_axes`).
- **Pins** are now also found by shape (every part featureless and within 14 LDU of a joint line),
  not only as the mechanism's still pins: a joint set by hand on a pin leaves it moving, and it
  must not then split the pair it was between.
- **Checked** on a scratch copy of Crank and rocker, driven with `--ui-actions` (`pick:body`,
  `select:`, `ui:<label>`, `save`): Slides written; Reset and Undo each leave no line; Not
  connected then Turns goes back to found; a new Turns link between a beam and the gear body
  written with its line and applied. Unit tests for `with_kind`, `with_meshes` and `reset`.
- **Not done**: changing the line from the body card (Part links… opens the part editor for it);
  a pair the app found Not connected with no line to turn about.

Each step is its own commit, with `cargo test`, clippy and a test pass whose verdicts are no
worse (the solver doesn't change, so they should be the same).

## 6. Open questions

- A body pair joined by two different moving links (a turn and a gear mesh, a wheel on its axle
  that also meshes): one row with both, or two rows? *Leaning:* one row, both kinds listed.
- Bodies inside a repeated submodel: a body pair's link applies to every copy, as part links do.
  The row should say so.
- Agents: `set_joint` takes parts by handle. A `set_body_joint` taking two bodies (by any of
  their parts) once B2 is built.

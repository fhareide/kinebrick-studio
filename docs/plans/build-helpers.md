# Plan: build helpers (chains, shocks, linkages, bands, hoses, pneumatics)

Status: **decisions settled in a design review (2026-10-26); B0, B1, B3 and B4 built (2026-10-26).** This plan replaces
the H1–H4 helper outlines and D1 (drive-to-pose) in `editor.md`. Specs: S09 (flex parts), S12
(editor), S05 (solver), S06 §7 (springs), S13 (`!KINEBRICK` lines). It builds on the conveyors plan
(`conveyors-chains.md`): C1–C3 find, couple and move chains that are already placed; this plan
*authors* them.

**B0 as built:**
- **Blocks** (`kb_editor/src/helpers.rs`): `blocks`, `block_at`, `content_hash` (FNV-1a over
  each generated line formatted canonically, so spacing doesn't count), `stamp`, `group_lines`,
  `detach`, `remove`, `ensure_id`, `find_id`. A bare `GENERATED` block with no wrapper is a
  block too.
- **Restamp:** `Editor` keeps each document's intact blocks. After every transaction, blocks
  that were intact and no longer match are restamped in the same undo entry, so moving a whole
  helper keeps it the helper's. A block that was already edited elsewhere is never restamped.
- **The `Helper` trait and `Kinds` registry:** `insert` writes wrapper, intent, generated block
  and files; `regenerate` rewrites them; `follow_anchors` regenerates the intact helpers whose
  anchors moved. The app runs it inside every edit (`view.rs` `follow`). The registry is empty
  until B1 adds the first kind.
- **Embedded files** (`kb_editor/src/doc.rs`): `Command::InsertFile` and
  `Command::RemoveFile`, with exact undo. The new `ChangeSet.files` flag makes the app bake every
  `MeshKey::Doc` mesh again.
- **Delete:** selecting all of a helper's parts and deleting removes the whole helper and the
  files only it used.
- **App:**
  - a click on one generated part selects its whole intact block;
  - `actions.rs` holds the action list, shown in the context bar above the selection, the
    viewport's right-click menu and the Ctrl+K palette. The first helper action is *Detach*
    (Shift+D, `--ui-actions detach`); Attached, Duplicate and Delete are listed too;
  - a block edited elsewhere is listed with the override warnings and its parts select one by
    one.
- **Tests:** 9 in `kb_editor/src/helper_tests.rs`:
  - finding blocks, and the hash ignoring spacing but not content;
  - group select, restamp with one undo, no restamp after outside edits;
  - Detach, and deleting a whole helper;
  - files only in an MPD, and their undo byte for byte;
  - a test kind written with `ensure_id`, following its anchor, with its file replaced and not
    duplicated, deleted with its file.

  Checked in the app with `--ui-actions` and `--ui-screenshot` on hand-written MPDs, stamped and
  edited elsewhere.
- **Different from the plan:**
  - Bent parts need no renderer slots yet: an embedded member is already a `MeshKey::Doc` mesh,
    so it bakes like any embedded part. Dynamic slots wait for B5, where hoses re-fit every
    Simulate step.
  - Embedded files need an MPD. A plain `.ldr` gets `EditError::NotMpd`; converting it on save
    comes with the first helper that writes a file (B4).
  - A helper and its anchors must be in the same file.

**B1 as built:**
- **The `FLEX` kind** (`kb_editor/src/chain.rs`): the intent carries the link's pins and each
  wheel's engagement circle (in its part's frame) with its side, so the links regenerate from
  the wheels' poses alone.
  - `Chain::layout` checks that the wheels are parallel (2°) and in one plane (4 LDU). It
    orders them round their centroid and builds `kb_connect::ChainPath`.
  - The link count goes round with some slack, spread evenly (`L / n`); `Fit::slack` is
    `n p − L`. A chain may be tight by up to 1/16 of a link, the hinges' play; otherwise it
    gets one more link, loose by up to a link. The banner says how far from exact it is, and
    conveyor detection reports a loose one by its length.
  - Wheels off the chain's plane (more than 4 LDU) slide along their own axles onto the plane
    most wheels share, up to 2 studs, in the wrap's undo step. Only the gear moves, and the
    banner names it. Further off, the wrap refuses and says which wheel and how far. (Found on
    a user model: a 16T 10 LDU off the others' plane made the wrap fail with no visible
    message.)
  - Messages (errors and notes, from any action) show over the view for 6 seconds as well as
    in the Model pane.
  - Each link's +Y side faces into the loop, towards the wheels. That is how every hand-built
    chain and tread in the bench models sits (GBC-Tower-II M05, M08 and M09, and TRON-Steppers'
    six loops), so the pin axis points along or against the normal depending on the link.
  - `default_sides`: wheels on the convex hull go round; a wheel inside that reaches the chain
    is a tensioner; others are left out.
- **App** (`kb_app/src/chain_ui.rs`): *Wrap with chain* (W, the context bar, the right-click
  menu, the palette; `--ui-actions wrap`) shows when two or more selected top-level parts are
  wheels of one family.
  - It gives the wheels `ID`s and writes the chain as one undo entry, then opens a session with
    a banner: links, slack and the wheel move that would fit.
  - In the session, a click on a chain wheel flips it between round and against, and a click on
    another wheel adds it, with its side from the new outline (`chainclick:N`). Each change
    folds into the same undo entry. Enter keeps the chain (`keep`), Esc takes it off (`takeoff`).
  - Moving a wheel later regenerates the chain (B0's `follow_anchors`).
  - **Teeth mesh.** A gear wheel's intent carries its teeth (`teeth= tip= ref=`, from the gear
    feature's measured tooth phase).
    - The chain is shifted along its path so the pins sit in the first gear's tooth gaps
      (`Layout::s0`).
    - Every other gear is turned through the mechanism by `Chain::turns`, chain couplings left
      out, so the gears and parts fixed or geared to it turn too. That happens in the wrap's undo
      entry, again on each flip or add.
    - A gear that can't turn (held, or geared to the first one) is named in the banner.
    - On the beam test model, every pin sits 0.49–0.52 of a tooth pitch from a tip on both gears
      (0.5 is the middle of a gap). Spreading the slack over the loop lets pins drift about 1/40
      of a tooth a link round a gear.
  - **Simulate:** a wrapped chain runs on `kb_mech::chain` like any detected loop. On the test
    model, 0.083 s at 30 rpm turns the 24T 15° and moves the links half a link. The drive's
    coordinate follows the first wheel exactly, so the mesh made at rest holds while running.
  - While it is placed, the chain is **outlined** as one shape, Blender-style.
    `INST_OUTLINE` (`kb_render`) marks the parts, and a pass after the scene reads the pick
    ids and draws a 3 px orange line wherever outlined and other pixels meet
    (`outline.wgsl`). Only what is in view is outlined. Tested offscreen.
  - **Every selection** is drawn the same way now: `INST_SELECTED` parts are outlined and keep
    their colours (the blue tint is gone).
  - The **Parts tree** shows each intact helper as one row, collapsed by default
    ("Chain f1 · 30 × Technic Chain Link", "Tread" for tread families), with its parts inside.
    A click on the row, or on any of its parts, selects the whole helper, as in the view.
- **Tests:** 6 in `kb_editor/src/chain_tests.rs`, running conveyor detection
  (`kb_connect::build`) on the generated links:
  - a 16T + 24T wrap is one closed loop with no problems;
  - slack is within ½ pitch at six centre distances;
  - a tensioner inside a triangle is found outside-wrapped, and a far inner wheel is left out;
  - moving a wheel 40 LDU regenerates the chain, it still runs, and one undo restores the file;
  - non-parallel and off-plane wheels are reported;
  - the intent reads back.

  Checked in the app on a 24T, a 16T and a third 16T: wrap, add the third wheel (a triangle),
  flip it against the chain, keep, and take off (the file is back to its bytes).
- **Not yet:**
  - *Move wheel to fit* is a hint in the banner, not one click. Moving a wheel needs its axle
    and what holds it, which B3's solver session will give.
  - With two families possible, the one with more selected wheels wins; there is no picker.
    Mixing 3873 carriers into a 3711 chain is not offered.
  - Moving the chain's links alone (without their wheels) keeps them where they are put.

**B2 as built** (shock absorbers):
- **Data:**
  - A `Telescope` feature (`kb_partdata::schema`) holds:
    - the two pin-hole ends `a` and `b`, and their pin axis;
    - the stroke (`min`, `max`) and the `rest` length;
    - the library pieces the part is drawn from, each following end A, end B, or stretched
      between them (`Follows::Stretch { length }`).
  - It is given for the eight 6.5L shocks: 41838, 73129, 76138, 76537, 89953, 89953p01,
    89954 and 89954p01. Their pin holes are 110 LDU apart fully out and 90 fully in, measured
    from geometry.
  - `validate-data` checks that each telescope's pieces are its part's own lines: the same part,
    colour and place, unturned.
  - 4255 (the cylinder) gets its rod slot: a female cross axle from the top to the chamber
    floor, with a `JointLimit` of 26–46 LDU of rod in it (a 20 LDU stroke). 4254 (the piston
    rod) gets its rod.
- **The `SPRING` kind** (`kb_editor/src/shock.rs`):
  - The intent carries the telescope data, so the shock regenerates from its pins' poses alone.
  - Each end is a point on a pin's axis level with the shock's hole, and the pin's axis, in that
    pin's part frame.
  - **Pose:** the shock lies along A→B with its holes on the pins. Pieces that follow an end go
    with it, and the spring is scaled along the shock.
  - **Refused:** pins out of the stroke (by more than 0.5 LDU), or pins that aren't parallel.
    The message says by how much.
- **Mechanism** (decision 14):
  - The rod is keyed in the cylinder, so an axle in an axle hole alone would make them rigid.
    Each shock forces a slide between them instead (`overrides::shock_joints`, from the helpers
    each time connectivity is built).
  - A slide whose parts have stroke data gets a coordinate of its own, even outside a loop. The
    `JointLimit` bounds it.
  - `Mechanism::springs` pull each shock's hole distance back to its rest length (at most 400
    LDU/s, closing the gap in about 0.15 s). This is a soft tier in the least-motion solve:
    below gears, drivers and loops, above "turn least". An island nothing drives still moves
    when a spring in it is off rest.
  - It is kinematic: no force and no mass. Stiffness and damping come with S06.
- **App** (`kb_app/src/shock_ui.rs`, `shock_sim.rs`): *Fit shock* (K, the context bar;
  `--ui-actions fitshock`) on one selected complete shock with an end on a pin.
  - The other end takes the pin within the stroke that is most in line with where the shock
    points now (within 45°), on the same plane across the pins.
  - The shock's line becomes a `SPRING` helper in one undo entry, and the message gives the
    length ("Fitted shock s1: 102 LDU between its pins (stroke 90–110)"). Out of reach, the
    shock stays as it was and the message says by how much the nearest pin is out.
  - In Simulate the spring piece, which is joined to nothing, is posed each frame from where the
    pins are, stretched as in Build.
  - The Parts tree shows "Shock s1 · Technic Shock Absorber 6.5L Soft (Complete)".
- **Different from the plan:**
  - There is no reach search while placing (§3.2a's ghost and slide intervals). The shock is
    placed like any part, then fitted with the action, so `snap.rs` is unchanged.
- **Tests:**
  - 4 in `shock.rs`: at rest the pieces are the complete part; a shock one stud short of rest
    fits and its spring shortens; out of reach says by how much; the intent reads back.
  - 2 in `kb_mech`: a free shock springs back to rest and stops at its stroke; a drive on its
    slide beats its spring.

  Checked in the app:
  - A 41838 seated on one pin, 95 LDU from a second pin, fits to 95 with its spring at 29 LDU.
  - On a swinging arm (102 LDU at fitting), Simulate brings it back to 109.99 LDU in about 2 s.
    The arm swings, and the spring piece follows.
- **Not yet:**
  - the reach search and ghost while placing;
  - a red ghost with the gap;
  - pneumatic cylinders (B6, on this flow).

**B2 as built, second pass** (every shock; choosing the pin):
- **Choosing the pin: end grips** (`shock_ui.rs`), like the flexible parts' (F3). Asked of the
  user: a grip drag, over a click session or selecting the shock with its target.
  - A selected shock shows a grip on each end whose other end is on a pin: a placed one (instead
    of K) or a fitted one (to move an end to another pin).
  - Dragged, the pins it reaches within its stroke from the other end show as rings. The end
    snaps to the one nearest the pointer (40 px) and the shock is drawn fitted there. Letting go
    fits it in one undo entry ("Fit shock" or "Move shock end"); Esc puts it back.
  - An axle hole (the 9L's lug) is offered axles only. A shock stays selected after fitting.
  - `ModelView::grips` / `end_dragging` / `end_banner` serve both kinds; `--ui-actions
    endsnap:K` puts the held shock end on its K-th reachable pin.
- **Data for every shock** (written by a script outside the repo from the parts' own lines,
  comparing each family's `-f1` and `-f2`; spring lengths from `xtask bounds`):
  - 6.5L 89953p02; 9L 41475, 74741, 75348, 95292; 9L Thick 79717p01–p04; 10L Damped 76320 and
    63144 (no spring); 11L/9L 47373 (not pre-tensioned f1/f3, and pre-tensioned f2/f4 as a
    second telescope, as the user chose); 11L Soft 65151c01/c02 (and the 65151 aliases); 18L
    67498.
  - Non-Technic, as the user chose: the pneumatic pumps 127c02, 127c03, 2797c01, 19482 and 26674,
    and the System shock brick 2605c01. 26288c01 is left out: its piston has no hole.
- **`Telescope` grew** (all optional, so the 6.5L files are unchanged):
  - `pin_b`: end B's axis when it differs from end A's `pin`. An end's axis is across the slide
    (a pin) or along it: 2605c01's brick takes studs into the plate above. Such an end is put on
    by placing the shock, not dragged (anti-studs aren't connectors).
  - `slide`: the way end B slides, when the holes are beside the rod. The 9L's foot lug, the
    11L Soft's and the 18L's side beam are 20–30 LDU off the rod's line. The length between the
    holes then solves for the slide (`Shock::slide_at`).
  - `turn` on a piece: the 47373's knob and springs and its turned u9013 lines.
  - `formed`: the other formed variants and how far end B is slid in each. They share the data:
    the store gives them the telescope with `slid` set (`FeatureR::Telescope::slid`), so an
    `-f2` placed compressed fits like its `-f1`.
  - `springs`: whether it springs back. By default it does when a piece is stretched; the 11L
    Soft and 18L say so (their springs are inside and not drawn). 63144 and the 1×1 pumps slide
    free.
  - A stretched piece whose own Y points away from end B goes with end B (the pumps' springs
    hang under the piston).
- **Springs:** fixed-shape springs (the `-f1`/`-f2` ones, 48918's stages) are stretched from the
  rest shape. The user chose that over swapping stages.
- **validate-data** checks each telescope against its part's lines, turns included. It also
  checks every formed variant against its own lines: end B's pieces slid, and the spring at its
  place in any shape or stage of the same spring (`41355-f2` for `41355-f1`, `48918c02` for
  `48918`, `70450a` for `70450b`). A variant must be within the stroke.
- **2910.ron:** the 9L rod's pin hole. It is drawn with cylinders, so it was not inferred, and
  inside the complete shock only our file gives it.
- **Mechanism:**
  - A slide an override forces (each shock's rod in its cylinder) gets its own coordinate, as
    one with `JointLimit` data does.
  - The slide runs along the rod (`slide`), not the line between the holes.
  - Each shock's stroke bounds that coordinate from where it is fitted (`overrides.rs`), so
    families without `JointLimit` data stop at their stroke too.
- **Tests:**
  - 4 more in `shock.rs`: an end beside the line slides along the rod; an axle end lines the
    shock up with its axle; studs at both ends keep the roll; a turned piece keeps its turn.
  - The intent test covers the new keys.
  - 1 in `kb_partdata`: a formed variant takes its telescope slid, and validate-data catches a
    variant whose slide is wrong.

  Checked in the app (`--ui-actions select:N,fitshock`, `endgrab`, `endsnap`, `endrelease`,
  screenshots):
  - All 16 test shocks fit with K, each seated at one end with pins around: one of each family,
    a compressed `-f2`, the 65151-f2 alias, three pumps and 2605c01.
  - A 41838 fitted to the pin in line was moved by its grip to a pin 53° off line, 100 LDU
    away.
  - The 47373's grip showed its reachable pins as rings and drew the shock fitted to the
    snapped one.
  - On a swinging arm, Simulate took a 41838 from 107.7 to 109.97 LDU, and a 9L from 145.6 to
    161.06 (its rest is 161.25): the 9L has no `JointLimit`, and its cylinder is the slide's
    child.
- **The rigs ship as examples:** `data/examples/sources/Shock absorbers` (one fit rig per family,
  the two-beam 6.5L, 2605c01 under a plate, and both swing rigs), laid out side by side in the
  *Shock absorber playground* by `cargo xtask playgrounds` (since moved to `data/examples/dev`,
  listed in developer mode), opened from *File › Examples*
  (`examples.rs`) as a working copy in the app's folder; `--ui-actions example:<file>.ldr`.

**B3 as built** (the bridge and closing linkages):
- **Keep this pose** (Simulate): every moved part's outermost line takes its posed transform
  (`ModelView::pose_lines`), as one undo step. A submodel placement moves as a whole when all
  its parts moved together; if its parts moved apart, it keeps its pose as built and is counted
  in the message. Helpers whose anchors moved are laid out again in the same step.
  - Found while testing: a helper whose parts and anchors moved in one edit counted as edited
    elsewhere. `Tx::was_intact` now judges by the transaction's start.
  - On the beam rig, 40° on the 24T writes 45° and the 16T +60°, with every pin in a gap.
- **Drag-to-pose (D1):** the Drive mode toggle (D) now also works in Build. A drag on a moving
  part turns it through the solver, and letting go writes the pose ("Pose", one undo step).
  Without Drive mode, drags place parts as before. On the beam rig, a drag turned the 24T 44.5°
  and the 16T 66.8° (3:2), still meshed.
- **Drive drags follow the hand** (`kb_sim/src/drag.rs`): a turning part seen face-on turns by
  the angle the pointer sweeps round its axle on screen. Slides and edge-on axles move by the
  pointer's motion along the grabbed point's path. The old drag turned toward a point the part
  could never reach, up to 1 rad a frame, when the pointer was far from it.
  - `Pace`: Shift ¼ speed, Ctrl 4×, both 1/16; Alt snaps to 15° steps (Shift 5°, Ctrl 45°), or
    to 1 stud along a slide (Shift ½, Ctrl 2), counted from where the drag began.
  - Tests: a pointer held far away holds the gear still; half a radian round at six times the
    rim's radius turns it half a radian; Shift gives a quarter and Ctrl four times the turn;
    Alt lands on 15° steps.
- **Swing and close** (`kb_app/src/linkage.rs`):
  - A *hanging* part swings on its pivot when dragged with the Swing tool (the fourth, after
    Select, Move and Rotate); Alt, or any other tool, moves it freely. Hanging
    means: it turns on one pivot on a moving body, nothing hangs from it, no loop runs through
    it, and it has a pin or hole off its pivot.
  - While it swings, its free pins and holes look for a pin or hole of the other gender on
    another body: axes within about 6°, within 12 LDU across.
  - A trial copy of the mechanism closes the gap (`Mechanism::close_gap`) and is shown. The
    banner says "Let go to connect …: N bodies move", or how far short it is. Letting go writes
    the closed pose ("Close linkage"), and connectivity finds the new joint on rebuild.
  - On a real-part four-bar (15L frame, three Beam 5s, four pins), the coupler swung 4° or 8°
    off the rocker's pin closes. The saved model has the loop (8 joints, one linkage loop) and
    runs as a crank-rocker. Only the coupler counts as hanging: crank, rocker and pins drag as
    parts. Swung 25° (35 LDU off) is out of reach and refused.
  - `--ui-actions`: `keeppose`, `turn:N:deg`, `drivemode`, `closeat:N`.
- **Found and fixed on the way:**
  - Chain links with hinge data (3711 from the shadow library) slid as one rigid string in
    Simulate. The solver now leaves link-to-link joints to the chain drive (S05).
  - A closed linkage could stand on a pin; frames now prefer the body with the most connectors
    (S05).
- **Not checked:** the swing itself as a mouse drag in the live window. Scripted runs use
  `closeat`, which takes the same path from the hanging part's pose to the closed one.

**B4 as built** (rubber bands):
- **Data** (`data/flex.ron`, kind `Band`, `kb_partdata::flex::BandPart`): the round belts
  85543, 85545 and 85546, with centreline radius 18.75 / 32.5 / 41.25 LDU and cross-section
  2.08 / 2.03 / 1.91 LDU.
  - The radii are measured from each part's torus primitive, and `validate-data` checks them
    (a wrong radius is an error).
  - `max_stretch` 1.5 is our estimate, not a measurement.
  - Wheels are the `Pulley` features: 3736, 4185a, 32123a, and 4185b (added: its rounded groove
    measured from its geometry, bottom r 27.5 like 4185a).
- **The `BAND` kind** (`kb_editor/src/band.rs`):
  - Pulleys go round their centroid on circles at the groove radius plus the belt's thickness
    (`ChainPath`). The stretch is the path length over the belt's length.
  - The shape is a tube swept along the path (8 sides, about 3 LDU segments), written as the
    embedded member `kb-<id>.dat`. Its header names the belt part and the keywords carry its
    number. The generated block places it once.
- **Plain models become MPD content** for their first band: `Command::MakeMpd` adds `0 FILE
  <name>` (the file keeps its .ldr name), and undo removes it (`MakePlain`), byte for byte.
- **App** (`kb_app/src/band_ui.rs`): *Add band* (B, the context bar, the right-click menu,
  the palette; `--ui-actions band`) on two or more selected top-level pulleys.
  - It picks the smallest belt that reaches without overstretching; if none fits, the nearest,
    and the banner says so.
  - A session with the stretch in the banner: `[` / `]` smaller or larger belt, in the same
    undo entry (`bandsmaller`, `bandlarger`), Enter keeps it (`bandkeep`), Esc takes it off.
  - It is outlined while placed, and the Parts tree shows "Band b1 · Rubber Belt Round 26 /
    1.6".
  - Found on the way: turning the file into MPD moves every line down one, so the pulleys'
    `ID`s now go in first.
- **Coupling** (`overrides::band_couplings`): each band's intent couples its pulleys at the
  groove ratio (a pulley the band runs against turns the other way). These couplings are added
  when connectivity is built and are never written back as `RATIO` lines.
- **Tests:** 3 in `kb_editor/src/band_tests.rs`:
  - the path matches the open-belt formula (±0.2 LDU), with every tube vertex one thickness
    from it;
  - a plain model becomes MPD with the member, reads back with the helper intact, and undo
    restores it byte for byte;
  - moving a pulley rewrites the one member.

  Checked in the app on a 3736 and a 4185a on a beam:
  - 160 LDU apart, the 85546 is overstretched (108%) and the banner says so; 80 apart it
    stretches 47%, and `[` gives the 85545 at 86%, flagged;
  - turning the 3736 by 30° in Simulate turns the 4185a by 40.71°, the groove ratio.
- **Not yet:**
  - clicking a pulley to flip it or add it, as chains have;
  - bare axles as pulleys;
  - slip (S06).

**B5 as built** (flexible axles and hoses):
- **Data** (`data/flex.ron`, kinds `FlexAxle` and `Hose`; `kb_partdata::flex`):
  - Flexible axles 32580, 32199, 32200, 32201, 32202 and 32235 are 140 to 380 LDU tip to tip.
  - Hoses: the Flex-System hoses 22463, 22461 and 22296 (radius 4). 76279 is left out: its
    far cap is mirrored.
  - These library parts are drawn from 4 LDU pieces made to be bent. Each axle end is a
    `stud3a` tip, then five `faxle` steps, with `axlehol8` segments between. Each hose is a
    `u9053` cap at each end of the `77` tube. `FlexAxlePart::pieces` and `HosePart::pieces` list
    these pieces. `validate-data` checks that each listed part's own lines are exactly those
    pieces, and checks the hose radius from its outer cylinder.
- **The `CURVE` kind** (`kb_editor/src/curve.rs`, `kind=axle|hose`):
  - **Ends:** each end is a hole's centre and its outward axis in the end part's frame, plus
    `hole=axle|round`.
  - **Path:** straight out of each hole, then a cubic Bézier chain through any `via` points.
    The handles are scaled together until the path is the part's length (a search, then
    bisection). They are never shorter than 20 LDU for an axle or 10 LDU for a hose, so the
    path has no corners.
  - **Axle:** 40 LDU is straight at each end: the tip, then the cross axle centred in its hole.
  - **Hose:** 8 LDU is straight from each hole's centre.
  - **Shape:** the library's own pieces, placed along the path in frames carried without
    twist. This is the embedded member `kb-<id>.dat`, named after the part: "32199 bent
    between two holes", or "22463 cut to 150 LDU and bent".
- **App** (`kb_app/src/curve_ui.rs`): *Flexible axle* (J) and *Hose* (H) on two selected
  top-level parts (`--ui-actions flexaxle`, `hose`).
  - It takes the nearest pair of free holes that fit. A hole with something in one end (an
    axle joiner with an axle in it) is free at its other end. Each end leaves on the side
    facing the other, or upwards when the holes are side by side.
  - An axle is the shortest library length that reaches. A hose is cut to a natural bend
    (handles 0.4 of the gap) and named after the shortest hose it can be cut from.
  - A session like the band's: `[` / `]` gives the next axle, or a hose 10 LDU shorter or
    longer (`curveshorter`, `curvelonger`); Enter keeps it (`curvekeep`); Esc takes it off.
  - The banner shows the length (studs, or mm for a hose) and how much the path is longer
    than the straight line. The Parts tree shows "Flexible axle c1 · Technic Axle Flexible 11".
- **Coupling** (`overrides::curve_couplings`): an axle keyed in both holes turns their parts
  1:1, about each hole's axis, one way along the shaft. Hoses, and axles in a round hole,
  transmit nothing.
- **Simulate** (`kb_app/src/curve_sim.rs`): when an end moves, the path is fitted again from
  where the ends are, and the shape is re-baked each frame.
  - It is written over the same GPU buffers (`Renderer::set_dynamic`, same counts), so they do
    not grow. Build puts the saved shape back.
  - It is one way and holds nothing back. A curve that can't reach keeps its last shape.
- **Found on the way:** the context bar's `clamp` panicked once the bar was wider than the
  view; it now starts at the left.
- **Tests:**
  - 6 in `curve.rs`:
    - the path leaves both ends along their axes and is the part's length;
    - straight, facing ends give exactly the library part;
    - too short and too long are told apart;
    - via points lie on the path, and the intent reads back;
    - the path follows an end part that turns;
    - a hose is cut to its length.
  - The flex catalogue checks.

  Checked in the app:
  - two 3L beams 60 apart get a 32199 in a U;
  - two 24T gears get a 32200 in an S, with "Ratio +1.000" between them;
  - a hose from a liftarm on a pin to a fixed beam follows the liftarm through a 120° turn.
- **Not yet:**
  - dragging a midpoint handle or clicking to add a via point (the intent and the path already
    take via points);
  - the axle's cross lined up with the hole's at the far end;
  - pneumatic hoses (B6; LDraw has no hose part for them);
  - BOM lengths for cut hoses.

## 0. The problem

Today the editor places one rigid part at a time. The parts GBC builders find hardest are the ones
that depend on other parts:
- a chain or tread has to wrap the wheels with the right link count;
- a rubber band has to stretch between pulleys;
- flex axles and hoses have to bend between two ends;
- a shock absorber or pneumatic cylinder has to be as long as the gap between its two pins;
- in a linkage, the last beam only fits when the rest of the mechanism is posed so that its far
  end reaches.

The goal: **the editor sees what you are building and offers the finished part.** You select two
sprockets and get a chain, you drop a shock between two pins and it takes that length, you drag
the free end of a beam onto an arm and the mechanism moves so that it closes.

## 1. What exists

| Piece | Where | Use here |
|---|---|---|
| Line-command edits, undo, insert/paste | `kb_editor` (`doc.rs`, `ops.rs`, `history.rs`) | Every helper commits one command |
| Connection-first snapping, ports, `SnapWorld`, `Moving` | `kb_editor/src/snap.rs` | Ends of helpers snap with the same ports |
| Placement and drag, ghost preview | `kb_app/src/view.rs`, `view/place.rs` | The helper ghosts |
| Drive mode (drag a body, the train follows) | `kb_sim/src/drag.rs` | Starting point for swing-drag and D1 |
| Chain/tread detection, couplings, moving links | `kb_connect/src/conveyors.rs`, `kb_mech/src/chain.rs`, `data/flex.ron` | Wrapped chains are detected and simulated with no new sim code |
| `Sprocket`, `Pulley` features | `kb_partdata/src/schema.rs` | Wheels the wrap tool can pick |
| Prismatic joints, joint limits, least-motion solve, loop closure | `kb_mech` (`lib.rs`, `limits.rs`, `solve.rs`) | Shocks, cylinders, linkage closing |
| `MeshKind::Ratio` couplings, overrides with `ID`s | `kb_connect/src/gears.rs`, `overrides.rs` | Bands, flex axles |
| MPD members (`0 FILE`) | `kb_ldraw/src/ast.rs`, `write.rs` | Embedded subfiles for bent parts |
| Workspaces Build / Simulate / Parts | `kb_app/src/dock.rs` | The bridge (§3.4) |

**Not built:** `!KINEBRICK FLEX`, `GENERATED` blocks, any swept (non-LDraw) mesh, spring or pneumatic
data, a pneumatic network.

## 2. Decisions

| # | Decision | Choice |
|---|---|---|
| 1 | What a helper leaves in the file | An **intent line plus a `!KINEBRICK GENERATED BEGIN/END` block** (S09 §5). The generated parts select as a group and *Detach* turns them into plain parts. Moving an anchor regenerates them |
| 2 | How proactive autodetection is | **Ghost suggestions.** When the situation fits, a ghost of the result plus a hint chip appears. Enter, Tab or a click accepts; carrying on ignores it |
| 3 | Pneumatics depth | **Full pressure simulation** (see 5) |
| 4 | Order | Foundation, then chains and treads, shocks, linkage closing, bands, flex axles and hoses, pneumatics |
| 5 | Air model | **Our own lumped model with no S06 dependency.** Each hose-connected network is one ideal-gas volume. Pumps add air when the mechanism strokes them, valves route it, and cylinders move at a speed set by pressure × area against a simple load, as drivers on their prismatic joints. S06 later replaces the load with real forces |
| 6 | Chain path | **Convex hull of the selected wheels.** A wheel inside the hull that touches it becomes an outside (tensioner) wrap. Click a wheel's badge in the ghost to flip its side. Selection order doesn't matter |
| 7 | Chain fit | **Nearest link count, spread evenly** (as `chain.rs` already does), never more than ½ pitch loose. The slack shows in the ghost ("slack +6 LDU"), with a one-click *Move wheel to fit* when a wheel can slide along its axle or beam, or a half-stud step fixes it |
| 8 | Bent parts in the file | An **embedded MPD subfile** of our swept mesh, named after the real part (the description and keywords carry its number, e.g. 32199). It is edited through the intent in our app and shows as one rigid mesh elsewhere. A hash mismatch on load keeps the lines as plain parts and warns (S09 §5). Our BOM reads the intent |
| 9 | Entering linkage closing | **Drag a hanging end.** A part joined to a moving body by one pivot (a pin or axle), with a free connector elsewhere, swings about that pivot when dragged. Alt frees it. Snapping its free end onto a connector offers the closed loop as a ghost |
| 10 | What the closing solve may move | **Least motion of the mechanism** (S05 least-motion solve): arms turn, cranks turn, slides slide, each as little as possible. Locked parts and the ground stay put. If no pose closes the loop, the ghost turns red and shows the gap |
| 11 | Build ↔ Simulate bridge | **Both ways.** Build calls the solver (linkage closing, drag-to-pose, shock fitting) and commits every moved line as one undoable command. Simulate gets *Keep this pose*, which writes the current pose back into the model |
| 12 | Where actions live | A **context bar** by the selection, showing only the actions that fit it, each with a key hint. The same actions are in the right-click menu and the command palette. Ghost suggestions run the same actions |
| 13 | Shock in the file | Intent (`!KINEBRICK SPRING`: two end connectors and the part) plus, in its generated block, the shock's **library sub-parts posed at the fitted length**. We measure the stroke ourselves from the LDraw geometry and record it in our own part data |
| 14 | Shock in Simulate before S06 | **Spring-return kinematic:** a prismatic joint within its stroke limits, whose least-motion solve prefers its rest (extended) length. Real k and c come with S06 §7 |
| 15 | Hoses and flex axles | **Automatic curve with handles.** Pick two ends; the curve leaves each connector along its axis. Flex axles snap to the nearest library length that reaches (sag shown). Hoses are cut to length (length shown in LDU and mm). Midpoint handles route the curve, and a click adds a point. In Simulate they follow the mechanism one way (S09 §3.4) |
| 16 | Bands | **Automatic size:** the smallest library band whose stretch range (our own data: unstretched length, largest stretch) fits, with a size picker in the ghost and a warning when it is over-stretched or slack. It runs as a non-slip belt coupling at the groove ratio, shared with conveyors C6. Slip waits for S06 |
| 17 | Flex axle in Simulate | **1:1 rotation coupling** between its two end axles, about each end's axis. Hoses transmit nothing |
| 18 | Cylinders and pumps | **The shock's fit-between flow** and prismatic-with-limits joint. Pneumatics only adds ports, hoses and the air model |
| 19 | Where the plan lives | This file. `editor.md` points here. S09 and S12 changes are made when each phase lands |

**Ground rule for data:** every pitch, length, stroke, band size and port position in `data/` is
measured by us from LDraw geometry or real parts and checked by `cargo xtask validate-data`, as
`flex.ron` is today.

**Out of scope:** hinges and fingers (connector conversion, in other work), ready-made kits
(turntables, differentials), and slip, tension and forces (S06).

## 3. Design

### 3.1 Intent and generated blocks (`kb_editor`, `kb_ldraw`)

```
0 !KINEBRICK FLEX BEGIN id=f3 family=technic_chain looped=true
0 !KINEBRICK FLEX POINT wrap=p12:spr1 side=in
0 !KINEBRICK FLEX POINT wrap=p40:spr1 side=out
0 !KINEBRICK GENERATED BEGIN by=flex hash=9c1e…
1 0 … 3711.dat
0 !KINEBRICK GENERATED END
0 !KINEBRICK FLEX END
```

- **One `Helper` trait** for every kind: `anchors()` (part ids and connector ids), `generate()`
  → lines (and an optional MPD member), `ghost()` → preview, plus a hash. Each kind (chain, band,
  hose, flex axle, spring, cylinder) implements it.
- **Anchors are connectors and features**, never poses. When an anchor moves, the helper's lines
  are regenerated inside the same command, so undo restores both together.
- **Selection:** clicking a generated part selects its helper. The inspector shows the intent
  (wheels and sides, ends, length, size). *Detach* drops the intent lines and keeps the parts as
  plain lines.
- **Load:** the generated block is checked against the regenerated hash. If it matches, it is
  regenerated in memory; if not, the lines are kept as plain parts with a warning in problems.
- **Bent parts:** `generate()` returns a swept mesh, written on save as `0 FILE kb-flex-<id>.dat`
  (triangles plus a description naming the real part) and referenced once in the block. In the
  app the mesh goes to the renderer as its own slot, with no LDraw bake.

### 3.2 Context bar and ghosts (`kb_app`)

- **One action registry** (`actions.rs`): each action has a test on the selection or hover ("2+
  parts with `Sprocket`, `Pulley` or chain-engaging gear features", "two free pneumatic ports",
  "a spring part with one end seated"), a key and a run step that opens the helper's ghost.
- The **context bar** floats beside the selection's screen box and shows only matching actions.
  Right-click and the command palette list the same entries.
- **Ghost suggestions:** while placing or dragging, a matching situation (a shock end seated near
  a pin, a hose end near a port, a hanging end near a connector) shows the ghost and a chip
  ("Enter: fit shock"). Enter or Tab accepts, Esc or carrying on dismisses it.
- **Ghost rendering** reuses placement's preview, with a red tint for impossible fits and
  floating labels (slack, length, band size, gap).

### 3.2a Snapping the helpers' ends (`kb_editor/src/snap.rs`)

The helpers' ends snap with today's ports. Four additions to `snap.rs` come in with the phase that
first needs them:
- **Connector groups** (B5, B6): a connector may name a group. A grouped connector only mates with
  the same group, and an ungrouped one only with ungrouped ones. This keeps a hose end or a
  pneumatic port from seating in a pin hole. It is a new optional `group` on `Conn`, read by
  `candidates`.
- **Slide intervals** (B2, B3): for each pair, the positions along the axis where the two can
  engage, worked out from both connectors' sections and caps. A drag along the axis is clamped to
  the nearest interval, then rounded to the grid step if grid is on. The shock reach search and
  the closing target use the same intervals.
- **Pick by ray distance** (ghost suggestions, §3.2): a target counts as hovered when the cursor
  ray passes within its radius plus a small margin (start at 5 LDU; tune it in the Snap tuning
  window). The nearest one in depth wins.
- **Spin step per connector** (B1, B2, B6): the spin about a round connector's axis is rounded
  to a step set in its data (none for free spin). Sprockets and gears get their tooth phase, and
  ports get the steps their geometry allows.

### 3.3 Fit-between (two-ended telescoping parts)

- **New `Telescope` feature** in `kb_partdata`: two end connectors (ids), the axis, rest length,
  the fully compressed and extended lengths, and the sub-parts with the offsets each one follows
  (body at end A, rod at end B, spring stretched between).
- **Placing:** seat end A by normal snapping. End B then searches ports along the reachable shell
  (stroke range, cone round the axis) and snaps to the best one. The ghost shows the length, or
  red with the shortfall.
- **Mechanism:** connectivity emits a prismatic joint between the two end bodies with stroke
  limits (`limits.rs`). For a spring, the solve gets a soft preference for the rest length
  (decision 14).

### 3.4 Linkage closing and the bridge (`kb_app`, `kb_mech`)

- **Build keeps a solver session.** `ModelView` already builds the mechanism after each edit. A
  `PoseSession` borrows it during a drag: it sets temporary constraints, runs the least-motion
  solve per frame and gives each moved body's pose to the renderer, with no edit until release.
- **Swing-drag:** a dragged part with exactly one pivot joint to a moving body gets a temporary
  revolute about it. The cursor drives its angle (as `drag.rs` does).
- **Closing:** when the free connector comes within snap range of a compatible connector, the
  session adds a *closure target*: a loop-closure constraint between the two connectors. It then
  solves for the least motion of every free coordinate, joint limits included. Green ghost if the
  residual is under tolerance, red with the gap if not.
- **Commit:** on release, every body that moved writes its lines in one command (the parts of a
  body move rigidly). The new contact is found by connectivity on the next rebuild, like any other
  snap.
- **D1 drag-to-pose** is the same session with no closure target: drag a crank in Build and the
  mechanism follows.
- **Keep this pose** (Simulate): the current `poses[body]` are written back as one Build command,
  and Simulate resets to the new rest.

### 3.5 Chain and tread authoring

- **Path:** the hull of the wheels' engagement circles, using the pin-circle radius
  `R = p / (2 sin(π/N))` (`FlexFamily::pin_circle_radius`), with tangents and arcs from
  `kb_connect::ChainPath`. Flipped wheels wrap from outside.
- **Plane checks:** the wheels must be coplanar within the conveyor detector's tolerance, or the
  ghost explains which wheel is off.
- **Links:** `n = round(L / p)`, lowered if more than ½ pitch loose. They are placed by the same
  even spacing as `chain.rs`. *Move wheel to fit* searches each wheel's free slide or half-stud
  offsets for a residual under 0.5 LDU.
- **Family:** the wheels decide it (sprockets name their family; gears take `technic_chain`).
  Where both are possible, a picker in the ghost chooses (3711 or a mix with 3873 carriers).
- **Detection agrees:** a wrapped chain must be found by `conveyors.rs` as one closed loop with no
  problems. That is the main test. Conveyors C5's *Re-seat links* shares the generation code.

### 3.6 Bands

- **Band data** (`data/flex.ron`, kind `Band`): part, unstretched length, largest stretch,
  cross-section. We measure them.
- **Path:** the same hull over `Pulley` grooves (and axles as bare pulleys). It is drawn as a
  swept mesh (§3.1) on the band's cross-section.
- **Coupling:** a belt coupling between the pulleys, from conveyors C6 (non-slip).

### 3.7 Flex axles and hoses

- **Curve:** a cubic Bézier chain from end A to end B, with end tangents along the connector
  axes and handle lengths set for the target length (bisection on the handle scale). User points
  are added as interior control points.
- **Flex axles:** the length snaps to library lengths in `flex.ron` (kind `FlexAxle`, measured).
  The ends are real library end parts posed at the curve's ends; the shaft is the swept subfile.
  Connectivity gets a 1:1 coupling between the two end bodies (`MeshKind::Ratio`, ratio 1).
- **Hoses:** cut to length; the length is shown, not snapped.
- **In Simulate:** the curve is re-fitted from the moving end frames each frame (cost is small:
  tens of points per hose). It is one-way and does not push back.

### 3.8 Pneumatics

- **Data:** a `PneumaticPort` connector kind (position, axis), and `Telescope` features with bore
  area and port roles on cylinders (extend or retract port) and pumps.
- **Valves:** a feature mapping a lever position (from its joint coordinate) to which ports are
  connected.
- **Network** (`kb_connect/src/pneumatics.rs`): hoses join ports into networks, and valves split
  or join them by lever state. Problems: an open port on a network, a cylinder with only one port
  connected.
- **Air model** (`kb_mech/src/pneumatics.rs`, decision 5):
  - per network, mass and volume (hoses, cylinder chambers), pressure `p = m R T / V`;
  - pumps add mass in proportion to their compression stroke;
  - each cylinder gets a velocity driver `v = k (p_ext − p_ret − p_load)`, clamped by its limits;
  - leaks and a vent on the valve's exhaust port.

  It runs each Simulate step. The overlay shows pressure per network.

## 4. Phases

Each phase ships something usable on its own.

| Phase | Ships | Touches | Tests |
|---|---|---|---|
| **B0 — Foundation** | Context bar, action registry, command palette entries; the `Helper` trait; `!KINEBRICK` intent and `GENERATED` blocks (parse, write, regenerate, hash, *Detach*, group select); MPD member write/read for subfiles; swept-mesh renderer slots. First user-visible action: *Detach*/group select on hand-written blocks | `kb_ldraw` (`ast.rs`, `parse.rs`, `write.rs`); `kb_editor` (new `helpers.rs`, `doc.rs`, `ops.rs`, `history.rs`); `kb_mesh` (`scene.rs`, new `sweep.rs`); `kb_render` (`lib.rs` slots for dynamic meshes); `kb_app` (new `actions.rs`, `view.rs`, `view/place.rs` ghosts, `dock.rs` palette) | Round-trip: a file with a block survives save/load byte for byte; a hash mismatch keeps plain parts and warns; undo of a regenerate restores both intent and parts |
| **B1 — Wrap with chain / tread** | Select 2+ wheels, then *Wrap with chain*: ghost with hull path, flip badges, link count, slack, family picker, *Move wheel to fit*. Moving a wheel regenerates the chain | `kb_editor` (new `helpers/chain.rs`); `kb_connect` (`conveyors.rs`: `ChainPath` shared for authoring); `kb_partdata` (`flex.rs`); `kb_app` (`actions.rs`, inspector in `joint_ui.rs`) | 16T+24T wrap is detected by `conveyors.rs` as one closed loop with no problems; 3-wheel hull with one outside tensioner; slack never over ½ pitch; moving a wheel 8 LDU regenerates the chain and it still runs (`chain.rs` test) |
| **B2 — Shocks (fit-between)** | Drop a shock: end B snaps where it reaches, written as pieces at the fitted length; in Simulate it springs back within its stroke. The ghost suggestion when one end is seated | `kb_partdata` (`schema.rs` `Telescope`, `data/parts/*.ron` for the shock parts, `validate.rs`); `kb_editor` (`snap.rs` reach search, new `helpers/telescope.rs`); `kb_connect` (`graph.rs` prismatic between ends); `kb_mech` (`limits.rs`, `solve.rs` rest preference); `kb_app` (`view/place.rs`) | Stroke values match geometry (`validate-data`); a shock between pins 1 stud short of rest fits; out of reach shows red with the gap; a free shock returns to rest in Simulate |
| **B3 — Linkage closing and the bridge** | Swing-drag of hanging parts; snap the free end, the mechanism moves to close, one undo step. D1 drag-to-pose in Build. *Keep this pose* in Simulate | `kb_mech` (`solve.rs` closure targets for a session, `lib.rs` `PoseSession`); `kb_app` (`drag.rs`, `view.rs`, `view/place.rs`, `dock.rs` Simulate toolbar, `motion.rs`); `kb_editor` (`ops.rs` multi-line pose command) | S12's `link_4bar`: closing the coupler from a crank at 0° gives the analytic rocker angle ±0.01°; an unreachable target reports the gap; crank-to-90° drag (D1); *Keep this pose* then reload reproduces the pose |
| **B4 — Rubber bands** | *Add band* on 2+ pulleys or axles: automatic size, picker, stretch warnings, swept band; it drives in Simulate | `data/flex.ron` (band families); `kb_partdata` (`flex.rs`); `kb_editor` (new `helpers/band.rs`); `kb_connect` (conveyors C6 belt coupling); `kb_mesh` (`sweep.rs`) | Two 3736 pulleys couple at the groove ratio; the chosen size is the smallest that fits; an over-stretched band warns |
| **B5 — Flex axles and hoses** | *Connect* two ends: curve with handles, length snap or readout; the flex axle turns both ends 1:1; hoses follow the mechanism | `data/flex.ron` (`FlexAxle`, `Hose`); `kb_editor` (new `helpers/curve.rs`); `kb_connect` (`gears.rs` 1:1 `Ratio`); `kb_mech` (per-step refit hook); `kb_mesh` (`sweep.rs`); `kb_app` (handles in `view.rs`) | The curve leaves both ends along their axes; flex length snaps to a library length; 1:1 coupling turns the far axle; a hose on a moving arm stays attached in Simulate |
| **B6 — Pneumatics** | Ports, hoses between ports (B5's curve), cylinders and pumps (B2's flow), valves, network overlay and problems, lumped air: pump a pump, the cylinder extends | `kb_partdata` (`schema.rs` `PneumaticPort`, valve feature, `data/parts` for cylinders, pumps and valves); `kb_connect` (new `pneumatics.rs`); `kb_mech` (new `pneumatics.rs`, drivers); `kb_app` (`problems.rs`, overlay in `view.rs`) | A pump → valve → cylinder network: strokes extend the cylinder, the other lever position retracts it; an open port is reported; pressure stays bounded and the cylinder stops at its limits |

## 5. Open points (for the phase that reaches them)

- Exact handle-length rule for the hose curve (B5): bisection is enough to start.
- Band cross-sections and stretch ranges need measuring (B4); round and square bands at least.
- Air model constants (B6): the volume per hose LDU, pump displacement, a leak rate. Tune them on
  a hand-built test model.
- S12 changes when B0 lands: §1 helper lines, §3 group select and *Detach*, the context bar.
  S09 changes: §5 adds the MPD subfile; §3.4 adds the flex axle 1:1 coupling.

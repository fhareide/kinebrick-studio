# Plan: one mechanism panel for the selection

Status: **built** 2026-11-11, in four steps (one part, two parts, the motor, the whole model; §2a).
The old controls it covers were taken away the same day (§2b), and the Mechanics pane after
them (§2c). A mock is laid out in Claude Design (canvas
*Mechanism panel*, four artboards: one part, two parts, a motor, nothing selected). Next: §2.

## 1. What and why

What a part accepts is spread over the Selection pane, the four Mechanics tabs, the Play pane,
the timeline, the Checks rows and banners in the view (§3: 87 controls). The panel shows, for
whatever is selected, everything it accepts at once:

- One collapsible section per thing (Joint, Limit, Gears, Drive, Weight, Contacts, Stops, Frame…),
  with a tick box in its header: ticked is on, unticked is off or not set.
- The header says what holds now (*Turns · found*, *−45° … 45°*), and marks what was set by hand
  (*yours*), so a closed section still reads.
- What the selection cannot take is listed below, greyed, with why (*Gears mesh needs two gears*).
- Two parts selected: what is between them (link, limit, loop play, contact). Nothing selected:
  the whole model's switches and a count of what was changed by hand.

## 2a. Built

Decided 2026-11-11: the panel is in the Selection pane, in place of its Weight, Contacts and
Run as motor controls; the Mechanics pane keeps its tabs for now, and an old control goes only
once the panel covers it. Built in steps.

**Step 1, one part** (`mech_panel.rs`; the widget is `kit::Fold` with `kit::Tick`). A section
*Mechanism* between Properties and the links list, one fold for each thing:

| Fold | Ticked | Unticking | Inside |
|---|---|---|---|
| Joint (one for each; a part fixed to another shows that part's joints to other bodies) | connected | `JOINT … none`; ticking again goes back to what was found | kind, the line, loop play, Reset to found (the Connections tab's editor) |
| Limit | a limit holds (dimmed when found by the app: set its ends to change it) | the `LIMIT` line goes | the bar, From and To, Reset to found (the Limits tab's editor) |
| Gear (one for each mesh) | on | the mesh is turned off | found as, ratio, speed, direction, Turn to mesh |
| Drive (a pump: Run as motor) | it has a track that is on | a part's track goes, a motor's is turned off | the speed (one key), Show on Play |
| Weight (gravity on) | Auto or Always | Never | Auto or Always |
| Contacts (contacts on) | in the live contacts | `NOCONTACTS` | what it sets |
| Stop (one for each `CONTACT` pair with its body) | on | the pair goes | |
| Frame | its body is the frame (dimmed when the app chose it) | the app chooses again | |
| Rest (a loose group) | resting | stops resting | |

What does not apply is a grey chip under *Not for this part*, with the reason on hover. Ticking
Drive adds the track without starting play (the script's `drive` plays). Not in step 1: adding a
stop (it takes two parts: step 2), ratios, chains and cams (still rows in the links list under
the panel), the More menu's Fix to the frame.

Checked in the window at 2560 × 1440 on Spur gears and Tripped ratchet: a gear, a pawl with
weight, a frame part; ticking Limit, Drive and Frame, a joint's kind chosen in its fold. Only
Windows was run.

**Step 2, two parts** (`mech_panel::pair`). A section *Between them* under the card of the two:

| Fold | Shown when | Ticked | Ticking or unticking |
|---|---|---|---|
| Joint | a joint is between them, or was taken away; or they are fixed to each other | connected | as for one part |
| Gear | a mesh is between them, on or off | on | as for one part |
| Joint or Gear, unticked, *None. Suggested: …* | nothing links them | | ticking makes the link `connect_to::propose` suggests; other kinds stay in the Mechanics pane |
| Link (no tick) | a ratio, a chain or a cam is between them | | Show in Mechanics |
| Limit | one's body turns or slides on the other's | a limit holds | ticking adds a quarter turn each way (20 LDU) |
| Stop | they are in two bodies | a `CONTACT` line names the two bodies | adds or removes it |

What does not apply is a grey chip under *Not for these two*. The Weight and Contacts rows for
the selection stay under it. Not in step 2: loop play has no fold of its own (it is inside the
Joint fold when the joint closes a loop); making a link of a chosen kind (the Mechanics pane's
New link card).

Checked in the window at 2560 × 1440: two gears in mesh, an axle and its beam (Limit ticked), a
pawl and its wheel (Stop ticked; no link, rigid suggested). Only Windows was run.

**Step 3, the motor** (`mech_panel::motor`, first among the one-part folds):

| Fold | For | Ticked | Inside |
|---|---|---|---|
| Run | a motor with no controller | its track is on (ticking makes one at full speed) | speed as a share of its rated rpm (of full power with Real motors), Show on Play |
| Run | a motor a controller runs | the controller is not at off | the controller's setting |
| Real motors | a motor | on, for the whole model | the power unit, this motor's rpm, torque, current and voltage |
| Controller | a battery box or a regulator | not at off (ticking: forward) | Reverse / Off / Forward, or the dial's steps |

Real motors and the controllers' settings stay session only, and the fold says so. Checked in
the window: Motor compressor (Real motors ticked: the power unit and the readings show) and
Battery box and motor (the box switched to forward from the motor's Run fold). Only Windows was
run.

**Step 4, the whole model** (`mech_panel::model`). With nothing selected the pane is titled
*The model* and has a fold for each of the model's switches: Gravity, Contacts (needs Gravity),
Gear teeth (needs both), Collision check, Floor (needs wheels) and, with motors, Real motors. A
switch that needs another first has a dimmed box that cannot be ticked, and says what it needs
inside. *Set by hand* (no tick) counts the model's overrides by kind, with Show in Mechanics.
Before the model has a mechanism the pane says *Click a part to inspect it* as it did.

Checked in the window: Tripped ratchet (three switches on, 3 changes), Spur gears (Gravity then
Contacts ticked from the pane; Gear teeth unlocked by them), Motor compressor (Real motors
listed). Only Windows was run.

## 2b. The old controls taken away (2026-11-11)

Each thing is now set in one place. Where a control was, a line says where it is, with **Show**
(`mech_panel::moved`), which opens the Selection pane; for the model's switches it clears the
selection too (`UiActions::show_model`, in any mode).

| Was | Now |
|---|---|
| Physics tab, Simulation: Gravity, Contacts, Gear teeth catch pawls, Check for collisions while playing, On the floor | the line says which are on; set in the Selection pane with nothing selected. Find cams and the *Put on the floor* offer stay |
| Physics tab: Ideal speed / Real motors, Power | the Real motors fold; the tab keeps every motor's readings while it is on |
| Physics tab, Weight and contacts per part: the rows for the selection | the Weight and Contacts folds (the rows in the Selection pane for several parts); the counts with *Select them* stay |
| Limits tab: the selected part's *Add a limit* card | the Limit fold |
| Limits tab, Stops: Add stop | the Stop fold with two parts selected; the list with Remove stays |
| Selection pane, More: Make this the frame, Reset frame, Rest on what is under it, Stop resting | the Frame and Rest folds; Fix to the frame and Undo stay |
| Selection pane: the Limit row in Properties | the Limit fold |
| Selection pane, Mechanics: every link's row | joints and meshes are folds; the rest is *Other links* |

Kept, because the panel does not cover them: the Connections tab (its editor is what the Joint
and Gear folds show; Slides along…, ratios, friction, cams, new links of a chosen kind), the
Limits tab's list over the whole model, the Physics tab's What is simulated, the Checks tab, the
Checks tab's own collision switch, the Play pane.

## 2c. The Mechanics pane taken away (2026-11-11)

Everything the Mechanics pane's four tabs held is in the Selection pane, and the pane is gone
from both workspaces (a saved layout drops it).

- **A part's other links** are folds too (`mech_panel::other_fold`): *Fixed* (what it is rigid
  with, Show body), *Ratio*, *Chain*, *Cam*, each holding the details the Connections tab showed.
- **Two parts with no link**: the unticked fold holds the Connections tab's new-link choices
  (the suggestion, Rigid, Turns, Slides, Turns and slides, Slides along…, Gears mesh, Fixed
  ratio, Driven by friction).
- **In the view**, under the selection's folds: Markers (`C`), Body, Close parts only, and the
  details of the link whose marker was clicked (`mechanics_ui::view_bar`, `link_detail`). The
  markers show while the Selection pane does.
- **The model**, under the selection and alone with nothing selected (`mech_panel::model`): the
  switches and Set by hand, then *Lists*: **Links** (the Connections tab's list, scope, kind
  chips and search), **Limits** (the Limits tab), **What is simulated** (the Physics tab),
  **Checks** (the Checks tab, with its problem count in the header). The tabs' own code draws
  inside the folds.
- What opened a tab opens its fold and scrolls it into sight (`kit::open_fold`;
  `mechanics_ui::set_tab` and the script's `mechtab:` keep their names). The limit handles in
  the view work while the Limits fold or a part's Limit fold is open.
- Gone with the pane: the Selection pane's *Other links* list and *Show in Mechanics* button
  (the right-click entry is *Show its links*), and the lines that pointed from the old places.

Checked in the window at 2560 × 1440: one part, two parts with no link (the new-link choices),
nothing selected, each list fold opened by `mechtab:`, the markers on. Only Windows was run.
`docs/plans/mechanics-pane.md` describes the pane as it was.

## 2d. A cam switched off came back (2026-11-11)

Found from a user's question. Switching a cam off never held for a cam the model saves: the
writer puts out one line for a pair, the later one winning, and the saved `CAM a b` line came
after `CAM a b off`, so the off was dropped and the cam was measured again. Now the `off` line is
written alone for such a pair; `connect_to::with_cam` is the one place a cam is switched (off:
the `off` line; on: a saved cam again), used by the Cam fold's tick, the details' buttons and the
rows in What is simulated. **Remove** on a saved cam that measures to nothing takes out every
line for the two bodies, either way round, and leaves the cam off. **Find cams** skips a cam
already saved or switched off by its bodies, not by the exact parts.

The Cam fold has a tick (unticked: off, tagged *yours*). Checked in the window on the Cam
example: unticked, the fold stays and reads *turned off*; after Find cams it is still off.

## 2e. Fixed gets a tick (2026-11-11)

A part's *Fixed* fold stood for every part it is rigid with and had no tick, so nothing on it
said how to take a rigid link away. Each part it is fixed to now has its own fold
(`mech_panel::fixed_fold`): unticked, the two are not connected (the fold becomes the unticked
*Joint* of a link taken away); inside are the kinds and *Slides along…*. Past six parts it is
one fold with the list inside, as before. Checked on Spur gears' 24-tooth gear. Windows only.

## 2f. An open fold keeps its link marked (2026-11-11)

The view is drawn before the Selection pane, so a fold's mark in the view (axis and ring) only
flashed. The pane keeps its mark for the view's next frame (`joint_ui::Hover::keep`), and a
link's fold clicked open keeps the mark while it stays open (`mech_panel::mark`; the one
clicked last where several are open).

## 2. Open

- The pane is long with a part selected: the model's section is under the part's. Whether the
  model's lists should be a tab of their own.
- The folds inside *What is simulated* and *Checks* are the old tabs' plain egui, not yet the kit's.
- A slip clutch's lock and a pair passing through are set in *What is simulated*, not yet by a
  tick on the part's own fold.

- Two joints to parts of the same name read alike in their headers (hovering one lights its
  partner in the view).
- A fold's open state is kept for the session, not saved.
- Whether Limits and Checks stay tabs of their own (lists over the whole model) with the panel
  showing the selection's share.
- Real motors and the power unit are session only today; a tick box that is not saved may surprise.

## 3. Inventory (2026-11-11, from the code)

What a user can set that changes the simulation, where it is now, and what it is saved as
(`!KINEBRICK` lines unless said).

| What | Applies to | Where now | Saved as |
|---|---|---|---|
| Weight: Auto / Always / Never | each selected part's body (Gravity on) | Selection pane; Physics tab list | `WEIGHT` |
| Contacts: On / Off | selected parts (Contacts on) | Selection pane; Physics tab list | `NOCONTACTS` |
| Run as motor | a fitted pump | Selection pane | `TRACK pump=` |
| Make this the frame / Reset frame | a part's body | Selection pane, More menu | `GROUND` |
| Fix to the frame | a part | Selection pane, More menu | `JOINT kind=rigid` |
| Rest on what is under it / Stop resting | a loose group | Selection pane, More menu | `REST` |
| Joint kind: Rigid / Turns / Slides / Turns and slides / Not connected; About (axis); Reset to found | a pair of parts | Mechanics, Connections | `JOINT` |
| Slides along… (guides, axis, turns as it slides) | a part and picked guides | Mechanics, Connections | `JOINT`, `COLLIDE` |
| New link (suggested, by kind, Gears mesh, Fixed ratio, Driven by friction) | two parts | Mechanics, Connections; context bar | `JOINT`, `MESH`, `RATIO` |
| Limit: add, From / To, free, Reset to found, drag the ends | a moving joint | Mechanics, Limits; Connections; drive-mode popup | `LIMIT` |
| Play | a joint that closes a loop | Mechanics, Connections | `PLAY` |
| Gear mesh: Turn off / on; Turn to mesh | a gear pair | Mechanics, Connections; Physics, Gears | `MESH on=false`; part lines |
| Friction drive off | a friction pair | Mechanics, Physics | `MESH on=false` |
| Fixed ratio: Remove | a ratio pair | Mechanics, Connections | `RATIO` |
| Slip clutch locked | a clutch gear | Mechanics, Physics | `CLUTCH locked` |
| Cam: off / on, Remove, Find cams, Set cam driver | a cam pair; the model | Mechanics, Connections and Physics | `CAM` |
| Stops: Add / Remove | two parts of different bodies | Mechanics, Limits | `CONTACT` |
| Pass through each other | a pair that touched | Mechanics, Physics; held-back note; view banner | `CONTACT off` |
| Gravity, Contacts, Gear teeth catch pawls | the model | Mechanics, Physics | `GRAVITY`, `CONTACTS`, `TEETH` |
| Check for collisions while playing | the model | Mechanics, Physics and Checks | `INTERFERENCE` |
| On the floor | a model with wheels | Mechanics, Physics | `FLOOR` |
| Ideal speed / Real motors; Power | the model's motors | Mechanics, Physics | session only (`POWER` is read) |
| Motor and part tracks: knob, + Play selected, Stop all | a motor, a body that turns or slides, a pump | Play pane | `TRACK rate=` |
| Timeline keys, track on/off, length, loop | a track | Play pane, Advanced | `TIMELINE`, `TRACK keys=` |
| Controller: Reverse / Off / Forward, dial | a battery box or regulator | Play pane; handles in the view | session only |
| Drive anyway; Move off the dead point; Ignore and drive on | the model; a binding linkage; a colliding pair | view banner | session only |
| Drive mode drag (gearbox lever, valve, pump, shock) | the dragged body | the view (D) | pose only |
| Keep this pose | the model | view badge, Play pane, timeline (P) | part lines |
| Leave apart / Apply; Accept, Skip; Join | a near miss | Mechanics, Checks | `NOSNAP`, part lines, `JOINT` |
| Helpers: shock, band, string, chain, flexible axle, hose, tube, cable; hold X to relax | their parts (Build) | context bar, right-click, keys | `SPRING`, `BAND`, `STRING`, `FLEX`, `CURVE` |

Not in the UI: an ideal driver on any body (`drive` in scripts), gravity's direction (`GRAVITY dir=`).

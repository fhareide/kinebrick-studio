# Plan: Edit connections mode

Status: **decisions settled in a design review (2026-10-28); M0–M5 built (2026-10-28)** on branch
`connections-mode`.

**As built:**
- **M0:** `connection_lines` leaves out a joint or mesh whose line would read back as another
  copy's pair (a part outside a repeated submodel links to its nearest copy only) and returns
  them; the app says why and suggests *Make unique*. Two lines on one pair keep the later, and
  reading keeps one override per pair.
- **M1:** *Edit connectors* and *View › Connector editor* need Developer mode (the menu entry also
  shows while the editor is open, to leave it).
- **M2/M3:** `links.rs`: `links()` (the badges of a part, tested on a small graph), drawing,
  the menus and the new-link popup. `ModelView::links` holds the focus and the open menu; picks in
  the mode come back through `App::links_pick`. `apply_view` ghosts all but the focus and its
  partners. In the mode, part drags, Build keys, gizmo handles and the right-click menu are off;
  the keys bar lists the mode's clicks. Menus stay inside the view.
- **Simulate:** a change pauses the run, and the rebuild starts the mechanism again from the
  start pose (not the pose reached, as decided: carrying the mechanism's state across a rebuild is
  not done yet). The Connections note says so.
- **M4:** `joint_ui::panel` is sentences (`sentence`), with *Edit connections*, *Undo* and the
  frame buttons; *Connect to…* and its pick and banner are gone.
- **M5:** help topic `edit-connections` with its clip (`gears.ldr`: the gear's links, its mesh
  menu, the lock's menu), the Selection pane and Problems pages updated, and scripted actions
  `links`, `links:off`, `linkmenu:N`.
- **Not checked by hand:** clicking badges and parts with the mouse in the window (the clip opens
  menus by script), and the mode in Simulate. Builds on the connection editor
(`joint-editor.md`, J0–J3): overrides, `ModelView::set_connections`, `joint_ui::propose`. Specs:
S04 §7 (overrides), S12 (editor).

Making connections by hand meant a list of drop-downs in the part inspector, with no picture of
which part was which. This plan moves editing into the view: pick a part and its links are drawn
on the model, with a menu on each that says what it is and why.

## Decisions

- **Mode, not pane.** *Edit connections* is a viewport mode like Drive: an icon in the view's tool
  strip, the `C` key (`Cmd::EditConnections`, rebindable), *Edit connections* on a part's
  right-click menu (focuses that part) and a button in the Connections section. Esc leaves.
- **Build and Simulate.** In Simulate a change pauses the run and rebuilds the mechanism from the
  pose it reached; Play carries on, Reset goes back to the start.
- **Drawing.** The focused part and its partners stay solid, the rest fades. Each moving link
  (turns, slides, turns and slides, gear mesh, ratio, chain) and each removed one gets a badge at
  its contact point, an arrow to the partner and, for a moving kind, its axis as a line. Rigid
  partners share one lock badge on the part ("rigid with 13 parts"). Edited links are drawn in the
  warning colour.
- **Clicks.** A click (or right-click) on a badge or a linked partner opens the link's menu. A
  double-click on any part focuses it. A click on a faded part not linked to the focused one
  opens the new-link popup.
- **Link menu:** why it was found (from the joint's contacts or the mesh geometry), the kinds
  each with a line on what they mean, the axis choice when the kind needs one, *Reset* (back to
  what was found) and *Remove* (not connected). For gears: the ratio, spur / bevel / tilted, a
  tooth-on-tooth warning, and on / off. The rigid badge's menu lists the parts and splits one off.
- **New-link popup:** the proposal first (`propose`), then every kind, each explained. Two gears
  also get *Mesh* and *Fixed ratio*. Parts that don't touch get every choice with a warning that
  the link is asserted by hand. This replaces *Connect to…*.
- **Side panel.** The Connections section becomes sentences ("Turns on Axle 4", "Meshes with
  24T gear, 1 : 1.2", "Rigid with 13 parts"), edited ones marked, with *Edit connections*,
  *Undo* and the frame buttons. The drop-downs go.
- **Show body** (added after M4): the focused part's whole body stays in colour, with the links
  that merged it drawn as a tree from a root part (`ConnectivityGraph::body_tree`). The Connections
  section gives the part's route link by link, including locks with no rigid joint (two pins
  through two beams), and how the body reaches the frame. Clicks trace another part.
- **Connector editor** (*Edit connectors* in the inspector, *Connector editor* in the View menu)
  shows only in Developer mode.

## Phases

- **M0** Duplicate rows: a pair that is both removed and forced showed two rows with one widget
  ID. One override per pair, one row per partner.
- **M1** Connector editor behind Developer mode.
- **M2** The mode: entering and leaving, fading, badges, arrows, axes, rigid group, double-click
  focus.
- **M3** Link menus and the new-link popup; Simulate pauses and rebuilds on a change.
- **M4** The Connections section as a summary.
- **M5** Help topic, `.help()` links, a clip; checked in the app.

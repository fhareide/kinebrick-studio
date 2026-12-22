# Mechanics pane: connections, limits and checks in one place

> Superseded 2026-11-11: the pane's tabs are folds in the Selection pane ([mechanism-panel](mechanism-panel.md), §2c). What follows is the pane as it was.

Status: **design agreed** 2026-11-07, mockup signed off
(`docs/plans/mockups/mechanics-pane.html`). All three phases built.

## Why

Connections, limits and placement checks were spread over many places: the Edit connections mode
(`C`) with a floating menu at the click, which covered the parts; the Selection pane's Connections
section; the Limits pane; the Mechanism pane's Stops & limits; the Drive-mode limit popup; the
Model pane's Problems and Placement check; and the Mechanism pane's interference check. You
couldn't look at connections without the mode, and limits could only be set on some joints.

## The design

One docked **Mechanics** pane (right, tabbed with Selection) with three tabs. The view only shows
markers, fans and handles. Details are always in the pane, never over the parts.

### Connections

- With markers on, every moving link has a small marker in the view, coloured by kind: blue
  turn, green slide, orange gear/chain, purple ratio, pink cam, grey rigid, red ring for removed.
  The selected part's links are full badges.
- `C` shows the markers and brings the tab up; `C` or `Esc` hides them; another tab or closing
  the pane hides them too. Opening the tab doesn't show them (its Markers button does), so
  looking at the list leaves the view as it is.
- Clicking a marker selects that link, and its details show in the pane. Clicking a part selects
  the part, and the list follows the selection. Clicking never makes anything.
- The list shows the selected parts' links. **All** shows every moving link. It filters by kind
  (removed links are hidden at first) and has a search box.
- There are two ways to make a new link. Select two unlinked parts, and the pane offers the
  suggestion first. Or click a free marker, then a part. One choice makes one link. That link is
  then selected, with a note and Undo. Nothing more is added until two parts are picked again.
- Connect (`S`) stays the tool that moves parts to join them.

### Limits

- The tab lists every limit in the model:
  - Yours are bold. Found ones are grey with their source.
  - Editing a found one makes it yours, and **Reset** goes back.
- Kinds you can set limits on:
  - turn angle;
  - slide distance;
  - spring and pneumatic stroke;
  - string length, drum turns and hanging-load depth.
- Three ways to set a limit, all available:
  - drag the end handles on the fan or bar in the view;
  - type From/To, or tick **free**;
  - in Drive mode, **Limit here: Lower / Upper / Clear** in the Drive banner. This also opens
    the joint in the tab.

### Checks

- One list: placement (parts slightly off), collisions over a cycle, problems, and overlap.
- **Run checks** runs them on demand, with a **while playing** option. Cheap checks rerun after
  each edit.
- Selecting a row shows it in the view. Placement steps through Before/After with Fix, Skip and
  Join as it is.

### Old places removed

These go: the Limits pane, the Mechanism pane's Stops & limits, the Model pane's Problems and
Placement check, and the Selection pane's Connections section. Selection keeps a one-line
Mechanics summary with **Show in Mechanics**.

## Phases

Each phase is built, tested and committed.

1. **Mechanics pane with Connections.**
   - Markers on every link.
   - Details in the pane, not floating.
   - Clicks select; two parts offer a new link; a made link is selected.
   - The Limits pane becomes the Limits tab. Saved layouts with Limits open Mechanics.
2. **Limits tab.**
   - Found and yours, grouped, with From/To/free and Reset to found.
   - New kinds: stroke, string, drum and load.
   - "Limit here" in the Drive banner.
3. **Checks tab, and the old places removed.** Selection keeps a summary.

## Notes

- The markers come from `links::model_links`, one pass over the graph, so models of a few
  thousand parts stay quick. Rigid groups get no dots.
- The tab's state (which tab, filters) is UI state in egui memory. It is not saved.
- Markers on is still the `Links` mode (`modes.rs`), so entering another mode (Drive, a tool)
  hides them, as before.

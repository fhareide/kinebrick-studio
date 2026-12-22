# Plan: the Parts pane and the menus on the style guide

Status: **signed off (2026-11-07); phases 1–5 built.** The user said yes to all four new
behaviours: right-click menus in Simulate and with nothing selected, greyed actions with a reason
in the palette, toasts at the top right, and the slimmer context bar.

Design: the Claude Design canvas *Kinebrick side panes*
(https://claude.ai/artifact/4EAhAvwCGCPronwmrqMPYP, private), row "Parts pane and menus": the
boards **Parts pane**, **Menus** and **View**. The rules they follow are in `docs/style-guide.md`;
the kit they build on is in `docs/plans/pane-kit.md`.

## What changes

**Parts pane** (`parts_ui.rs`, `parts_bodies.rs`)
- Today: egui collapsing headers and selectable labels; the eye and a `!` on the left; every row is
  drawn each frame inside a plain `ScrollArea` (GBC-Tower-II: 45 945 parts).
- New:
  - **File and Bodies** become a segmented control. The search field gets an icon and a clear
    button.
  - **One tree row widget** in the kit (`kit::TreeRow`): 24 tall, 14 indent, a chevron column, a
    name cut with "…", a trailing count or text, a warn triangle, and the eye on the right. The eye
    shows on hover, always when hidden (eye-slash), and dim when partly hidden.
  - **Groups**: steps and helpers in 600 with a count. Submodels in italics with a cube icon and
    their copy count. Helpers get their kind's icon.
  - **Virtual scrolling**: the open tree is flattened into a row list, cached until the model, the
    open set or the search changes, and drawn with `show_rows`. Open and closed state moves from
    egui's collapsing state to our own set, so "open the selection's step and scroll to it" keeps
    working.
  - **Search**: a flat list of matches with where each sits (Step 2 › *lifter*), the match marked,
    and a count.
  - **Bodies**:
    - Each body carries the kind dot of the link that holds it, with the first link on the right.
    - The hierarchy is shown by indent.
    - "Not connected" and "No connector data" move under a *Need a look* header.
    - A summary line ("225 bodies · 859 parts · 6 need a look").
  - **Add step** becomes a ghost button. A footer hint says where new parts go.

**Menus** (menu bar in `main.rs`, `view_menu`, `window_menu`; `actions.rs`)
- **One menu look** for every egui menu and popup: card fill, radius 6, 26 rows, hover
  `raised_hover`, separators in `border_weak`. It is set once in `theme::install` (menu and popup
  visuals, button padding and spacing), plus a kit `menu_item` with an icon column, a right-aligned
  mono shortcut, a check or radio, and a submenu `›`, and `menu_header` for caps group titles.
- **Menu bar**:
  - Icons on the main items (New, Open, Save, Undo, Redo, Settings).
  - Open recent shows each file's folder weak and missing files greyed.
  - Window gets a "Panes · Simulate" header and a Layouts group.
  - Edit's Undo keeps naming what it undoes.
  - Disabled items get a tooltip saying why.
- **Right-click menu**:
  - Grouped: connect and helpers, select, model edits, then Delete in the error tone.
  - A caps header names what was clicked.
  - An "All actions… Ctrl+K" row at the end.
  - This needs a `group` on each action in `actions::available`.
  - Also offered in Simulate (Drive, Hide, Show in Mechanics) and with nothing selected (Paste,
    Show hidden, Frame all). The empty-selection and Simulate menus are new behaviour, flagged
    below.
- **Context bar**:
  - At most 5 items: the three likeliest actions as words with key caps, Duplicate and Delete as
    icons, then `⋯`, which opens the right-click menu.
  - It keeps its side of the selection and stays clear of the move handles, as now.
- **Action palette (Ctrl+K)**:
  - 460 wide, a 40-tall field, results in the menu look with matches marked.
  - ↑ ↓ choose, Enter runs, a key-hint footer.
  - Actions that don't fit the selection show greyed with why ("select a chain").
  - This needs `available` to report the unavailable actions with a reason.

**View** (`gizmo.rs` toolbar, `viewport_menus` in `main.rs`, toasts and banners)
- **Tool strip**: 28 icon buttons on the overlay, dividers between groups, the active tool in
  `accent_bg`. Tooltips carry the name, a key cap and one line. Grid shows `▾` and opens a popover
  in the menu look.
- **Overlays** says how many are on ("Overlays · 3"), with caps headers (Always, Build, Simulate,
  Parts).
- **View** is grouped: Look, Detail as a segmented control, Background swatches, hiding.
- **Toast**: top right, card fill, with Undo when there is one. Today it is centred, outlined in
  warn, and lasts 6 s. **Mode banner and frame** share the mode colour; **status** stays top
  centre.

## Phases

Each phase is its own commit (or a few), with help updated in the same commit.

1. **Parts pane.**
   - Do this first: it is self-contained, and it is the one with a speed win on big models.
   - The tree row widget, the flattened row list with `show_rows`, the File and Bodies views,
     search results, and the empty states.
   - Built: on GBC-Tower-II (45 945 parts) the Bodies view's UI pass fell from 136 ms to 8.8 ms a
     frame, and the File view's from 1.64 ms to 1.44 ms.
1b. **Part colours and thumbnails in the tree** (asked for after sign-off; the board **Parts pane ·
   colours and thumbnails**). The user picked **A, swatch only**, and it is built: a 10-point
   swatch before each part row in the File, Bodies and search lists. Thumbnails (B and C) stay
   below as the way to add them later.
   - Options: A, compact 24-point rows with a 10-point swatch of the LDraw colour; B, 32-point
     rows with a 28-point thumbnail (the colour's name in the tooltip); C, two-line 44-point rows
     with a 40-point thumbnail, then a swatch, the colour's name and the part number. The row size
     could be a choice in the pane's `⋯` menu, kept per workspace.
   - A swatch costs nothing: the colour is on the line. Transparent colours show a checker; a
     hidden part's swatch or thumbnail dims; a helper takes its parts' colour; steps and submodels
     keep their icons and get no swatch.
   - Thumbnails reuse the palette's: `thumbs::Thumbs`, a worker with its own renderer on the
     window's device that renders each part's Low LOD mesh (via `MeshCache::get_transient`) in its
     colour into 64-pixel tiles, cached as PNGs in `cache_dir()/thumbs` and keyed by part, colour
     and angle. The tree asks only for the rows `show_rows` draws, so a few thousand rows (or the
     Tower's 45 945) cost only the twenty or so on screen. Until a tile comes, the row shows a
     dot of the colour.
   - `Thumbs::want` replaces the list it was last given, so the palette and the tree must ask
     together: one list per frame, the tree's rows and the palette's tiles, with textures held in
     one shared map instead of in `PaletteUi`.
2. **The menu look and the menu bar.**
   - Global menu and popup visuals in `theme::install`, `kit::menu_item` and `kit::menu_header`.
   - The menu bar menus, View and Window.
   - The View and Overlays dropdowns come along, since they share the code.
   - Built: `kit::MenuItem` (icon column, check, radio, weak text, key, submenu `›`, a reason
     when greyed), `menu_header`, `menu_sep` and `menu_setup`; `window_fill` is now `card`, so
     menus, popups and tooltips are cards (dialogs and tool windows get `panel` back: phase 5). The View and
     Overlays dropdowns stay open while toggles are clicked, and Overlays counts what is on.
3. **Right-click menu, context bar and palette.**
   - Action groups and reasons in `actions.rs`, the grouped right-click menu, the slimmer context
     bar, and the palette with keyboard choosing.
   - Built: `actions::catalog` lists every Build action with its `Group` and, when it doesn't
     fit, why; `available` keeps the ones that fit. The right-click menu has a header, groups and
     All actions…, plus its own menus with nothing selected and in Simulate (`sim_menu`). The
     context bar shows three actions with their first key, Duplicate and Delete as icons, and
     `⋯`. The palette lists everything (greyed with why), with ↑ ↓ and Enter.
4. **The view's tool strip, Grid popover, toasts and banners.**
   - Built: 28-point strip buttons (`raised_hover`, the tool in `accent_bg` with an accent icon),
     line dividers, the Grid button with `▾` opening a menu-look panel that stays open while
     the custom steps are typed, and the toast as a card at the top right under the frame-time
     box. Not done: an Undo button in the toast (the message doesn't say whether it came from an
     edit), and the mode banner and frame colours, which already match (drive mode).
5. **Dialogs sweep** (optional, after sign-off of 1–4).
   - Button order and verbs in the modals: Unsaved changes, Make submodel, Save, Recover, Settings,
     Resolve missing parts.
   - Built: `kit::dialog_frame` (`panel`, radius 8, border, shadow, 16 margin), `dialog_title`
     (15/600) and `DialogButtons` (an optional ghost on the left; Cancel as a ghost, then the
     primary named by its verb, right-aligned; Enter confirms unless the primary is danger, Esc
     cancels). Unsaved changes asks "Discard unsaved changes?" with a danger primary that Enter
     doesn't press; Save asks "Save the model?" or "Save the placement fixes?"; Save layout is a
     modal like them. Settings and Resolve missing parts leave Enter to their fields. Tool windows
     (Manual, Render, Snap tuning, Thumbnail angle, Report a problem, the crash notice) get
     `kit::window_frame`; the crash notice and the recovery note put Dismiss or Delete the copy on
     the left and the main action last.

## How each phase is checked

- `cargo clippy -p kb_app --all-targets` with no new warnings; `cargo test -p kb_app`.
- **Screenshots** with `--ui-screenshot` on CardanLift and GBC-Tower-II, compared with the boards.
  New script actions make the menus shootable:
  - `menu:File` (opens a menu-bar menu),
  - `context-menu` (the right-click menu at the selection),
  - `palette:<text>`,
  - `parts:search:<text>`.
- **Speed**, phase 1: `--bench` UI pass time on GBC-Tower-II with the Parts pane in front, File
  view with every step open, before and after. Expected: from every row each frame to only the
  visible ones. The pane-kit numbers were 2.4–2.7 ms for the whole UI pass with the Selection or
  Mechanics pane in front.
- **By hand** in the release build:
  - Click, Shift-range and Ctrl-toggle in the tree.
  - Hide and show from the eye.
  - Select in the view and see the row scroll in.
  - Every menu item still does what it did, keyboard shortcuts unchanged.
  - Esc closes menus and the palette.
- Help (`data/help/help.ron`) updated where wording or controls change: parts-pane, the actions
  topic, the view and overlay topics.

## Risks

- **Tree state.** Moving from egui's collapsing state to our own open set must keep the current
  behaviour: steps open by default, submodels and helpers closed, and the selection's step opening.
  Saved layouts don't hold tree state, so no migration.
- **Shift-range selection** today walks the drawn rows. With `show_rows` it must walk the flattened
  list instead; that is simpler, but it needs a test.
- **egui menus** position and close submenus themselves. We restyle through `Style` and draw our own
  item rows inside, rather than replacing egui's menu code. Keyboard focus inside menus is limited in
  egui 0.37 (no arrow-key walking in the menu bar). The palette gets its own arrow keys.
- **New behaviour** (all agreed at sign-off): a right-click menu in Simulate and with
  nothing selected; greyed "not for this selection" actions in the palette; the toast moving to the
  top right; Hide in the right-click menu.
- **The toast** must not cover the FPS readout or the View and Overlays buttons. It sits left of
  them, as on the View board.
- **Other sessions** touch `main.rs` often. Each phase keeps its `main.rs` hunks small (call sites)
  and puts the code in `parts_ui.rs`, `actions.rs`, `gizmo.rs` and `kit.rs`.
- **Platforms**: all of this is egui-drawn, so macOS and Linux look the same. Only Windows is tested
  here.

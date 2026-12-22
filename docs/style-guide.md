# Kinebrick Studio style guide

The look of the whole app: tokens, type, spacing, icons, components, and where each goes. The
reference designs are on the Claude Design canvas *Kinebrick side panes*
(https://claude.ai/artifact/4EAhAvwCGCPronwmrqMPYP, private: the boards "Style guide · tokens and
components" and "Style guide · rules", with every pane and menu mocked up). In code the tokens are
`crates/kb_app/src/theme.rs` and the components `crates/kb_app/src/kit.rs`. A surface that needs
something new adds it to the kit first; how the kit was built and measured is in
`docs/plans/pane-kit.md`.

## Principles

- **The model is the subject.** Chrome stays dark and quiet. Colour means something: accent is the
  one thing to do, kind colours are links, tones are status.
- **One primary action** per pane section, menu or dialog. The rest are secondary, ghost or icons.
- **Same thing, same look.** A part row looks the same in the Parts tree, a menu and search
  results. A link has its kind colour everywhere: view marker, list dot, Selection pane, Bodies tree.
- **Keys on show.** An action with a key shows it in a key cap: menus, tooltips, buttons, keys bar.
- **Fast on big models.** Lists past a few hundred rows draw only what is on screen
  (`ScrollArea::show_rows`), and are never laid out by taffy (taffy is for pane structure only).
- **Debug output only in developer mode** (`kit::dev_block`).

## Tokens (`theme.rs`)

| Group | Tokens |
|---|---|
| Surfaces | `bg #161616` (menu bar, status bar, tab strips), `panel #1f1f1f` (panes), `card #252525` (cards, popups), `raised #2a2a2a` (hover row, secondary button), `raised_hover #343434` (menu item hover), `sunken #141414` (fields, segmented track), `border_weak #303030`, `border #363636` |
| Text | `text #e6e6e1`, `text_weak #9d9d96`, `text_faint #6f6f69` (disabled, hidden rows, empty-state icons) |
| Accent | `accent #b6f24e`, `accent_hover #ccff7a`, `accent_bg #2f3a1d` (selected row, active tool), `accent_dim #4d6a24` (selected card outline, search match), `on_accent #141414` |
| Tones | ok `#8ce08c` / `ok_bg #1d2a1d` / `ok_line #2f4a2f`; warn `#f5b841` / `warn_bg #2a2416` / `warn_line #4a3a17`; error `#ff6a5c` / `error_bg #2e1c1a` / `error_line #5a2a24` |
| Link kinds `K` | turn `#4f9cf0`, slide `#4cc38a`, gear/chain `#f0a04f`, ratio `#b48cf2`, cam `#ef7fb4`, rigid `#8a929c`, removed `#e5534b` (a ring) |
| Overlay | view overlays on `overlay_bg` with `border`, radius 6 |

**Type** (`theme::size`): title 15/600, heading 14/600, body 13, label 12, small 11.5, caps 11/600
+6% tracking, mono 12 (JetBrains Mono, for numbers that line up). Inter for everything else.

**Spacing** (`theme::space`): 4, 6, 8, 12, 16. Pane padding 12, sections 14 apart, inside a card
6–8, rows 1 apart. A pane's title row has 8 above it and 4 between the name and its subtitle. Controls 24 (small) and 28. **Radii** (`theme::radius`): tag 3, control 4,
note 5, card 6, dialogs 8, chips are pills.

**Icons**: Phosphor regular from the vendored font (`kit::icon`): 16 in buttons and menus, 14 in
rows, 24 in empty states. Colour `icon #c9c9c3`, white on hover, accent when on. One meaning, one
icon (eye shows or hides, cube a body or submodel, link a connection, warning a problem, trash
deletes). An icon stands alone only with a tooltip.

## Components (`kit.rs`)

Title, section header (caps with a count), card, note (ok, warn, error, with an optional action),
buttons (primary, secondary, ghost, danger, toggle; icon and key cap), icon button, chip (filter or
status), segmented control, list row (`Row`: dot, one line cut with "…", trailing value or tag),
two-line row (`row2`), option (radio with its meaning), search field, property grid (`props`),
action bar (`bar`), chip row (`chips`), empty state, footer hint, dev block, fold (`Fold`: a card
whose 30-point header opens it, with a caret, a tick box that switches its subject on and off, a
title, what holds now at the right in grey, and a *yours* tag for a value set by hand).

## Surfaces

### The app frame
Menu bar 28 and status bar 22 on `bg`; dock tabs body 13 in text_weak, the front tab in text with a
2 px accent line under it; panes on `panel` with 12 padding and a title row. In the view, overlays
float in the corners; nothing sits in the centre third except a status banner.

### Menus
Menu bar dropdowns, right-click menus, the View/Overlays dropdowns, popovers (Grid) and submenus
share one look: `card` fill, `border`, radius 6, 4 padding, a shadow.
- Item 26 tall, 8 side padding, radius 4. A 16 px icon column whenever any item has an icon, empty
  for the others so labels line up.
- Shortcut right-aligned, mono 11, text_weak. Submenus end in `›`, never a shortcut.
- Hover and keyboard focus: `raised_hover`. Checked toggles: a check in the icon column, in accent.
  Radio groups: a ring with a dot.
- Disabled: text_faint, with a tooltip saying why.
- Groups: separators (1 px `border_weak`, 4 margin) or a caps header when a menu mixes subjects.
  Destructive items last, in the error tone.
- At most about 12 items a group; recent files cap at 10. Width 200–320.
- Words: verbs in sentence case; "…" only when a dialog follows.

### Lists and trees
- Rows 26 in lists, 24 in trees, one line cut with "…" and the full text on hover. Leading: a kind
  dot, an icon or a chevron. Trailing: a count, a mono value or a tag.
- States: hover `raised`; selected `accent_bg` with light text; hidden text_faint; a problem is a
  warn triangle after the name.
- Trees: 14 indent a level, a 12 chevron column. Groups (steps, helpers, bodies) in 600 with a weak
  count; submodels in italics with a cube icon and their copy count. The eye sits at the row's
  right end: on hover, and always when hidden (eye-slash) or partly hidden (dim eye).
- Big lists: flatten the open rows and draw them with `show_rows`; selecting in the view opens the
  row's group and scrolls it to the middle.
- Sections in caps with a count; an empty list shows an empty state, never a blank.

### Toolbars and keys
Icon buttons 28 on an overlay, dividers between groups; the active tool in `accent_bg` with an
accent icon. Every tooltip: the name, its key cap, one line on what it does. A button that opens a
popover shows `▾`. The keys bar shows the keys for what is active now.

### Banners and toasts
- **Status** (work in progress, nothing to click): top centre, overlay fill.
- **Mode** (the view's clicks do something else): bottom right in the mode colour, with the key that
  leaves it, and a 3 px frame round the view in the same colour. One mode at a time.
- **Toast** (something happened): top right, `card` fill, one line, Undo when there is one; gone
  after 5 s or the next edit.
- Warnings that need a decision are notes in a pane, not banners.

### Dialogs
- Modal only when the app cannot go on without an answer (saving over a file, losing changes).
  Everything else is a pane, a popover or a toast.
- Width 420–560, radius 8, `panel` fill. Title 15/600 as a question or a name; body 13, one or two
  sentences on what happens.
- Buttons right-aligned: Cancel (ghost) first, the primary last and named by its verb ("Save",
  never "OK"). A destructive primary uses the danger button.
- Enter confirms, Esc cancels; focus starts on the primary unless it destroys something.
- Tool windows (Manual, Connector editor, Render) are non-modal with a title row, a close
  button and Esc.

### Settings
One window (`settings_ui.rs`; board *Settings · sidebar window, pages, search*), 780 × 560 at
most, with a 40 title row and a close button. It stays modal: it edits a draft that Save applies
and Cancel or Esc throws away.
- Sidebar 200 on `bg`: a search field, then the pages under caps groups (App, Models, Advanced).
  Items 28 with a 16 icon; the open page in `accent_bg` with an accent icon; an accent dot when the
  page has unsaved changes; while searching, a mono count, and pages with no match in text_faint.
- A page: title 15/600 and one weak line on what it is for, then caps sections over cards of rows.
  A row is the label, one weak line on what it does, and the control at the right: a switch for
  on/off, a segmented control for two to four choices, a dropdown for more, a mono value.
- Footer 52: Reset page (ghost, only the open page) and the file it saves to, then Cancel and Save.
- Appearance holds the View menu's choices and applies them at once, so each saved choice has one
  home. A new setting gets a row on its page and an entry in `ITEMS`, so search finds it.

### Words
Sentence case everywhere. Buttons are verbs; labels say what the user sees ("Turns on Axle 4"),
not the data structure. Numbers carry units (LDU, rpm, °); counts follow a middle dot
(`Gears · 16`). Hints say what a click does; the help topic (`.help("…")`) holds the rest.

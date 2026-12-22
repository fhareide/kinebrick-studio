# Plan: the pane kit (design tokens, widgets, taffy layout)

Status: **Selection and Mechanics panes rebuilt on the kit (2026-11-07).** The other side panes
(Mechanism, Model, Parts, Palette, Play) still use plain egui and move over one at a time.

The app-wide rules built on this kit are in `docs/style-guide.md`; the next panes and the menus
are planned in `docs/plans/parts-and-menus.md`.

## Why

The side panes grew one control at a time: button rows that wrapped anyhow, debug lines next to
real information, the same body/gear-train line repeated, and one-off colours and spacings.
The redesign gives every pane the same parts: a title, cards of properties, a list with coloured
dots, chips to filter it, and one primary action.

## Design

Mocked in Claude Design and signed off before any code: the Selection pane (one part, several
parts, nothing), the Mechanics pane's Connections, Limits and Checks tabs with real-looking data
in hover, selected and warning states, and a small design system page. The mockups are the
reference for spacing and colour (Claude Design artifact https://claude.ai/artifact/4EAhAvwCGCPronwmrqMPYP, private); the screenshots in `--ui-screenshot` runs match them closely.

## Tokens (`theme.rs`)

- **Palette `P`**: the existing colours plus `card`, `border_weak`, `icon`, `text_faint`, and a
  background and line colour for each tone (`ok_bg`/`ok_line`, `warn_line`,
  `error_bg`/`error_line`).
- **Kinds `K`**: one colour per link kind (turn blue, slide green, gear orange, ratio purple,
  cam pink, rigid grey, removed red), shared by the view's markers, the Connections list and the
  Selection pane.
- **`size`**: TITLE 15, HEADING 14, BODY 13, LABEL 12, SMALL 11.5, CAPS 11, MONO 12.
- **`space`**: S 4, M 6, L 8, XL 12, XXL 16. **`radius`**: TAG 3, CONTROL 4, NOTE 5, CARD 6.
- **Icons**: Phosphor (regular, MIT), vendored from egui-phosphor 0.14 as a font file rather than
  the crate, which depends on egui 0.36. It is subset to its private-use code points
  (`U+E000–U+F8FF`): the original also maps a–z and space for its ligatures, and it has to sit
  first in each font family because Inter and egui's emoji font have glyphs on some of the same
  private-use points. `kit::icon` names the ones in use.

## Widgets (`kit.rs`)

Text: `title`, `heading`, `section` (caps header with a count; long titles are cut, the count
stays), `text`, `hint`, `footer`, `empty`, `dev_block`. Containers: `card`, `note` (a tone and an
optional action, such as Undo). Buttons: `Btn` (primary, secondary, ghost, danger, toggle; with an
icon and a key cap) and `IconBtn`. Filters: `Chip` (filter or status), `segmented`. Lists: `Row`
(a dot, one line of text cut with an ellipsis and its full text on hover, and a trailing value or
tag; a wide trailing value goes on its own line under the text), `row2` (an icon, a title and a
grey line), `option` (a radio with its meaning), `search`. Layout: `props`, `bar`, `chips`, `gap`.

Rule for panes: one primary button per pane, the rest secondary, ghost or icon buttons; debug
output only in developer mode (`dev_block`); hints at the bottom (`footer`), not between actions.

## Taffy

`egui_taffy` 0.16 (taffy 0.15) lays out pane *structure* only: the property grid (`props`, a
label column of 84 points and a flexible value column), the action bar (`bar`, flex-wrap with a
spacer between the left and right groups) and the chip rows (`chips`, flex-wrap). Long lists
(links, limits, problems) stay out of taffy and are plain egui rows, so their cost doesn't grow
with a node tree. egui's second pass (default `max_passes` 2) lets taffy settle a new layout
without a visible jump.

`KB_PLAIN_LAYOUT=1` draws the three with plain egui instead, so frame times can be compared.

## Measurement

`--bench` now also prints the UI pass time (egui's `run_ui`, all panes). GBC-Tower-II, 1600×1000,
RTX 3070, 600 frames after 30 of warm-up, a part selected, two runs each:

| Pane showing | UI pass, taffy | UI pass, plain | Frame, taffy | Frame, plain |
|---|---|---|---|---|
| Selection | 2.62 ms (p95 3.59) | 2.44 ms (p95 2.79) | 11.89 ms | 11.66 ms |
| Mechanics › Connections | 2.72 ms (p95 3.54) | 2.42 ms (p95 2.78) | 12.31 ms | 11.59 ms |
| Mechanics › Limits | 2.48 ms (p95 2.89) | 2.45 ms (p95 2.88) | 11.62 ms | 11.60 ms |

(Averages of the two runs; frame time is the whole frame, GPU-bound with vsync off.)

Taffy costs about 0.17 ms per frame in the UI pass on average (up to 0.3 ms with the chip rows
of Connections), under 2% of the frame, and up to 0.8 ms on the p95 UI pass. The whole-frame
difference is mostly run-to-run noise: one Connections run with taffy was 0.8 ms slower overall
than the other. Worth keeping for structure; worth not spreading into long lists.

## Next

- Move the Mechanism, Model and Play panes to the kit.
- The Selection action bar wraps its icon buttons to a second line when the pane is narrow;
  a narrower primary button or icons on the left would keep it on one line.

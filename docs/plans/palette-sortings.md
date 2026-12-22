# Plan: selectable palette sortings

Status: **built** 2026-11-01 (see §8); BrickArchitect waits behind a feature flag (§5). From [issue #6](https://github.com/fhareide/kinebrick-studio-releases/issues/6):
support the Studio, BrickLink and BrickArchitect part categories in the palette.

## 0. What and why

The palette has one category tree: Kinebrick's Technic-first rules (`data/palette.ron`), with a
raw *All LDraw* branch beside it. People coming from Studio or BrickLink look for parts where those
programs file them, and don't find them.

This plan adds a **Sort by** choice above the tree. Each sorting is a full category tree over the
same parts. Search, Favourites, Recent and parts bins don't change.

| Sorting | Where the data comes from | What ships with the app |
|---|---|---|
| Kinebrick (today's tree) | `data/palette.ron` | The rules |
| LDraw (today's *All LDraw*) | The parts' headers | Nothing |
| By shape (ours, §3a) | Rules over the parts' headers, `data/palette-shape.ron` | The rules |
| Rebrickable | Its free CSV dumps, downloaded like the part counts | Nothing |
| Studio (by shape) | The user's Studio install | Nothing |
| BrickLink | The user's Studio install | Nothing |
| BrickArchitect | Their part-to-category data, once they agree (§5) | A category file, with attribution |

## 1. Facts this plan rests on (checked 2026-10-30)

- **Today's palette:** `PaletteIndex::build` makes `tree` and `raw` as `Vec<Node>`, on a worker, once
  per library (`kb_editor/src/palette.rs`). `PaletteIndex::node` finds a node by a path of names, and
  `ALL_LDRAW` is a special first name. `palette_ui.rs` draws the tree.
- **Studio:** `data/StudioPartDefinition2.txt` (about 19,900 rows) has `LDraw ItemNo`,
  `BLCatalogIndex/SubIndex` and `XPCatalogIndex/SubIndex` per part.
  `data/CategoryIndex.txt` (219 rows) and `StudioCategoryDefinition.txt` name those indexes: BL
  catalog name, Shape Name, XP main and sub category. So one install gives both the BrickLink tree
  and Studio's own. `kb_ldraw/src/library.rs` already finds a Studio install for its parts.
- **Studio's licence** (`Licenses/software license agreement.txt` in the install): it forbids copying
  Studio, making derivative works of it and redistributing it. BrickLink's
  [IP guidance](https://studiohelp.bricklink.com/hc/en-us/articles/6610276581015-IP-Guidance-Statement)
  says Studio "or parts of it" can't be redistributed. Neither mentions an exception for attribution.
- **BrickLink directly:** the catalog files need a login, and forum reports say the API doesn't give
  the subcategories. Reading the user's Studio install avoids both.
- **Rebrickable:** `parts.csv.gz` (`part_num,name,part_cat_id,part_material`) and
  `part_categories.csv.gz` (`id,name`, 76 flat categories) sit beside the dumps that
  `common_colours.rs` already downloads. Its terms, read through a mirror because the page refuses
  scripts, allow any use of the API and ask for a statement that the data is from Rebrickable. They
  don't name the download files separately, and the API page points bulk users to them.
- **BrickArchitect:** [brickarchitect.com/parts](https://brickarchitect.com/parts/) shows 12 top-level
  categories (Basic, Wall, Angle, Curve, SNOT, Articulation, Minifig, Nature, Vehicle, Technic,
  Electronics, Duplo). It offers no download or API, and its footer says use of its content without
  permission is prohibited.

### Coverage

Share of the LDraw parts in Studio's bundled library that each source can file, counted by a throwaway
script. "Plain" leaves out names that look patterned or assembled, so it is close to what the palette
shows; its filter is rough. "Fallback" also tries the base number (`3648b` → `3648`).

| Source | Plain, exact | Plain, with fallback | All, with fallback |
|---|---|---|---|
| Studio (BL index) | 79 % | 88 % | 79 % |
| Studio (XP index) | 83 % | 91 % | 82 % |
| Rebrickable | 77 % | 87 % | 78 % |

So about one plain part in ten has no category in any of these, and each tree needs a place for them.
Fallback can be wrong on a real name, so step 2 must check it on a sample.

## 2. Model

In `kb_editor::palette`:

- `Sorting { id: String, name: String, nodes: Vec<Node> }`. `id` is what settings save (`kinebrick`,
  `ldraw`, `rebrickable`, `studio`, `bricklink`, `brickarchitect`).
- `PaletteIndex { sortings: Vec<Sorting> }` replaces `tree` and `raw`. *All LDraw* becomes the `ldraw`
  sorting, and `ALL_LDRAW` goes.
- `node(sorting_id, path)` looks in that sorting's tree. Only the UI's lookups change.
- New: `build_from_assignments(lib, hide, name, &[(part stem, category path)]) -> Vec<Node>`. Every
  outside source becomes a list of assignments, so each one is a small parser. It keeps today's
  behaviour: `hide` applies, a parent lists its children's parts, and parts stay in natural order.
- Parts with no assignment go in a last category, **Other**. No part disappears from a tree.
- A part is looked up by its exact name, then by its base number, as `CommonColours::entry` does.
  That lookup moves somewhere both can share.

## 3. Sources

New module `kb_app/src/palette_sources.rs`, on the existing palette worker:

- **Rebrickable:** fetch the two dumps with the same weekly cache as `common_colours.rs`, and keep a
  small `part_categories.tsv` (part, category). Offline, use the last one. No cached copy: the choice
  is greyed out with a note.
- **Studio and BrickLink:** parse the Studio files at start, from the install the library code finds.
  Nothing is copied into the repo, the cache or a release: these tables are Studio's own. Their format is not
  public and can change, so a parse failure hides the two choices and logs why.
- **Working without Studio installed:** shipping these trees needs BrickLink's written permission
  (§1); attribution alone doesn't cover it. With a yes, a small `xtask` writes the tables to a
  category file in `data/`, and they load like BrickArchitect's, with attribution. Until then,
  people without Studio have By shape (§3a) and Rebrickable.
- A missing source never blocks the palette: Kinebrick and LDraw are always there.

## 3a. By shape, our own tree

For people who think in shapes rather than Technic, with or without Studio installed. It's a second
rules file in the format of `data/palette.ron`, so it uses the same rule engine and needs no new
parser: `PaletteIndex::build` makes a sorting from each rules file.

The parts' LDraw headers give 115 categories over the 4,425 plain parts (§1's rough count), so
grouping them files nearly everything. The largest are Technic 669, Minifig Accessory 320, Brick 268,
Plate 235 and Slope 146. A first grouping, to refine against the real library:

| Top level | LDraw categories |
|---|---|
| Bricks | Brick, Arch, Cylinder, Cone, Dish, Sphere |
| Plates and tiles | Plate, Baseplate, Tile, Panel |
| Slopes and wedges | Slope, Wedge, Wing, Tail |
| Connecting | Hinge, Bracket, Bar, Turntable, Arm |
| Building | Door, Window, Windscreen, Glass, Fence, Support, Staircase, Ladder, Container, Roadsign, Flag |
| Vehicles | Wheel, Tyre, Car, Vehicle, Train, Monorail, Boat, Plane, Propellor, Crane |
| Figures and nature | Minifig and Figure categories, Animal, Plant |
| Technic | Technic, with children taken from `data/palette.ron` |
| Electric | Electric |
| Other systems | Constraction, Znap, Scala, and what's left |

The tree is our own work from LDraw's public headers. It's written without using Studio's Shape
Names, so that nothing of theirs ends up in it and it can ship freely.

## 4. UI

- **Sort by** combo box at the top of the palette tree, listing sortings that have data. Ones that
  don't are greyed out, and the tooltip says why ("Needs BrickLink Studio installed").
- `PaletteSettings.sorting: String`, default `kinebrick`; an unknown id falls back to it.
- Each sorting remembers its open category for the session. A first switch starts at its top level.
- Search still covers the whole library, and tiles behave the same in every tree.
- Help: the `palette` topic gets a *Sort by* section, and `.help()` on the combo box.

## 5. BrickArchitect

Built behind the `brickarchitect` cargo feature, off by default, so no release has it. With the
feature on, the sorting reads `data/palette-brickarchitect.tsv` (`part<TAB>Category/Subcategory`), and
without that file it is greyed out in the list. The credit text is in `palette_sources.rs`.

Permission was requested from BrickArchitect's author on 2026-10-30, and the answer
is pending. The project owner adds the attribution.

- **Data:** a part-to-category list from them, in `data/` as one more assignments file. Scraping the
  site is not an option given its terms, so this is built once they send it or agree how to get it.
- **Attribution:** shown with the sorting in the app (the Sort by tooltip and the help topic), in the
  wording they ask for.

Nothing of theirs goes into the repo or a release before they say yes. If they say no, the issue gets
that answer, and we don't copy their tree by hand under another name.

## 6. Steps

Each ends with a build and a commit.

1. **Selector with what exists.** `Sorting`, `PaletteIndex` change, `build_from_assignments`, the
   combo box, the setting, migrating *All LDraw*. Tests: assignments to tree, `hide`, **Other**,
   parents listing children, unknown saved id.
2. **By shape.** `data/palette-shape.ron` (§3a), a test that loads it, and a count of parts landing in
   **Other** so the rules can be tightened. Clean-up lines such as `FILE` (bad headers) go to **Other**.
3. **Rebrickable.** Download, summary, parser, offline. Check fallback on a sample of lettered variants.
4. **Studio and BrickLink.** Parsers, hiding on failure, tests on a small made-up fixture (not
   Studio's files).
5. **Docs.** Help topic, a clip if the palette clip shows the change, reply on the issue.
6. **BrickArchitect**, when their permission and data are in (§5): the data file, the attribution,
   and it joins the Sort by list. Nothing else depends on it, so steps 1–5 don't wait.

## 7. Open decisions

- **Asking BrickLink.** Permission to ship the Studio and BrickLink trees, as with BrickArchitect.
  The project owner writes to them.
- **Default sorting.** Recommended: keep Kinebrick (Technic-first suits GBC building). The issue asks
  for BrickArchitect by default; decide that once it ships (§5).
- **Reading Studio's install.** Nothing of Studio's is copied or shipped, but its licence doesn't say
  this is allowed either. Worth including in any letter to BrickLink.

## 8. As built

- `PaletteIndex` holds `sortings`, in the list's order, and `missing` (name and why, greyed out in the
  list). `Sorting.credit` shows under the dropdown.
- `kb_app/src/palette_sources.rs` makes the outside sortings on a worker. The palette opens without
  them and each joins the list when ready, so a slow download never holds it up.
- Studio's sorting is its XP tree; BrickLink's splits catalog names at `, ` into levels. Studio's
  tables are read at start and never written anywhere. A changed format greys both out and logs why.
- Rebrickable keeps `part_categories.tsv` in the cache beside the part counts, refreshed weekly.
- Script action `sorting:<id>`; `KB_STUDIO` points at another Studio install;
  `KB_LDRAW=<library> cargo test -p kb_editor -- --ignored --nocapture shape_on` counts By shape.

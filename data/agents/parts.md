# Adding and moving parts

These tools change the parts themselves, in the open window. Each call is one undo step, as with
the setup tools; ask the builder first, and check after.

| Tool | What it does |
| --- | --- |
| `search_parts` | Finds a library part by words (`gear 24`, `axle 8`, `beam 7`). Gives its file. |
| `part_connectors` | A library part's connectors, numbered as `add_part` takes them, in its own frame. |
| `add_part` | Adds a part: fitted `on` a connector of a part in the model, or `at` a point. |
| `move_parts` | Moves parts by an offset. |
| `turn_parts` | Turns parts about a line. |
| `set_colour` | Gives parts a colour. |
| `remove_parts` | Removes parts. `undo` brings them back. |
| `duplicate_parts` | Copies parts: one copy, or a row or ring of them in one call. |
| `replace_parts` | Swaps parts for another library part, where each is. |
| `make_submodel` | Groups parts into a submodel, so they move and copy as one. |
| `release_submodel` | Takes a submodel apart into loose parts again. |
| `select` | Selects parts in the window, to show the builder which you mean. |
| `seat_part` | Moves a part so one of its connectors sits on another part's: a pin pushed home (see `fixing`). |
| `close_loop` | Turns a rod and a rocker (or any two links) about their pivots until their ends meet, closing a linkage loop. |

## Fitting a part on another

1. Find the part's file with `search_parts`, and the connector to fit it to with `live_parts`
   (`connectors` set) on the part already in the model: an axle's end, a hole, a stud.
2. `add_part` with `on`: the part in the model and its `connector`. Leave out `new_connector` and
   the app tries every connector of the new part; give it (from `part_connectors`) to say which
   end goes on.
3. The answer lists the poses that fit, best first, in `choices`: where each puts the part
   (`at`, its origin, and `dir`, the way its connector points), its `box` (min and max: where
   it reaches), how many connectors engage, `joins`: the parts it joins there, and `cuts_into`:
   the parts it would cut into. Poses that cut into nothing come first, then those joining the
   most parts (a pin through a rod and a rocker before a pin in the rocker alone). `chosen` is
   the one placed, and `placed` its box; its handle is in `added`.
4. `reach` is how far each pose's part reaches along the connector it goes on: from `target`'s
   `at`, along its `dir`. That connector itself runs from 0 to its `length`. A pin in a 20 LDU
   hole with `reach` [-20, 20] sticks out 20 on the side the hole starts; [0, 40] sticks out on
   the other. Read it before choosing: `at` alone does not say which way a part sticks out.
5. If it went in the wrong place, `undo` and add again with another `choice`, or `roll` it by
   quarter turns about the connection. `choice`, `roll`, `slide` and `new_connector` go inside
   `on` (beside it they are read too). The answer's `chosen` says which pose went in: check it.
   A `warning` in the answer means the pose cuts into something: pick a choice without
   `cuts_into`.
6. `slide` moves the chosen pose along the connector it goes on (LDU, along `target`'s `dir`):
   a gear, bush or crank to its place on an axle, where the choices only offer the axle's ends.
   `seat_part` with `slide` slides a part already there.
7. `live_check` (or the answer's `changes`) says what it joined: a new turning joint, a gear mesh
   found, or a loose part (joined to nothing).

Plan the layers before you build: a part's `box` in `live_parts` says where it reaches. A beam
lying flat with its holes upright is 20 LDU thick and centred on its origin; what turns on it
goes on the next layer, above or below, with pins long enough to join both.

A part you add is selected in the window, so it has the selection outline in pictures until the
builder selects something else.

An axle with several places along it lists each place as a choice. A gear meshes with another
only when its axle is at the right distance: check `gear_meshes` after.

## Closing a linkage loop: close_loop

A rod from a crank to a rocker closes at an angle no choice offers. Build it in this order:

1. The crank on its axle, the rocker on a pin on the frame, each where it turns (`add_part`).
2. The rod on the crank's pin by one end, pointing about the right way.
3. `close_loop` with `a` the rocker and `b` the rod: each its `pivot` (the hole it turns on)
   and `reach` (the hole the closing pin goes through), as `live_parts` numbers its
   connectors. It turns both about their pivots until the two reach holes meet. The pivots
   must be parallel. `choice` 1 is the other way the loop closes (the elbow on the other side).
4. The answer's `along_pivots` says where each reach hole sits along the pivots: a pin through
   both goes there (`add_part` on either hole). Then `live_check`: one group with a linkage loop.

When they can't meet the answer says how far short they are: a longer part, or a hole further
out. `with` names parts fixed to an end that turn with it.

## At a point

`at` puts the part's origin at a point (LDU, -Y up) with no snapping, wherever that is: read
`overlaps_new` in the answer to see whether it cut into something (see *Parts that cut into
each other*);
`rotation` turns it (LDraw's a to i, by rows). Use it for parts with no connectors, or to start
something away from the model. To put a part beside one like it, read that part's `origin` and
`rotation` from `live_parts` (not its `at`, which is the middle of its box) and offset the
origin.

## Parts that cut into each other

Two parts can't share the same space in a real build. The app's overlap check finds where they
do, and you see the same list, whatever the builder's **Overlap check** setting is.

- `live_check` → `overlaps`: every pair now. `part` cuts into `into` (`part` is the smaller of
  the two, or the pin; the app shows it as glass), `depth` is how deep in LDU, and `part_file`
  and `into_file` say what they are. `wrong_way_in_hole: true` means a pin or axle sits in a
  hole of `into` without being joined to it: sideways, the wrong way round or pushed in too far.
  That one is listed however shallow; take it out and fit it again with `add_part` and `on`.
  `collar_in_hole: true` means the pin is joined but its collar lies inside a hole of `into`
  (`depth`: how far along it): pushed in only part way, or too far. Seat it again the same way.
- Every tool that changes the model (`add_part`, `move_parts`, `turn_parts`, `remove_parts`,
  `add_helper`, `undo` and the rest) answers with `overlaps_new`: the pairs that were not there
  before the change. An empty list means the change cut nothing new. Fix what it lists (move
  the part, pick another `choice`, or `undo`) before building on.
- When the list before the change was not known yet (no `live_check` since the model opened or
  last rebuilt), the answer has `overlaps` instead, with every pair. `overlaps_note` instead of
  either means the search was not done in time: `live_check` again in a moment.
- Left out: parts that are joined (a pin in its hole), gears that mesh, parts that only touch,
  and anything less than 3 LDU deep. More than 60 pairs are cut short, with `overlaps_count`.
- Parts that move into each other only when the mechanism runs are not here: `simulate`
  reports those as collisions.

## Moving, turning and colouring

- `move_parts` and `turn_parts` don't snap. What was joined to the parts may come apart: the
  answer's `changes` say so. Move whole assemblies together (every part that should go with them).
- A part in a submodel placed several times moves, turns or changes colour in every copy; a
  handle with `@2` still names the one line in the submodel.
- Colours are LDraw codes (`4`) or names (`Red`, `Light_Bluish_Grey`, `Black`).
- Helper pieces (chains, bands, curves) are not parts to move: `add_helper` fits a helper,
  `remove_helper` takes it out (see `mechanisms`), and it follows the parts it is on.

## Copies: duplicate_parts

`duplicate_parts` makes `copies` (default 1) of the parts, each moved `by` and turned `turn`
from the one before, so a row of beams or a ring of segments is one call. Give `by`, `turn` or
both: copies right on top of the parts are refused.

- A row: `by: [0, 0, 40]`, `copies: 5`.
- A ring: `turn` with the ring's axis (`dir`), a point on it (`at`, the ring's centre) and
  `degrees` per step: 16 copies turned 22.5° go round once, with the original.
- A part in a submodel copies the whole submodel, as the builder's click takes it.
- The copies land where the numbers put them, without snapping: they are loose until a
  connector meets them. `added` names them; read `overlaps_new` and `changes` after.

To copy one segment of a repeated assembly, make it a submodel first (below): its copies then
move and copy as one, and a change inside it shows in every copy.

## Swapping a part: replace_parts

`replace_parts` puts library part `with` in place of each part named, where it is and turned as
it is, in its own colour (or `colour`). Use it for a wrong or missing part, or another size of
the same kind. The two share only the origin LDraw gives them: a beam of another length still
starts at the same hole, a gear of another size needs its axle moved to mesh. Look after.

## Submodels: make_submodel, release_submodel

`make_submodel` groups the parts into a submodel (a subassembly) where they are, as the
builder's **Make submodel** (Ctrl+G) does: `name` names its file (the app picks one when left
out), and a chain or band goes whole with the parts it runs on. `release_submodel`, naming any
part in a submodel, turns it back into loose parts; other placed copies of it stay a submodel.
Both refuse while the builder is editing inside a submodel. The parts get new handles: the
answer's `added` lists them.

## The builder's selection

`live_status` lists what the builder has selected (`selected`, with `primary`, the part they
clicked last). When they say "this part" or "these", that is what they mean: start there.
`select` selects parts for them to see, or none with no parts. It changes nothing in the model
and is not an undo step, but it replaces their selection: say so.

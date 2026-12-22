# Making a model work

When the model does not move as its builder means, find out why before changing anything. The
app knows why a part moves or doesn't; ask it, then change one thing and play it again.

## The tools that say why

- `explain_part` with a part: its body (the parts that move as one with it) and `in_its_body`,
  the route of links from the part to its body's root, each with what the app `found` there (an
  axle in an axle hole, a friction pin) and `only_link` when cutting that one link alone frees
  the part. `carried` is how its body moves on what carries it, up to the frame: `turns`,
  `slides`, or `is held still`, with the joints between them. `driven_by` is what moves it (a
  motor, its track, a gear chain from another part, what carries it, a cam, a spring, its
  weight), `state` its group's state, then its `settings`, its `weight` with gravity on, the
  `problems` that name it, and a `verdict` in a sentence.
- `explain_link` with two parts: their `joint` (and what the app found), a gear `mesh`, whether
  they stop each other (`contact`), and the `route` between them when they are `one_body`. When
  nothing joins them, `suggest` is what the geometry gives: a joint, or a mesh.
- `simulate` with `explain` (up to 6 parts): as the run ends, each part's `held_by` (what it
  touches, the end of a range, a jam) and `pushed_by` (a motor, the gears or links from one, its
  weight, a spring), and `rests_on`. `stuck` lists driven parts that lag their speed, each with
  the pairs that hold it.
- `simulate`'s `moved`: a part that turns on the frame gives its `axis` there, a crank on a
  linkage loop too. `swing_degrees` is how far a part went each way from where it started (a
  rocker), and `centre_travel` the box its middle moved through when it turns about no fixed
  line (a rod). A rocker that should swing 40° and swings 5° has links of the wrong lengths.
- `live_check` and every change's answer: the `problems`, with ready fixes for `apply_fix`.

## From what you see to what to ask

| Symptom | Ask | Usual fix |
|---|---|---|
| A part that should turn stands still | `explain_part`: is it `is_frame`, or `carried` with `is held still`? | Fused to the frame: in `in_its_body`, the link that should turn (an axle in an axle hole that should be a round hole, a pin that should be a friction-free pin): `set_joint` it `turn`. Two joints on lines that disagree: keep one (`set_joint` the others `none`) |
| It is free but doesn't move | `explain_part`: `driven_by` is empty | Nothing drives it: a gear that should mesh (`explain_link` with both gears, then `set_mesh` or `turn_to_mesh`), a chain or band (`add_helper`), a motor track (`set_motor`), or gravity (`set_simulation`, `set_weight`) |
| A motor turns nothing | the problem `Motor … turns nothing`; `explain_link` motor and the part it should drive | The output axle is not in the motor: `seat_part` the axle onto the motor's output, or `set_joint` it rigid to the output |
| A gear train jams or is locked | the problem; `explain_part` on a gear (`state`) | A mesh that should not be (`set_mesh` off), gears of a loop that disagree, a gear fixed to the frame through its axle |
| A linkage binds | the problem `binds`; `simulate` with `explain` on the bars | A joint that should turn is rigid (`set_joint`), a bar a hole off (`seat_part`), or a limit (`set_limit`) |
| It moves a little, then stops | `simulate` with `explain`: `held_by`, and `stuck` | Two parts built touching that should pass: `set_stop` with them and `on: false`; built too close: move one (`seat_part`, `move_parts`) |
| It falls, or flies off | `simulate` with `explain`: `rests_on`, `pushed_by` | What should hold it passes through (`set_stop` on), weight it should not have (`set_weight` `never`), a loose group that should rest (`set_rest`) |
| Two parts that should join don't | `explain_link`: no `joint`, read `suggest` | A near miss (a pin a little out of its hole): `seat_part` it home. Else make what `suggest` says with `set_joint` or `set_mesh` |
| A pin or part is loose though it looks in | `live_parts`: compare the two parts' `box` along the pin | It sits a layer off (a pin sticking out the wrong side): `seat_part` with another `choice`, or `slide` it along |
| A rod's end misses the rocker's hole | `explain_link` rod and rocker | `close_loop` turns both to meet; it says how far short a loop is that can't close |
| Loose steps or a drawer don't move | the problem *slide(s) in a guide(s)* | `apply_fix` on it: each group slides on the frame, gravity comes on, and cams are found by themselves (`find_cams` to look again) |
| Parts move as one that shouldn't | `explain_link`: `one_body`, read `route` | Every route between them must turn or slide somewhere; the link with `only_link` is the one to `set_joint` |

## Seating a part

`seat_part` moves a part of the model so one of its connectors sits on another part's connector,
as `add_part` places a new part: `on` names the part it goes on and that part's `connector`
(`live_parts` with `connectors` lists both parts'), and `new_connector` is which connector of
the moved part, else whichever fits best. `with` moves the parts fixed to it along. The answer
lists the other ways it fits (`choice`), `moved_ldu`, and `cuts_into` for a pose that cuts into
another part. A part moved more than a few LDU is a different build: say what moved, and check
with `live_render`.

## Working through it

1. `live_check`: the problems, with ready fixes first.
2. Ask the builder what should move, and how.
3. For the part that does not do it, `explain_part`; for a pair, `explain_link`.
4. Propose one change, the smallest: a joint, a mesh, a seat. Make it when the builder agrees.
5. `simulate` (with `explain` on the parts in question) and read what moved. Undo it if it made
   things worse.
6. Repeat until it works, or say what the app can't simulate yet.

# Balls

`drop_balls` drops balls into the open model and runs them with gravity while the model plays
(its motors and timeline, from the start). It is computed off screen, faster than real time:
nothing is drawn, nothing in the window moves, and it is not a step on the undo list. Use it to
check a Great Ball Contraption module by yourself: do the balls get through, where do they fall
out, how many a second come out.

## Asking

| To check | Ask for |
|---|---|
| Where one ball goes from a spot | `at: [x, y, z]` (above the part: a smaller y) |
| A stream down a ramp or lift | `at`, `balls: 10` (one a second) |
| So many at once, every so often | `batch: 5`, `every: 10` (5 balls every 10 s); `batch: 30`, `every: 30` is the standard's largest batch |
| A full input basket, all at once | `balls: 30`, `at_once: true` (no `at`: into the input bin) |
| The module as it runs at a show | nothing but `seconds`: one ball a second into the input bin |
| Balls counted at a place of your choosing | `exit: {at, size}`: a box; a ball that gets inside it has arrived |

- `seconds` is model time, 0.5 to 120 (default 10). A lift needs long enough for a ball to get
  through: look at `took_s` of the first that arrives.
- A run stops after `compute_seconds` of real time (default 120, up to 600) and its `note` says
  how far it got and how many model seconds it computed a second. Chain and tread lifts, and
  many balls, compute slowly: try the mechanism with `balls: 1` first, then a stream.
- Without `at`, balls go into the input the builder saved for the model, else into the input bin
  found by the GBC standard (an open-topped box of the standard size). The answer's `input` says
  which, and `bins_found` lists every bin seen. With no bin, give `at`.
- `batch` balls are dropped at once, every `every` seconds (defaults 1 and 1): one at a time is
  spread over the drop area, more are piled over it. `rate` (balls a second) is the older way to
  give the pace; give it or `every`, not both. The answer's `input` has `batch` and `every_s`.
- `spread` scatters the balls either side of the drop point; a basket filled `at_once` is piled
  over it.
- The exit, when you give none, is the saved one, else a bin found in line with the input, else
  a standard bin standing on the table to the right of the model (+X): where the next module's
  input would be. `exits` in the answer says where it is.

## Saving the input and exit

`set_ball_run` saves where balls come in (`inputs`: `at`, `batch` balls at once every `every`
seconds, `count` in all, `spread`) and where they leave (`exits`: a box, `at` its middle and `size`) in
the model, in place of what it had; both lists empty takes them out. One undo step. `drop_balls`
and the builder's **Simulate balls** then start from them, and `live_check` shows them as
`ball_run`. Save them once a `drop_balls` with `at` and `exit` works as the builder wants.

The builder can have the exit shown as a bin (**Choose input…**, then **Bin**): `bin=standard` or
`bin=FILE` at the end of the `BALLSINK` line, `fit=off` when the box is not the bin's size.
`set_ball_run` writes exits without one, so say so before replacing a run that has a bin. A
standard bin's inside, the usual `exits` size, is 160 × 224 × 160.

## Levels

A level is a model that sets a goal: `set_level` with `balls` that must reach an exit within
`time` seconds (defaults 1 and 60), a `name` and a `hint` for the player, and limits on the parts
the player adds: `parts` (each `3001.dat`, or `3001.dat:6` for at most 6), `budget` (most parts in
all) and `motors`. `lock: true` makes every part in the model now scenery the player cannot move;
the player's parts are the ones added after. `remove: true` makes it an ordinary model again. A
level needs a ball run too: `set_ball_run` with an input and an exit (the goal). Each is one undo
step; `live_check` shows it as `level`, with `locked_parts`.

## Reading the answer

- `summary` counts the balls by what became of them; `balls` lists them one by one (the first 60;
  those that went wrong first):
  - `arrived`: it reached the exit, `at_s` seconds in, `took_s` after it was dropped.
  - `fell_out`: it left the model, at `at`; `onto: the table` when it ended on the table outside
    any bin. `near` is the part it was last near: where to look for the gap.
  - `stuck`: at rest for 5 s or more outside the input, at `at`, `near` a part.
  - `resting`: at rest for less than that; `moving`: still on its way. Run longer to know.
  - `in_the_input`: waiting in the input bin (a lift takes them a few at a time).
- `exit`: `arrived`, `first_at_s`, `last_at_s`, and `balls_per_second` between the first and the
  last arrival (the GBC standard asks for 1 a second on average), with `longest_gap_s`.
  `balls_per_second_over_the_run` counts the whole run, the wait for the first ball included.
- `not_dropped_yet`: balls that found no room at the drop point (the basket was full).
- Positions are in LDU, LDraw axes (-Y is up), as everywhere.

## The GBC standard, as the app checks it

- The input bin: 10 × 10 studs outside, an 8 × 8 stud opening, 10 bricks high, at the left end
  (-X) at the back; the output to the right (+X), dropping into the next module's bin.
- A module takes a batch of 30 balls at once without spilling: `balls: 30`, `at_once: true`, and
  read `fell_out` and `stuck`.
- It passes 1 ball a second on average: a steady feed for 60 s, and read `exit`.

## Limits

- Parts are solid as their shapes are; balls roll and bounce with friction, but real balls differ
  a little: treat a near miss as a risk, not a pass.
- The model must stand as it will run: the motors and timeline tracks drive it. Gravity and
  contacts for the *parts* are the model's own switches (`set_simulation`); balls push only parts
  that have weight.
- To show the builder, tell them to open the **Balls** tab of the Play pane and press **Simulate
  balls**: that run is drawn. With **Run** set to **Cached**, it computes ahead of the play
  head and plays back in real time; the cache is kept on disk for the model as it is, so going
  back or running the same again replays it at once.

## Ball settings

The builder's **Ball settings** (Balls tab, or Edit › Settings › Ball simulation) apply to every
run, `drop_balls` too. `ball_settings` in `drop_balls` changes them for that run only, leaving
the builder's alone; those left out stay the builder's, and each is kept within its range. The
answer's `ball_settings` lists the settings that differ from the defaults.

- `sub_steps` (1 to 8, default 1): ball steps per 1/240 s step. Raise it to 2–4 when a fast ball
  passes through a thin part or a paddle, or a ball is flung by a fast part.
- `solver_iterations` (1 to 16, default 4): raise it when balls in a pile or pinched between
  parts jitter or are pushed out.
- `contact_margin_mm` (1 to 40, default 2): how near a ball and a part come before their
  contact is worked out.
- `friction` (0 to 1.5, default 0.35), `restitution` (bounciness, 0 to 0.95, default 0.4),
  `damping` (air drag a second, 0 to 2, default 0.01), `max_speed` (m/s, 0.5 to 10, default 3).
- `keep_in_sink`, `keep_on_floor`, `freeze_at_rest` (all default false): balls that reach the
  exit stay in it and pile up, balls that fall off stay on the floor, and kept balls at rest are
  frozen in place. A kept ball still counts as `arrived` or `fell_out`, when it gets there. Keep
  a full exit frozen to see whether a pile backs up into the module.

The builder's **Freeze model** (Simulate: Edit menu, the Balls tab, the command palette) writes a
moment of a run into the model, one undo step: the parts where they have moved to, and every
ball as a `43702.dat` part in a submodel `frozen-balls.ldr`. Those balls are then parts like any
other: before checking balls again, ask the builder whether to keep them, since new balls pile
onto them. The input, sink and bin boxes are hidden while balls run unless the builder clicks
**Helpers**.

Try a change in `drop_balls` first; tell the builder which settings worked rather than leaving a
run that only works with settings they don't have.

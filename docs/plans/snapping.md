# Snapping: LDCad's pick, and what we may add back

Since November 2026 a dragged part snaps as LDCad does, with the agreement of its author, Roland
Melkert: the targets are the fixed connectors whose axis the pointer's ray passes within the
connector's radius plus 5 LDU, the nearest along the ray first (targets within 1 LDU of depth rank alike), hidden behind other parts or not. The part turns
to fit, the least from the orientation the user chose. Nothing under the pointer: it comes off.
Code: `kb_editor::snap::candidates`.

This replaced our Studio-style search (connectors near the pointer on screen, hidden ones left out
by a depth read-back, a 20 LDU release distance, sticky targets, a placed part never turned). A
first test on a large model (77985's dragon head) felt good; keep it and add back only what testing
shows is missing.

## Possible fixes, if testing asks for them

- **Sticky hold.** An axle or pin in a hole stays there until another target is clearly nearer
  (the old `sticky_ldu`, 8 LDU), so sliding along a hole does not jump to a neighbour the ray
  grazes. LDCad has no such hold; its slide is clamped to the allowed intervals instead,
  which we could take too.
- **Skip hidden connectors.** Leave out connectors behind other parts (the old view read-back, or
  the surface under the pointer as the engine did: `HIDDEN_BEHIND`, 15 LDU). Stops picks through
  geometry in dense models. LDCad does not do this.
- **Closest to the ray first, among near ones.** Seen at an angle, a ray aimed at one hole passes
  within radius + 5 LDU of a neighbour nearer the camera, and the neighbour wins (seen in the
  real-library tests: the paddle's axle went to the connector 20 LDU above the motor output, and
  gear-up's axle turned upright into a stud 10 LDU beside the wall hole). A tie-break on how near
  the ray passes the axis, among targets within some depth of each other, would pick the one
  pointed at. A smaller pick margin alone did not fix gear-up.
- **Limit the turn.** A part now turns any way to fit (gear-up's axle stood up). A placed part
  could turn only up to 45° (the first fix of this round), or only square to the fixed part.

## Open

- `real_library_gear_up_is_solved_by_gearing_the_motor_down` fails with LDCad picking (see
  above). 2026-11-11: its parts snap and the paddle turns with the motor (those asserts pass);
  it fails at the end, one of its two balls not arriving in 12 s. Not looked into.
  `real_library_limits_view_lists_set_and_found_limits` failed before this change: the test was
  stale (found limits are settable), corrected 2026-11-11.
- The `place` help clip shows the old snapping; record it again.

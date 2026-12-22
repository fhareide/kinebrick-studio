# Pictures

`live_render` draws the window's model as it stands. What you ask for is set for the picture
only: the builder's view, selection and overlays stay as they were.

## Getting a useful picture

- **Small first.** The default 1024 × 640 is plenty; each picture costs context.
- **Frame what you mean.** `focus` with the handles you are looking at. Without it, `current` is
  the builder's own camera, and any other view frames the whole model.
- **From the side that shows it.** `views` takes `front`, `back`, `left`, `right`, `top`,
  `three-quarter`, `current`, or `yaw,pitch` in degrees (`30,20`). Ask for two or three in one call
  when depth matters: a gear behind another, a pin through a hole. See *Which way each view
  looks* below.
- **Name the parts.** `label: true` writes the handles of the focused and highlighted parts beside
  them; `labels` names others. Use it whenever you will talk about parts.
- **Cut the clutter.** `isolate` shows only the parts named, or `moving` for everything that moves;
  `ghost: true` keeps the rest faint instead of hiding it.
- **Show the mechanism.** `overlays`: `joints` draws each turning or sliding axis, `gears` each
  mesh, `bodies` colours each body (parts that move as one), `connectors` the pins and holes,
  `missing` the parts the app has no connector data for. Overlays show the rest pose.
- `highlight` draws parts in the selection colour.
- **Pictures of a run**: `simulate` with `pictures` takes them as the model plays, with the same
  `view`, `focus` and `isolate`.

## Which way each view looks

Up in every picture is -Y. The side views look slightly down (6°), with perspective: they are
not flat drawings.

| View | The camera is | It looks along | To the right in the picture |
|---|---|---|---|
| `front` | in front, at -Z | +Z | +X |
| `back` | behind, at +Z | -Z | -X |
| `left` | at -X | +X | -Z (the front) |
| `right` | at +X | -X | +Z (the back) |
| `top` | above, at -Y | +Y (down) | +X, with the front at the bottom |
| `three-quarter` | in front, to the right and above | | |
| `yaw,pitch` | `0,0` is `back`, `90,0` is `right`, `180,0` is `front`, `-90,0` is `left`; a positive pitch looks down from above | | |

A model built facing another way than -Z shows its side in `front`: try `left` or `right` too.

## What the overlay colours mean

| Overlay | Colours |
|---|---|
| `joints` | green short line: a turning axis (paler green: turns stiffly, a friction pin); light blue longer line: a sliding axis |
| `gears` | magenta cross where two gears touch, with lines to their centres; **red**: tooth on tooth (see `tooth_on_tooth`), not a fault in the mesh |
| `connectors` | orange: round pin; pink: axle; cyan: round hole; blue: axle hole; yellow: stud |
| `bodies` | grey: the frame; dark grey: a part on its own; any other colour: one body that moves as one |
| `missing` | red: no connector data; amber: attached to nothing; grey: the rest |

## Good combinations

| To see | Ask for |
|---|---|
| What moves | `isolate: ["moving"]`, `ghost: true`, `overlays: ["joints", "gears"]` |
| What moves, and what holds it | `isolate` with `moving` and the frame's handles, `overlays: ["joints"]` |
| One problem | `focus` and `highlight` its `parts`, `label: true`, two `views` |
| Which parts move as one | `overlays: ["bodies"]` |
| Whether a pin is in its hole | `focus` on both, `overlays: ["connectors"]`, `views: ["front", "top"]` |

The picture is the window's quick view, not a finished render. Hidden parts in the builder's view
stay hidden unless you `isolate` them.

## The look: set_look

`live_render` draws the look the window has. `set_look` changes it, as the View menu does:

- `rendered`: the Rendered view (materials, shadows, studio light) on or off.
- `light`: `Photo studio`, `Dark studio`, `Cyclorama`, or the absolute path of a Radiance
  `.hdr` map the builder gave you.
- `floor` and `backdrop`: the Rendered view's floor colour and what shows behind the model.
  `backdrop: "light"` shows the light's own map instead of a colour.
- `shadow_catcher`: the floor disappears and only the model's shadows stay, over the backdrop.
  With an `.hdr` of a place and `backdrop: "light"`, the model stands in that place.
- `ground` and `edges`: the Rendered view's stud grid and part outlines.
- `background`: the build view's background.

Colours take `#rrggbb`, `r,g,b` (0 to 255), `default`, or a name; called with nothing,
`set_look` answers with the look now and the names it knows. It changes the builder's own view,
and keeps the colours and the light for next time. It is not an undo step, so ask before
changing it. Say what you changed, so the builder can put it back (`default` does, or the
values `set_look` reported before).

The Rendered view's picture refines once the view stops, so a picture taken just after a change
may be grainier than the window. For seeing how parts fit, the build view (`rendered: false`)
is clearer: its edges are drawn and nothing is in shadow.

## The builder's view: set_camera and hide_parts

`live_render` never moves the builder's view. To show them what you mean, `set_camera` turns it
to a side (`view`, as `live_render` takes them) and frames parts (`focus`, or `all`); called with
nothing, it answers where the camera is. It is not an undo step: say what you did.

`hide_parts` hides parts in the builder's view (`how: hide`), shows them again (`show`), shows
only them (`only`) or shows every hidden part (`show_all`). It is only the view: hidden parts
still simulate, and pictures leave them out. Each is one undo step; `live_status` gives
`hidden_count`.

## A finished render: render_final

`render_final` makes the picture the builder's **Render** window makes, of the model as it
stands: `output` `still` (a `.png`), `video` (an `.mp4`, needs FFmpeg) or `sequence` (numbered
`.png` frames); `engine` `fast` (the Rendered view's look, seconds) or `cycles` (the Cycles path
tracer that comes with the app, minutes). `view` is `current` (the window's view, framed to the picture)
or a side; `width`, `height`, `quality` (Fast passes, Cycles samples), `seconds` for a video and
`transparent` for a still with no backdrop. What you leave out is the builder's own setting.
`file` is a name beside the saved model; `replace: true` writes over one that is there. It runs
in the background and the builder sees it in the Render window: call `render_final` with no
`file` to see how far it is (`done`, or `error`), and `cancel: true` stops it. Ask before
starting one: it writes a file and Cycles keeps the computer busy.

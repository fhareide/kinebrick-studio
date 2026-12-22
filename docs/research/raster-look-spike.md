# Raster "Rendered" look: does it hold up against Cycles? (spike, 2026-11-01)

Branch `spike/raster-look`. **Yes on speed; the look is your call.** Glass, live anti-aliasing and
light between parts are the known weak spots. The spike is throwaway: headless only, and `crates/kb_render/src/look.rs` is not the design
for Phase 1.

## Phase 1, built (branch `rendered-view`)

View › Rendered draws the look under the overlays, in the window, with no Blender. The spike below
is the record of how it got here: where they differ, this section is right. In particular **part
light and its filter were left out**: a small gain, and live mode could not have it.

- **In:** the look in `kb_render/src/look.rs`, fully editable (picking, outline, gizmos and hover
  marks over it), its own Edges and Ground switches, the finish of each colour, a Radiance reader,
  and three bundled CC0 maps (18 MB): Photo studio (default), Dark studio, Cyclorama.
  `ferndale_studio_06` was tried and dropped, a red room.
- **Beyond the plan's Phase 1:** shadows, AO, bevel, gaps and sorted glass, as the look needed them
  and the spike had them. Quality tiers stay in Phase 2.
- **Moving and still are one image.** The first version had a quick lighting model for moving and
  another for still, and any pause of the mouse swapped them, so shadows popped. Now 16 shadow
  maps (8 of the key, 8 of the sky) belong to the model: a moving camera redraws none, a test
  holds that, and a view that stops only gains passes and fresh maps. Each map keeps to its own
  share of the light, so a fresh one softens without changing brightness. The blur follows the
  distance to the blocker, or long shadows show as copies. Worst-case jump on floor shadows when
  the view stops (p99, of full scale): 0.227 to 0.088 on the crane, 0.276 to 0.122 on the lift.
  While parts move, maps are redrawn from the same light points (fresh ones blink under single
  frames), the light keeps its place by bounds that only grow, up to 2000 parts redraw the whole
  set each frame, and a still camera blends frames, as single passes shimmer. A plain blend smeared
  moving parts, so the old picture is limited to the colours round each pixel in the new frame.
  A view counts as still after six unchanged frames, as a simulation steps slower than the view.
  The maps take 268 MB. 4096 maps gained 0.0015 of error for four times that.
- **X-ray** shows the build view. Ghosts draw on top in the build style.
- **Not yet:** the Fast engine in the Render window, FFmpeg, Open Image Denoise, tiers.

| RTX 3070, 1080p, viewport LOD at 1 pass | Parts | Live | 8 passes (High LOD) |
|---|---:|---:|---:|
| 8270 Tower Crane | 100 | 2.5 ms | 16.5 ms |
| Hockey Stick Lift | 1,277 | 3.3 ms | 25.0 ms |
| stress20k | 20,000 | 21.8 ms (46 fps) | 257 ms |
| GBC-Tower-II | 45,945 | 33.1 ms (30 fps) | 328 ms |

Shadow maps from Normal LOD made the big models' 8 passes much cheaper, so a 6 s video is about 46 s
for stress20k and 59 s for GBC-Tower-II, GPU only, against 76 s and 105 s before. Live, the shared
shadows cost those two 3 to 8 ms.

Against Cycles at 16 passes on Photo studio, model error is 0.090 on the crane and 0.079 on the lift
(0.100 and 0.113 in the first spike, 0.089 and 0.072 before stable shadows), and the floor 0.95
against 0.96. The first frame, and a change
of map, takes 0.7 to 1.0 s, on the UI thread: reading and filtering the map.

Tested: 55 tests, one of them drawing the view on the GPU (viewport, picking, refinement, restart),
and the real window: a click selecting a part, the outline, X-ray, an empty scene, and Rendered off
matching the build view to 0.01 of 255. **Not tested:** balls in a run (they are ordinary instances,
but no scripted run reached its capture), shadows while parts move (each frame redraws four maps
and re-uploads the casters, which may slow a big model in a simulation), a mouse-driven orbit, the GTX 1660, AMD or Intel GPUs.
MSAA stays with the build view: in Rendered the scene pass has one sample, as it only draws overlays.

## Fast engine (Render window)

Stills, image sequences and videos from `crates/kb_app/src/fast.rs`. A worker steps the mechanism
(`ExportJob::play`), the frame loop draws one picture a frame with its own images and shadow maps
(`Renderer::render_export`), so the view is left alone, and another worker writes PNGs or feeds
FFmpeg. Every picture takes the same lights in the same order, or a video would flicker.

Balls come from `ball_run::record`, the same physics on no clock: one frame's time between pictures
however long the steps take, so a video is the same every time.

Chains and treads are mechanism bodies, so videos take their poses like any part (not yet seen in
a video: no driven chain model was to hand). A band keeps its one shape, as it does on screen.
Flexible axles and hoses and shock springs follow through `ExportJob::posed_at`, the on-screen code
without the model. A bent part draws from a slot of its own, so the model on screen keeps its shape.

Not yet: Open Image Denoise, the FFmpeg download, a transparent
background.

## What the spike is

A deferred path beside `Renderer::render`, drawing the same mesh buffers: key and sky shadow maps,
a G-buffer (albedo and metallic, normal and roughness, part id, depth) with a floor quad, one
full-screen lighting pass (screen-space bevel, 16-sample AO, GGX, image-based light, a shadow on
the floor's bounce, a depth-buffer walk that shadows reflections and carries light between parts, filtered once at
the end), translucent
parts sorted per instance (tint, then reflection), a running mean in linear light, and Khronos PBR
Neutral at the end. Materials, exposure, gaps and bevel radius are the ones in `render_gltf.py`.
The key's strength (19) and the floor bounce (0.35) are the best of a sweep against Cycles, not
derived from its watts.

The camera comes from the app and Blender is given the same one, so the two images line up
exactly. The lighting is Blender's own `studio.exr`, for a fair comparison. That file is not ours
to ship: Phase 1 still needs the CC0 maps.

```
$env:KB_LOOK = "passes,scale,frames"          # as many frames as a turntable
$env:KB_LOOK_ENV = "<studio.bin>"             # the map as raw floats
kinebrick-studio model.ldr --screenshot out.png --size 1920x1080
```

## Speed (RTX 3070, 1920×1080, GPU time per frame over a turntable)

| Model | Parts | 1 pass | 8 passes | 32 passes |
|---|---|---:|---:|---:|
| 8270 Tower Crane | 100 | 2.5 ms | 23.7 ms | |
| Hockey Stick Lift | 1,277 | 3.2 ms | 36.7 ms | 111 ms |
| stress20k | 20,000 | 17.2 ms (58 fps) | 420 ms | |
| GBC-Tower-II | 45,945 | 23.0 ms (43 fps) | 584 ms | |

- 1 pass uses the viewport's LOD choice. 8 and 32 passes draw every part at High LOD and add a sky shadow map, which is why the
  big models jump: stress20k took 37 ms for one pass at High LOD (27 fps) and about 50 ms per pass
  at 8. Export with LODs was not tried. Nothing is frustum culled, in any row. The
  32-pass figure predates the AO rework, the new shadows and part light; the rest include them.
- Readback and PNG writing are not counted. A video pipes frames to FFmpeg, so it pays for those.
- Cycles for comparison, 1600×1200, 128 samples, OptiX on the same GPU: **10.4 s** (crane) and
  **11.7 s** (lift), plus 7 to 12 s of Blender start-up, import and material setup per job. Raster
  at 16 passes, same size: about 0.3 s including set-up.
- A 6 s 1080p video at 8 passes (180 frames) is about 7 s of GPU time for the lift, against the
  60 s target, but 76 s for stress20k and 105 s for GBC-Tower-II at High LOD. Encoding is not counted.
- The first frame costs 200 to 400 ms: pipelines, and the map's filtering on the CPU.

## The look

See `spike-out/comparison.png` (not committed). What holds up: exposure, the floor's gradient, soft
shadows at 8+ passes, colours, gaps and bevelled highlights at part edges. Side by side close up:
`spike-out/ao_before_after.png`, and `spike-out/parts_gear.png` for part light at 16 and 8 passes.

| Where Cycles still wins | Why | What it would take |
|---|---|---|
| Light between parts | Works only from what the camera sees and only after the first pass: the glow under a yellow arm is there, the warm floor shadow barely (warmth unchanged at -0.062 against -0.042), and live mode has none. Crane recesses stay too bright | World-space bounce, such as a low-resolution voxel or probe pass, or a key-view map of lit surfaces. Not tried |
| Glass | Clear parts read as flat white against a bright floor. Since 2026-12-12 better: both sides of every face are drawn (the light crosses near and far walls), a wall seen at a slant absorbs more (outlines, deeper colour at edges), far walls' reflections take the part's colour, the part scatters a little light in its own colour, and translucent parts tint each shadow map's light (a colour map per shadow map, 512², cleared white, multiplied by every translucent face in front of the nearest opaque surface), so they cast coloured light and shadow. No measurable cost a frame orbiting 800 transparent bricks (3.25 against 3.22–3.32 ms, RTX 3070, 1600×1000); 16 MB of colour maps. Refraction since 2026-12-12, as Eevee does it in screen space: the lit opaque scene is copied, every translucent face adds its share of the sideways shift (entry face minus its distance, exit face plus, times the bent ray's lean, IOR 1.585), so each wall crossed shifts by its thickness; a full-screen pass then reads the copy from the shifted place, unless something in front of the glass is there. Same frame time as before over the opaque model (+0.8 ms for 800 transparent bricks) | Screen space only: nothing off screen or behind another part is seen through glass, translucent parts don't refract each other, and no internal reflection. Cycles still wins on clear parts |
| Reflections on dark, glossy parts | Parts reflect only what is on screen, a little grainy, and the floor shows no reflections | Filtering the reflection's visibility, or a sky-only trick for the floor |
| Long shadows, 1 pass | A 64-texel blocker search can't see far, so tall parts cast too hard and dark a shadow | A wider search, or filtered shadow maps |
| Anti-aliasing, 1 pass | None in the spike | Needs a real answer, see below |

## Lessons for Phase 1

- **The studio map is nearly black with a few tiny lamps** (maximum 551, 99th percentile 0.27, the
  brightest texel 3° above the horizon). Sampling it evenly misses them: passes must sample by
  brightness. The look depends on these lamps, so the CC0 maps need checking for the same character.
- **The key has to be an area light** at a place: falloff makes the floor's gradient, and the
  highlight must be widened by the light's angle, or black parts get white patches.
- **AO is not what is missing.** With every other setting held, radius 12 to 40, full strength on
  the sky, and leaking it into the key all moved model error (mean absolute luminance against
  Cycles, parts only) by under 0.01, from about 0.10. AO reaches contact only, never the floor.
  The first version also occluded flat surfaces with themselves (25 to 40% of pixels touched
  against 4 to 8% now), so an occluder must now sit above the surface's plane.
- **Split the light into passes before tuning.** One light at a time, in both renderers, against
  Cycles with bounces off, found in minutes what sweeps could not. The sky already matched (0.045
  against 0.044, linear, around the tan gear). The key was too weak (0.088 against 0.136). The
  floor's bounce and the reflected world had no shadow, so they lit parts deep inside the model.
- **Both need shadows.** The bounce asks whether the key reaches the floor below the point (six
  lookups in the key's map). The reflection walks up to 12 steps through the depth buffer. With
  key 17, bounce 0.7: model error 0.100 to 0.087 (crane), 0.113 to 0.067 (lift); dark recesses on
  the lift 0.202 to 0.134 (Cycles 0.102); floor 0.87 to 0.94 (Cycles 0.96). Recesses on the crane
  did not move (0.185 to 0.183, Cycles 0.108), and its error gained least. Cost: about 4 ms at 8
  passes on small models.
- **Light between parts comes from the depth walk too.** Two rays a pass read the running image of
  earlier passes. It adds on top of the floor's bounce, since a ray that hits a part cannot also
  see the floor, hence bounce 0.35. Final, against the original spike: model error 0.100 to 0.080
  (crane), 0.113 to 0.066 (lift); gear area 0.50 to 0.43 (Cycles 0.43); floor 0.87 to 0.95. Lift
  recesses 0.20 to 0.14 (Cycles 0.10). Crane recesses got brighter, 0.185 to 0.203 (Cycles 0.108).
- **Bounced light needs its own buffer and a filter.** Thirty-two rays a pixel showed as a dot
  pattern on yellow parts and floor shadows. It now accumulates apart and takes one filter of 11
  by 11 pixels at the end, stopped by a change of part, facing or plane. The earlier passes no
  longer hold the bounce, so only one bounce between parts is simulated.
- **Open Image Denoise clears the remaining grain.** Run through Blender's node on the finished PNG,
  without part light and with no albedo or normal input: fine detail on the lift 10.36 to 9.54
  (Cycles 9.50), and 8 passes denoised look like 16 (error 0.0677 and 0.0663). Over 30 frames of slow
  turntable, flicker p99 went from 13.5 to 10.0. It took 0.34 s a frame at 1080p, device not
  checked, so 61 s for a 6 s video on top of the render: over the 60 s target unless a GPU or faster
  mode cuts that, and too slow for live. See `spike-out/denoise.png`.
- **The depth walk must be jittered.** Fixed steps showed as a woven pattern on flat dark beams,
  which the error figure did not catch. A turn inside the gloss lobe each pass fixed that; a fine
  grain remains at 16 passes under zoom.
- **Per-pass blur scales with `1/sqrt(passes)`**, or 16 hard shadows show as polygons.
- **The bevel shimmers in live mode.** Second difference of frames under sub-pixel motion (0.02° a
  frame), crane, 99th percentile of 255: 7.1 with the bevel and 3.3 without at 1 pass, 7.0 and 6.1
  at 8 passes. It needs temporal smoothing live, and export is fine. A first version of this test at
  1° a frame only measured edges moving, and said nothing. That was with the first AO. Rerun with the
  final settings at a different framing, so not comparable: 3.3 at 1 pass with the new shadows, 3.5
  without, 5.0 at 8 passes with part light (4.0 before it, 3.0 before the shadows).
- **Name every setting in a test run.** An empty `""` argument disappears through `powershell -File`,
  so `off` and `on` renders once ran with different keys and looked like AO darkening the floor.

## Decided for Phase 1

- **Open Image Denoise is an export step**, off for previews and never live. It takes linear HDR
  with the albedo and normal buffers, not the tone-mapped image this test used. Live mode needs its
  own temporal smoothing.
- **Licence and size:** Apache 2.0, so it may be bundled. Blender's build is 63 MB (45 MB core, the
  CPU, CUDA, HIP and SYCL devices), and the CPU device also needs TBB, not counted. It fetches on
  demand with FFmpeg, one download for video export. NVIDIA Turing and later and AMD RDNA 2 and later
  have GPU devices, which covers the RTX 3070 and the GTX 1660.
- **Timed through Blender on 1600×1200, RTX 3070:** GPU 0.22 s a frame at high quality, 0.19 s at
  fast; CPU 0.68 s and 0.40 s. Those include Blender's own overhead. At GPU high, a 6 s video adds
  40 s, so the lift's total is about 46 s before encoding: the 60 s target holds at lift size. It
  needs the CUDA or HIP device, as on a CPU it adds two minutes.

## Gate

| Criterion | Target | Result |
|---|---|---|
| Live speed, spike models | 30+ fps | Pass: 300+ fps |
| 20k parts on the RTX 3070 | 30 fps | Pass: 58 fps, 43 fps at 46k parts |
| 6 s of 1080p at Good | under 60 s | Pass at lift size; fails on 20k+ parts at High LOD (76 s, 105 s). Encoding not measured |
| Would you post it | Your call | Open |

Not tested: the GTX 1660 of the S11 budget, AMD or Intel GPUs, any video of the mechanism moving
(all motion here is a camera turntable), balls, chains, and the viewport itself (no overlays,
picking, MSAA or window surface). The 32-pass images were timed but not looked at.

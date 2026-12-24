# Photoreal rendering: can we render models like Studio does? (spike, 2026-10-24)

Branch `spike/photoreal-render`. **Yes**, using the same engine family Studio uses, with no
Studio code: our app exports the posed model as glTF, and a Blender script renders it with Cycles.

## What Studio uses

Studio itself is closed source (freeware, a Unity app). Its photoreal renderer is a separate
program, `PhotoRealisticRenderer/win/64/eyesight.exe`. The licence file shipped next to it says:

> Eyesight is a standalone renderer, customized and optimized to brick rendering.
> Eyesight is based on Cycles v1.9.0.

Copyright KOG Corporation, all rights reserved. **Eyesight is proprietary; Cycles, the base it
forked, is open source** (Blender's path tracer, Apache 2.0). Eyesight's scene XML (`settings.xml`,
`LEGO_StudioSet.xml`) is a variant of the Cycles standalone XML format. So "the same renderer as
Studio" in practice means Cycles. Studio's look comes from its materials
(`data/CustomColors/CustomColorSettings.xml`, Cycles-style node graphs) plus bevelled edges and an
HDRI studio set. We can reproduce all of that ourselves.

We do not ship, call or copy Eyesight.

## Options considered

| Option | Verdict |
|---|---|
| Call Studio's `eyesight.exe` | No. Proprietary, not redistributable, and it needs Studio installed. |
| Blender + an LDraw import add-on (ImportLDraw, LDraw for Blender) | Tried with Blender 5.2: ImportLDraw 1.2 crashes on current `LDConfig.ldr` (`MATERIAL FABRIC`), then on shader nodes removed in Blender 4.0. LDraw for Blender imported nothing. Fragile, and it would render the **rest pose only**, since it reads the `.ldr` instead of our mechanism state. |
| **Our glTF export + Blender Cycles script** | **Chosen for the spike.** Uses our own baked meshes (smooth normals, high-res primitives), our colours and **the current mechanism pose**. Blender's glTF importer is built in and stable. |
| Cycles standalone (no Blender) | Possible later: same engine, no Blender install needed. But building Cycles on Windows (OIIO, OSL, Embree, OptiX SDK) is heavy, and Blender is the easy way to get a working Cycles. |
| Our own wgpu path tracer | Large project, and still won't match Cycles' materials or denoising. Out of scope. |

## What the spike built

- `kinebrick-studio model.mpd --export-gltf out.glb [--drive motors|auto|<instance> --rpm R --sim-time S] [--anim S --fps F]`
  (`crates/kb_app/src/export.rs`). It writes a binary glTF:
  - one glTF mesh per (part, instance colour), one primitive per colour in the part (printed or
    multi-colour parts keep their fixed colours);
  - instances as nodes with their **posed** transform (`ModelView::instance_world`), so mirrored
    parts and shared meshes come through;
  - materials named `ld<code>|<finish>` (`plain`, `chrome`, `metal`, `rubber`, `pearl`, `glitter`,
    ...), with a linear baseColorFactor and BLEND for translucent colours;
  - a root node that converts LDU and -Y up into metres and +Y up (1 LDU = 0.4 mm);
  - with `--anim S`: the sim keeps running for S seconds after `--sim-time`, and every body that
    moves gets a parent node with translation and rotation keyframes at `--fps` (default 30). Its
    parts hang under it at their rest transforms, so a mirrored part never has to be decomposed into
    TRS. Frame 0 is the still pose.
- `tools/render/render_gltf.py`: a headless Blender script. It imports the `.glb` and replaces each
  material with a LEGO Principled BSDF picked by finish (glossy ABS, clear polycarbonate for trans
  colours, chrome, metal, rubber). It adds a **bevel normal** (0.5 LDU) for moulded edge highlights,
  a floor, the bundled `studio.exr` HDRI plus an area key light, and an auto-framed 70 mm camera,
  then renders with Cycles (OptiX/CUDA/HIP/Metal if available) using denoising and AgX Punchy.
  - **Stills**: `out.png`, optionally at `--frame N` of the animation.
  - **Video**: `out.mp4` (or `.mkv`/`.webm`) renders the frame range as H.264 through Blender's
    FFmpeg. The range is the mechanism animation, or `--seconds S`. `--turntable` orbits the camera
    once over the video (a seamless loop) and works for static models too. The camera is framed on
    the bounds swept over the whole animation, so moving parts stay in shot. Persistent data keeps
    the BVH between frames.

```
# still
cargo run --release -p kb_app -- model.mpd --export-gltf model.glb
blender -b --factory-startup -P tools/render/render_gltf.py -- model.glb model.png --samples 128 --size 1600x1200
# video of the mechanism running from its motors
cargo run --release -p kb_app -- model.mpd --drive motors --anim 4 --export-gltf model.glb
blender -b --factory-startup -P tools/render/render_gltf.py -- model.glb model.mp4 --samples 32 --size 1280x720
# turntable of a static model
blender -b --factory-startup -P tools/render/render_gltf.py -- model.glb spin.mp4 --turntable --seconds 8
```

## Results (8270 Tower Crane, 100 parts, RTX 3070)

| Step | Time |
|---|---|
| Export (load, bake High LOD, connectivity, mechanism) | 0.7–0.9 s, 4.3 MB `.glb` |
| Blender import + material swap | 0.8–1.0 s |
| Cycles render 1200×900, 64 samples + denoise (OptiX) | 5.1–5.4 s |
| First-ever OptiX render | +~130 s (one-off kernel compile, cached afterwards) |

Video (Hockey Stick Lift, 1278 parts, 62 moving bodies, RTX 3070):

| Step | Time |
|---|---|
| Export with `--drive motors --sim-time 0.5 --anim 4` (121 frames) | 1.8 s, 15.4 MB `.glb` |
| Still, 1200×900, 64 samples, frame 60 | 5.6 s |
| Video, 121 frames, 960×720, 32 samples | 290 s (2.4 s per frame), 0.7 MB H.264 |
| Crane turntable, 60 frames, 640×480, 16 samples | 60 s |

The render quality is in the same class as a Studio photoreal render: glossy plastic, soft shadows,
correct colours, rounded edge highlights. Posing works: `--drive auto --rpm 60 --sim-time 3` moves
the crane's gear train (7 parts change transform). A GBC module run from its motors would show this
better.

## In the app (2026-10-26)

**Render…** in the top bar opens a Render window (`crates/kb_app/src/render.rs`). It does not
block the 3D view, so the camera can still be moved while it is open.

- **Still image** (PNG) or **Video** (MP4).
- **Camera**: *Current view* (the 3D view's eye, target and vertical field of view, mapped into
  Blender space, so the render frames what the screen shows), or a preset (Three-quarter, Front,
  Back, Left side, Right side, Top) fitted to the model in Blender.
- **Video**: Motion (*Run the motors* unless something already drives it, *As it runs now*, or
  *None*), *Turntable* (one camera orbit, so the video loops), length and fps (24–60).
- **Settings**: size presets (HD … 4K, 4:3, square, portrait) or a custom size; quality (Draft 16,
  Good 64, High 128, Final 512 samples, or custom); lighting (Blender's studio lights); a
  transparent background for stills (the floor becomes a shadow catcher); GPU on or off.
- **Blender** is found by itself (`BLENDER`, `Program Files/Blender Foundation/*` newest first,
  `/Applications/Blender.app`, `PATH`), or chosen with *Choose Blender…*. The script is embedded in
  the app and written next to the exported scene (`<cache>/render/`) for each render.
- The render runs in the background: export (from the model in memory, with its edits and current
  pose) on a worker, then Blender as a child process. The script prints `[progress]` lines, which
  drive a progress bar (samples for a still, frames for a video). The job can be cancelled; closing
  the app stops Blender. When it finishes, the window shows a preview of a still, plus **Open** and
  **Show in folder**.
- The choices are saved in the user settings (`render`).
- Headless: `kinebrick-studio model.ldr --render out.png|out.mp4` runs the same job with the saved
  settings and the `--yaw/--pitch/--zoom` view. `--open-render` opens the window at start (for
  `--ui-screenshot`).

## Cycles built in (2026-12-12)

Blender no longer has to be installed. `tools/cycles` builds `kinebrick-render`, a small C++
program on Cycles 5.3 (the standalone library, Apache-2.0) and Blender's precompiled libraries,
which ships in a `render/` folder beside the app (about 130 MB on Windows: Embree, OpenImageDenoise,
OpenImageIO and the rest). See `tools/cycles/README.md` for building it.

- **Same input, same output.** It reads the `.glb` the app exports (`cgltf`) and takes the Blender
  script's arguments and progress lines, so `render.rs` runs either with the same arguments: the
  built-in renderer by default, Blender when *Renderer › Blender* is chosen (or when a build has no
  renderer of its own). Materials, gaps, rounded edges (Cycles' bevel node), lighting, camera fit and
  tone mapping are the script's. On the Hockey Stick Lift (1277 parts, 1200×900, 64 samples) the two
  pictures differ by about 1 grey level in 255 on average.
- **Not built in:** wear and fingerprints (the script's procedural textures) and OptiX (its SDK
  may not be redistributed). GPUs are CUDA, HIP and Metal; their kernels are built in CI.
- **Videos.** The renderer writes numbered frames; the app hands them to FFmpeg (the Fast engine's
  writer). The mechanism's animation and the camera path are sampled per frame from the `.glb`.
- **Platforms.** Windows x64, Linux x64, and Apple silicon Macs. Cycles 5 has no libraries for
  Intel Macs; the universal app's Intel half renders with Blender.
- **Pitfalls met on the way** (Cycles as a library, unlike in Blender): lights need `use_mis` set
  (Blender sets it; without it a glossy floor gets bright specks), objects moved between frames need
  `Object::tag_update` (not only `set_tfm`), and a light's shadow-catcher flag decides whether its
  shadows reach a transparent picture.
- **Licences.** The libraries' notices ship in `render/licenses` (Blender's `release/license`).
  Blender's OpenImageIO has libheif (LGPL-3.0) linked in; it stays replaceable as a shared library.
  Eyesight-NG (an Apache-2.0 Cycles build for Studio) rebuilt OpenImageIO without it instead.

## Where the materials come from

The materials are our own: Cycles' standard Principled BSDF with a few settings per LDraw finish
(`FINISHES` in `tools/render/render_gltf.py`, repeated in `tools/cycles/src/main.cpp` and
`crates/kb_render/src/look.wgsl`). Colours and finishes come from LDraw's `LDConfig.ldr`, the light
maps are CC0 (Poly Haven), and the tone mapping is Khronos PBR Neutral. No values are taken from
Studio's material files, and none should be (see `CONTRIBUTING.md`): tune against photos of real
parts instead.

## Gaps and next steps

- **Fit with the vision.** "Rendering for print" is a non-goal in `00-vision.md`. The renderer stays
  outside the app (Blender), but rendering is now an app feature; `00-vision.md` should say so.
- **Balls.** Videos show the mechanism only. Once the ball physics (S08) exists, export balls as
  instanced spheres with their own keyframes.
- **Loose parts.** Parts with no connection to the model render where they were placed (a stray
  white part lies on the floor in the Hockey Stick Lift export).
- **Materials.** Add stud logos (we bake plain studs), and real glitter/speckle and printed-part
  textures.
- **Big models.** Not yet measured on 20k+ parts. glTF mesh sharing keeps the file small, and
  Blender links shared meshes, but the material-swap pass and BVH build should be timed.
- **Wear and fingerprints** in the built-in renderer (as shader nodes, like the script's).
- **Time estimate.** The window shows the frame count but not how long a render will take.

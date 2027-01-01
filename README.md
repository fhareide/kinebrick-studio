# Kinebrick Studio

A fast, Technic-first LEGO® building and **mechanism simulation** tool built on the open
[LDraw](https://www.ldraw.org/) parts library, written from scratch in Rust.

Build a model, drop in a real LEGO motor and a battery box, press play: axles turn, gears mesh,
linkages swing, chains run, and Great Ball Contraption (GBC) balls get lifted, rolled and dumped,
with motors that slow down and stall under real load.

> Status: **v0.7.14**, early and changing fast. What it does now:
> - **Build**: place parts from the palette, snapping to their connections (keyed fits first,
>   turning up to 45° to fit), move and rotate on a grid, swing parts about a link, connect two
>   parts with the Connect tool, make and release submodels, hide parts.
> - **Flexible parts**: chains and treads, rubber bands (twisted, or as springs), strings,
>   flexible axles, hoses, pneumatic tubes and electric cables, bent by hand with live shapes;
>   LDCad's hoses and cables convert on opening.
> - **Mechanisms**: gear trains at the right ratios, linkage loops (4-bars, crank-sliders),
>   universal and ball joints, cams, Geneva drives, friction drives, slip clutches, limits and
>   stops, all shown and changed in the **Selection** pane's Mechanism folds.
> - **Simulate**: motors, battery boxes and speed regulators wired by cable, real motor torque
>   that slows and stalls under load, gravity and contacts, vehicles on a floor, loose
>   assemblies resting on the model, pneumatics with pumps, valves and cylinders, and GBC balls
>   lifted and dumped. The **Play** pane has a knob per motor and part you drive, and a timeline.
> - **Checks**: problems (locked or jammed gear trains, binding linkages, loose parts) with fixes
>   to apply, placement that is a little off, and parts passing through each other.
> - **Files**: `.ldr`, `.mpd` and Studio `.io` (tested up to 46k parts); **Export clean LDraw**
>   writes the model without Kinebrick's own lines. `--diff` and **Compare with…** show what
>   changed between two versions.
> - **Help**: a manual with hover cards and clips, interactive tutorials, and the Console.
>   Agents (AI assistants) can read and set up the open model over MCP when turned on in
>   **Settings › Agents**.
>
> Start at [docs/00-vision.md](docs/00-vision.md); the plan is in [docs/02-roadmap.md](docs/02-roadmap.md),
> and measurements in [docs/perf-log.md](docs/perf-log.md).

## Build and run

```
cargo run --release -p kb_app -- path/to/model.ldr      # or drop a file on the window
cargo test --workspace
cargo xtask library-check                                  # parse + round-trip your LDraw library
cargo xtask gen-stress --parts 20000                       # benchmark model
```

On Windows, release builds are GUI programs, so they open no console window. Run from a terminal,
they still print there, but PowerShell and cmd don't wait for them to finish. For the headless modes
(`--screenshot`, `--report`, …), pipe the output (`kinebrick-studio.exe … | Out-Host`) or use
`Start-Process -Wait`. `cargo run` and Git Bash wait as usual.

### In-app help

Hovering a control shows its help card, and resting a moment longer grows it to a short clip.
F1 opens the manual (Help › Manual). The pages are in `data/help/help.ron`. The clips are GIFs in
`data/help/clips/`, recorded by the app itself from the recipes in `data/help/clips.ron`, which
use the demo models in `data/help/models/`. Record them again after a UI change:

```
cargo run --release -p kb_app -- --record-clips all        # or a comma list: flex-axle,hose
```

Tutorials are recipes in `data/tutorials/`. `--check-tutorials` lists problems in them, and
`--record-tutorial all` (or a comma list) records each as an MP4.

`--mcp` runs an MCP server over stdio for AI agents (see **Help › Agents**).

Choose the LDraw library and the unofficial parts in **Edit › Settings… › Parts library** (each a
folder or a zip), or press **Download latest** there on any platform. Left empty, the library is
found automatically: `LDRAWDIR`, the usual install folders, or `Documents/LDraw` (a folder or
`complete.zip`, plus `ldrawunf.zip`). Add any number of extra folders of parts there too; they are
searched last, so they never hide a library part. `--library <folder|complete.zip>` overrides the
settings for one run.

## Install

[Releases](https://github.com/fhareide/kinebrick-studio/releases) have, for Windows, a per-user
installer (`…-setup.exe`: no admin, installs into
`%LOCALAPPDATA%\Programs\Kinebrick Studio`) and a portable zip (unzip anywhere and run
`kinebrick-studio.exe`), plus a `.dmg` for macOS (drag the app onto Applications) and a `.tar.gz` for Linux
(run its `add-to-desktop.sh` to add the app to your menu). To open `.ldr` and `.mpd` files with a
double click, see *Opening and saving* in the app's manual. Settings live in
`%APPDATA%\Kinebrick Studio` (macOS `~/Library/Application Support/Kinebrick Studio`, Linux
`~/.config/kinebrick-studio`), caches in the platform cache folder, and downloaded LDraw libraries
in `%LOCALAPPDATA%\Kinebrick Studio\library` (macOS `~/Library/Application Support/Kinebrick
Studio/library`, Linux `~/.local/share/kinebrick-studio/library`). Connectors you edit in the
Parts workspace and ball setups you save go to `data\` and `ball-setups.ron` in the settings
folder, read over the shipped `data/`, so updates keep them. Running from a source checkout writes
them in the checkout instead (`data/`, `bench/ball-setups.ron`).

## Documents

| Doc | What |
|---|---|
| [00 Vision and decisions](docs/00-vision.md) | Goals, non-goals, the settled design decisions |
| [01 Architecture](docs/01-architecture.md) | Crate layout, data flow, threading, units |
| [02 Roadmap](docs/02-roadmap.md) | Phases, milestones, benchmark mechanisms |
| [specs/](docs/specs/) | One codespec per subsystem (S01–S14) |
| [research/](docs/research/) | Notes on LDCad's approach to the same problems, rendering, and the MCP server |

## Codespecs

| # | Spec | Crate(s) |
|---|---|---|
| S01 | [LDraw library and parser](docs/specs/S01-ldraw-library.md) | `kb_ldraw` |
| S02 | [Mesh baking and collision proxies](docs/specs/S02-mesh-baking.md) | `kb_mesh` |
| S03 | [Part metadata (connectors + mechanics)](docs/specs/S03-part-metadata.md) | `kb_partdata` |
| S04 | [Connectivity graph](docs/specs/S04-connectivity.md) | `kb_connect` |
| S05 | [Mechanism model and kinematic solver](docs/specs/S05-mechanism-solver.md) | `kb_mech` |
| S06 | [Dynamics and load model](docs/specs/S06-dynamics.md) | `kb_mech` |
| S07 | [Motors, power and controls](docs/specs/S07-motors-electrics.md) | `kb_electric` |
| S08 | [Physics world (balls and contact)](docs/specs/S08-physics-world.md) | `kb_physics` |
| S09 | [Flexible parts](docs/specs/S09-flex-parts.md) | `kb_flex` |
| S10 | [Simulation orchestrator](docs/specs/S10-sim-orchestrator.md) | `kb_sim` |
| S11 | [Renderer](docs/specs/S11-renderer.md) | `kb_render` |
| S12 | [Editor: document, snapping, tools](docs/specs/S12-editor.md) | `kb_model`, `kb_editor` |
| S13 | [File format and interop](docs/specs/S13-file-format.md) | `kb_model` |
| S14 | [App shell, UI and testing](docs/specs/S14-app-ui-testing.md) | `kb_app`, `xtask` |

## Contributing

Bug reports and pull requests are welcome: see [CONTRIBUTING.md](CONTRIBUTING.md). Report security
problems privately, as [SECURITY.md](SECURITY.md) says.

## License

Code: [MIT](LICENSE-MIT) or [Apache-2.0](LICENSE-APACHE), at your option. Part metadata in `data/`:
[CC BY 4.0](data/LICENSE-CC-BY-4.0.txt), with the exceptions in [data/README.md](data/README.md). The
largest is `data/ldcad-shadow`, a copy of
[LDCad's shadow library](https://github.com/RolandMelkert/LDCadShadowLibrary) under its own licence,
CC BY-SA 4.0 (see its `LICENSE.md` and `SOURCE.md`). The LDraw library is not bundled.
It is downloaded on first run, or you point the app at an existing install. It is CC BY 4.0 by
ldraw.org contributors.

Dragged parts snap the way they do in [LDCad](https://www.melkert.net/LDCad), with the agreement of its
author, Roland Melkert.

The fonts in the app keep their own licences (beside them in `crates/kb_app/assets/fonts/`). The
downloads list the licences of the Rust crates in `THIRD-PARTY-LICENSES.txt`, which `cargo xtask
notices` writes.

LEGO® is a trademark of the LEGO Group, which does not sponsor, authorize or endorse this project.

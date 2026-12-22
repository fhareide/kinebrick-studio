# An MCP server for Kinebrick Studio

Status: first slice built 2026-11-02 (`crates/kb_app/src/mcp.rs`), and the read-only half of the live
link (`crates/kb_app/src/live.rs`). The spike was throwaway and is not in the repo.

## Decisions (2026-11-02)

- **First slice:** built as below.
- **Audience:** developers first. `--mcp` is not in the manual yet; the help topic and the entry with
  the command to copy come once it has proved useful.
- **Next:** the live link (slice 3) before edits on a copy (slice 2), after the subassembly and
  hiding work lands. The part handles from slice 2 are needed by agent edits either way, so they
  move into the live link's work.
- **Live access:** a setting, off by default, with a visible mark while an agent is connected.

## Recommendation

Add MCP as a mode of the app, `kinebrick-studio --mcp`, speaking stdio, built on `rmcp`.

- **Headless first, live connection later, one tool layer for both.** The agent always starts the
  same `--mcp` process. It works on its own copy of a model, and later it can also reach a running
  window.
- **Start read-only:** report, still render, part search and diff. These wrap flags that already
  work, so the first slice changes no engine code and can write nothing over the user's files.
- **Be clear about what the first slice buys.** An agent with a shell can already run these flags.
  The gain is typed tools, pictures returned to the model, and reach to clients with no shell. What
  the command line cannot do at all is connection-aware placing and working in the open window:
  those are slices 2 and 3.

## What to expose, by value

| # | Tools | Why | State today |
|---|---|---|---|
| 1 | Check a model: parts, missing parts, connector coverage, loose parts, jams, binding, problems | The agent's feedback loop; everything else depends on it | `kb_sim::report::Record`, already serde; `--report` |
| 2 | Render a still | Lets the agent see what it did, and is not available as a tool result today | `--screenshot`, about 2 s; needs a GPU |
| 3 | Search parts, part info with connectors | An agent cannot build without knowing the parts | `kb_ldraw` `Query`; connectors via `kb_editor::snap::ports` |
| 4 | Place and connect parts, with undo | The real prize, but needs a new call (below) | `kb_engine::World` for add, move, remove, undo |
| 5 | Run motors, ball runs, static torque, interference | Tests a mechanism, not just its shape | `--drive motors`, `--ball-test`, `--torque`, `--interference` |
| 6 | Diff two models, turntable, video, glTF | Useful, not needed early | `--diff`, `--rendered`, `--export-gltf` |

Left out: raw `--ui-actions` (pixel coordinates, no reply), and anything that changes settings or
downloads the library or FFmpeg.

## What is usable as a base

- **`kb_engine::World` is the base for editing.** It is headless and synchronous, with add, move,
  remove, undo, redo, step, balls, problems, poses and state hashes, and it already serves the game.
- **`headless.rs` is not a library.** `kb_app` is binary-only and `ModelView` needs a renderer, so
  rendering is reachable only from inside the app's binary. That is the main reason for a flag over
  a separate binary.
- **The CLI flags are a sound first layer.** `--mcp` starts itself as a child per heavy call, as
  `xtask regress` does. Three things come free: other output cannot reach MCP's stdout, a hung
  solve can be killed, and a panic does not take the server down.
- **`--ui-actions` is a vocabulary, not an interface.** `ui_queue` does show the way into the frame
  loop for slice 3.
- **`xtask` and `bench/` are not a base.** `xtask` does not ship, and `bench/` is only output.

Gaps found:

1. **Agents cannot place by connector.** `snap::candidates` and `World::snap_placement` work in
   screen space, from a camera and a cursor, and an agent should not work out LDU poses by hand.
   Slice 2 needs "put this part's connector on that part's connector". Pointing a made-up camera at
   the target, as the engine's Paddle test does, is a cheap first version.
2. **Part indices shift when parts are removed.** Results need handles that last, built on the
   editor's `LineId`. Line numbers in edit scripts have the same problem.
3. **`println!` in the engine.** `kb_sim` has 34 (`balls`, `report`, `export`) and `kb_app` 134. In
   the `--mcp` process any of these corrupts the protocol, because stdout may carry only MCP
   messages. Running them in child processes avoids this; the cleaner fix is returning `Record`
   instead of printing.
4. **Feature trap.** `kb_engine` turns on `deterministic` by default, which Cargo would merge into
   Studio (Rapier's enhanced determinism and libm). `kb_app` must depend on it by path with
   `default-features = false`; a member cannot turn that off through a workspace dependency that
   leaves it on.
5. **The library comes from `kb_sim::open_chosen`, not `Engine::open`.** Open it the way Studio does
   and pass it in with `Engine::with`, or the server may use a different library from the window.

## Headless, live or both

Both, in that order.

**Headless** needs no window and cannot disturb an open model. `--mcp` holds a `World` per handle
for edits, and its handles are explicit tool arguments, which is what the current spec expects now
that it has no sessions.

**Live** is a small change to the loop and a larger change to behaviour:

- A background thread in the app takes requests on a private connection and hands them to the event
  loop through winit's `EventLoopProxy`, replying over a channel. Winit 0.30 has `user_event`;
  `App` does not use it yet.
- The loop redraws all the time (`about_to_wait`), so polling in `redraw` would seem enough, but a
  covered or minimised window may stop drawing on macOS or Wayland. Use the proxy. This is untested.
- Edits go through `ModelView::edit`, so they land on the one undo stack and show in the window.
  Label them ("Agent: add 3001").
- **`ModelView::edit` silently ends a chain, band, curve, pivot or transform in progress.** An agent
  edit arriving then would drop the user's work, so the bridge must refuse while a tool session,
  `placing`, a dialog or a pointer drag is active, and say why.

`--mcp` stays the only thing clients start, and it talks to the app over `127.0.0.1` on a random
port. The app listens only when the user turns it on, with a token in a file in the user's config
folder and a visible "agent connected" mark. MCP's own stdio framing can be reused on that line.
Plain `std::net` needs no `unsafe`, which the workspace forbids outside `kb_console`.

## Transport and SDK

**Stdio.** The client starts the server, so there is no port, no token and no firewall prompt.
Streamable HTTP would oblige the app to validate `Origin` against DNS rebinding and to authenticate
callers, and it brings an HTTP stack for no gain on one machine.

**`rmcp` 3.8.0**, the official SDK (Apache-2.0, Rust 1.88, released 2026-10-26). The protocol
changed a lot this year: revision 2026-07-28 removed the `initialize` handshake and sessions, added
a mandatory `server/discover`, and requires `resultType` on results. Clients are mid-move, and
Claude Code runs both a v1 and a v2 runtime. So the server must speak both, which is the case
against writing the JSON-RPC by hand. `rust-mcp-sdk` was at 2025-11-25 when last checked.

Spike on Windows 11, `rmcp` with `server,transport-io,macros` and a binary built as
`windows_subsystem = "windows"` like release Studio, started with no console and driven over pipes:

| Question | Result |
|---|---|
| Serves an old client (`initialize`, 2025-11-25)? | Yes: `tools/list`, `tools/call` |
| Serves a new client (`server/discover`, `_meta`, 2026-07-28)? | Yes; `resultType` is present |
| Returns text and a PNG together? | Yes |
| Exits when stdin closes? | Yes, in under 10 ms |
| Build cost | 53 s clean, 61 crates in all |
| Binary size | 2.7 MB in all, against Studio's 69 MB |

`kb_app` has no `tokio` on native today (only `wasm-bindgen-futures` pulls it in, for wasm), so
`tokio` is new. A `current_thread` runtime only started under `--mcp` keeps it out of normal runs.

Timing on `Helper playground.ldr` (18 parts): `--report` 1.0 s, of which 0.9 s is load;
`--screenshot` 2.0 s. The **first** `--report` took 48.5 s. The cause was not found (a fresh cache,
or a scan of a new binary, are guesses). Tool calls must allow for that, and the server should say
it is working rather than look hung.

## Shipping

A flag in `kinebrick-studio`, not a separate binary.

- **Neither release workflow changes.** A separate binary would need new copy steps in both
  `release.yml` files (the one that really publishes is in `kinebrick-studio-releases`), a second
  `lipo`, and care with the Windows console. `--locked` only needs `Cargo.lock` committed.
- **Rendering needs `kb_app` anyway**, and the Inno installer takes the whole folder, so it needs no
  change either.
- **Nothing to install or add to `PATH`.** The installers do not touch `PATH`, so Studio should
  show the exact command to paste, from Help or Settings:
  - Windows: `%LOCALAPPDATA%\Programs\Kinebrick Studio\kinebrick-studio.exe --mcp`
  - macOS: `/Applications/Kinebrick Studio.app/Contents/MacOS/kinebrick-studio --mcp`
  - Linux: wherever the tarball was unpacked

Docs ship with it: a `help.ron` topic and the `.help()` text. Tests can use the same driver as the
spike, on a bundled example model.

Not tested here: macOS and Linux, including whether an unnotarized app that Gatekeeper has not yet
seen can be started by a client. Ubuntu under WSL can cover Linux, as it did for the engine hashes;
macOS needs a run on a Mac.

## Safety

- **Local only.** Stdio has no listener. The live link binds `127.0.0.1` only, is off by default
  and needs its token.
- **No writing over the user's files.** No in-place save tool. `save_copy` refuses a path that
  exists. `World::save` does not check that today, so the tool must. It already refuses a copy when
  a referenced file was edited, so multi-file edits cannot be saved as a copy yet: report that
  plainly.
- **In the window**, saving goes through the app's own Save dialog: the agent may open it, only the
  user confirms it. Never expose `saveconfirm`.
- **Paths.** Renders go to a folder the server owns and come back inline, so agents supply no output
  paths. Inputs must be model files (`.ldr`, `.mpd`, `.dat`, `.io`).
- **No side effects from `--mcp`.** No settings writes, recent files, autosave or downloads. With no
  library, return an error saying so; downloading stays the user's choice in the app.
- **Tool annotations** mark read-only and destructive tools, but clients treat them as hints.
- **Model files are untrusted text.** Comments and names in a model reach the agent; return them as
  data, and never put them in tool descriptions.

## First slice

`crates/kb_app/src/mcp.rs`, reached by `--mcp` early in `main` before any window code:

| Tool | Does |
|---|---|
| `check_model(path, seconds, motors)` | Child `--report` to a server-owned file; returns `Record` as text and structured content |
| `render_still(path, yaw, pitch, size, focus)` | Child `--screenshot`; returns the PNG inline |
| `search_parts(text)` | In process, on the library |
| `diff_models(a, b)` | Child `--diff`; returns the text |

Each child gets a time limit and is killed on cancel. `crates/kb_app/tests/mcp.rs` drives a real
`--mcp` over pipes as both protocol eras. To use it from Claude Code:

```powershell
claude mcp add kinebrick --transport stdio -- "G:\path\to\kinebrick-studio.exe" --mcp
```

Done when Claude Code, on all three platforms, can check and picture a bundled example, nothing is
written outside the server's folder, and `Cargo.lock`'s additions are reviewed.

**Checked on Windows 11, 2026-11-02, release build:**

- Claude Code (`claude -p`) called `check_model` and `render_still` on `Helper playground.ldr`,
  reported its 18 parts and described the picture.
- All four tools pass on the real library, and both protocol eras pass over pipes.
- A cancelled call's child was gone within 1 s, with nothing more on stdout. Closing stdin during a
  call left no process, and no temporary folder stayed behind.
- Studio grew by about 2.2 MB, from 68.9 to 71.1 MB. The older binary was built from the main
  checkout with other work in it, so that figure is approximate.

**Not checked:** macOS and Linux, and clients other than Claude Code.

## Live link, read-only half

Built 2026-11-02. An agent can look at the open window but not change it.

| Tool | Does |
|---|---|
| `live_status` | The model, unsaved files, Build or Simulate, any tool in progress |
| `live_windows` | The open windows by id (`w1`, `w2`…), with their models |
| `use_window` | Which window the live tools reach, when several are open |
| `set_mode` | Build, Simulate, or stop a play or ball run (not an undo step) |
| `live_check` | Problems and mechanism counts for the model as it stands, unsaved changes included; no simulation |
| `live_render(width, height)` | A still from the window's camera, on a copy of the render choices |
| `live_profile(on, seconds)` | Profiles the play worker: a sample a second of model s per wall s, ms per step, stage own times, islands, how far ahead (added 2026-12-11) |

- **Turning it on:** Settings › Agents, shown in developer mode only and off by default. `--allow-agents`
  turns it on for one run. A scripted run stays off unless given that flag.
- **The link:** `127.0.0.1` at a random port, with the port and a 256-bit token in `live.json` in the
  config folder (mode 0600 on Unix). `--mcp` connects on the first live tool and stays connected. A
  connection that gives no right token within 5 s is dropped.
- **In the window:** requests arrive as winit user events and are answered on the UI thread. "Agent
  connected" comes first in the status bar, so a narrow window cannot cut it off.
- **`render_with`** is the part of `render_to` that does not save the settings.
- `KB_LIVE_FILE` moves the address file, for tests.

**Checked on Windows 11, 2026-11-02:** Claude Code called all three tools on an open window and
described its picture. Wrong and missing tokens were dropped. The address file went when the window
closed, and a call after that said to open Studio. `settings.ron` and `layouts.json` were
byte-identical after a live render. The tests are in `crates/kb_app/tests/mcp.rs`; the window test is
ignored by default as it opens a window.

**Not checked:**

- The Settings checkbox itself: every run used `--allow-agents`.
- A covered or minimised window. `live_render` draws in the frame loop, so it may wait or time out
  there; the other two should answer.
- macOS and Linux.

A killed window leaves its `live.json`, which fails to connect and is harmless, and a
`kinebrick-live-*` temporary folder.

The other half, edits with lasting part handles and the refusal rules, is next.

## Cost

Estimates, not measurements.

| Slice | Work | Size |
|---|---|---|
| 1. Read-only `--mcp` | About 500 lines, docs, test; no engine changes | 1 to 2 days |
| 2. Edits on a copy | Handles, connector placing, `save_copy`, returning `Record` | About 1 week |
| 3. Live link | Proxy, bridge, refusal rules, setting, indicator, three-platform testing | 1 to 2 weeks |

Ongoing: `tokio` and `rmcp` to keep up with (MCP revisions have been breaking), and about 2 MB on
the binary. Slice 3 touches `main.rs` and `view.rs`, so it should wait for the subassembly and
hiding work to land.

## Sources

- [MCP versioning](https://modelcontextprotocol.io/specification/versioning),
  [2026-07-28 changelog](https://modelcontextprotocol.io/specification/2026-07-28/changelog),
  [era compatibility](https://modelcontextprotocol.io/specification/2026-07-28/basic/versioning.md),
  [stdio](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports/stdio),
  [Streamable HTTP](https://modelcontextprotocol.io/specification/2026-07-28/basic/transports/streamable-http),
  [tools](https://modelcontextprotocol.io/specification/2026-07-28/server/tools)
- [Official Rust SDK](https://github.com/modelcontextprotocol/rust-sdk); `rmcp` 3.8.0 on
  [crates.io](https://crates.io/crates/rmcp)
- [Claude Code MCP docs](https://code.claude.com/docs/en/mcp): runtimes, output limits, images
- [`rust-mcp-sdk` status](https://github.com/rust-mcp-stack/rust-mcp-sdk/wiki) (via search, not
  read directly)

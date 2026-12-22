# S14 — App shell, UI and testing (`kb_app`, `xtask`)

## Part A: App shell and UI

### A1. Shell

- `winit` event loop, plus `wgpu` surface, plus `egui-winit`/`egui-wgpu`. We own the loop (no
  eframe), so the 3D view, egui and the sim snapshot pipeline share one frame schedule.
- **First run:**
  1. Library discovery (S01). If nothing is found, offer to download the LDraw library, showing the
     source URL and size and asking the user before downloading.
  2. Build the index cache.
  3. Open an example model.
- Settings live in `settings.ron` in the platform config dir (`directories` crate): library roots,
  units, keymap, render quality, sim rate and theme.
- Crash safety: autosave (S12 §2), and a panic hook that writes a log and the last command list.

### A2. Workspaces (top-level modes)

| Workspace | Panels |
|---|---|
| **Build** | Part bin · 3D view · Properties (part, colour, pose, connectors) · Model tree (submodels, groups, steps) · Diagnostics |
| **Mechanism** | 3D view with drivetrain overlays · Mechanism inspector (bodies, joints, couplings, DOF report, jams, "explain this joint") · Gear-train table (axle → rpm, ratio, torque) |
| **Electrics** | A schematic of batteries, controllers, motors and wires (auto-laid out, editable) · Remote/control panel · Battery and motor telemetry plots |
| **Simulate** | 3D view · Transport bar (play/pause/step/speed/record) · Live controls · Telemetry (rpm/torque/current plots, throughput, jam list) · Stage timing bar |
| **Part Data** | The metadata authoring mode (S03 §7) |

Panels dock and tab via `egui_dock`. Layouts are saved per workspace.

### A3. Telemetry and plots

- `egui_plot` for time series: motor rpm, torque, current, battery voltage, and ball throughput.
- Probes: right-click any axle and choose "probe", which adds rpm and torque series for it.
- Export a probe series to CSV.

### A4. Accessibility and UX

- All colours in overlays have colour-blind-safe alternatives, chosen as a setting.
- UI scaling (egui `pixels_per_point`), and dark and light themes.
- Units are switchable ([01-architecture.md](../01-architecture.md) §Units).

---

## Part B: Testing, benchmarks, CI

### B1. Test layers

| Layer | Tooling | Location |
|---|---|---|
| Unit | `cargo test` | inside each crate |
| Property | `proptest` | grid expansion, connectivity invariance, undo/redo, gear rule |
| Snapshot | `insta` | resolved part data, connectivity graphs, DOF reports, diagnostics |
| Analytic physics | custom asserts | S05/S06/S08/S09 tests vs closed-form results |
| Model regression | `cargo xtask regress` | `tests/models/**` with `.expect.ron` (numeric expectations with tolerances) |
| Determinism | `cargo xtask determinism` | hash sequences for `gbc_loop_3`, run twice |
| Render | headless wgpu + image diff | `tests/render/` |
| Fuzz | `cargo fuzz` | LDraw tokenizer, `!KINEBRICK` parser, `.io` reader |
| Perf | `criterion` + `xtask bench` | budgets from each spec; CI fails on regressions > 15% against a stored baseline |

### B2. `.expect.ron` example (illustrative values)

```ron
Expect(
  model: "bench/link_crank_slider.ldr",
  mode: Kinematic,
  driver: Ideal(part: "p1", rpm: 60.0),
  at: [
    (t: 0.25, probe: SliderPos(part: "p7"), value: 31.25, tol: 0.01),  // LDU
    (t: 0.50, probe: SliderPos(part: "p7"), value: 0.0,   tol: 0.01),
  ],
  diagnostics: Exactly([]),
)
```

### B3. Benchmark model set

The set is listed in [02-roadmap.md](../02-roadmap.md) §Benchmarks. Models are authored in GBC
Workshop itself as soon as P3E lands. Before that, they are hand-written LDraw. They are licensed
CC BY 4.0, and each is credited in `tests/models/ATTRIBUTION.md`.

The user's own models can be added to `tests/models/user/`, which is git-ignored by default. A
local regression run uses them when present.

### B4. CI

- GitHub Actions matrix: `windows-latest`, `macos-latest`, `ubuntu-latest`. Stable Rust, pinned by
  `rust-toolchain.toml`.
- Jobs:
  - fmt
  - clippy (deny warnings)
  - test
  - `wasm32` check (core crates)
  - xtask validate-data
  - regress
  - determinism
  - bench (nightly scheduled, with results published as an artifact)
- An LDraw library cache for CI: download `complete.zip` once per library release, cached by
  version.

### B5. Definition of done (every phase)

1. The phase's acceptance tests in the roadmap pass in CI on all three OSes.
2. Its specs are updated to match what was built. A spec change is part of the same PR.
3. There is a demo recording (GIF), and its benchmark numbers are recorded in `docs/perf-log.md`.

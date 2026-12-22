# Plan: kinematic test pass over the author's models

Status: **built** (TP1–TP3, 2026-10-25); decisions A–D as recommended. First run: TP4. Kinematic only (P3S/P4S): motors turn at their no-load speed, no
forces, no balls. The question it answers: *which of the author's models move as they should,
which do not, and why*, across the whole collection instead of six benchmarks.

## 1. What there is to test

In the author's folder of models (surveyed 2026-10-25):

| Kind | Files | Readable today |
|---|---|---|
| `.ldr` / `.mpd` | 199 | yes |
| Studio `.io` | 181 | not yet: zip archives encrypted with Studio's public password (`soho0909`), holding `model.ldr` (and older `model2.ldr`, `modelv1.ldr`); 56 have an `.ldr`/`.mpd` of the same name next to them, 125 do not |
| LDD `.lxf` | 3 | no (out of scope) |

So about **324 distinct models**: 199 LDraw files plus 125 `.io`-only. The largest are Berthil van
Beek's Rollercoaster versions (7–10 MB) and GBC-Tower-II (5.5 MB, 46k parts).

## 2. Design

**Process per model, driven by an xtask.** `cargo xtask test-pass` finds the models and runs the
app binary once per model in a new headless report mode (`kinebrick-studio <model> --report out.json`),
several at a time, each with a timeout. Reasons:
- the report mode reuses everything the app already has: problems (`problems::find`), the joint
  check, floating groups, the placement check, part-data coverage;
- one model that panics, hangs or exhausts memory does not stop the pass: it is recorded as
  *crashed* / *timed out* with its stderr tail;
- models run in parallel without sharing state.

**Report mode (no GPU).** Load and flatten (assemblies split), bake bounds on the CPU (disk mesh
cache), connectivity, mechanism, run the motors, simulate `--sim-time` seconds at 240 Hz, then
write one JSON record. No window, no renderer.

**`.io` reading** (in `kb_ldraw`, next to the existing zip root support): open the archive with
the public Studio password and read `model.ldr`; the record names the inner file. Studio-only part
names that are not in the LDraw library come out as *missing parts*, already counted.

**Which file to test.** An `.io` with a same-named `.ldr`/`.mpd` beside it is skipped (the LDraw
export is what the author works from). Folders named `backup` and `render` are skipped. Every
other version (`model.ldr`, `model2.ldr`, `_fixN`) is its own entry.

## 3. What each record holds

- Load: parts, unique parts, missing parts (count and top names), part-data coverage, times
  (load, connectivity, mechanism, simulation).
- Mechanism: bodies, moving coordinates, gear trains, linkage loops, motors found / driven.
- After `--sim-time` (default 5 s): islands turning, jammed, binding, at a limit, locked trains;
  **joints apart** (solver failure: should always be 0).
- Problems: each blocker and warning title (motor drives nothing, locked train, binding...).
- Floating: loose groups and parts (≤ 10 parts), separate assemblies (see `xtask floating`).
- Placement check: near misses, proposals (no sweep; see §6).

## 4. Verdict and ranking

One verdict per model, the first that applies:

1. **Crashed / timed out / failed to load**: our bugs, top of the list.
2. **Solver failure**: joints apart after simulating.
3. **Blocked**: a motor drives nothing, a driven train is locked or jammed, a linkage binds or
   stops at a limit.
4. **No drive**: no motor found (static models, or motors we do not know); see decision B.
5. **Runs with gaps**: everything driven turns, but loose parts or many near misses remain.
6. **Runs**: everything driven turns, nothing loose.

Within a verdict, models sort by part count (bigger first). Across the pass, two aggregate
tables: **parts most often loose** (with whether they have connector data: the data to-do list,
weighted by how many models it unblocks) and **most common blockers**.

## 5. Output

- `docs/test-pass.md` (generated, committed): summary counts per verdict, the ranked model table
  (verdict, parts, coverage, turning/blocked, loose, near misses, time, main problem), and the
  aggregate tables.
- `bench/test-pass.json` (committed): one record per model, stable order, so `git diff` between
  runs shows what a change fixed or broke. The xtask also prints *improved* / *regressed* against
  the previous JSON before overwriting it, as the last lines of its output. `--against <json>`
  compares with a kept run instead: a change made in several steps is measured against where it
  started (a Real motors regression of one step was missed in 2026-11, because the next step's
  run compared with it and found nothing).

## 6. Costs and limits

- Expected time: most models under 5 s each; the tower about 30 s (5 s of simulation is 23 s
  there); rollercoasters unknown. With 6 processes in parallel, roughly 10–20 minutes for the
  whole pass on a warm mesh cache. Timeout 180 s per model.
- **No interference sweep by default** (it costs up to 12 s per model on top); `--interference`
  turns it on for a slower, fuller pass.
- Kinematic only: a model that "runs" may still stall or spill balls in reality.

## 7. Decisions for the author

- **A. Models with no motor:** drive the first gear train automatically (`--drive auto`, as the
  headless mode can) and label the verdict *ran on auto drive*? *Recommended*: yes, otherwise a
  third of the collection may be untestable (hand-cranked modules, motors we lack data for).
- **B. `.io` next to an `.ldr`:** skip the `.io`? *Recommended*: yes (see §2).
- **C. Commit the reports** (`docs/test-pass.md`, `bench/test-pass.json`)? *Recommended*: yes; the
  JSON diff is the regression signal. The paths in it are relative to the folder of models.
- **D. Simulated time:** 5 s? *Recommended*: 5 s by default, `--sim-time` to change it.

## 8. Tasks

| Id | Task | Done when |
|---|---|---|
| TP1 ✅ | `.io` reading in `kb_ldraw` (password zip, `model.ldr`), with a test on a generated archive | the app opens an `.io` from the command line and from Open… |
| TP2 ✅ | `--report out.json` headless mode without GPU: the record of §3 | the Hockey Stick Lift fix5 record matches what the existing reports print |
| TP3 ✅ | `cargo xtask test-pass [--root] [--jobs N] [--sim-time S] [--timeout S] [--interference]`: discovery and skips (§2), parallel runs with timeouts, verdicts (§4), `docs/test-pass.md`, `bench/test-pass.json`, improved/regressed against the previous run | a full pass over the folder completes, crashes and timeouts included |
| TP4 | First full run; review the report with the author; turn the top blockers and data gaps into follow-up tasks | the author has a ranked list of what to fix |

## 9. First run (2026-10-25)

324 models, 6 at a time, 5 s simulated, about 3.5 minutes wall.

- **Run 1:** 17 crashed, all one bug: a model whose parts are all missing or without data gives
  an empty graph, and the mechanism started its tree walk at a body 0 that did not exist
  (`kb_mech`, fixed, test `a_model_with_no_parts_builds_an_empty_mechanism`). 1 timed out:
  GBC-PassCircle (50 linkage loops; one island of 152 coordinates and 40 loops costs about
  126 ms per step, so 5 s takes about 150 s).
- **Run 2 (committed report):** 0 crashed, 0 timed out; 39 blocked, 133 no drive, 128 run with
  gaps, 24 run; 70 on auto drive.

**Follow-ups**, most models first:
1. *Motor 58120 (PF Medium) turns nothing* in 15 models, 99499 (PF Large) in 4: too many to be
   building mistakes; check the motor output data against how these models mount them.
2. *Linkage binds* in 18 models (Basket Shooter variants, Rollercoaster, Robot Dreams, Ball
   Factory): sort slop (near misses, the placement check) from solver limits.
3. *Data:* 62519 (3L universal joint centre) is loose in 25 models: placed as a separate part
   it needs the `UJointCross` data the 3326 centres have. Grooved tiles (3069b, 6636, 3068b) and
   the 42610 wheel rim are loose without data.
4. *Solver speed* on large loop islands (PassCircle): 126 ms per step for 152 coordinates.
5. *Loose pins, axles and bushes* (2780, 32062, 59443, 6558, ...) in 50–86 models each, all with
   data: mostly slop; the placement check per model.
6. *Missing parts* are mostly Studio-only (`bb0339c01` in 15 models) and LDCad rubber-band
   segments: not ours to fix; a Studio part map would come with Studio import (P9).

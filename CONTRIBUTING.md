# Contributing to Kinebrick Studio

## Reporting a problem

Open an issue and attach the model (`.ldr`, `.mpd` or `.io`) if you can: most problems show only on
the model they happened in. Only attach models you are happy to make public. In the app, **Help ›
Report a problem…** collects the version and the last error for you.

Report security problems privately: see [SECURITY.md](SECURITY.md).

## Changing the code

You need a stable Rust toolchain (`rust-toolchain.toml` picks it). On Linux also install
`libxkbcommon-dev libwayland-dev libudev-dev`.

```
cargo run --release -p kb_app -- path/to/model.ldr
cargo test --workspace
```

Before you open a pull request, run what CI runs:

```
cargo fmt --all -- --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

- Open an issue first for anything large, so we can agree on the approach.
- Add a test for a bug you fix or a behaviour you add.
- Start with [docs/01-architecture.md](docs/01-architecture.md) for how the crates fit together. The
  specs in [docs/specs/](docs/specs/) cover each subsystem, and [docs/style-guide.md](docs/style-guide.md)
  covers the interface.
- `cargo xtask regress`, `sim-bench`, `test-pass`, `floating` and `data-report` use models that are not
  in the repository. Set `KB_MODELS` to the folders that hold yours (a list, separated as `PATH` is).
  `regress` and `sim-bench` skip the models they don't find.

## Part data

Fixes to connectors go in `data/parts` or `data/p`, not in `data/ldcad-shadow`, which is a copy of
LDCad's shadow library.

## Where a contribution may come from

Only contribute what you wrote yourself or may pass on under the licences below. Do not contribute code
or data taken from another program, or worked out by decompiling or disassembling one. For parts,
measure the LDraw geometry or a real part. Say in the pull request where any third-party material comes
from and what its licence is.

## Licence

Unless you say otherwise, what you contribute to the code is licensed under both the
[MIT](LICENSE-MIT) and [Apache-2.0](LICENSE-APACHE) licences, and what you contribute to `data/` under
[CC BY 4.0](data/LICENSE-CC-BY-4.0.txt), with no further terms.

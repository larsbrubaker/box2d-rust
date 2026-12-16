# box2d-rust

A pure Rust port of [Box2D v3](https://github.com/erincatto/box2d), Erin Catto's 2D physics
engine, including cross-platform deterministic math.

[![crates.io](https://img.shields.io/crates/v/box2d-rust.svg)](https://crates.io/crates/box2d-rust)
[![docs.rs](https://docs.rs/box2d-rust/badge.svg)](https://docs.rs/box2d-rust)
[![License](https://img.shields.io/badge/License-MIT-lightblue.svg)](LICENSE)
[![Live Demo](https://img.shields.io/badge/Live_Demo-Interactive-blue)](https://larsbrubaker.github.io/box2d-rust/)

## Interactive Demo

[Download Box2D Studio](https://github.com/larsbrubaker/box2d-rust/releases/latest)
for macOS, Windows or Linux, or choose **Install** in
[Rust Apps Launcher](https://github.com/larsbrubaker/Launcher/releases/latest) v0.1.5 or newer.
The desktop packages run without Rust or Git.

Click a tree row or press Tab to browse with the keyboard. Up and Down move
through visible rows. Right expands a category or enters it. Left returns to
the category or collapses it. Enter opens the highlighted scene. Press Esc or
click the viewport to use the arrow keys for movement again.

**[Try it in your browser — no installation required](https://larsbrubaker.github.io/box2d-rust/)**

[![box2d-rust demo](readme_hero.jpg)](https://larsbrubaker.github.io/box2d-rust/)

Box2D Studio runs the same Rust application on the desktop and in WebAssembly.
Browse 155 entries in 16 categories. Expand several branches at once or choose
**Expand all**, then click a scene. Try [Benchmark → Washer](https://larsbrubaker.github.io/box2d-rust/?scene=Benchmark%2FWasher),
**Tumbler** or **Many Tumblers**. Drag a dynamic shape to grab it, drag empty
space to pan, scroll to zoom about the pointer, or Shift-click to push bodies.
Space pauses, period steps, R restarts and F resets the camera. System follows
your platform theme and the Light and Dark buttons override it.

## Port status

The reference submodule tracks [1b7aa84](https://github.com/erincatto/box2d/commit/1b7aa84014e40caeb90cd80523d08f1473a2ebbc).
Falling Hinges matches the reference sleep step and transform hash in single
precision (299, `0x465F3DF4`) and double precision (337, `0x7FCA93B8`).
This revision uses Rust snapshot version 3 and recording version 3.4.
Studio exchanges fixed-width recordings between native and WASM builds
using the same schema and precision. Earlier images require their original build.

Studio also imports and exports compatible Box2D 4.1 recordings with native snapshot
version 15. See [Studio coverage](demo/native/README.md) for format limits,
sample comparisons and instructions for running the regression suites.

| Area | Ported | Tests |
|---|---|---|
| Foundation: math_functions, core/constants, id, bitset, id_pool, table, types | ✅ | ✅ (test_math/id/bitset/table.c) |
| Collision: aabb, distance (GJK/TOI), hull, geometry, manifold, dynamic_tree | ✅ | ✅ (test_collision/distance/shape/dynamic_tree.c) |
| Broad phase: proxy ops, move buffer, pair update → contact creation | ✅ | ✅ |
| Dynamics: body/shape/contact lifecycles, constraint graph, solver sets, islands | ✅ | ✅ |
| Joints: distance, motor, filter, prismatic, revolute, weld, wheel, motion lock, mover, pogo | ✅ | ✅ |
| Solver: coupled normal impulses, deferred restitution, staged stepping, sensors, sleeping, continuous | ✅ | ✅ (test_world.c) |
| World API: queries, casts, character movers, explosions, all setters | ✅ | ✅ |
| Determinism: hand-rolled trig, bit-exact FallingHinges vs the C build | ✅ | ✅ (test_determinism.c) |
| Snapshots: `world_snapshot` / `world_restore`, deep state hash | ✅ | ✅ (test_snapshot.c) |
| Recording: Rust operation stream with seed snapshot and state hashes | ✅ | ✅ (test_recording.c) |
| Replay player: incremental playback, keyframe ring, timeline scrub, outliner | ✅ | ✅ (test_recording.c viewer subtests) |
| Debug draw: `world_draw` with the complete `DebugDraw` trait + color palette | ✅ | ✅ |
| Large world mode (`double-precision` feature = `BOX2D_DOUBLE_PRECISION`) | ✅ | ✅ (test_large_world.c) |

Worlds are owned Rust values. Native steps reuse a worker pool or run through
a host scheduler supplied with `tasks::with_executor`. Work includes pair
generation, collision updates, tree rebuilds, island splitting, solver batches,
body finalization, continuous collision and sensor queries. Results are applied
in deterministic order. Pre-solve callbacks stay on the calling thread.
The caller can advance the phases with `world_begin_step` and
`world_continue_step`. Studio uses up to eight threads on browsers with
cross-origin isolation and shared memory. Other browsers use the serial build.
Contact kernels
use SSE2, AVX2, NEON or WASM SIMD128 where available, with a portable fallback.

### WASM targets

On `wasm32-unknown-unknown` the default `web-time` feature supplies the profiling clock
(`performance.now()` through `wasm-bindgen`), which is what browsers want. Non-browser WASM
hosts (Wasmtime, WASI runtimes, ...) have no `__wbindgen_placeholder__` module, so those
imports make the module fail to instantiate. Build without them:

```toml
box2d-rust = { version = "1.4", default-features = false }
```

If you already build with `default-features = false` (for any reason) and want to keep the
browser clock on wasm, add `features = ["web-time"]` — it moved out of the always-on
dependencies in 1.4.0.

Without a clock, every `Profile` field reads zero; simulation and determinism are
unaffected. To get real timings, hand the crate a host clock returning monotonic
nanoseconds:

```rust
box2d_rust::timer::set_clock(Some(host_nanos));
```

## Historical single-worker benchmarks

These measurements predate the current SIMD and worker implementation.

The port is measured against the C reference using the C repo's own `benchmark` app (10
scenes) and a line-for-line Rust port of it (`examples/benchmark`, run with
`cargo run --release --example benchmark`). Both used a single worker (C with `-w=1`), the
same scenes, the same constants, `dt = 1/60`, 4 sub-steps, and the warm-up step excluded.

Methodology: scenes are measured **interleaved** — C then Rust for each scene, back-to-back,
minimum of 2 runs kept per scene. This mobile CPU thermally throttles under sustained load,
so a sequential whole-suite comparison (all of C, then all of Rust) is unfair: the second
suite runs hotter and slower. Measuring each scene's C and Rust builds from equal thermal
state makes the ratio — the stable quantity — meaningful; absolute times still vary with
hardware. Rust runs second within each scene pair, so any residual thermal drift biases
against Rust. Intel Core i7-7660U (2C/4T mobile, 2017) · 8 GB RAM · Windows 10 · rustc 1.91.0
(release) vs MSVC 19.x /O2 (VS 2022 Build Tools) · C reference @ submodule pin `56edae7` ·
updated 2026-07-19.

Total ms for the scene's full step count (min of 2 runs, interleaved):

| Scene | Steps | C (ms) | Rust (ms) | Rust / C |
|---|---|---|---|---|
| compounds | 500 | 3676 | 4869 | 1.32× |
| joint_grid | 500 | 5933 | 6737 | 1.14× |
| junkyard | 800 | 8829 | 12003 | 1.36× |
| large_pyramid | 500 | 3189 | 4676 | 1.47× |
| many_pyramids | 200 | 6427 | 9318 | 1.45× |
| rain | 1000 | 18250 | 21312 | 1.17× |
| smash | 300 | 3933 | 4568 | 1.16× |
| spinner | 500 | 10468 | 12097 | 1.16× |
| tumbler | 750 | 3075 | 3466 | 1.13× |
| washer | 500 | 11749 | 13895 | 1.18× |

Geometric mean ≈ **1.25× slower than C** (range 1.13–1.47×). Progression: 1.9× at first
measurement → 1.45× (release-mode validator gating) → 1.25× (SIMD contact solver).

### What closed the gap

1. **Release-mode validator gating.** The largest single win was not an algorithm change but
   a build-configuration bug. The port ran C's `B2_VALIDATE`-only structure validators (notably
   `b2ValidateIsland`) in **release** builds; on island-churning scenes that walk is effectively
   quadratic. Gating those validators to debug builds (matching C, where `B2_VALIDATE` compiles
   out of release) took spinner from 2.73× to 1.21×, back in line with C.
2. **Build configuration.** Fat LTO + `codegen-units=1`, a zero-copy in-place collide driver
   matching C's access pattern, and minor capsule `sqrt` reuse.
3. **4-wide SIMD contact solver.** Ported C's 4-wide `b2FloatW` contact-solver kernels as safe
   `[f32; 4]` lane-wise Rust: graph colors run wide, the overflow set stays scalar, and per-lane
   op order is identical to C, so the determinism hash is unchanged. This took the geometric mean
   from 1.45× to 1.25× and closed most of the pyramid-scene gap.

## Porting principles

- **Exact behavioral match** — same algorithms, same `f32` arithmetic, same edge cases as the C
  source. Floating-point operations are never reordered or "improved".
- **Determinism preserved** — Box2D's hand-rolled `b2Atan2` and `b2ComputeCosSin` (built for
  cross-platform determinism) are ported bit-for-bit, never replaced with std functions.
- **Tests ported too** — every module lands together with its portion of the C test suite.
- **No stubs** — no `todo!()`, no placeholders; modules are ported whole, in dependency order.
- **Large world mode** — the `double-precision` cargo feature mirrors `BOX2D_DOUBLE_PRECISION`.

The approach follows
[HOW_WE_PORTED_CLIPPER2.md](https://github.com/larsbrubaker/clipper2-rust/blob/main/HOW_WE_PORTED_CLIPPER2.md)
from our Clipper2 port.

## Development

```bash
# Clone with the C reference submodule
git clone --recurse-submodules https://github.com/larsbrubaker/box2d-rust.git

# Run tests (both precision modes)
cargo test
cargo test --features double-precision

# Full pre-commit gauntlet: file lengths, tests, fmt, clippy, build
./scripts/pre-commit-check.ps1   # or .sh
```

### Box2D Studio

Clone agg-gui, agg-rust and tess2-rust from github.com/larsbrubaker into sibling
directories alongside box2d-rust. Build with a recent stable Rust toolchain.

```sh
cargo run --release --manifest-path demo/native/Cargo.toml
cargo test --manifest-path demo/native/Cargo.toml
```

Append `--features double-precision` to the native run or test command for
double precision. The web script builds both precisions, with threaded and
serial WASM variants. Install Bash, Python 3 and these build dependencies.

```sh
rustup toolchain install nightly-2026-11-24 --profile minimal --component rust-src
rustup target add wasm32-unknown-unknown
cargo install wasm-bindgen-cli --version 0.2.127 --locked
./run_demo.sh   # Windows uses run_demo.cmd
```

Use Rust 1.97.1 for the serial WASM build to match CI. GitHub Pages builds Studio on pushes to main.

## Acknowledgments

- [Erin Catto](https://github.com/erincatto) — Box2D author
- [MatterHackers](https://www.matterhackers.com/) — sponsoring the port
- Ported with [Claude Code](https://claude.com/claude-code)

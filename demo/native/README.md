# Box2D Studio coverage

Studio shares Rust application code between the native shell and WASM.
The previous TypeScript gallery remains outside the Pages build.

Set `BOX2D_SCENE` or use `?scene=Stacking/Arch` on the web to open a scene.
Drag a dynamic body to move it, drag empty space or use the right mouse button to pan,
and scroll to zoom at the cursor. Sample-specific gestures appear in the footer.
Drag horizontally across a value to change it. System is the default theme.

## Verification

Initialize the reference submodule and run
`cargo test --manifest-path demo/native/Cargo.toml` from the engine repository.
The catalog test compares the group and title of every registration against
the C++ samples. The simulation test opens all 155 entries and advances 120
ticks, checking finite transforms or the output of world-free geometry demos.
Run `cargo test --release --manifest-path demo/native/Cargo.toml upstream_`
to check the larger release scenes as well. Repeat both commands with
`--features double-precision` for the independent double-precision fixtures.
Set `BOX2D_EXPORT_DIR` to an existing directory when running the export_catalog
test to retain upstream replay files for external verification.

The fixtures in `src/upstream.rs` and its accompanying text files come from
a separate headless build of upstream 1b7aa84. Neither Studio nor the Rust
engine links to that build.

- For 154 scenes we compare the initial state and 120 steps at 60 Hz with one
  worker. Wave Drop uses seed 12345. Each trajectory folds the upstream world
  hash and a separate stream of body, joint and contact counts using FNV-1a
  on 64-bit values. Release fixtures override scenes that differ by build mode.
- Keyboard fixtures exercise 15 scenes. The debug control suite checks 353
  control positions across 77 scenes, each starting from a fresh scene.
  It toggles or activates discrete controls and samples sliders at 25% and
  63%. The expected result folds the state hash and counts over 11 frames.
- Replay starts without a world. Recording tests load upstream files, check
  playback and seek, and exercise both precision modes in the engine.

These checks detect changes in body motion and counts. They cannot establish
that every drawing, query annotation, text entry, sequence of inputs or
long-running simulation matches upstream.

The build compresses editable JSON construction commands in scenes/.
Each array starts with a SimWorld method name followed by its arguments.
Studio decodes only the selected scene. Rust supplies per-frame behavior,
interactive controls, and additional scene builders.

## Interactive samples

- Collision includes direct geometry queries for the ray, sweep, distance,
  manifold and time-of-impact cases. Cast World and Overlap World create
  and remove bodies at runtime. Dynamic Tree uses the 100 by 100 debug or
  1000 by 1000 release grid with ray and rectangle queries.
- Joints includes the articulated desk lamp, walker, lifts, ragdolls and
  motion locks. Use A, S and D to drive, L to push the lock samples and
  F to toggle the walker's motor.
- Dynamic Mover uses A and D, Space to jump, and Shift or Ctrl for speed.
- Restitution experiments include instrumented energy and rebound tests.
- Wave Drop uses a 32 × 32 grid. Enter a seed and select Generate to reproduce
  a run. Solo X and Y select one grid cell, with −1 disabling the filter.
- Polygon Chains cycles through 14 terrain tests. Chains switches between
  individual polygons and welded loops. Drop uses 1–4, C and S.
- World / Tiles uses 600 chunks in release builds. Use A, S and D to drive.
- Rollback captures frames every 20 steps until sleep. Choose a snapshot and
  select Roll Back to compare the new sleep step and transform hash.
- Vertical Stack supports shape and size changes and B to launch fast bodies.
  Bullet Thin Plate compares crossing counts for polygon and chain surfaces.
- Record and stop a simulation, then scrub the timeline or step with comma
  and period. Hold Shift to move five frames. Save writes a .b2rec file to
  Downloads on desktop or uses the browser download mechanism. Drop a
  recording on the viewport to reopen it. The viewer includes object and
  query inspection, looping, playback speed and cancellable seek indexing.
- Open Solver to adjust the simulation rate, substeps, restitution iterations,
  contact recycling and worker count. You can toggle sleeping, warm
  starting, continuous collision and bounce propagation.

## Compatibility

Studio uses AGG GUI controls and targets a viewport of at least 960 by 610
pixels. Build native Studio with double-precision world positions using
`cargo run --release --manifest-path demo/native/Cargo.toml --features double-precision`.
Omit the feature for single precision. Native builds support up to 32 workers.

On the web, use Solver to restart the current scene in the other precision.
Restarting discards unsaved state. URLs accept `?precision=double` or
`?precision=single`. Direct links to Far Gate, Far Pyramid and Far Ragdolls
default to double precision. Other scenes default to single precision.

The browser uses up to eight threads including the main thread. A scoped
service worker supplies cross-origin isolation on GitHub Pages and can reload
the page once. If shared memory or worker startup is unavailable, Studio loads
the serial build. Use `?threads=1` to force serial execution. JavaScript handles
browser startup and worker creation. Rust schedules and runs the physics.

Save writes Rust recordings (format 3.4, snapshot 3). They store physics
operations and world state and can move between native and WASM builds of
the same precision. The replay panel also offers Box2D 4.1 export for
the 64-bit little-endian snapshot 15 layout at upstream 1b7aa84. Choose the
validation variant if the receiving build enables validation. Match the
position precision in both programs. Studio can read both variants.
Rust-only features such as linear motion locks or disabling speculative
collision cannot be represented in the upstream format.

Recording is unavailable in worlds that rely on custom filtering or pre-solve
callbacks. This affects Dynamic Mover, Ghost Culling, Sensor (Benchmark) and
Custom Filter. The callback code cannot be reconstructed from the file.

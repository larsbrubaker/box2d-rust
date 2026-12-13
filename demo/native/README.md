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
Numerical and control parity require additional per-sample checks.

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
  Downloads on desktop or uses the browser download mechanism. Drop a Rust
  recording on the viewport to reopen it. Native and browser builds share
  the same fixed-width snapshot and recording schema and must use the same
  position precision. Recordings contain physics operations, not editor state.

## Outstanding differences from upstream 1b7aa84

- The Rust solver uses scoped workers for large batches. It lacks the full
  upstream scheduler, including concurrent island splitting.
  Dynamic tree optimizations and lifecycle validation still need comparison.
- Replay accepts Rust seed snapshots. C recordings use native structure
  layouts. Viewer controls, query inspection and selection need further
  comparison against the upstream viewer.
- Some default recipes use reduced benchmark counts. Several event,
  shape and other samples still use simplified setups,
  controls or runtime logic. Buoyancy uses a fixed irregular gravel polygon.
- Studio uses single precision, including the far-world samples, and targets
  desktop viewports at least 960 by 610 pixels.

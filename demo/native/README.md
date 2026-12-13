# Box2D Studio coverage

The catalog test compares the group and title of every registration with the
checked-out C++ samples. Initialize the reference submodule to run that comparison.
The simulation test opens every entry, advances 120 ticks and checks finite body
transforms. These tests cover registration and execution, not visual or numerical parity.

125 scenes use editable JSON construction commands derived from the previous
demo's default setups, with debug-scale benchmark counts. Each array starts with
a SimWorld method name followed by its arguments. The build compresses them
individually. Rust decodes only the selected scene, then runs Box2D live.
The remaining scenes and per-frame hooks are in src/samples.rs.
The old TypeScript gallery is retained for comparison and is outside the Pages build.

Set BOX2D_SCENE or use ?scene=Stacking/Arch on the web to open a scene.
Use A and D for Driving, Pinball and Character, and W to jump.
The determinism scenes support saving and restoring a frame.

## Known differences from upstream 1b7aa84

- The engine still uses the earlier serial solver, restitution, tree and chain
  implementations. Upstream task scheduling, SIMD dispatch, cache changes,
  deferred restitution and several validation and lifecycle fixes remain outstanding.
- Dynamic Mover, Ghost Culling, Chain Builder, Locked Joints, Motion Lock Joint,
  Theo Jansen and Desk Lamp use simplified mechanisms. The new pogo and motion
  lock constraints and chain editing API are not implemented.
- Buoyancy uses circular segment displacement for disks. The general upstream
  buoyancy API and its capsule and rounded polygon support remain outstanding.
- Several collision, restitution, continuous and issue scenes illustrate the
  scenario with smaller setups. Replay loops in-memory snapshots of a built-in
  scene. The full recording viewer, sample-specific editor panels, event handling,
  runtime spawning and benchmark controls are incomplete.
- The studio uses single precision, including for the far-world samples.
  It is designed for a desktop viewport at least 960 by 610 pixels.

// FallingHinges oracle from upstream 1b7aa84.
// Port of test_determinism.c + the shared FallingHinges harness
// (shared/determinism.c). This is the acceptance test for cross-platform
// determinism: 80 hinged boxes fall, settle, and sleep; the step on which
// they all sleep and a djb2 hash over every final body transform must match
// the C reference bit-for-bit.
//
// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

use crate::body::{body_get_transform, create_body};
use crate::core::{hash, HASH_INIT};
use crate::geometry::make_square;
use crate::id::BodyId;
use crate::joint::create_revolute_joint;
use crate::math_functions::{make_rot, to_pos, Vec2, WorldTransform, PI};
use crate::shape::create_polygon_shape;
use crate::types::{
    default_body_def, default_revolute_joint_def, default_shape_def, default_world_def, BodyType,
};
use crate::world::{world_get_awake_body_count, world_get_body_events, world_step, World};

struct FallingHingeData {
    body_ids: Vec<BodyId>,
    step_count: i32,
    sleep_step: i32,
    hash: u32,
}

/// Hash a transform's raw bytes exactly like C's
/// `b2Hash(hash, (uint8_t*)&transform, sizeof(b2WorldTransform))`. The C
/// struct is {p, q} with no padding (p is 2 floats, or 2 doubles in the
/// double-precision build; q is always 2 floats), fields serialized here in
/// declaration order as little-endian, matching x86/wasm memory layout.
fn hash_transform(h: u32, transform: &WorldTransform) -> u32 {
    let mut bytes: Vec<u8> = Vec::with_capacity(24);
    bytes.extend_from_slice(&transform.p.x.to_le_bytes());
    bytes.extend_from_slice(&transform.p.y.to_le_bytes());
    bytes.extend_from_slice(&transform.q.c.to_le_bytes());
    bytes.extend_from_slice(&transform.q.s.to_le_bytes());
    hash(h, &bytes)
}

/// (shared/determinism.c CreateFallingHinges)
fn create_falling_hinges(world: &mut World) -> FallingHingeData {
    {
        let mut body_def = default_body_def();
        body_def.position = to_pos(Vec2 { x: 0.0, y: -1.0 });
        let ground_id = create_body(world, &body_def);

        let box_poly = crate::geometry::make_box(40.0, 1.0);
        let shape_def = default_shape_def();
        create_polygon_shape(world, ground_id, &shape_def, &box_poly);
    }

    let column_count = 4usize;
    let row_count = 20usize;
    let body_count = row_count * column_count;

    let mut body_ids: Vec<BodyId> = Vec::with_capacity(body_count);

    let h = 0.25f32;
    // C builds a rounded box and immediately overwrites it with the square;
    // the dead store is kept out of the Rust port.
    let box_poly = make_square(h);

    let shape_def = default_shape_def();

    let mut joint_def = default_revolute_joint_def();
    joint_def.enable_limit = true;
    joint_def.lower_angle = -0.1 * PI;
    joint_def.upper_angle = 0.2 * PI;
    joint_def.enable_spring = true;
    joint_def.hertz = 1.0;
    joint_def.damping_ratio = 1.0;
    joint_def.enable_motor = true;
    joint_def.max_motor_torque = 0.25;
    joint_def.base.local_frame_a.p = Vec2 { x: -h, y: h };
    joint_def.base.local_frame_b.p = Vec2 { x: -h, y: -h };
    joint_def.base.constraint_hertz = 60.0;
    joint_def.base.constraint_damping_ratio = 0.0;
    joint_def.base.draw_scale = 0.5;

    let offset = 0.4 * h;
    let dx = 10.0 * h;
    let x_base = -0.5 * dx * (column_count as f32 - 1.0);

    for j in 0..column_count {
        let x = x_base + j as f32 * dx;

        let mut prev_body_id = BodyId::default();

        for i in 0..row_count {
            let mut body_def = default_body_def();
            body_def.type_ = BodyType::Dynamic;

            body_def.position = to_pos(Vec2 {
                x: x + offset * i as f32,
                y: h + 2.0 * h * i as f32,
            });

            // this tests the deterministic cosine and sine functions
            let angle = if (i & 1) == 0 { -0.1 } else { 0.1 };
            body_def.rotation = make_rot(angle);

            let body_id = create_body(world, &body_def);

            if (i & 1) == 0 {
                prev_body_id = body_id;
            } else {
                joint_def.base.body_id_a = prev_body_id;
                joint_def.base.body_id_b = body_id;
                create_revolute_joint(world, &joint_def);
                prev_body_id = BodyId::default();
            }

            create_polygon_shape(world, body_id, &shape_def, &box_poly);

            body_ids.push(body_id);
        }
    }

    assert_eq!(body_ids.len(), body_count);

    FallingHingeData {
        body_ids,
        step_count: 0,
        sleep_step: -1,
        hash: 0,
    }
}

/// (shared/determinism.c UpdateFallingHinges)
fn update_falling_hinges(world: &World, data: &mut FallingHingeData) -> bool {
    if data.hash == 0 {
        let body_events = world_get_body_events(world);

        if body_events.is_empty() {
            let awake_count = world_get_awake_body_count(world);
            assert_eq!(awake_count, 0);

            data.hash = HASH_INIT;
            for body_id in &data.body_ids {
                let transform = body_get_transform(world, *body_id);
                data.hash = hash_transform(data.hash, &transform);
            }

            data.sleep_step = data.step_count;
        }
    }

    data.step_count += 1;

    data.hash != 0
}

#[cfg(feature = "double-precision")]
const EXPECTED_SLEEP_STEP: i32 = 337;
#[cfg(feature = "double-precision")]
const EXPECTED_HASH: u32 = 0x7FCA93B8;

#[cfg(not(feature = "double-precision"))]
const EXPECTED_SLEEP_STEP: i32 = 299;
#[cfg(not(feature = "double-precision"))]
const EXPECTED_HASH: u32 = 0x465F3DF4;

// (test_determinism.c SingleMultithreadingTest, serial)
#[test]
fn falling_hinges() {
    let world_def = default_world_def();
    let mut world = World::new(&world_def);

    let mut data = create_falling_hinges(&mut world);

    let time_step = 1.0 / 60.0;
    let step_limit = 500;
    for _ in 0..step_limit {
        let sub_step_count = 4;
        world_step(&mut world, time_step, sub_step_count);

        let done = update_falling_hinges(&world, &mut data);
        if done {
            break;
        }
    }

    if data.sleep_step != EXPECTED_SLEEP_STEP || data.hash != EXPECTED_HASH {
        println!("  sleepStep={} hash=0x{:08X}", data.sleep_step, data.hash);
    }

    assert_eq!(data.sleep_step, EXPECTED_SLEEP_STEP);
    assert_eq!(data.hash, EXPECTED_HASH);
}

#[test]
fn contact_width_parity() {
    use crate::recording::hash_world_state_deep;
    use crate::world::world_enable_sse2_fallback;
    let mut four = World::new(&default_world_def());
    let mut eight = World::new(&default_world_def());
    world_enable_sse2_fallback(&mut four, true);
    assert_eq!(four.simd_width, 4);
    // Run portable eight-wide math in test builds even on ARM.
    eight.simd_width = 8;
    create_falling_hinges(&mut four);
    create_falling_hinges(&mut eight);
    for step in 0..300 {
        world_step(&mut four, 1. / 60., 4);
        world_step(&mut eight, 1. / 60., 4);
        assert_eq!(
            hash_world_state_deep(&four),
            hash_world_state_deep(&eight),
            "step {step}"
        );
    }
    world_enable_sse2_fallback(&mut four, false);
    assert_eq!(four.simd_width, crate::core::get_simd_width());
}

#[test]
#[cfg(not(target_arch = "wasm32"))]
fn staged_workers_match_serial() {
    use crate::recording::hash_world_state_deep;
    use crate::world::{world_begin_step, world_continue_step, world_get_counters, StepStage};
    let build = |workers| {
        let mut def = default_world_def();
        def.worker_count = workers;
        let mut world = World::new(&def);
        let shape = make_square(0.5);
        let sd = default_shape_def();
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        for i in 0..4224 {
            bd.position = to_pos(Vec2 {
                x: (i % 64) as f32 * 0.99,
                y: (i / 64) as f32 * 0.99,
            });
            let b = create_body(&mut world, &bd);
            create_polygon_shape(&mut world, b, &sd, &shape);
        }
        world
    };
    let mut serial = build(1);
    let mut parallel = build(4);
    for i in 0..3 {
        world_step(&mut serial, 1. / 60., 2);
        {
            let mut step = world_begin_step(&mut parallel, 1. / 60., 2).unwrap();
            assert_eq!(step.stage(), StepStage::Pairs);
            assert!(world_continue_step(&mut step));
            assert_eq!(step.stage(), StepStage::Collide);
            if i != 1 {
                while world_continue_step(&mut step) {}
                assert_eq!(step.stage(), StepStage::Done);
            }
        }
        assert!(!parallel.locked);
        assert!(world_get_counters(&parallel).task_count > 20);
        assert_eq!(
            hash_world_state_deep(&serial),
            hash_world_state_deep(&parallel)
        );
    }
}

#[test]
fn parallel_joint_colors_match_serial() {
    use crate::recording::hash_world_state_deep;
    let build = |workers| {
        let mut def = default_world_def();
        def.worker_count = workers;
        let mut world = World::new(&def);
        let ground = create_body(&mut world, &default_body_def());
        let mut joint = default_revolute_joint_def();
        joint.base.body_id_a = ground;
        joint.base.local_frame_b.p = Vec2 { x: 0.5, y: 0. };
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        for i in 0..1100 {
            let p = Vec2 {
                x: 2. * i as f32,
                y: 0.,
            };
            bd.position = to_pos(p);
            let body = create_body(&mut world, &bd);
            create_polygon_shape(&mut world, body, &default_shape_def(), &make_square(0.25));
            joint.base.body_id_b = body;
            joint.base.local_frame_a.p = Vec2 {
                x: p.x + 0.5,
                y: 0.,
            };
            create_revolute_joint(&mut world, &joint);
        }
        world
    };
    let mut serial = build(1);
    let mut parallel = build(4);
    for _ in 0..3 {
        world_step(&mut serial, 1. / 60., 2);
        world_step(&mut parallel, 1. / 60., 2);
        assert!(parallel.task_count >= 12);
        assert_eq!(
            hash_world_state_deep(&serial),
            hash_world_state_deep(&parallel)
        );
    }
}

#[test]
fn sensor_workers_publish_in_id_order() {
    use crate::world::world_get_sensor_events;
    let build = |workers| {
        let mut def = default_world_def();
        def.worker_count = workers;
        let mut w = World::new(&def);
        let mut sensor = default_shape_def();
        sensor.enable_sensor_events = true;
        sensor.is_sensor = true;
        let mut visitor = default_shape_def();
        visitor.enable_sensor_events = true;
        let mut ids = vec![];
        for i in 0..257 {
            let mut bd = default_body_def();
            bd.position = to_pos(Vec2 {
                x: i as f32 * 4.,
                y: 0.,
            });
            let a = create_body(&mut w, &bd);
            create_polygon_shape(&mut w, a, &sensor, &make_square(1.));
            bd.type_ = BodyType::Kinematic;
            let b = create_body(&mut w, &bd);
            create_polygon_shape(&mut w, b, &visitor, &make_square(0.25));
            ids.push(b);
        }
        (w, ids)
    };
    let (mut serial, a) = build(1);
    let (mut parallel, b) = build(4);
    for i in 0..3 {
        for (w, ids) in [(&mut serial, &a), (&mut parallel, &b)] {
            if i == 1 {
                for &id in ids.iter().step_by(2) {
                    crate::body::body_set_linear_velocity(w, id, Vec2 { x: 0., y: 100. });
                }
            }
            world_step(w, 1. / 60., 1);
        }
        let s = world_get_sensor_events(&serial);
        let p = world_get_sensor_events(&parallel);
        assert_eq!(s.begin_events, p.begin_events);
        assert_eq!(s.end_events, p.end_events);
        if i == 0 {
            assert_eq!(p.begin_events.len(), 257);
        }
        if i == 1 {
            assert_eq!(p.end_events.len(), 129);
        }
        assert!(parallel.task_count > 1);
    }
}

#[test]
fn split_during_joint_solve() {
    use crate::joint::destroy_joint;
    use crate::recording::hash_world_state_deep;
    let build = |workers| {
        let mut def = default_world_def();
        def.worker_count = workers;
        let mut w = World::new(&def);
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        let mut joint = default_revolute_joint_def();
        joint.base.local_frame_a.p.x = 0.5;
        joint.base.local_frame_b.p.x = -0.5;
        let mut ids = Vec::new();
        let mut cuts = Vec::new();
        for i in 0..2200 {
            bd.position = to_pos(Vec2 { x: i as f32, y: 0. });
            let id = create_body(&mut w, &bd);
            create_polygon_shape(&mut w, id, &default_shape_def(), &make_square(0.25));
            if let Some(prev) = ids.last() {
                joint.base.body_id_a = *prev;
                joint.base.body_id_b = id;
                let link = create_revolute_joint(&mut w, &joint);
                if i % 550 == 0 {
                    cuts.push(link)
                }
            }
            ids.push(id);
        }
        for link in cuts {
            destroy_joint(&mut w, link, true)
        }
        w.split_island_id = w.bodies[(ids[0].index1 - 1) as usize].island_id;
        world_step(&mut w, 1. / 60., 2);
        let islands: Vec<_> = ids
            .iter()
            .map(|id| w.bodies[(id.index1 - 1) as usize].island_id)
            .collect();
        for chunk in islands.chunks(550) {
            assert!(chunk.iter().all(|id| *id == chunk[0]));
        }
        assert_eq!(
            islands
                .iter()
                .collect::<std::collections::HashSet<_>>()
                .len(),
            4
        );
        (islands, hash_world_state_deep(&w))
    };
    assert_eq!(build(1), build(4));
}

#[test]
#[cfg(not(target_arch = "wasm32"))]
fn host_scheduled_sweeps_match_serial() {
    use crate::tasks::{with_executor, Task, TaskExecutor, TaskType};
    use std::sync::{Arc, Mutex};
    #[derive(Default)]
    struct Host(Mutex<Vec<TaskType>>);
    impl TaskExecutor for Host {
        fn execute(&self, kind: TaskType, batch: &mut [Task<'_>]) {
            self.0.lock().unwrap().push(kind);
            // Deliberately leave the first task to the caller.
            for task in batch.iter_mut().skip(1).rev() {
                task.run();
                task.run();
            }
        }
        fn join(&self, kind: TaskType, side: &mut Task<'_>, foreground: &mut dyn FnMut()) {
            self.0.lock().unwrap().push(kind);
            std::thread::scope(|s| {
                s.spawn(|| side.run());
                foreground();
            });
        }
    }
    let build = |workers| {
        let mut def = default_world_def();
        def.worker_count = workers;
        let mut w = World::new(&def);
        let sd = default_shape_def();
        let ground = create_body(&mut w, &default_body_def());
        create_polygon_shape(&mut w, ground, &sd, &crate::geometry::make_box(100., 0.05));
        let mut bd = default_body_def();
        bd.type_ = BodyType::Dynamic;
        bd.is_bullet = true;
        bd.linear_velocity.y = -100.;
        let shape = make_square(0.1);
        for i in 0..1152 {
            bd.position = to_pos(Vec2 {
                x: (i % 96) as f32 - 48.,
                y: 1. + (i / 96) as f32 * 2.,
            });
            let id = create_body(&mut w, &bd);
            create_polygon_shape(&mut w, id, &sd, &shape);
            if i % 3 == 0 {
                create_polygon_shape(&mut w, id, &sd, &make_square(0.05));
            }
        }
        w
    };
    let mut serial = build(1);
    let mut pool = build(4);
    let mut hosted = build(4);
    let host = Arc::new(Host::default());
    for _ in 0..3 {
        world_step(&mut serial, 1. / 60., 4);
        world_step(&mut pool, 1. / 60., 4);
        with_executor(host.clone(), || world_step(&mut hosted, 1. / 60., 4));
        for other in [&pool, &hosted] {
            assert_eq!(
                crate::recording::hash_world_state_deep(&serial),
                crate::recording::hash_world_state_deep(other)
            );
            assert_eq!(serial.body_move_events.len(), other.body_move_events.len());
        }
    }
    let seen = host.0.lock().unwrap();
    for kind in [
        TaskType::Pairs,
        TaskType::TreeRebuild,
        TaskType::Finalize,
        TaskType::Continuous,
    ] {
        assert!(seen.contains(&kind), "{kind:?} missing from {seen:?}");
    }
}

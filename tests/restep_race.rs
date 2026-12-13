// ReStepRaceTest from test/test_recording.c and CreateJunkyard from shared/benchmarks.c.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT

use box2d_rust::{
    body::create_body,
    geometry::{make_offset_box, make_polygon},
    hull::compute_hull,
    math_functions::{compute_cos_sin, make_rot, to_pos, Vec2, PI},
    recording::{hash_world_state_deep, world_restore, world_snapshot},
    shape::create_polygon_shape,
    types::{default_body_def, default_shape_def, default_world_def, BodyType},
    world::{world_step, World},
};

fn junkyard(w: &mut World) {
    let mut bd = default_body_def();
    let sd = default_shape_def();
    let ground = create_body(w, &bd);
    for x in -80..=80 {
        let floor = make_offset_box(0.55, 0.5, Vec2 { x: x as f32, y: 0. }, make_rot(0.));
        create_polygon_shape(w, ground, &sd, &floor);
    }
    for x in [-80., 80.] {
        for y in 1..=50 {
            let wall = make_offset_box(0.5, 0.55, Vec2 { x, y: y as f32 }, make_rot(0.));
            create_polygon_shape(w, ground, &sd, &wall);
        }
    }
    let phi = PI * (5f32.sqrt() - 1.);
    let points: [Vec2; 5] = std::array::from_fn(|i| {
        let cs = compute_cos_sin(phi * i as f32);
        Vec2 {
            x: 0.25 * cs.cosine,
            y: 0.25 * cs.sine,
        }
    });
    let debris = make_polygon(&compute_hull(&points), 0.);
    bd.type_ = BodyType::Dynamic;
    let mut side = -0.1;
    for i in 0..200 {
        for j in 0..if cfg!(debug_assertions) { 2 } else { 40 } {
            bd.position = to_pos(Vec2 {
                x: 0.375 * (2. * i as f32 - 200.) + side,
                y: 15. + j as f32,
            });
            side = -side;
            let id = create_body(w, &bd);
            create_polygon_shape(w, id, &sd, &debris);
        }
    }
    bd.type_ = BodyType::Kinematic;
    bd.position = to_pos(Vec2 { x: 0., y: 0. });
    let id = create_body(w, &bd);
    let pusher = make_offset_box(2., 4., Vec2 { x: 0., y: 4. }, make_rot(0.));
    create_polygon_shape(w, id, &sd, &pusher);
}

// Two workers expose tied split candidates as debris islands fall asleep.
// Restoring into the same world also exercises reuse of task scratch storage.
#[test]
fn restep_race() {
    let mut def = default_world_def();
    def.worker_count = 2;
    let image = {
        let mut live = World::new(&def);
        junkyard(&mut live);
        for _ in 0..150 {
            world_step(&mut live, 1. / 60., 4);
        }
        world_snapshot(&live)
    };
    let mut clone = World::new(&def);
    let mut reference = None;
    for rep in 0..16 {
        assert!(world_restore(&mut clone, &image));
        assert_eq!(clone.worker_count, 2);
        for _ in 0..50 {
            world_step(&mut clone, 1. / 60., 4);
        }
        let hash = hash_world_state_deep(&clone);
        assert_eq!(hash, *reference.get_or_insert(hash), "repetition {rep}");
    }
}

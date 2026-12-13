// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! Reference scenarios from test_restitution.c.
use crate::{
    body::*, collision::Circle, geometry::make_box, math_functions::*, shape::*, types::*, world::*,
};
fn scene() -> World {
    World::new(&WorldDef {
        gravity: VEC2_ZERO,
        enable_sleep: false,
        ..Default::default()
    })
}
fn ball(w: &mut World, p: Vec2, v: Vec2, density: f32, e: f32) -> crate::id::BodyId {
    let id = create_body(
        w,
        &BodyDef {
            type_: BodyType::Dynamic,
            position: to_pos(p),
            linear_velocity: v,
            ..Default::default()
        },
    );
    let mut def = default_shape_def();
    def.density = density;
    def.material.friction = 0.;
    def.material.restitution = e;
    create_circle_shape(
        w,
        id,
        &def,
        &Circle {
            center: VEC2_ZERO,
            radius: 0.5,
        },
    );
    id
}
#[test]
fn head_on() {
    for density in [1., 10., 100.] {
        for e in [0., 0.25, 0.5, 0.75, 1.] {
            let mut w = scene();
            let a = ball(
                &mut w,
                Vec2 { x: -1., y: 0. },
                Vec2 { x: 2.5, y: 0. },
                1.,
                e,
            );
            let b = ball(
                &mut w,
                Vec2 { x: 1., y: 0. },
                Vec2 { x: -2.5, y: 0. },
                density,
                e,
            );
            let ma = body_get_mass(&w, a);
            let mb = body_get_mass(&w, b);
            let p0 = ma * 2.5 - mb * 2.5;
            for _ in 0..120 {
                world_step(&mut w, 1. / 60., 4);
            }
            let va = body_get_linear_velocity(&w, a).x;
            let vb = body_get_linear_velocity(&w, b).x;
            assert!(((vb - va) / 5. - e).abs() <= 0.02);
            assert!(((ma * va + mb * vb - p0) / (ma + mb)).abs() <= 1e-4);
        }
    }
}
#[test]
fn threshold() {
    for scale in [0.5, 0.9, 1.5, 4.] {
        let mut w = scene();
        let speed = scale * w.restitution_threshold;
        let ground = create_body(
            &mut w,
            &BodyDef {
                position: to_pos(Vec2 { x: 0., y: -1. }),
                ..Default::default()
            },
        );
        let mut def = default_shape_def();
        def.material.friction = 0.;
        create_polygon_shape(&mut w, ground, &def, &make_box(40., 1.));
        let b = ball(
            &mut w,
            Vec2 {
                x: 0.,
                y: 0.5 + 0.5 * speed * (1. / 60.),
            },
            Vec2 { x: 0., y: -speed },
            1.,
            1.,
        );
        for _ in 0..60 {
            world_step(&mut w, 1. / 60., 4);
        }
        let ratio = body_get_linear_velocity(&w, b).y / speed;
        assert!(
            if scale < 1. {
                ratio <= 0.05
            } else {
                ratio >= 0.9
            },
            "scale {scale} ratio {ratio}"
        );
    }
}
#[test]
fn iteration_config_roundtrip() {
    use crate::recording::*;
    let mut w = scene();
    assert_eq!(w.restitution_iterations, 2);
    assert!(!w.enable_restitution_propagation);
    world_start_recording(&mut w, Recording::new(0));
    world_set_restitution_iterations(&mut w, 100);
    world_enable_restitution_propagation(&mut w, true);
    world_step(&mut w, 1. / 60., 4);
    let rec = world_stop_recording(&mut w).unwrap();
    let mut p = RecPlayer::create(&rec.buffer).unwrap();
    p.step_frame();
    for world in [
        p.world(),
        &create_world_from_snapshot(&world_snapshot(&w)).unwrap(),
    ] {
        assert_eq!(world.restitution_iterations, 63);
        assert!(world.enable_restitution_propagation);
    }
}

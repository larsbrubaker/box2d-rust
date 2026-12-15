// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! The same gate mechanism is used at the origin and one million units away.
use super::SimWorld;
use box2d_rust::{
    collision::{Capsule, Circle},
    geometry::{make_box, make_offset_rounded_box, make_polygon, make_square},
    hull::compute_hull,
    math_functions::*,
    shape::{create_capsule_shape, create_chain, create_circle_shape, create_polygon_shape},
    types::{default_chain_def, default_shape_def, default_surface_material},
};

impl SimWorld {
    pub fn gate(&mut self, far: bool) {
        let origin: f64 = if far { 1_000_000. } else { 0. };
        let g = self.add_body_at(origin, 0., 0., 0);
        let ground = self.body_id_at(g);
        let mut chain = default_chain_def();
        chain.is_loop = true;
        chain.points = crate::dynamic_mover::terrain(PATH, -120.)
            .chunks_exact(2)
            .map(|p| Vec2 { x: p[0], y: p[1] })
            .collect();
        let mut material = default_surface_material();
        material.custom_color = 0x8fbc8f;
        chain.materials = vec![material];
        create_chain(&mut self.world, ground, &chain);
        let x0 = origin - 4.25;
        let mut prev = g;
        for (i, (x, y)) in [(x0, 9.75), (x0 + 2., 10.75)].into_iter().enumerate() {
            let gear = self.add_body_at(x, y, 0., 2);
            let b = self.body_id_at(gear);
            let mut shape = default_shape_def();
            shape.material.friction = 0.1;
            shape.material.custom_color = 0x8b4513;
            create_circle_shape(
                &mut self.world,
                b,
                &shape,
                &Circle {
                    center: VEC2_ZERO,
                    radius: 1.,
                },
            );
            shape.material.custom_color = 0x808080;
            let step = make_rot(2. * PI / 16.);
            let mut q = Rot { c: 1., s: 0. };
            for _ in 0..16 {
                let center = rotate_vector(
                    q,
                    Vec2 {
                        x: if i == 0 { 1.06 } else { 1.09 },
                        y: 0.,
                    },
                );
                let tooth = make_offset_rounded_box(0.09, 0.06, center, q, 0.03);
                create_polygon_shape(&mut self.world, b, &shape, &tooth);
                q = mul_rot(step, q);
            }
            if i == 0 {
                self.add_revolute_joint_at(
                    g,
                    gear,
                    x,
                    y,
                    false,
                    0.,
                    0.,
                    true,
                    if far { -0.3 } else { 0. },
                    80.,
                    false,
                    0.,
                    0.,
                    false,
                );
            } else {
                let follower = self.add_revolute_joint_at(
                    g,
                    gear,
                    x,
                    y,
                    true,
                    -0.3 * PI,
                    0.8 * PI,
                    true,
                    0.,
                    0.5,
                    false,
                    0.,
                    0.,
                    false,
                );
                self.joint_set_frame_angle_a(follower, 0.25 * PI);
            }
            prev = gear;
        }
        let x = x0 + 2. + f64::from(1f32 + 2. * 0.09 + 0.03);
        let mut y = 10.75 - f64::from(0.07f32);
        let mut shape = default_shape_def();
        shape.density = 2.;
        shape.material.custom_color = 0xb0c4de;
        let cap = Capsule {
            center1: Vec2 { x: 0., y: -0.07 },
            center2: Vec2 { x: 0., y: 0.07 },
            radius: 0.05,
        };
        for _ in 0..40 {
            let id = self.add_body_at(x, y, 0., 2);
            let b = self.body_id_at(id);
            create_capsule_shape(&mut self.world, b, &shape, &cap);
            self.add_revolute_joint_at(
                prev,
                id,
                x,
                y + f64::from(0.07f32),
                false,
                0.,
                0.,
                true,
                0.,
                0.05,
                false,
                0.,
                0.,
                false,
            );
            prev = id;
            y -= f64::from(2. * 0.07f32);
            if !box2d_rust::core::is_double_precision() {
                y = f64::from(y as f32);
            }
        }
        let y = 10.75 - f64::from(2. * 40. * 0.07f32 + 1.5);
        let door = self.add_body_at(x, y, 0., 2);
        let b = self.body_id_at(door);
        let mut shape = default_shape_def();
        shape.material.friction = 0.1;
        shape.material.custom_color = 0x008b8b;
        create_polygon_shape(&mut self.world, b, &shape, &make_box(0.15, 1.5));
        self.add_revolute_joint_at(
            prev,
            door,
            x,
            y + 1.5,
            false,
            0.,
            0.,
            true,
            0.,
            0.05,
            false,
            0.,
            0.,
            false,
        );
        self.add_prismatic_joint_at(
            g, door, x, y, 0., 1., false, 0., 0., true, 0., 0.2, false, 0., 0., true,
        );
    }
    pub fn gate_gravel(&mut self, x: f64, y: f32, points: &[f32], radius: f32, color: usize) {
        let id = self.add_body_at(x, y.into(), 0., 2);
        let b = self.body_id_at(id);
        let verts: Vec<_> = points
            .chunks_exact(2)
            .map(|p| Vec2 { x: p[0], y: p[1] })
            .collect();
        let hull = compute_hull(&verts);
        let mut polygon = if hull.count > 0 {
            make_polygon(&hull, 0.)
        } else {
            make_square(0.1)
        };
        polygon.radius = radius;
        let mut shape = default_shape_def();
        shape.material.rolling_resistance = 0.3;
        shape.material.custom_color = [0x808080, 0xdcdcdc, 0xd3d3d3, 0x778899, 0xa9a9a9][color];
        create_polygon_shape(&mut self.world, b, &shape, &polygon);
    }
}
const PATH:&str=concat!("m 63.500002,201.08333 103.187498,0 1e-5,-37.04166 h -2.64584 l 0,34.39583 h -42.33333 v -2.64583 l ",				"-2.64584,-1e-5 v -2.64583 h -2.64583 v -2.64584 h -2.64584 v -2.64583 H 111.125 v -2.64583 h -2.64583 v ",				"-2.64583 h -2.64583 v -2.64584 l -2.64584,1e-5 v -2.64583 l -2.64583,-1e-5 V 174.625 h -2.645834 v -2.64584 l ",				"-2.645833,1e-5 v -2.64584 H 92.60417 v -2.64583 h -2.645834 v -2.64583 l -26.458334,0 0,37.04166");

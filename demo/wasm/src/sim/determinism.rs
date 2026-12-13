// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT
use super::SimWorld;
use box2d_rust::{
    body::create_body,
    geometry::make_square,
    id::BodyId,
    joint::create_revolute_joint,
    math_functions::{make_rot, to_pos, Aabb, Pos, Vec2, PI},
    shape::create_polygon_shape,
    types::{
        default_body_def, default_query_filter, default_revolute_joint_def, default_shape_def,
        BodyType,
    },
    world::{world_cast_ray, world_get_body_events, world_overlap_aabb},
};

impl SimWorld {
    pub fn create_hinges(&mut self) {
        {
            let mut body_def = default_body_def();
            body_def.position = to_pos(Vec2 { x: 0.0, y: -1.0 });
            let ground_id = create_body(&mut self.world, &body_def);

            self.track_body(ground_id);
            let box_poly = box2d_rust::geometry::make_box(40.0, 1.0);
            let shape_def = default_shape_def();
            create_polygon_shape(&mut self.world, ground_id, &shape_def, &box_poly);
        }

        let column_count = 4usize;
        let row_count = 20usize;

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

                let body_id = create_body(&mut self.world, &body_def);

                if (i & 1) == 0 {
                    prev_body_id = body_id;
                } else {
                    joint_def.base.body_id_a = prev_body_id;
                    joint_def.base.body_id_b = body_id;
                    let joint = create_revolute_joint(&mut self.world, &joint_def);
                    self.track_joint(joint);
                    prev_body_id = BodyId::default();
                }

                create_polygon_shape(&mut self.world, body_id, &shape_def, &box_poly);

                self.track_body(body_id);
            }
        }
    }
    pub fn hinges_complete(&self) -> bool {
        world_get_body_events(&self.world).is_empty()
    }
    pub fn hinge_queries(&mut self, step: u64) {
        world_overlap_aabb(
            &mut self.world,
            Pos::default(),
            Aabb {
                lower_bound: Vec2 { x: 5., y: 1. },
                upper_bound: Vec2 { x: 7., y: 2.5 },
            },
            default_query_filter(),
            |_| true,
        );
        if step == 30 {
            self.cast_ray_closest(0., 12., 0., -14.);
        }
        if !(5..=100).contains(&step) {
            world_cast_ray(
                &mut self.world,
                Pos { x: -10., y: 2. },
                Vec2 { x: 20., y: 0. },
                default_query_filter(),
                |_, _, _, _| 1.,
            );
        }
    }
}

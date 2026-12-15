//! Linkages from sample_joints.cpp. The construction order is significant
//! for graph coloring, especially when several pins share a body.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::SimWorld;
use box2d_rust::{
    body::{body_get_local_point, create_body},
    collision::{Capsule, Circle},
    geometry::{make_box, make_polygon},
    hull::compute_hull,
    joint::{create_distance_joint, create_revolute_joint},
    math_functions::{
        inv_mul_rot, length, make_rot, make_rot_from_unit_vector, mul_add, mul_sv, normalize,
        offset_pos, right_perp, rot_get_y_axis, rotate_vector, sub, sub_pos, to_pos, Pos, Rot,
        Vec2, VEC2_ZERO,
    },
    shape::{create_capsule_shape, create_circle_shape, create_polygon_shape},
    types::{
        default_body_def, default_distance_joint_def, default_revolute_joint_def,
        default_shape_def, BodyType,
    },
};

fn v(x: f32, y: f32) -> Vec2 {
    Vec2 { x, y }
}

impl SimWorld {
    pub fn theo_jansen(&mut self) {
        let ground = self.add_segment(-50., 0., 50., 0.);
        for x in [-50., 50.] {
            self.attach_segment(ground, x, 0., x, 10.);
        }
        for i in 0..40 {
            let b = self.add_body(-40. + 2. * i as f32, 0.5, 0., 2);
            self.attach_circle(b, 0., 0., 0.25, 1., 0.6, 0.);
        }
        let mut shape = default_shape_def();
        shape.filter.group_index = -1;
        shape.density = 1.;
        let height = 8. + f64::from(0.8f32);
        let chassis = self.add_body_at(0., height, 0., 2);
        let id = self.body_id_at(chassis);
        create_polygon_shape(&mut self.world, id, &shape, &make_box(2.5, 1.));
        let wheel = self.add_body_at(0., height, 0., 2);
        let id = self.body_id_at(wheel);
        create_circle_shape(
            &mut self.world,
            id,
            &shape,
            &Circle {
                center: VEC2_ZERO,
                radius: 1.6,
            },
        );
        self.add_revolute_joint_at(
            wheel, chassis, 0., height, false, 0., 0., true, 2., 400., false, 0., 0., false,
        );

        // Successive pairs share a crank at three different local angles.
        for degrees in [0., 120., -120.] {
            if degrees != 0. {
                self.set_transform_at(wheel, 0., height, degrees * std::f32::consts::PI / 180.);
            }
            for sign in [-1., 1.] {
                let p1 = v(5.4 * sign, -6.1);
                let p2 = v(7.2 * sign, -1.2);
                let p3 = v(4.3 * sign, -1.9);
                let p4 = v(3.1 * sign, 0.8);
                let p5 = v(6. * sign, 1.5);
                let p6 = v(2.5 * sign, 3.7);
                let a = self.add_body(0., 8., 0., 2);
                let b = self.add_body_at(p4.x.into(), f64::from(p4.y) + 8., 0., 2);
                for (body, points) in [
                    (a, [p1, p2, p3]),
                    (b, [VEC2_ZERO, sub(p5, p4), sub(p6, p4)]),
                ] {
                    self.set_angular_damping(body, 10.);
                    let poly = make_polygon(&compute_hull(&points), 0.);
                    let id = self.body_id_at(body);
                    create_polygon_shape(&mut self.world, id, &shape, &poly);
                }
                for (first, second, u, w) in [
                    (a, b, p2, p5),
                    (a, b, p3, p4),
                    (a, wheel, p3, VEC2_ZERO),
                    (b, wheel, p6, VEC2_ZERO),
                ] {
                    self.add_distance_joint_ex_at(
                        first,
                        second,
                        u.x.into(),
                        f64::from(u.y) + 8.,
                        w.x.into(),
                        f64::from(w.y) + 8.,
                        0.,
                        true,
                        10.,
                        0.5,
                        f32::MAX,
                        f32::MAX,
                        false,
                        0.,
                        f32::MAX,
                        false,
                    );
                }
                self.add_revolute_joint_at(
                    b,
                    chassis,
                    p4.x.into(),
                    f64::from(p4.y) + 8.,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                );
            }
        }
    }

    pub fn desk_lamp(&mut self) {
        self.add_segment(-20., 0., 20., 0.);
        let scale = 5.;
        let base = self.add_body(0., 0., 0., 0);
        let pivot = v(0., 0.185 * scale);
        let h = 0.018 * scale;
        let post_h = 0.5 * (pivot.y - 2. * h);
        self.attach_box(base, 0.070 * scale, h, 0., h, 0., 1., 0.6, 0.);
        self.attach_box(
            base,
            0.008 * scale,
            post_h,
            0.,
            pivot.y - post_h,
            0.,
            1.,
            0.6,
            0.,
        );
        let top_len = 0.296 * scale;
        let foot = 0.024 * scale;
        let arm_len = 0.324 * scale;
        let lower_len = top_len - foot;
        let radius = 0.0036 * scale;
        let top_rot = make_rot(-0.878);
        let arm_rot = make_rot(1.192);
        let shade_rot = make_rot(-0.41);
        let axis = rot_get_y_axis(top_rot);
        let span = v(0.0212 * scale, 0.0109 * scale);
        let silver_len = length(span);
        let silver = rotate_vector(top_rot, span);
        let silver_rot = make_rot_from_unit_vector(right_perp(normalize(silver)));
        let upper_pin = offset_pos(to_pos(pivot), mul_sv(top_len, axis));
        let silver_base = offset_pos(to_pos(pivot), mul_sv(foot, axis));
        let lower_foot = offset_pos(silver_base, silver);
        let lower_pin = offset_pos(upper_pin, silver);
        let head_pivot = offset_pos(upper_pin, mul_sv(arm_len, rot_get_y_axis(arm_rot)));
        let top_lever = 0.019 * scale;
        let lower_lever = 0.028 * scale;
        let mut shape = default_shape_def();
        shape.density = 20.;
        let mut tube = |p: Pos, q: Rot, start: f32, end: f32, r: f32, silver: bool| {
            let mut def = default_body_def();
            def.type_ = BodyType::Dynamic;
            def.position = p;
            def.rotation = q;
            let id = create_body(&mut self.world, &def);
            self.track_body(id);
            let mut sd = shape;
            if silver {
                sd.material.custom_color = 0xc0c0c0;
            }
            create_capsule_shape(
                &mut self.world,
                id,
                &sd,
                &Capsule {
                    center1: v(0., start),
                    center2: v(0., end),
                    radius: r,
                },
            );
            id
        };
        let top = tube(to_pos(pivot), top_rot, -top_lever, top_len, radius, false);
        let lower = tube(lower_foot, top_rot, -lower_lever, lower_len, radius, false);
        let bar = tube(silver_base, silver_rot, 0., silver_len, 1.4 * radius, true);
        let arm = tube(upper_pin, arm_rot, 0., arm_len, 0.8 * radius, false);
        let bracket = body_get_local_point(&self.world, arm, lower_pin);
        create_capsule_shape(
            &mut self.world,
            arm,
            &shape,
            &Capsule {
                center1: VEC2_ZERO,
                center2: bracket,
                radius,
            },
        );
        let base = self.body_id_at(base);
        let mut pin = default_revolute_joint_def();
        pin.base.constraint_hertz = 240.;
        pin.base.constraint_damping_ratio = 2.;
        pin.base.draw_scale = 0.03 * scale;
        pin.max_motor_torque = 100.;
        for (a, b, pa, pb, brake) in [
            (base, top, pivot, VEC2_ZERO, true),
            (top, bar, v(0., foot), VEC2_ZERO, false),
            (bar, lower, v(0., silver_len), VEC2_ZERO, false),
            (lower, arm, v(0., lower_len), bracket, false),
            (top, arm, v(0., top_len), VEC2_ZERO, true),
        ] {
            pin.base.body_id_a = a;
            pin.base.body_id_b = b;
            pin.base.local_frame_a.p = pa;
            pin.base.local_frame_b.p = pb;
            pin.enable_motor = brake;
            let joint = create_revolute_joint(&mut self.world, &pin);
            self.track_joint(joint);
        }
        for (id, lever) in [(top, top_lever), (lower, lower_lever)] {
            let mut spring = default_distance_joint_def();
            spring.base.draw_scale = 0.03 * scale;
            spring.enable_spring = true;
            spring.damping_ratio = 4.;
            spring.length = 0.01;
            spring.hertz = 5.;
            spring.base.body_id_a = base;
            spring.base.body_id_b = id;
            spring.base.local_frame_a.p = v(0., 0.095 * scale);
            spring.base.local_frame_b.p = v(0., -lever);
            let joint = create_distance_joint(&mut self.world, &spring);
            self.track_joint(joint);
        }
        let head = self.add_body_at(head_pivot.x as f64, head_pivot.y as f64, -0.41, 2);
        let len = 0.161 * scale;
        let neck = 0.45 * len;
        let mouth = neck - len;
        let a = 0.020 * scale;
        let b = 0.061 * scale;
        self.attach_polygon(
            head,
            &[-a, neck, a, neck, b, mouth, -b, mouth],
            0.01 * scale,
            1.,
            0.6,
            0.,
        );
        pin.base.body_id_a = arm;
        pin.base.body_id_b = self.body_id_at(head);
        pin.base.local_frame_a.p = v(0., arm_len);
        pin.base.local_frame_a.q = inv_mul_rot(arm_rot, shade_rot);
        pin.enable_motor = false;
        pin.max_motor_torque = 10.;
        pin.enable_spring = true;
        pin.hertz = 8.;
        pin.damping_ratio = 2.;
        pin.enable_limit = true;
        pin.lower_angle = -1.2;
        pin.upper_angle = 1.2;
        let joint = create_revolute_joint(&mut self.world, &pin);
        self.track_joint(joint);
    }

    pub fn distance_spring_force(&self, index: usize) -> f32 {
        box2d_rust::distance_joint::distance_joint_get_spring_force(&self.world, self.joints[index])
    }
}

impl SimWorld {
    /// Sample-defined unilateral springs run after the world step. Solve
    /// sequentially so the second anchor sees the first anchor's impulse.
    pub fn user_constraint(&mut self, dt: f32, lines: &mut Vec<[f32; 4]>) -> [f32; 2] {
        use box2d_rust::math_functions::{cross, dot, PI};
        let omega = 2. * PI * 3.;
        let sigma = 2. * 0.7 + dt * omega;
        let softness = dt * omega * sigma;
        let coeff = softness * (1. / (1. + softness));
        let bias = omega / sigma;
        let inverse = |n: f32| if n < 0.0001 { 0. } else { 1. / n };
        let inv_mass = inverse(self.get_mass(0));
        let inv_i = inverse(self.get_rotational_inertia(0));
        let velocity = self.get_linear_velocity(0);
        let mut linear = v(velocity[0], velocity[1]);
        let mut angular = self.get_angular_velocity(0);
        let id = self.body_id_at(0);
        let center = box2d_rust::body::body_get_world_center(&self.world, id);
        let mut forces = [0.; 2];
        lines.clear();
        for (i, y) in [-0.5, 0.5].into_iter().enumerate() {
            let p = box2d_rust::body::body_get_world_point(&self.world, id, v(1., y));
            lines.push([3., 0., p.x as f32, p.y as f32]);
            let delta = sub_pos(p, to_pos(v(3., 0.)));
            let extension = length(delta) - 1.;
            if extension < 0. {
                continue;
            }
            let axis = normalize(delta);
            let lever = cross(sub_pos(p, center), axis);
            let mass = inverse(inv_mass + lever * inv_i * lever);
            let speed = dot(linear, axis) + lever * angular;
            let impulse = (-coeff * mass * (speed + bias * extension)).clamp(-1000. * dt, 0.);
            linear = mul_add(linear, inv_mass * impulse, axis);
            angular += impulse * inv_i * lever;
            forces[i] = impulse * (1. / dt);
        }
        self.set_linear_velocity(0, linear.x, linear.y);
        self.set_angular_velocity(0, angular);
        forces
    }
}

// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! Port of dynamic_mover.cpp and DynamicMoverSample in sample_character.cpp.
use crate::SimWorld;
use box2d_rust::{
    body::*,
    collision::{Capsule, Circle},
    geometry::make_box,
    id::{BodyId, JointId, ShapeId},
    joint::*,
    math_functions::*,
    mover_joint::*,
    pogo_joint::*,
    shape::*,
    types::*,
    world::*,
};
const TERRAIN_0:&str=concat!("M -34.395834,201.08333 H 293.68751 v -47.625 h -2.64584 l -10.58333,7.9375 -13.22916,7.9375 -13.24648,5.29167 ","-31.73269,7.9375 -21.16667,2.64583 -23.8125,13.22919 -15.875,2e-5 0,-6.61461 -17.19792,2e-5 v 2.64582 h ","-17.19791 v -1.32292 h -3.96875 v -1.32292 h -3.96875 v -1.32292 h -3.96875 v -1.32291 h -3.96875 v -1.32292 h ","-3.96875 v -1.32292 h -3.96875 v -1.32291 h -3.968754 v -1.32292 h -3.96875 v -1.32292 h -3.968751 v -1.32291 h ","-3.96875 v -1.32292 h -3.96875 v -1.32292 h -3.96875 v -1.32291 h -3.96875 v -1.32292 h -3.96875 v -1.32292 h ","-3.968751 v -1.32291 h -3.96875 l -2e-6,-1.32294 H 52.916669 L 39.6875,177.27083 h -5.291667 l ","-7.937499,5.29167 H 15.875001 l -47.625002,-50.27083 v -26.45834 h -2.645834 l 10e-7,95.25");
const TERRAIN_1:&str=concat!("M 2.6458333,201.08333 H 399.52085 v -23.8125 h -23.8125 l 21.16667,18.52084 -232.83335,-1e-5 -0.0575,2.64584 h ","-5.29166 v -2.64583 l -7.86855,-1e-5 -0.0114,-2.64583 h -2.64583 l -2.64583,2.64584 h -7.9375 l ","-2.64584,2.64583 -2.58891,-2.64584 -10.64031,2e-5 v -2.64583 l -7.9375,0 v -2.64584 l -7.9375,0 v -2.64583 l ","-7.9375,0 v -2.64583 l -7.9375,0 v -2.64583 l -7.937501,-1e-5 v -2.64584 l -7.9375,1e-5 v -2.64583 l ","-7.937501,-2e-5 V 174.625 l -7.937501,1e-5 v -2.64584 l -5.291669,0 -7.9375,-2.64584 -7.9375,-2.64583 ","-5.291667,-5.29167 H 21.166667 L 13.229167,158.75 5.2916668,153.45833 H 2.6458334 l -10e-8,47.625");
// The sample uses only line, horizontal and vertical commands.
pub(crate) fn terrain(path: &str, dx: f32) -> Vec<f32> {
    let mut points = vec![];
    let (mut x, mut y) = (0f32, 0f32);
    let mut op = "M";
    for token in path.split_whitespace() {
        if token.starts_with(char::is_alphabetic) {
            op = token;
            continue;
        }
        let mut values = token.split(',').map(|s| s.parse::<f32>().unwrap());
        let a = values.next().unwrap();
        match op {
            "M" | "L" => {
                x = a;
                y = values.next().unwrap();
            }
            "l" | "m" => {
                x += a;
                y += values.next().unwrap();
            }
            "H" => x = a,
            "V" => y = a,
            "h" => x += a,
            "v" => y += a,
            _ => unreachable!(),
        }
        points.extend([0.2 * (x + dx), -0.2 * (y - 200.)]);
    }
    let n = points.len();
    if (points[0] - points[n - 2]).hypot(points[1] - points[n - 1]) <= 0.005 {
        points.truncate(n - 2);
    }
    points
}
fn one_way(a: ShapeId, b: ShapeId, _: Pos, n: Vec2, context: u64) -> bool {
    let elevator = (context >> 32) as i32;
    let mover = context as i32;
    if a.index1 == elevator && b.index1 == mover {
        return n.y >= 0.;
    }
    if a.index1 == mover && b.index1 == elevator {
        return n.y <= 0.;
    }
    true
}
const FOOT: Vec2 = Vec2 { x: 0., y: -0.5 };
const REST: f32 = 0.9;
pub struct DynamicMover {
    body: BodyId,
    ground: BodyId,
    motor: JointId,
    spring: JointId,
    elevator: usize,
    platforms: [usize; 2],
    time: f32,
    pub velocity: Vec2,
    pub grounded: bool,
    pub walkable: bool,
    pub jumping: bool,
    pub ticks: i32,
    released: bool,
    hit: RayResult,
    pub impulse: f32,
    pub spring_velocity: f32,
    pub spring_length: f32,
    pub side: bool,
    pub follow: bool,
    pub tuning: [f32; 10],
}
fn motor(w: &mut World, a: BodyId, b: BodyId, v: Vec2, f: Vec2) -> JointId {
    let mut d = default_mover_joint_def();
    d.base.body_id_a = a;
    d.base.body_id_b = b;
    d.base.collide_connected = true;
    d.linear_velocity = v;
    d.max_velocity_force = f;
    create_mover_joint(w, &d)
}
impl DynamicMover {
    pub const CONTROLS: [(&'static str, f32); 10] = [
        ("Jump speed", 40.),
        ("Min speed", 1.),
        ("Max speed", 20.),
        ("Stop speed", 10.),
        ("Accelerate", 100.),
        ("Friction", 10.),
        ("Gravity scale", 4.),
        ("Air steer", 1.),
        ("Pogo hertz", 30.),
        ("Pogo damping", 4.),
    ];
    pub fn new(s: &mut SimWorld) -> Self {
        let g = s.add_body(0., 0., 0., 0);
        let ground = s.body_id_at(g);
        let id = s.add_body(0., 8., 0., 2);
        let body = s.body_id_at(id);
        s.body_set_name(id, "mover");
        s.enable_body_sleep(id, false);
        s.set_motion_locks(id, false, false, true);
        body_set_gravity_scale(&mut s.world, body, 1.5);
        let mut shape = default_shape_def();
        shape.material.friction = 0.;
        shape.filter.category_bits = 2;
        shape.filter.mask_bits = 5;
        shape.enable_pre_solve_events = true;
        let mover = create_capsule_shape(
            &mut s.world,
            body,
            &shape,
            &Capsule {
                center1: FOOT,
                center2: neg(FOOT),
                radius: 0.3,
            },
        );
        let drive = motor(
            &mut s.world,
            ground,
            body,
            VEC2_ZERO,
            Vec2 { x: 70., y: 0. },
        );
        s.joints.push(drive);
        let right = terrain_and_bridge(s, false);
        let (elevator, lift, dynamic) = balls_and_lift(s);
        world_set_pre_solve_callback(
            &mut s.world,
            Some(one_way),
            ((lift.index1 as u64) << 32) | mover.index1 as u64,
        );
        let ledge = s.add_body(0., 0., 0., 0);
        for (x, h) in [(117.05, 2.95), (136., 2.), (151.75, 1.75)] {
            s.attach_box(ledge, h, 0.25, x, 13.85, 0., 1., 0.6, 0.);
        }
        let mut platform = dynamic;
        platform.material.user_material_id = 1;
        let platforms = [127., 144.].map(|x| {
            let i = s.add_body(x, 14., 0., 1);
            let b = s.body_id_at(i);
            create_polygon_shape(&mut s.world, b, &platform, &make_box(1.5, 0.1));
            i
        });
        for i in 0..10 {
            let idx = s.add_body(140., (2. * i as f32 + 1.) * 0.25 + 1., 0., 2);
            let b = s.body_id_at(idx);
            create_polygon_shape(&mut s.world, b, &dynamic, &make_box(0.25, 0.25));
        }
        let paddle = s.add_body(160., 4., 0., 2);
        s.attach_box(paddle, 0.1, 4., 0., 0., 0., 1., 0.6, 0.);
        s.add_revolute_joint(
            right, paddle, 160., 8., false, 0., 0., true, 1., 500., false, 0., 0., false,
        );
        Self {
            body,
            ground,
            motor: drive,
            spring: Default::default(),
            elevator,
            platforms,
            time: 0.,
            velocity: VEC2_ZERO,
            grounded: false,
            walkable: false,
            jumping: false,
            ticks: 0,
            released: true,
            hit: Default::default(),
            impulse: 0.,
            spring_velocity: 0.,
            spring_length: 0.,
            side: false,
            follow: true,
            tuning: [7., 0.1, 6., 3., 20., 8., 1.5, 0.5, 5., 0.8],
        }
    }
    pub fn slider_value(i: usize, max: f32, t: f32) -> f32 {
        let digits = [0, 2, 0, 1, 0, 1, 1, 2, 0, 1][i];
        let value = max * t.clamp(0., 1.);
        format!("{value:.digits$}").parse().unwrap()
    }
    pub fn tune(&mut self, s: &mut SimWorld, i: usize, t: f32) {
        match i {
            10 => self.side = !self.side,
            11 => self.follow = !self.follow,
            _ => {
                self.tuning[i] = Self::slider_value(i, Self::CONTROLS[i].1, t);
                if i == 6 {
                    body_set_gravity_scale(&mut s.world, self.body, self.tuning[i]);
                }
            }
        }
    }
    pub fn update(
        &mut self,
        s: &mut SimWorld,
        h: f32,
        axis: f32,
        scale: f32,
        jump: bool,
        lines: &mut Vec<[f32; 4]>,
    ) {
        let [jump_speed, min_speed, max_speed, stop_speed, accelerate, friction, gravity, air, hertz, damping] =
            self.tuning;
        s.set_target_transform(
            self.elevator,
            112.,
            4. * (self.time + PI).cos() + 10.,
            0.,
            h,
            true,
        );
        for (i, (x, amp, rate)) in [(127., 5.5, 0.5), (144., 4.5, 0.8)].into_iter().enumerate() {
            s.set_target_transform_at(
                self.platforms[i],
                f64::from(amp * (rate * self.time).sin()) + x,
                14.,
                0.,
                h,
                true,
            );
        }
        self.time += h;
        let w = &mut s.world;
        if !jump {
            self.released = true;
        }
        if jump && self.released && self.grounded && self.walkable {
            let surface = shape_get_body(w, self.hit.shape_id);
            let vy = body_get_world_point_velocity(w, surface, self.hit.point).y;
            let dv = (jump_speed - body_get_linear_velocity(w, self.body).y).max(0.) + vy;
            body_apply_linear_impulse_to_center(
                w,
                self.body,
                Vec2 {
                    x: 0.,
                    y: body_get_mass(w, self.body) * dv,
                },
                true,
            );
            self.released = false;
            self.grounded = false;
            self.walkable = false;
            self.jumping = true;
            self.ticks = 0;
        }
        let len = if self.grounded { REST + REST } else { REST };
        let origin = offset_pos(body_get_position(w, self.body), FOOT);
        let dir = if body_get_linear_velocity(w, self.body).x < 0. {
            -1.
        } else {
            1.
        };
        let mut best = f32::MAX;
        let mut offset = 0.;
        self.hit = Default::default();
        lines.clear();
        for dx in [0., dir * 0.3, -dir * 0.3] {
            let o = offset_pos(origin, Vec2 { x: dx, y: 0. });
            let hit = world_cast_ray_closest(
                w,
                o,
                Vec2 { x: 0., y: -len },
                QueryFilter {
                    category_bits: 2,
                    mask_bits: 5,
                },
            );
            let d = if hit.hit { hit.fraction * len } else { len };
            lines.push([o.x as f32, o.y as f32, o.x as f32, o.y as f32 - d]);
            if hit.hit && (d - REST).abs() < best {
                best = (d - REST).abs();
                self.hit = hit;
                offset = dx;
            }
            if dx == 0. && (self.hit.hit || !self.side) {
                break;
            }
        }
        if self.jumping {
            self.ticks += 1;
            if self.ticks > 2 && self.hit.hit && dot(self.velocity, self.hit.normal) <= 0. {
                self.jumping = false;
            }
        }
        self.grounded = self.hit.hit && !self.jumping;
        self.walkable = self.hit.hit && self.hit.normal.y >= 0.7;
        let mut base = self.ground;
        if self.hit.hit && shape_get_user_material(w, self.hit.shape_id) == 1 {
            let b = shape_get_body(w, self.hit.shape_id);
            if body_get_type(w, b) == BodyType::Kinematic {
                base = b;
            }
        }
        if joint_get_body_a(w, self.motor) != base {
            let f = mover_joint_get_max_velocity_force(w, self.motor);
            destroy_joint(w, self.motor, true);
            self.motor = motor(w, base, self.body, self.velocity, f);
            s.joints[0] = self.motor;
        }
        self.velocity = sub(
            body_get_linear_velocity(w, self.body),
            body_get_linear_velocity(w, base),
        );
        let force = if self.grounded {
            let speed = length(self.velocity);
            if speed < min_speed {
                self.velocity.x = 0.;
            } else if speed > 0. {
                let drop = speed.max(stop_speed) * friction * h;
                self.velocity.x *= (speed - drop).max(0.) / speed;
            }
            if self.walkable {
                70.
            } else {
                0.
            }
        } else {
            20.
        };
        mover_joint_set_max_velocity_force(w, self.motor, Vec2 { x: force, y: 0. });
        let speed = scale * max_speed;
        let mut desired = 0.;
        let direction = get_length_and_normalize(
            &mut desired,
            Vec2 {
                x: speed * axis,
                y: 0.,
            },
        );
        let gain = desired.min(speed) - dot(self.velocity, direction);
        if gain > 0. {
            let steer = if self.walkable { 1. } else { air };
            self.velocity.x += (steer * accelerate * speed * h).min(gain) * direction.x;
        }
        if joint_is_valid(w, self.spring) {
            self.spring_length = pogo_joint_get_current_length(w, self.spring);
            self.impulse = pogo_joint_get_impulse(w, self.spring);
            self.spring_velocity = pogo_joint_get_current_speed(w, self.spring);
            destroy_joint(w, self.spring, true);
            s.joints.pop();
            self.spring = Default::default();
        }
        if self.hit.hit {
            let weight = gravity * length(world_get_gravity(w)) * body_get_mass(w, self.body);
            let mut d = default_pogo_joint_def();
            d.base.body_id_a = shape_get_body(w, self.hit.shape_id);
            d.base.body_id_b = self.body;
            d.base.collide_connected = true;
            d.base.local_frame_a.p = body_get_local_point(w, d.base.body_id_a, self.hit.point);
            d.base.local_frame_b.p = add(FOOT, Vec2 { x: offset, y: 0. });
            d.normal = self.hit.normal;
            d.rest_length = REST;
            d.hertz = hertz;
            d.damping_ratio = damping;
            d.max_compression_force = 100. * weight;
            d.max_tension_force = if self.jumping { 0. } else { 100. * weight };
            d.impulse = self.impulse;
            d.velocity = self.spring_velocity;
            self.spring = create_pogo_joint(w, &d);
            s.joints.push(self.spring);
        } else {
            self.impulse = 0.;
            self.spring_velocity = 0.;
        }
        mover_joint_set_linear_velocity(w, self.motor, self.velocity);
    }
}

fn terrain_and_bridge(s: &mut SimWorld, geometric: bool) -> usize {
    let left = s.add_body(0., 0., 0., 0);
    s.body_set_name(left, "svg");
    s.attach_chain(left, &terrain(TERRAIN_0, -50.), true);
    let right = s.add_body(98., 0., 0., 0);
    s.attach_chain(right, &terrain(TERRAIN_1, 0.), true);
    if geometric {
        let friend = s.add_body(32., 4.5, 0., 0);
        let id = s.body_id_at(friend);
        let mut shape = default_shape_def();
        shape.filter.category_bits = 2;
        let sid = create_capsule_shape(
            &mut s.world,
            id,
            &shape,
            &Capsule {
                center1: FOOT,
                center2: neg(FOOT),
                radius: 0.3,
            },
        );
        let index = s.track_shape(sid);
        s.shape_set_plane_user_data(index, 0.025, false);
    }
    let mut prev = left;
    for i in 0..50 {
        let b = s.add_body(48.7 + 0.5 + i as f32, 9.2, 0., 2);
        s.set_angular_damping(b, 0.2);
        s.attach_box(b, 0.55, 0.125, 0., 0., 0., 1., 0.6, 0.);
        s.add_revolute_joint(
            prev,
            b,
            48.7 + i as f32,
            9.2,
            false,
            0.,
            0.,
            true,
            0.,
            10.,
            true,
            3.,
            0.8,
            false,
        );
        prev = b;
    }
    s.add_revolute_joint(
        prev,
        right,
        48.7 + 50.,
        9.2,
        false,
        0.,
        0.,
        true,
        0.,
        10.,
        true,
        3.,
        0.8,
        false,
    );

    right
}

fn balls_and_lift(s: &mut SimWorld) -> (usize, ShapeId, ShapeDef) {
    let mut dynamic = default_shape_def();
    dynamic.filter.category_bits = 4;
    let mut ball = dynamic;
    ball.material.restitution = 0.7;
    ball.material.rolling_resistance = 0.2;
    for i in 0..5 {
        let idx = s.add_body(7., 7. + 0.5 * i as f32, 0., 2);
        let b = s.body_id_at(idx);
        create_circle_shape(
            &mut s.world,
            b,
            &ball,
            &Circle {
                center: VEC2_ZERO,
                radius: 0.25,
            },
        );
    }
    let elevator = s.add_body(112., 6., 0., 1);
    let b = s.body_id_at(elevator);
    let lift = create_polygon_shape(&mut s.world, b, &dynamic, &make_box(2., 0.1));

    (elevator, lift, dynamic)
}

impl SimWorld {
    pub fn geometric_course(&mut self) -> usize {
        let right = terrain_and_bridge(self, true);
        let (elevator, lift, dynamic) = balls_and_lift(self);
        let index = self.track_shape(lift);
        self.shape_set_plane_user_data(index, 0.1, true);
        for i in 0..10 {
            let idx = self.add_body(140., (2. * i as f32 + 1.) * 0.25 + 1., 0., 2);
            let b = self.body_id_at(idx);
            create_polygon_shape(&mut self.world, b, &dynamic, &make_box(0.25, 0.25));
        }
        let paddle = self.add_body(160., 5., 0., 2);
        self.attach_box(paddle, 0.1, 4., 0., 0., 0., 1., 0.6, 0.);
        self.add_revolute_joint(
            right, paddle, 160., 9., false, 0., 0., true, 1., 500., false, 0., 0., false,
        );
        self.mover_spawn(0., 8.);
        elevator
    }
}

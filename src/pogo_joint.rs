// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! Port of pogo_joint.c.
use crate::{
    body::{body_flags, BodyState, IDENTITY_BODY_STATE},
    core::NULL_INDEX,
    id::JointId,
    joint::{
        get_joint_sim_check_type, get_joint_sim_check_type_ref, JointPayload, JointSim, JointType,
    },
    math_functions::*,
    solver::StepContext,
    solver_set::AWAKE_SET,
    world::World,
};
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PogoJoint {
    pub normal: Vec2,
    pub rest_length: f32,
    pub hertz: f32,
    pub damping_ratio: f32,
    pub max_tension_force: f32,
    pub max_compression_force: f32,
    pub impulse: f32,
    pub velocity: f32,
    pub frame_a: Transform,
    pub frame_b: Transform,
    pub delta_center: Vec2,
    pub index_a: i32,
    pub index_b: i32,
    pub linear_mass: f32,
}
impl Default for PogoJoint {
    fn default() -> Self {
        Self {
            normal: VEC2_ZERO,
            rest_length: 0.,
            hertz: 0.,
            damping_ratio: 0.,
            max_tension_force: 0.,
            max_compression_force: 0.,
            impulse: 0.,
            velocity: 0.,
            frame_a: TRANSFORM_IDENTITY,
            frame_b: TRANSFORM_IDENTITY,
            delta_center: VEC2_ZERO,
            index_a: NULL_INDEX,
            index_b: NULL_INDEX,
            linear_mass: 0.,
        }
    }
}
impl JointSim {
    pub fn pogo(&self) -> &PogoJoint {
        match &self.payload {
            JointPayload::Pogo(j) => j,
            _ => unreachable!("wrong joint type"),
        }
    }
    pub fn pogo_mut(&mut self) -> &mut PogoJoint {
        match &mut self.payload {
            JointPayload::Pogo(j) => j,
            _ => unreachable!("wrong joint type"),
        }
    }
}
pub fn pogo_joint_get_rest_length(world: &World, id: JointId) -> f32 {
    get_joint_sim_check_type_ref(world, id, JointType::Pogo)
        .pogo()
        .rest_length
}
pub fn pogo_joint_set_rest_length(world: &mut World, id: JointId, value: f32) {
    use crate::recording::*;
    if !is_valid_float(value) {
        return;
    }
    record_op(world, |rec, _| {
        write_joint_f32(rec, OP_POGO_SET_REST_LENGTH, id, value)
    });
    get_joint_sim_check_type(world, id, JointType::Pogo)
        .pogo_mut()
        .rest_length = value;
}
pub fn pogo_joint_get_spring_hertz(world: &World, id: JointId) -> f32 {
    get_joint_sim_check_type_ref(world, id, JointType::Pogo)
        .pogo()
        .hertz
}
pub fn pogo_joint_set_spring_hertz(world: &mut World, id: JointId, value: f32) {
    use crate::recording::*;
    if !is_valid_float(value) {
        return;
    }
    record_op(world, |rec, _| {
        write_joint_f32(rec, OP_POGO_SET_SPRING_HERTZ, id, value)
    });
    get_joint_sim_check_type(world, id, JointType::Pogo)
        .pogo_mut()
        .hertz = value;
}
pub fn pogo_joint_get_spring_damping_ratio(world: &World, id: JointId) -> f32 {
    get_joint_sim_check_type_ref(world, id, JointType::Pogo)
        .pogo()
        .damping_ratio
}
pub fn pogo_joint_set_spring_damping_ratio(world: &mut World, id: JointId, value: f32) {
    use crate::recording::*;
    if !is_valid_float(value) {
        return;
    }
    record_op(world, |rec, _| {
        write_joint_f32(rec, OP_POGO_SET_SPRING_DAMPING_RATIO, id, value)
    });
    get_joint_sim_check_type(world, id, JointType::Pogo)
        .pogo_mut()
        .damping_ratio = value;
}
const AXIS: Vec2 = Vec2 { x: 0., y: 1. };
pub fn pogo_joint_get_current_length(world: &World, id: JointId) -> f32 {
    let base = get_joint_sim_check_type_ref(world, id, JointType::Pogo);
    let xf = crate::body::get_body_transform(world, base.body_id_a);
    let a = to_relative_transform(xf, xf.p);
    let b = to_relative_transform(crate::body::get_body_transform(world, base.body_id_b), xf.p);
    let axis = rotate_vector(b.q, rotate_vector(base.local_frame_b.q, AXIS));
    dot(
        sub(
            transform_point(b, base.local_frame_b.p),
            transform_point(a, base.local_frame_a.p),
        ),
        axis,
    )
}
pub fn pogo_joint_get_impulse(world: &World, id: JointId) -> f32 {
    get_joint_sim_check_type_ref(world, id, JointType::Pogo)
        .pogo()
        .impulse
}
pub fn pogo_joint_get_current_speed(world: &World, id: JointId) -> f32 {
    get_joint_sim_check_type_ref(world, id, JointType::Pogo)
        .pogo()
        .velocity
}
pub fn get_pogo_joint_force(world: &World, base: &JointSim) -> Vec2 {
    let j = base.pogo();
    mul_sv(world.inv_h * j.impulse, j.normal)
}
pub fn prepare_pogo_joint(world: &World, base: &mut JointSim, context: &StepContext) {
    debug_assert!(base.joint_type() == JointType::Pogo);

    // chase body id to the solver set where the body lives
    let id_a = base.body_id_a;
    let id_b = base.body_id_b;

    let body_a = &world.bodies[id_a as usize];
    let body_b = &world.bodies[id_b as usize];

    debug_assert!(body_a.set_index == AWAKE_SET || body_b.set_index == AWAKE_SET);

    let body_sim_a =
        &world.solver_sets[body_a.set_index as usize].body_sims[body_a.local_index as usize];
    let body_sim_b =
        &world.solver_sets[body_b.set_index as usize].body_sims[body_b.local_index as usize];

    let m_a = body_sim_a.inv_mass;
    let i_a = body_sim_a.inv_inertia;
    let m_b = body_sim_b.inv_mass;
    let i_b = body_sim_b.inv_inertia;

    base.inv_mass_a = m_a;
    base.inv_mass_b = m_b;
    base.inv_i_a = i_a;
    base.inv_i_b = i_b;

    let local_frame_a = base.local_frame_a;
    let local_frame_b = base.local_frame_b;

    let index_a = if body_a.set_index == AWAKE_SET {
        body_a.local_index
    } else {
        NULL_INDEX
    };
    let index_b = if body_b.set_index == AWAKE_SET {
        body_b.local_index
    } else {
        NULL_INDEX
    };

    let joint = base.pogo_mut();
    joint.index_a = index_a;
    joint.index_b = index_b;

    // Compute joint anchor frames with world space rotation, relative to
    // center of mass
    joint.frame_a.q = mul_rot(body_sim_a.transform.q, local_frame_a.q);
    joint.frame_a.p = rotate_vector(
        body_sim_a.transform.q,
        sub(local_frame_a.p, body_sim_a.local_center),
    );
    joint.frame_b.q = mul_rot(body_sim_b.transform.q, local_frame_b.q);
    joint.frame_b.p = rotate_vector(
        body_sim_b.transform.q,
        sub(local_frame_b.p, body_sim_b.local_center),
    );

    joint.delta_center = sub_pos(body_sim_b.center, body_sim_a.center);
    let cr_a = cross(joint.frame_a.p, joint.normal);
    let cr_b = cross(joint.frame_b.p, joint.normal);
    let k = m_a + m_b + i_a * cr_a * cr_a + i_b * cr_b * cr_b;
    joint.linear_mass = if k > 0. { 1. / k } else { 0. };
    if !context.enable_warm_starting {
        joint.impulse = 0.;
    }
}
pub fn warm_start_pogo_joint(base: &mut JointSim, states: &mut [BodyState]) {
    apply(base, states, None);
}
pub fn solve_pogo_joint(
    base: &mut JointSim,
    context: &StepContext,
    states: &mut [BodyState],
    bias: bool,
) {
    apply(base, states, Some((context.h, bias)));
}
fn apply(base: &mut JointSim, states: &mut [BodyState], step: Option<(f32, bool)>) {
    let m_a = base.inv_mass_a;
    let m_b = base.inv_mass_b;
    let i_a = base.inv_i_a;
    let i_b = base.inv_i_b;

    let joint = base.pogo_mut();

    // dummy state for static bodies
    let mut state_a = if joint.index_a == NULL_INDEX {
        IDENTITY_BODY_STATE
    } else {
        states[joint.index_a as usize]
    };
    let mut state_b = if joint.index_b == NULL_INDEX {
        IDENTITY_BODY_STATE
    } else {
        states[joint.index_b as usize]
    };

    let r_a = rotate_vector(state_a.delta_rotation, joint.frame_a.p);
    let r_b = rotate_vector(state_b.delta_rotation, joint.frame_b.p);
    if joint.hertz == 0. {
        joint.impulse = 0.;
        return;
    }
    let impulse = if let Some((h, use_bias)) = step {
        let mut bias = 0.;
        if use_bias {
            let d = add(
                add(
                    sub(state_b.delta_position, state_a.delta_position),
                    sub(r_b, r_a),
                ),
                joint.delta_center,
            );
            let error = dot(rotate_vector(joint.frame_b.q, AXIS), d) - joint.rest_length;
            joint.velocity =
                spring_damper(joint.hertz, joint.damping_ratio, error, joint.velocity, h);
            bias = -joint.velocity;
        }
        let vr = sub(
            add(
                state_b.linear_velocity,
                cross_sv(state_b.angular_velocity, r_b),
            ),
            add(
                state_a.linear_velocity,
                cross_sv(state_a.angular_velocity, r_a),
            ),
        );
        let old = joint.impulse;
        let delta = -joint.linear_mass * (dot(joint.normal, vr) + bias);
        joint.impulse = clamp_float(
            old + delta,
            -(h * joint.max_tension_force),
            h * joint.max_compression_force,
        );
        joint.impulse - old
    } else {
        joint.impulse
    };
    let p = mul_sv(impulse, joint.normal);
    if state_a.flags & body_flags::DYNAMIC_FLAG != 0 {
        state_a.linear_velocity = mul_sub(state_a.linear_velocity, m_a, p);
        state_a.angular_velocity -= i_a * cross(r_a, p);
        states[joint.index_a as usize] = state_a;
    }
    if state_b.flags & body_flags::DYNAMIC_FLAG != 0 {
        state_b.linear_velocity = mul_add(state_b.linear_velocity, m_b, p);
        state_b.angular_velocity += i_b * cross(r_b, p);
        states[joint.index_b as usize] = state_b;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{body::*, joint::*, mover_joint::*, recording::*, types::*, world::world_step};
    #[test]
    fn motor_and_support_recording() {
        let mut w = World::new(&default_world_def());
        let a = create_body(&mut w, &default_body_def());
        let b = create_body(
            &mut w,
            &BodyDef {
                type_: BodyType::Dynamic,
                position: to_pos(Vec2 { x: 0., y: 1. }),
                ..Default::default()
            },
        );
        crate::shape::create_polygon_shape(
            &mut w,
            b,
            &default_shape_def(),
            &crate::geometry::make_box(0.5, 0.5),
        );
        world_start_recording(&mut w, Recording::new(0));
        let mut d = default_mover_joint_def();
        d.base.body_id_a = a;
        d.base.body_id_b = b;
        let m = create_mover_joint(&mut w, &d);
        let velocity = Vec2 { x: 3., y: 0. };
        mover_joint_set_linear_velocity(&mut w, m, velocity);
        mover_joint_set_max_velocity_force(&mut w, m, Vec2 { x: 30., y: 0. });
        assert_eq!(mover_joint_get_linear_velocity(&w, m), velocity);
        let p = create_pogo_joint(
            &mut w,
            &PogoJointDef {
                base: d.base,
                normal: AXIS,
                max_compression_force: 100.,
                max_tension_force: 10.,
                ..Default::default()
            },
        );
        pogo_joint_set_rest_length(&mut w, p, 1.5);
        pogo_joint_set_spring_hertz(&mut w, p, 4.);
        pogo_joint_set_spring_damping_ratio(&mut w, p, 0.8);
        assert_eq!(pogo_joint_get_current_length(&w, p), 1.);
        world_step(&mut w, 1. / 60., 4);
        assert!((body_get_linear_velocity(&w, b).x - 0.5).abs() < 1e-5);
        assert!(pogo_joint_get_current_speed(&w, p) > 0.);
        assert!(pogo_joint_get_current_length(&w, p) > 1.);
        for _ in 0..30 {
            world_step(&mut w, 1. / 60., 4);
        }
        assert_eq!(body_get_linear_velocity(&w, b).x, 3.);
        let rec = world_stop_recording(&mut w).unwrap();
        assert!(validate_replay(&rec.buffer));
        let mut copy = create_world_from_snapshot(&world_snapshot(&w)).unwrap();
        for _ in 0..30 {
            world_step(&mut w, 1. / 60., 4);
            world_step(&mut copy, 1. / 60., 4);
            assert_eq!(hash_world_state_deep(&w), hash_world_state_deep(&copy));
        }
    }
}

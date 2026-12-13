// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! Port of mover_joint.c.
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
pub struct MoverJoint {
    pub linear_velocity: Vec2,
    pub max_velocity_force: Vec2,
    pub linear_velocity_impulse: Vec2,
    pub index_a: i32,
    pub index_b: i32,
    pub linear_mass: f32,
}
impl Default for MoverJoint {
    fn default() -> Self {
        Self {
            linear_velocity: VEC2_ZERO,
            max_velocity_force: VEC2_ZERO,
            linear_velocity_impulse: VEC2_ZERO,
            index_a: NULL_INDEX,
            index_b: NULL_INDEX,
            linear_mass: 0.,
        }
    }
}
impl JointSim {
    pub fn mover(&self) -> &MoverJoint {
        match &self.payload {
            JointPayload::Mover(j) => j,
            _ => unreachable!("wrong joint type"),
        }
    }
    pub fn mover_mut(&mut self) -> &mut MoverJoint {
        match &mut self.payload {
            JointPayload::Mover(j) => j,
            _ => unreachable!("wrong joint type"),
        }
    }
}
pub fn mover_joint_get_linear_velocity(world: &World, id: JointId) -> Vec2 {
    get_joint_sim_check_type_ref(world, id, JointType::Mover)
        .mover()
        .linear_velocity
}
pub fn mover_joint_set_linear_velocity(world: &mut World, id: JointId, value: Vec2) {
    use crate::recording::*;
    if !is_valid_vec2(value) {
        return;
    }
    record_op(world, |rec, _| {
        write_joint_vec2(rec, OP_MOVER_SET_LINEAR_VELOCITY, id, value)
    });
    get_joint_sim_check_type(world, id, JointType::Mover)
        .mover_mut()
        .linear_velocity = value;
}
pub fn mover_joint_get_max_velocity_force(world: &World, id: JointId) -> Vec2 {
    get_joint_sim_check_type_ref(world, id, JointType::Mover)
        .mover()
        .max_velocity_force
}
pub fn mover_joint_set_max_velocity_force(world: &mut World, id: JointId, value: Vec2) {
    use crate::recording::*;
    if !is_valid_vec2(value) {
        return;
    }
    record_op(world, |rec, _| {
        write_joint_vec2(rec, OP_MOVER_SET_MAX_VELOCITY_FORCE, id, value)
    });
    get_joint_sim_check_type(world, id, JointType::Mover)
        .mover_mut()
        .max_velocity_force = value;
}
pub fn get_mover_joint_force(world: &World, base: &JointSim) -> Vec2 {
    mul_sv(world.inv_h, base.mover().linear_velocity_impulse)
}
pub fn prepare_mover_joint(world: &World, base: &mut JointSim, context: &StepContext) {
    let lookup = |id: i32| {
        let b = &world.bodies[id as usize];
        let sim = &world.solver_sets[b.set_index as usize].body_sims[b.local_index as usize];
        (
            sim.inv_mass,
            if b.set_index == AWAKE_SET {
                b.local_index
            } else {
                NULL_INDEX
            },
        )
    };
    let (ma, a) = lookup(base.body_id_a);
    let (mb, b) = lookup(base.body_id_b);
    base.inv_mass_a = ma;
    base.inv_mass_b = mb;
    base.inv_i_a = 0.;
    base.inv_i_b = 0.;
    let j = base.mover_mut();
    j.index_a = a;
    j.index_b = b;
    let k = ma + mb;
    j.linear_mass = if k > 0. { 1. / k } else { 0. };
    if !context.enable_warm_starting {
        j.linear_velocity_impulse = VEC2_ZERO;
    }
}
pub fn warm_start_mover_joint(base: &mut JointSim, states: &mut [BodyState]) {
    apply(base, states, None);
}
pub fn solve_mover_joint(base: &mut JointSim, context: &StepContext, states: &mut [BodyState]) {
    apply(base, states, Some(context.h));
}
fn apply(base: &mut JointSim, states: &mut [BodyState], step: Option<f32>) {
    let (ma, mb) = (base.inv_mass_a, base.inv_mass_b);
    let j = base.mover_mut();
    let state = |i: i32| {
        if i == NULL_INDEX {
            IDENTITY_BODY_STATE
        } else {
            states[i as usize]
        }
    };
    let a = state(j.index_a);
    let b = state(j.index_b);
    let p = if let Some(h) = step {
        if j.max_velocity_force.x <= 0. && j.max_velocity_force.y <= 0. {
            j.linear_velocity_impulse = VEC2_ZERO;
            return;
        }
        let cdot = sub(sub(b.linear_velocity, a.linear_velocity), j.linear_velocity);
        let impulse = neg(mul_sv(j.linear_mass, cdot));
        let old = j.linear_velocity_impulse;
        let limit = mul_sv(h, j.max_velocity_force);
        j.linear_velocity_impulse = clamp(add(old, impulse), neg(limit), limit);
        sub(j.linear_velocity_impulse, old)
    } else {
        j.linear_velocity_impulse
    };
    if a.flags & body_flags::DYNAMIC_FLAG != 0 {
        states[j.index_a as usize].linear_velocity = mul_sub(a.linear_velocity, ma, p);
    }
    if b.flags & body_flags::DYNAMIC_FLAG != 0 {
        states[j.index_b as usize].linear_velocity = mul_add(b.linear_velocity, mb, p);
    }
}

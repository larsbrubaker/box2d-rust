// SPDX-FileCopyrightText: 2025 Erin Catto
// SPDX-License-Identifier: MIT
//! Linear constraints along either or both axes of the first body's joint frame.
use crate::body::{body_flags, BodyState, IDENTITY_BODY_STATE};
use crate::core::NULL_INDEX;
use crate::id::JointId;
use crate::joint::{get_joint_sim_check_type, get_joint_sim_check_type_ref, JointSim, JointType};
use crate::math_functions::*;
use crate::solver::StepContext;
use crate::solver_set::AWAKE_SET;
use crate::world::World;

pub fn motion_lock_joint_enable_linear_lock(
    world: &mut World,
    id: JointId,
    axis: usize,
    flag: bool,
) {
    if axis >= 2 {
        return;
    }
    crate::recording::record_op(world, |rec, _| {
        crate::recording::write_linear_lock(rec, id, axis, flag)
    });
    let j = get_joint_sim_check_type(world, id, JointType::MotionLock).motion_lock_mut();
    if j.lock_linear[axis] != flag {
        j.lock_linear[axis] = flag;
        if axis == 0 {
            j.linear_impulse.x = 0.;
        } else {
            j.linear_impulse.y = 0.;
        }
    }
}
pub fn motion_lock_joint_is_linear_lock_enabled(world: &World, id: JointId, axis: usize) -> bool {
    axis < 2
        && get_joint_sim_check_type_ref(world, id, JointType::MotionLock)
            .motion_lock()
            .lock_linear[axis]
}
pub fn get_motion_lock_joint_force(world: &World, base: &JointSim) -> Vec2 {
    let xf = crate::body::get_body_transform(world, base.body_id_a);
    rotate_vector(
        xf.q,
        rotate_vector(
            base.local_frame_a.q,
            mul_sv(world.inv_h, base.motion_lock().linear_impulse),
        ),
    )
}
pub fn prepare_motion_lock_joint(world: &World, base: &mut JointSim, context: &StepContext) {
    debug_assert!(base.joint_type() == JointType::MotionLock);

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

    let joint = base.motion_lock_mut();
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

    // Subtract in world precision for anchors far from the center of A.
    joint.separation = sub_pos(
        offset_pos(body_sim_b.center, joint.frame_b.p),
        offset_pos(body_sim_a.center, joint.frame_a.p),
    );
    joint.diagonal = i_a == 0. && (i_b == 0. || joint.frame_b.p == VEC2_ZERO);
    if !context.enable_warm_starting {
        joint.linear_impulse = VEC2_ZERO;
    }
}
pub fn warm_start_motion_lock_joint(base: &mut JointSim, states: &mut [BodyState]) {
    apply(base, states, None);
}
pub fn solve_motion_lock_joint(base: &mut JointSim, states: &mut [BodyState], use_bias: bool) {
    apply(base, states, Some(use_bias));
}

fn apply(base: &mut JointSim, states: &mut [BodyState], bias: Option<bool>) {
    let softness = base.constraint_softness;
    let m_a = base.inv_mass_a;
    let m_b = base.inv_mass_b;
    let i_a = base.inv_i_a;
    let i_b = base.inv_i_b;

    let joint = base.motion_lock_mut();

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

    let dp_a = add(state_a.delta_position, sub(r_a, joint.frame_a.p));
    let dp_b = add(state_b.delta_position, sub(r_b, joint.frame_b.p));
    let d = add(joint.separation, sub(dp_b, dp_a));
    let rad = add(r_a, d);
    let q = mul_rot(state_a.delta_rotation, joint.frame_a.q);
    let (p, la, lb) = if let Some(use_bias) = bias {
        let (mass, scale, rate) = if use_bias {
            (
                softness.mass_scale,
                softness.impulse_scale,
                softness.bias_rate,
            )
        } else {
            (1., 0., 0.)
        };
        let axes = [rot_get_x_axis(q), rot_get_y_axis(q)];
        let rel = sub(
            add(
                state_b.linear_velocity,
                cross_sv(state_b.angular_velocity, r_b),
            ),
            add(
                state_a.linear_velocity,
                cross_sv(state_a.angular_velocity, rad),
            ),
        );
        let sa = axes.map(|axis| cross(rad, axis));
        let sb = axes.map(|axis| cross(r_b, axis));
        let rhs = axes.map(|axis| dot(rel, axis) + rate * dot(d, axis));
        let m = m_a + m_b;
        let k = |i: usize| m + i_a * sa[i] * sa[i] + i_b * sb[i] * sb[i];
        let mut old = [joint.linear_impulse.x, joint.linear_impulse.y];
        let mut delta = [0.; 2];
        if joint.diagonal {
            let inv = if m > 0. { 1. / m } else { 0. };
            for i in 0..2 {
                delta[i] = -mass * inv * rhs[i] - scale * old[i];
            }
        } else if joint.lock_linear == [true, true] {
            let xy = i_a * sa[0] * sa[1] + i_b * sb[0] * sb[1];
            let s = solve_22(
                Mat22 {
                    cx: Vec2 { x: k(0), y: xy },
                    cy: Vec2 { x: xy, y: k(1) },
                },
                Vec2 {
                    x: rhs[0],
                    y: rhs[1],
                },
            );
            delta = [-mass * s.x - scale * old[0], -mass * s.y - scale * old[1]];
        } else {
            let i = usize::from(joint.lock_linear[1]);
            let solution = if k(i) > 0. { rhs[i] / k(i) } else { 0. };
            delta[i] = -mass * solution - scale * old[i];
        }
        let (mut p, mut la, mut lb) = (VEC2_ZERO, 0., 0.);
        for i in 0..2 {
            if joint.lock_linear[i] {
                old[i] += delta[i];
                p = mul_add(p, delta[i], axes[i]);
                la += delta[i] * sa[i];
                lb += delta[i] * sb[i];
            }
        }
        joint.linear_impulse = Vec2 {
            x: old[0],
            y: old[1],
        };
        (p, la, lb)
    } else {
        let p = rotate_vector(q, joint.linear_impulse);
        (p, cross(rad, p), cross(r_b, p))
    };
    if state_a.flags & body_flags::DYNAMIC_FLAG != 0 {
        state_a.linear_velocity = mul_sub(state_a.linear_velocity, m_a, p);
        state_a.angular_velocity -= i_a * la;
        states[joint.index_a as usize] = state_a;
    }
    if state_b.flags & body_flags::DYNAMIC_FLAG != 0 {
        state_b.linear_velocity = mul_add(state_b.linear_velocity, m_b, p);
        state_b.angular_velocity += i_b * lb;
        states[joint.index_b as usize] = state_b;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        body::*, geometry::make_box, joint::*, recording::*, shape::create_polygon_shape, types::*,
        world::world_step,
    };
    const ORIGIN: Vec2 = Vec2 { x: 1., y: 4. };
    fn scene(mask: u8, anchor: Vec2, q: Rot) -> (World, crate::id::BodyId, JointId) {
        let mut w = World::new(&WorldDef {
            gravity: Vec2 { x: 0., y: -10. },
            ..Default::default()
        });
        let a = create_body(&mut w, &default_body_def());
        let b = create_body(
            &mut w,
            &BodyDef {
                type_: BodyType::Dynamic,
                position: to_pos(ORIGIN),
                enable_sleep: false,
                ..Default::default()
            },
        );
        create_polygon_shape(&mut w, b, &default_shape_def(), &make_box(0.5, 0.25));
        world_start_recording(&mut w, Recording::new(0));
        let mut def = default_motion_lock_joint_def();
        def.base.body_id_a = a;
        def.base.body_id_b = b;
        def.base.local_frame_a = Transform {
            p: add(ORIGIN, anchor),
            q,
        };
        def.base.local_frame_b = Transform { p: anchor, q };
        def.lock_linear_x = mask & 1 != 0;
        def.lock_linear_y = mask & 2 != 0;
        let j = create_motion_lock_joint(&mut w, &def);
        (w, b, j)
    }
    fn step(w: &mut World, n: usize) {
        for _ in 0..n {
            world_step(w, 1. / 60., 4);
        }
    }
    #[test]
    fn linear() {
        for mask in 1..=3 {
            let (mut w, b, j) = scene(mask, VEC2_ZERO, ROT_IDENTITY);
            body_set_linear_velocity(&mut w, b, Vec2 { x: 2., y: 3. });
            step(&mut w, 60);
            let delta = sub_pos(body_get_position(&w, b), to_pos(ORIGIN));
            for (i, d) in [delta.x, delta.y].into_iter().enumerate() {
                assert!(if mask & (1 << i) != 0 {
                    d.abs() < 0.01
                } else {
                    d.abs() > 1.
                });
            }
            assert!(joint_get_linear_separation(&w, j) < 0.01);
        }
    }
    #[test]
    fn coupled_and_replay() {
        let (mut w, b, j) = scene(3, Vec2 { x: 0.5, y: 0.25 }, ROT_IDENTITY);
        step(&mut w, 120);
        assert!(joint_get_linear_separation(&w, j) < 0.01);
        assert!(body_get_angular_velocity(&w, b).abs() > 0.1);
        motion_lock_joint_enable_linear_lock(&mut w, j, 1, false);
        assert!(!motion_lock_joint_is_linear_lock_enabled(&w, j, 1));
        step(&mut w, 60);
        assert!(joint_get_linear_separation(&w, j) < 0.01);
        let rec = world_stop_recording(&mut w).unwrap();
        assert!(validate_replay(&rec.buffer));
        world_start_recording(&mut w, Recording::new(0));
        step(&mut w, 10);
        assert!(validate_replay(
            &world_stop_recording(&mut w).unwrap().buffer
        ));
    }
    #[test]
    fn force() {
        for y in [0., 0.5] {
            let (mut w, b, j) = scene(3, Vec2 { x: 0., y }, make_rot(0.5));
            step(&mut w, 120);
            let weight = 10. * body_get_mass(&w, b);
            let f = joint_get_constraint_force(&w, j);
            assert!(f.x.abs() < 0.02 * weight && (f.y - weight).abs() < 0.02 * weight);
            assert_eq!(joint_get_constraint_torque(&w, j), 0.);
        }
    }
}
#[test]
fn fixed_rotation_preserves_inertia() {
    use crate::{body::*, types::*};
    let mut w = World::new(&default_world_def());
    let b = create_body(
        &mut w,
        &BodyDef {
            type_: BodyType::Dynamic,
            ..Default::default()
        },
    );
    crate::shape::create_polygon_shape(
        &mut w,
        b,
        &default_shape_def(),
        &crate::geometry::make_box(1., 1.),
    );
    let mass = body_get_mass_data(&w, b);
    body_set_motion_locks(
        &mut w,
        b,
        MotionLocks {
            angular_z: true,
            ..Default::default()
        },
    );
    body_apply_angular_impulse(&mut w, b, 1., true);
    assert_eq!(body_get_angular_velocity(&w, b), 0.);
    body_set_mass_data(&mut w, b, mass);
    body_apply_angular_impulse(&mut w, b, 1., true);
    assert_eq!(body_get_angular_velocity(&w, b), 0.);
    body_set_motion_locks(&mut w, b, Default::default());
    body_apply_angular_impulse(&mut w, b, 1., true);
    assert_eq!(
        body_get_angular_velocity(&w, b),
        1. / mass.rotational_inertia
    );
}

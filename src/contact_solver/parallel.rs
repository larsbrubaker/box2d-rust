//! Within a graph color, each dynamic body has at most one writer. Workers
//! read the same immutable state slice and queue only the velocity writes.
//! Committing in block order before advancing colors preserves solver order
//! without sharing mutable slices or relying on unchecked graph invariants.
use super::super::wide::{scatter_bodies, BodyStateW};
use super::{ContactConstraintWide, StepContext, SIMD_WIDTH};
use crate::body::{body_flags, BodyState};
use crate::math_functions::Vec2;

pub trait Velocities {
    fn read(&self) -> &[BodyState];
    fn scatter(&mut self, indices: &[i32; SIMD_WIDTH], body: &BodyStateW);
}

impl Velocities for [BodyState] {
    #[inline(always)]
    fn read(&self) -> &[BodyState] {
        self
    }
    #[inline(always)]
    fn scatter(&mut self, indices: &[i32; SIMD_WIDTH], body: &BodyStateW) {
        scatter_bodies(self, indices, body);
    }
}

#[derive(Default)]
pub(crate) struct Writes(Vec<(usize, Vec2, f32)>);
struct Buffered<'a> {
    states: &'a [BodyState],
    out: &'a mut Writes,
}

impl Velocities for Buffered<'_> {
    #[inline(always)]
    fn read(&self) -> &[BodyState] {
        self.states
    }
    #[inline(always)]
    fn scatter(&mut self, indices: &[i32; SIMD_WIDTH], body: &BodyStateW) {
        for (lane, &index) in indices.iter().enumerate() {
            if index == 0 {
                continue;
            }
            let i = (index - 1) as usize;
            if self.states[i].flags & body_flags::DYNAMIC_FLAG != 0 {
                self.out.0.push((
                    i,
                    Vec2 {
                        x: body.v.x.0[lane],
                        y: body.v.y.0[lane],
                    },
                    body.w.0[lane],
                ));
            }
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) enum Pass {
    Warm,
    Solve(bool),
    Restitution,
}
impl Pass {
    fn run(
        self,
        blocks: &mut [ContactConstraintWide],
        states: &mut (impl Velocities + ?Sized),
        context: &StepContext,
    ) {
        match self {
            Self::Warm => super::warm_start_contacts_wide(blocks, states),
            Self::Solve(bias) => super::solve_contacts_wide(blocks, states, context, bias),
            Self::Restitution => super::apply_restitution_wide(blocks, states, context),
        }
    }
    pub(crate) fn execute(
        self,
        blocks: &mut [ContactConstraintWide],
        states: &mut [BodyState],
        context: &StepContext,
        buffers: &mut [Writes],
    ) -> i32 {
        let n = buffers
            .len()
            .min((blocks.len() * SIMD_WIDTH).div_ceil(1024));
        if n < 2 {
            self.run(blocks, states, context);
            return 0;
        }
        let size = blocks.len().div_ceil(n);
        let buffers = &mut buffers[..blocks.len().div_ceil(size)];
        std::thread::scope(|scope| {
            let input = &*states;
            let mut jobs = blocks.chunks_mut(size).zip(buffers.iter_mut());
            let (first, out) = jobs.next().unwrap();
            for (chunk, out) in jobs {
                scope.spawn(move || self.run(chunk, &mut Buffered { states: input, out }, context));
            }
            self.run(first, &mut Buffered { states: input, out }, context);
        });
        commit(buffers, states);
        buffers.len() as i32
    }
}

fn commit(buffers: &mut [Writes], states: &mut [BodyState]) {
    for buffer in buffers.iter_mut() {
        for (i, v, w) in buffer.0.drain(..) {
            states[i].linear_velocity = v;
            states[i].angular_velocity = w;
        }
    }
}

use crate::core::NULL_INDEX;
use crate::joint::{JointPayload, JointSim};

fn indices(payload: &mut JointPayload) -> Option<(&mut i32, &mut i32)> {
    Some(match payload {
        JointPayload::Filter => return None,
        JointPayload::Distance(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Motor(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::MotionLock(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Mover(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Pogo(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Prismatic(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Revolute(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Weld(j) => (&mut j.index_a, &mut j.index_b),
        JointPayload::Wheel(j) => (&mut j.index_a, &mut j.index_b),
    })
}

/// Joint kernels use zero-based indices with -1 for a static body. Give
/// each kernel a private pair of states and restore its indices afterwards.
pub(crate) fn joints(
    joints: &mut [JointSim],
    states: &mut [BodyState],
    buffers: &mut [Writes],
    apply: impl Fn(&mut JointSim, &mut [BodyState]) + Sync,
) -> i32 {
    let n = buffers.len().min(joints.len().div_ceil(1024));
    if n < 2 {
        for joint in joints {
            apply(joint, states);
        }
        return 0;
    }
    let size = joints.len().div_ceil(n);
    let buffers = &mut buffers[..joints.len().div_ceil(size)];
    let solve = |chunk: &mut [JointSim], out: &mut Writes| {
        for joint in chunk {
            let Some((a, b)) = indices(&mut joint.payload) else {
                continue;
            };
            let original = [*a, *b];
            let mut local = original.map(|i| {
                if i == NULL_INDEX {
                    crate::body::IDENTITY_BODY_STATE
                } else {
                    states[i as usize]
                }
            });
            if *a != NULL_INDEX {
                *a = 0;
            }
            if *b != NULL_INDEX {
                *b = 1;
            }
            apply(joint, &mut local);
            let (a, b) = indices(&mut joint.payload).unwrap();
            [*a, *b] = original;
            for (i, state) in original.into_iter().zip(local) {
                if i != NULL_INDEX && state.flags & body_flags::DYNAMIC_FLAG != 0 {
                    out.0
                        .push((i as usize, state.linear_velocity, state.angular_velocity));
                }
            }
        }
    };
    std::thread::scope(|scope| {
        let mut jobs = joints.chunks_mut(size).zip(buffers.iter_mut());
        let (first, out) = jobs.next().unwrap();
        for (chunk, out) in jobs {
            scope.spawn(move || solve(chunk, out));
        }
        solve(first, out);
    });
    commit(buffers, states);
    buffers.len() as i32
}

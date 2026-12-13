// Wide (SIMD) primitives for the contact solver, ported from the b2FloatW
// abstraction in contact_solver.c.
//
// Each build of the kernels uses a fixed lane count. LLVM can vectorize
// the independent lanes using the target features of the calling function.
//
// Bit-exactness requirement: the lane arithmetic is composed op-for-op exactly
// as the C intrinsics compose it. In particular b2MulAddW on SSE2 is
// `_mm_add_ps(a, _mm_mul_ps(b, c))` — a real multiply followed by a real add,
// NOT a fused multiply-add — so `mul_add(a, b, c)` here is `a + b * c` computed
// as two separate rounded operations. min/max/sym_clamp mirror the SSE2 `>`/`<`
// comparison semantics, which coincide with the scalar `max_float`/`min_float`/
// `clamp_float` used by the overflow path. The four- and eight-lane kernels must
// agree even when the contact order differs within a color.
//
// b2FloatW is four or eight `float` lanes regardless of BOX2D_DOUBLE_PRECISION: in
// Box2D `b2Vec2` and `b2BodyState` stay f32 in large-world mode (only b2Pos /
// transform translation becomes f64), so the wide solver is identical in both
// precision configurations and `FloatW` is always `[f32; SIMD_WIDTH]`.
//
// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT
//
// bring-up: called by the wide contact kernels.
//
// The fixed-size lane loops index several `[f32; SIMD_WIDTH]` arrays in lockstep, which
// is the point of the SIMD layout; enumerate() would obscure the C-mirroring
// intent. The add/sub/mul methods deliberately mirror b2AddW/b2SubW/b2MulW
// rather than the std::ops traits so the kernels read like the C source.
#![allow(clippy::needless_range_loop)]
#![allow(clippy::should_implement_trait)]

use crate::body::{body_flags, BodyState, IDENTITY_BODY_STATE};
use crate::core::NULL_INDEX;
use crate::math_functions::Vec2;

/// Four on the portable path, eight on AVX2.
pub const SIMD_WIDTH: usize = super::LANES;

/// Wide float holding one block. (b2FloatW)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct FloatW(pub [f32; SIMD_WIDTH]);

/// Comparison mask, one boolean per lane. The C code represents masks as
/// all-ones / all-zero float bit patterns and blends with bitwise and/or; a
/// per-lane boolean with a `select` blend is behaviorally identical.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct MaskW(pub [bool; SIMD_WIDTH]);

impl MaskW {
    #[inline(always)]
    pub fn and(self, other: Self) -> Self {
        Self(std::array::from_fn(|i| self.0[i] && other.0[i]))
    }
    /// (b2OrW on masks)
    #[inline(always)]
    #[allow(dead_code)]
    pub fn or(self, other: MaskW) -> MaskW {
        let mut r = [false; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = self.0[i] || other.0[i];
        }
        MaskW(r)
    }
}

// Explicit packed arithmetic keeps the optimizer from scalarizing long
// contact expressions. Unaligned loads/stores use exactly one whole block.
macro_rules! binary_op {
    ($name:ident, $op:tt, $sse:ident, $avx:ident, $neon:ident, $wasm:ident) => {
        #[inline(always)]
        pub fn $name(self, b: Self) -> Self {
            #[cfg(target_arch = "x86_64")]
            {
                use std::arch::x86_64::*;
                let mut r = Self::zero();
                // SAFETY: SSE2 is baseline on x86-64. The eight-lane instantiation is
                // private to solver::eight and entered only via its checked AVX2 call.
                // In each branch the arrays hold exactly the indicated number of floats.
                unsafe {
                    if SIMD_WIDTH == 8 {
                        _mm256_storeu_ps(
                            r.0.as_mut_ptr(),
                            $avx(
                                _mm256_loadu_ps(self.0.as_ptr()),
                                _mm256_loadu_ps(b.0.as_ptr()),
                            ),
                        );
                    } else {
                        _mm_storeu_ps(
                            r.0.as_mut_ptr(),
                            $sse(_mm_loadu_ps(self.0.as_ptr()), _mm_loadu_ps(b.0.as_ptr())),
                        );
                    }
                }
                return r;
            }
            #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
            {
                use std::arch::aarch64::*;
                let mut r = Self::zero();
                // SAFETY: NEON is enabled and both supported widths are multiples of four.
                for i in (0..SIMD_WIDTH).step_by(4) {
                    unsafe {
                        vst1q_f32(
                            r.0.as_mut_ptr().add(i),
                            $neon(
                                vld1q_f32(self.0.as_ptr().add(i)),
                                vld1q_f32(b.0.as_ptr().add(i)),
                            ),
                        );
                    }
                }
                return r;
            }
            #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
            {
                use std::arch::wasm32::*;
                let mut r = Self::zero();
                // SAFETY: each unaligned vector covers four valid elements.
                for i in (0..SIMD_WIDTH).step_by(4) {
                    unsafe {
                        v128_store(
                            r.0.as_mut_ptr().add(i).cast(),
                            $wasm(
                                v128_load(self.0.as_ptr().add(i).cast()),
                                v128_load(b.0.as_ptr().add(i).cast()),
                            ),
                        );
                    }
                }
                return r;
            }
            #[cfg(not(any(
                target_arch = "x86_64",
                all(target_arch = "aarch64", target_feature = "neon"),
                all(target_arch = "wasm32", target_feature = "simd128")
            )))]
            Self(std::array::from_fn(|i| self.0[i] $op b.0[i]))
        }
    };
}

impl FloatW {
    /// (b2ZeroW)
    #[inline(always)]
    pub fn zero() -> FloatW {
        FloatW([0.0; SIMD_WIDTH])
    }

    /// (b2SplatW)
    #[inline(always)]
    pub fn splat(scalar: f32) -> FloatW {
        FloatW([scalar; SIMD_WIDTH])
    }

    binary_op!(div, /, _mm_div_ps, _mm256_div_ps,vdivq_f32,f32x4_div);
    #[inline(always)]
    pub fn neg(self) -> Self {
        Self(self.0.map(|v| -v))
    }
    binary_op!(add, +, _mm_add_ps, _mm256_add_ps,vaddq_f32,f32x4_add);
    binary_op!(sub, -, _mm_sub_ps, _mm256_sub_ps,vsubq_f32,f32x4_sub);
    binary_op!(mul, *, _mm_mul_ps, _mm256_mul_ps,vmulq_f32,f32x4_mul);

    /// Deliberately round the product separately on every backend.
    #[inline(always)]
    pub fn mul_add(self, b: FloatW, c: FloatW) -> FloatW {
        self.add(b.mul(c))
    }
    #[inline(always)]
    pub fn mul_sub(self, b: FloatW, c: FloatW) -> FloatW {
        self.sub(b.mul(c))
    }

    /// (b2MinW) matches SSE2 `_mm_min_ps` (a < b ? a : b) and `min_float`.
    #[inline(always)]
    pub fn min(self, b: FloatW) -> FloatW {
        let mut r = [0.0; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = if self.0[i] < b.0[i] {
                self.0[i]
            } else {
                b.0[i]
            };
        }
        FloatW(r)
    }

    /// (b2MaxW) matches SSE2 `_mm_max_ps` (a > b ? a : b) and `max_float`.
    #[inline(always)]
    pub fn max(self, b: FloatW) -> FloatW {
        let mut r = [0.0; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = if self.0[i] > b.0[i] {
                self.0[i]
            } else {
                b.0[i]
            };
        }
        FloatW(r)
    }

    /// (b2SymClampW) clamp(self, -b, b) as max(-b, min(self, b)).
    #[inline(always)]
    pub fn sym_clamp(self, b: FloatW) -> FloatW {
        let mut r = [0.0; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            let nb = -b.0[i];
            let m = if self.0[i] < b.0[i] {
                self.0[i]
            } else {
                b.0[i]
            };
            r[i] = if nb > m { nb } else { m };
        }
        FloatW(r)
    }

    /// (b2GreaterThanW) per-lane self > b.
    #[inline(always)]
    pub fn greater_than(self, b: FloatW) -> MaskW {
        let mut r = [false; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = self.0[i] > b.0[i];
        }
        MaskW(r)
    }

    /// (b2EqualsW) per-lane self == b.
    #[inline(always)]
    #[allow(dead_code)]
    pub fn equals(self, b: FloatW) -> MaskW {
        let mut r = [false; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = self.0[i] == b.0[i];
        }
        MaskW(r)
    }

    /// (b2AllZeroW) true if every lane is exactly zero.
    #[inline(always)]
    pub fn all_zero(self) -> bool {
        self.0.iter().all(|&x| x == 0.)
    }

    /// (b2BlendW) component-wise returns mask ? b : a.
    #[inline(always)]
    pub fn blend(a: FloatW, b: FloatW, mask: MaskW) -> FloatW {
        let mut r = [0.0; SIMD_WIDTH];
        for i in 0..SIMD_WIDTH {
            r[i] = if mask.0[i] { b.0[i] } else { a.0[i] };
        }
        FloatW(r)
    }
}

/// Wide vec2. (b2Vec2W)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec2W {
    pub x: FloatW,
    pub y: FloatW,
}

/// Wide rotation. (b2RotW)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct RotW {
    pub c: FloatW,
    pub s: FloatW,
}

/// (b2DotW)
#[inline(always)]
pub fn dot_w(a: Vec2W, b: Vec2W) -> FloatW {
    a.x.mul(b.x).add(a.y.mul(b.y))
}

/// (b2CrossW)
#[inline(always)]
pub fn cross_w(a: Vec2W, b: Vec2W) -> FloatW {
    a.x.mul(b.y).sub(a.y.mul(b.x))
}

/// (b2RotateVectorW)
#[inline(always)]
pub fn rotate_vector_w(q: RotW, v: Vec2W) -> Vec2W {
    Vec2W {
        x: q.c.mul(v.x).sub(q.s.mul(v.y)),
        y: q.s.mul(v.x).add(q.c.mul(v.y)),
    }
}

/// Wide version of b2BodyState. (b2BodyStateW)
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct BodyStateW {
    pub v: Vec2W,
    pub w: FloatW,
    pub flags: FloatW,
    pub dp: Vec2W,
    pub dq: RotW,
}

/// Load four body states through lane indices. A stored index of 0 means null
/// (the C encodes body sim index + 1), which yields the identity body state.
/// This mirrors the scalar-fallback `b2GatherBodies`; the SSE2/NEON transpose
/// variants compute the same logical result. (b2GatherBodies)
#[inline(always)]
pub fn gather_bodies(states: &[BodyState], indices: &[i32; SIMD_WIDTH]) -> BodyStateW {
    let mut out = BodyStateW::default();
    for lane in 0..SIMD_WIDTH {
        // zero means null
        let i = indices[lane] - 1;
        let s = if i == NULL_INDEX {
            IDENTITY_BODY_STATE
        } else {
            states[i as usize]
        };
        out.v.x.0[lane] = s.linear_velocity.x;
        out.v.y.0[lane] = s.linear_velocity.y;
        out.w.0[lane] = s.angular_velocity;
        out.flags.0[lane] = s.flags as f32;
        out.dp.x.0[lane] = s.delta_position.x;
        out.dp.y.0[lane] = s.delta_position.y;
        out.dq.c.0[lane] = s.delta_rotation.c;
        out.dq.s.0[lane] = s.delta_rotation.s;
    }
    out
}

/// Write the four lanes' velocities back to the solver bodies. Only dynamic
/// bodies are written (checked against the live state flags, not the gathered
/// lane), matching the C which avoids sharing a dummy body across workers.
/// (b2ScatterBodies)
#[inline(always)]
pub fn scatter_bodies(states: &mut [BodyState], indices: &[i32; SIMD_WIDTH], body: &BodyStateW) {
    for lane in 0..SIMD_WIDTH {
        // zero means null
        let i = indices[lane] - 1;
        if i == NULL_INDEX {
            continue;
        }
        let state = &mut states[i as usize];
        if state.flags & body_flags::DYNAMIC_FLAG != 0 {
            state.linear_velocity = Vec2 {
                x: body.v.x.0[lane],
                y: body.v.y.0[lane],
            };
            state.angular_velocity = body.w.0[lane];
        }
    }
}

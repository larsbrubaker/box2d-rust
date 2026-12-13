// AABB query, ray cast, and box cast traversals from dynamic_tree.c.
//
// The C callbacks take a `void* context`; the Rust versions take closures,
// which capture their context directly.
//
// SPDX-FileCopyrightText: 2023 Erin Catto
// SPDX-License-Identifier: MIT

use super::{BoxCastInput, DynamicTree, TreeStats, TREE_STACK_SIZE};
use crate::collision::RayCastInput;
use crate::core::NULL_INDEX;
use crate::math_functions::{
    aabb_center, aabb_extents, abs, abs_float, add, cross_sv, distance_squared, dot, max, min,
    mul_sv, normalize, sub, Aabb, Vec2,
};

impl DynamicTree {
    /// Query an AABB for overlapping proxies. The callback is called for each
    /// proxy that overlaps the supplied AABB and passes the mask-bits filter;
    /// return false from the callback to stop. (b2DynamicTree_Query)
    pub fn query(
        &self,
        aabb: Aabb,
        mask_bits: u64,
        callback: impl FnMut(i32, u64) -> bool,
    ) -> TreeStats {
        self.overlap_pairs(aabb, Some(mask_bits), callback)
    }

    pub fn query_all(&self, aabb: Aabb, callback: impl FnMut(i32, u64) -> bool) -> TreeStats {
        self.overlap_pairs(aabb, None, callback)
    }

    // Upstream visits both siblings before descending into either subtree.
    // Leaf callbacks run immediately in left-to-right order. Reversing two
    // hits at a chain vertex can change the clipped time of impact.
    fn overlap_pairs(
        &self,
        aabb: Aabb,
        mask: Option<u64>,
        mut callback: impl FnMut(i32, u64) -> bool,
    ) -> TreeStats {
        let mut stats = TreeStats::default();
        if self.root == NULL_INDEX {
            return stats;
        }
        let mut stack = [0; TREE_STACK_SIZE];
        stack[0] = self.root;
        let mut count = 1;
        while count > 0 {
            count -= 1;
            let parent = stack[count];
            let p = &self.nodes[parent as usize];
            let pair = if p.is_leaf() {
                [parent, NULL_INDEX]
            } else {
                [p.child1, p.child2]
            };
            stats.node_visits += 1;
            for id in pair {
                if id == NULL_INDEX {
                    continue;
                }
                let node = &self.nodes[id as usize];
                if !overlaps(aabb, node.aabb) {
                    continue;
                }
                if node.is_leaf() {
                    if mask.is_some_and(|m| m & node.category_bits == 0) {
                        continue;
                    }
                    stats.leaf_visits += 1;
                    if !callback(id, node.user_data) {
                        return stats;
                    }
                } else {
                    stack[count] = id;
                    count += 1;
                }
            }
        }
        stats
    }

    /// Ray cast against the proxies in the tree. The callback performs an
    /// exact ray cast when the proxy contains a shape, and returns the new
    /// ray fraction:
    /// - return 0 to terminate the ray cast
    /// - return a value less than the input max_fraction to clip the ray
    /// - return the input max_fraction to continue without clipping
    ///
    /// (b2DynamicTree_RayCast)
    pub fn ray_cast(
        &self,
        input: &RayCastInput,
        mask_bits: u64,
        mut callback: impl FnMut(&RayCastInput, i32, u64) -> f32,
    ) -> TreeStats {
        let mut sub_input = *input;
        let origin = Aabb {
            lower_bound: input.origin,
            upper_bound: input.origin,
        };
        self.cast_pairs::<true>(
            origin,
            input.translation,
            input.max_fraction,
            mask_bits,
            |fraction, id, data| {
                sub_input.max_fraction = fraction;
                callback(&sub_input, id, data)
            },
        )
    }

    /// Cast a swept AABB with the same clipping semantics as a ray.
    pub fn box_cast(
        &self,
        input: &BoxCastInput,
        mask_bits: u64,
        mut callback: impl FnMut(&BoxCastInput, i32, u64) -> f32,
    ) -> TreeStats {
        let mut sub_input = *input;
        self.cast_pairs::<false>(
            input.box_,
            input.translation,
            input.max_fraction,
            mask_bits,
            |fraction, id, data| {
                sub_input.max_fraction = fraction;
                callback(&sub_input, id, data)
            },
        )
    }

    // Test both siblings against the same bounds before a callback can clip
    // the sweep. Only internal nodes go on the stack. Sibling leaves run in
    // storage order even when the second one is closer to the cast origin.
    fn cast_pairs<const RAY: bool>(
        &self,
        origin: Aabb,
        d: Vec2,
        mut fraction: f32,
        mask: u64,
        mut callback: impl FnMut(f32, i32, u64) -> f32,
    ) -> TreeStats {
        let mut stats = TreeStats::default();
        if self.root == NULL_INDEX {
            return stats;
        }
        let p = if RAY {
            origin.lower_bound
        } else {
            aabb_center(origin)
        };
        let extension = aabb_extents(origin);
        let v = cross_sv(1., if RAY { normalize(d) } else { d });
        let abs_v = abs(v);
        let sweep = |f| {
            let t = mul_sv(f, d);
            Aabb {
                lower_bound: min(origin.lower_bound, add(origin.lower_bound, t)),
                upper_bound: max(origin.upper_bound, add(origin.upper_bound, t)),
            }
        };
        let mut bounds = sweep(fraction);
        let mut stack = [0; TREE_STACK_SIZE];
        stack[0] = self.root;
        let mut count = 1;
        while count > 0 {
            count -= 1;
            let parent = stack[count];
            let node = &self.nodes[parent as usize];
            let pair = if node.is_leaf() {
                [parent, NULL_INDEX]
            } else {
                [node.child1, node.child2]
            };
            stats.node_visits += 1;
            let mut hits = [NULL_INDEX; 2];
            let mut n = 0;
            for id in pair {
                if id == NULL_INDEX {
                    continue;
                }
                let child = &self.nodes[id as usize];
                let aabb = child.aabb;
                if !overlaps(bounds, aabb) {
                    continue;
                }
                let h = if RAY {
                    aabb_extents(aabb)
                } else {
                    add(aabb_extents(aabb), extension)
                };
                if dot(abs_v, h) < abs_float(dot(v, sub(p, aabb_center(aabb)))) {
                    continue;
                }
                hits[n] = id;
                n += 1;
            }
            if n == 2 {
                let a = &self.nodes[hits[0] as usize];
                let b = &self.nodes[hits[1] as usize];
                if !a.is_leaf()
                    && !b.is_leaf()
                    && distance_squared(aabb_center(a.aabb), p)
                        < distance_squared(aabb_center(b.aabb), p)
                {
                    hits.swap(0, 1);
                }
            }
            for &id in &hits[..n] {
                let child = &self.nodes[id as usize];
                if !child.is_leaf() {
                    stack[count] = id;
                    count += 1;
                } else if child.category_bits & mask != 0 {
                    stats.leaf_visits += 1;
                    let f = callback(fraction, id, child.user_data);
                    if f == 0. {
                        return stats;
                    }
                    if f > 0. && f < fraction {
                        fraction = f;
                        bounds = sweep(f);
                    }
                }
            }
        }
        stats
    }
}

// Compare the four separating planes in parallel. Construct the lanes
// explicitly so no particular layout or alignment of a Rust Aabb is required.
#[inline(always)]
fn overlaps(a: Aabb, b: Aabb) -> bool {
    let lo = [
        a.lower_bound.x,
        a.lower_bound.y,
        b.lower_bound.x,
        b.lower_bound.y,
    ];
    let hi = [
        b.upper_bound.x,
        b.upper_bound.y,
        a.upper_bound.x,
        a.upper_bound.y,
    ];
    #[cfg(target_arch = "x86_64")]
    {
        use core::arch::x86_64::*;
        // SAFETY: SSE is baseline on x86-64. Both arrays have four valid lanes.
        unsafe {
            _mm_movemask_ps(_mm_cmpgt_ps(
                _mm_loadu_ps(lo.as_ptr()),
                _mm_loadu_ps(hi.as_ptr()),
            )) == 0
        }
    }
    #[cfg(all(target_arch = "aarch64", target_feature = "neon"))]
    {
        use core::arch::aarch64::*;
        // SAFETY: NEON is enabled and the unaligned loads read four floats.
        unsafe { vmaxvq_u32(vcgtq_f32(vld1q_f32(lo.as_ptr()), vld1q_f32(hi.as_ptr()))) == 0 }
    }
    #[cfg(all(target_arch = "wasm32", target_feature = "simd128"))]
    {
        use core::arch::wasm32::*;
        // SAFETY: Each unaligned vector load reads a 16-byte array.
        unsafe {
            !v128_any_true(f32x4_gt(
                v128_load(lo.as_ptr().cast()),
                v128_load(hi.as_ptr().cast()),
            ))
        }
    }
    #[cfg(not(any(
        target_arch = "x86_64",
        all(target_arch = "aarch64", target_feature = "neon"),
        all(target_arch = "wasm32", target_feature = "simd128")
    )))]
    {
        !(0..4).any(|i| lo[i] > hi[i])
    }
}

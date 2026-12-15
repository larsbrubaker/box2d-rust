//! Benchmark Cast / Shape Distance query helpers (`sample_benchmark.cpp`).

use wasm_bindgen::prelude::*;

use box2d_rust::distance::{make_proxy, ShapeProxy};
use box2d_rust::id::ShapeId;
use box2d_rust::math_functions::{aabb_center, Aabb, Pos, Vec2, VEC2_ZERO};
use box2d_rust::shape::shape_get_aabb;
use box2d_rust::types::{default_query_filter, QueryFilter, RayResult};
use box2d_rust::world::{
    world_cast_ray_closest, world_cast_shape, world_overlap_aabb, world_rebuild_static_tree,
};

use super::SimWorld;

fn mask_filter(mask_bits: u32) -> QueryFilter {
    let mut f = default_query_filter();
    f.mask_bits = u64::from(mask_bits);
    f
}

#[wasm_bindgen]
impl SimWorld {
    /// (b2World_RebuildStaticTree) — Benchmark Cast "top down".
    pub fn rebuild_static_tree(&mut self) {
        world_rebuild_static_tree(&mut self.world);
    }

    /// Closest ray with mask. Returns
    /// `[hit, px, py, nx, ny, fraction, nodeVisits, leafVisits]`.
    pub fn cast_ray_closest_mask(
        &mut self,
        ox: f32,
        oy: f32,
        tx: f32,
        ty: f32,
        mask_bits: u32,
    ) -> Vec<f32> {
        let r: RayResult = world_cast_ray_closest(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            Vec2 { x: tx, y: ty },
            mask_filter(mask_bits),
        );
        vec![
            if r.hit { 1.0 } else { 0.0 },
            r.point.x as f32,
            r.point.y as f32,
            r.normal.x,
            r.normal.y,
            r.fraction,
            r.node_visits as f32,
            r.leaf_visits as f32,
        ]
    }

    /// Circle shape cast (proxy radius, one point at origin). Closest-hit callback.
    /// Returns `[hit, px, py, fraction, nodeVisits, leafVisits]`.
    pub fn cast_circle_closest_mask(
        &mut self,
        ox: f32,
        oy: f32,
        radius: f32,
        tx: f32,
        ty: f32,
        mask_bits: u32,
    ) -> Vec<f32> {
        let proxy: ShapeProxy = make_proxy(&[VEC2_ZERO], radius);
        let mut hit = false;
        let mut point = Pos { x: 0.0, y: 0.0 };
        let mut fraction = 1.0f32;
        let stats = world_cast_shape(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            &proxy,
            Vec2 { x: tx, y: ty },
            mask_filter(mask_bits),
            |_, p, _n, f| {
                hit = true;
                point = p;
                fraction = f;
                f
            },
        );
        vec![
            if hit { 1.0 } else { 0.0 },
            point.x as f32,
            point.y as f32,
            fraction,
            stats.node_visits as f32,
            stats.leaf_visits as f32,
        ]
    }

    /// Overlap AABB centered at origin with half-extents (hx, hy).
    /// Returns `[nodeVisits, leafVisits, count, cx0, cy0, …]` (centers, cap 32).
    pub fn overlap_aabb_centers_mask(
        &mut self,
        ox: f32,
        oy: f32,
        hx: f32,
        hy: f32,
        mask_bits: u32,
    ) -> Vec<f32> {
        let aabb = Aabb {
            lower_bound: Vec2 { x: -hx, y: -hy },
            upper_bound: Vec2 { x: hx, y: hy },
        };
        let mut ids = Vec::new();

        let stats = world_overlap_aabb(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            aabb,
            mask_filter(mask_bits),
            |shape_id: ShapeId| {
                if ids.len() < 32 {
                    ids.push(shape_id);
                }
                true
            },
        );
        let mut out = vec![
            stats.node_visits as f32,
            stats.leaf_visits as f32,
            ids.len() as f32,
        ];
        for id in ids {
            let c = aabb_center(shape_get_aabb(&self.world, id));
            out.push(c.x);
            out.push(c.y);
        }
        out
    }
}

#[cfg(feature = "studio")]
impl SimWorld {
    /// Discard dead trailing slots only when a benchmark owns the entire batch.
    /// No surviving handle is renumbered.
    pub fn finish_benchmark_batch(&mut self) {
        while self.bodies.last() == Some(&super::body_ops::DESTROYED_BODY_SLOT) {
            self.bodies.pop();
        }
    }

    pub fn wake_sleep_pyramid(&mut self, a: usize, b: usize) -> bool {
        if box2d_rust::body::body_is_awake(&self.world, self.body_id_at(a)) {
            return false;
        }
        let index = self.add_filter_joint(a, b);
        let joint = self.joints.remove(index);
        box2d_rust::joint::destroy_joint(&mut self.world, joint, true);
        true
    }

    pub fn smash_block(&mut self, x: f32, y: f32) {
        use box2d_rust::{
            body::create_body,
            geometry::make_square,
            shape::create_polygon_shape,
            types::{default_body_def, default_shape_def, BodyType},
        };
        let mut def = default_body_def();
        def.type_ = BodyType::Dynamic;
        def.is_awake = false;
        def.position = Pos {
            x: x as _,
            y: y as _,
        };
        let b = create_body(&mut self.world, &def);
        create_polygon_shape(&mut self.world, b, &default_shape_def(), &make_square(0.2));
        self.track_body(b);
    }
}

#[cfg(feature = "studio")]
impl SimWorld {
    /// Count every hit for Queries. Cast limits its overlap display and hit count to 32.
    pub fn query_batch(
        &mut self,
        rays: &[[f32; 4]],
        kind: usize,
        mask: u32,
        cap: usize,
    ) -> [usize; 3] {
        let filter = mask_filter(mask);
        let circle = make_proxy(&[VEC2_ZERO], 0.1);
        let bounds = Aabb {
            lower_bound: Vec2 { x: -5., y: -5. },
            upper_bound: Vec2 { x: 5., y: 5. },
        };
        let mut total = [0; 3];
        for &[x, y, dx, dy] in rays {
            let origin = Pos {
                x: x as _,
                y: y as _,
            };
            let delta = Vec2 { x: dx, y: dy };
            let (hits, nodes, leaves) = match kind {
                0 => {
                    let r = world_cast_ray_closest(&mut self.world, origin, delta, filter);
                    (r.hit as usize, r.node_visits, r.leaf_visits)
                }
                1 => {
                    let mut hit = false;
                    let stats = world_cast_shape(
                        &mut self.world,
                        origin,
                        &circle,
                        delta,
                        filter,
                        |_, _, _, fraction| {
                            hit = cap == 32 || fraction < 1.;
                            fraction
                        },
                    );
                    (hit as usize, stats.node_visits, stats.leaf_visits)
                }
                _ => {
                    let mut count = 0;
                    let stats = world_overlap_aabb(&mut self.world, origin, bounds, filter, |_| {
                        count += 1;
                        true
                    });
                    (count.min(cap), stats.node_visits, stats.leaf_visits)
                }
            };
            total[0] += hits;
            total[1] += nodes as usize;
            total[2] += leaves as usize;
        }
        total
    }
}

#[cfg(feature = "studio")]
impl SimWorld {
    /// Compute mass once for the entire grid, as in the compound benchmarks.
    pub fn benchmark_grid(&mut self, index: usize, span: i32, kinematic: bool) {
        use box2d_rust::{
            geometry::make_offset_box, math_functions::make_rot, shape::create_polygon_shape,
            types::default_shape_def,
        };
        let mut def = default_shape_def();
        def.update_body_mass = false;
        let start = if kinematic {
            def.filter.mask_bits = 2;
            -span
        } else {
            0
        };
        let body = self.body_id_at(index);
        for i in start..span {
            for j in start..span {
                let square = make_offset_box(
                    0.5,
                    0.5,
                    Vec2 {
                        x: j as f32,
                        y: i as f32,
                    },
                    make_rot(0.),
                );
                create_polygon_shape(&mut self.world, body, &def, &square);
            }
        }
        self.body_apply_mass_from_shapes(index);
    }
}

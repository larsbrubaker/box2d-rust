//! SimWorld world-query bindings for Cast World / Overlap World
//! (`sample_collision.cpp`).

use wasm_bindgen::prelude::*;

use box2d_rust::distance::{make_proxy, ShapeProxy};
use box2d_rust::id::ShapeId;
use box2d_rust::math_functions::{Pos, Vec2};
use box2d_rust::shape::{shape_get_user_data, shape_set_user_data};
use box2d_rust::types::default_query_filter;
use box2d_rust::world::{world_cast_ray, world_cast_shape, world_overlap_shape};

use super::SimWorld;

fn proxy_from_flat(pts: &[f32], radius: f32) -> ShapeProxy {
    let n = pts.len() / 2;
    let mut points = Vec::with_capacity(n);
    for i in 0..n {
        points.push(Vec2 {
            x: pts[i * 2],
            y: pts[i * 2 + 1],
        });
    }
    make_proxy(&points, radius)
}

fn shape_demo_index(shapes: &[ShapeId], shape_id: ShapeId) -> i32 {
    for (i, s) in shapes.iter().enumerate() {
        if s.index1 == shape_id.index1 && s.generation == shape_id.generation {
            return i as i32;
        }
    }
    shape_id.index1 - 1
}

impl SimWorld {
    /// Register newly attached shapes, including each child of a chain.
    pub fn register_query_body(&mut self, index: usize, ignore: bool) -> usize {
        let body = self.body_id_at(index);
        let mut first = None;
        for id in box2d_rust::body::body_get_shapes(&self.world, body, 4) {
            if ignore {
                shape_set_user_data(&mut self.world, id, 1);
            }
            let slot = if let Some(slot) = self.shapes.iter().position(|&s| s == id) {
                slot
            } else if let Some(slot) = self
                .shapes
                .iter()
                .position(|&s| !box2d_rust::shape::shape_is_valid(&self.world, s))
            {
                self.shapes[slot] = id;
                slot
            } else {
                self.shapes.push(id);
                self.shapes.len() - 1
            };
            first.get_or_insert(slot);
        }
        first.expect("query body needs a shape")
    }
    fn ignored_shapes(&self) -> Vec<ShapeId> {
        self.shapes
            .iter()
            .copied()
            .filter(|&s| {
                box2d_rust::shape::shape_is_valid(&self.world, s)
                    && shape_get_user_data(&self.world, s) == 1
            })
            .collect()
    }
}
type Hit = (f32, f32, f32, f32, f32, ShapeId);
fn collect_hit(raw: &mut Vec<Hit>, hit: Hit, mode: i32) -> f32 {
    let f = hit.0;
    match mode {
        0 => {
            raw.push(hit);
            0.
        }
        1 => {
            raw.clear();
            raw.push(hit);
            f
        }
        2 => {
            raw.push(hit);
            if raw.len() == 3 {
                0.
            } else {
                1.
            }
        }
        _ => {
            let i = raw.partition_point(|h| h.0 <= f);
            if i < 3 {
                raw.insert(i, hit);
                raw.truncate(3);
            }
            raw.get(2).map_or(1., |h| h.0)
        }
    }
}

#[wasm_bindgen]
impl SimWorld {
    /// (b2Shape_SetUserData) — Cast/Overlap World ignore flag uses user_data==1.
    pub fn shape_set_user_data(&mut self, shape_index: usize, user_data: u32) {
        if shape_index >= self.shapes.len() {
            return;
        }
        let id = self.shapes[shape_index];
        shape_set_user_data(&mut self.world, id, user_data as u64);
    }

    pub fn shape_get_user_data(&self, shape_index: usize) -> u32 {
        if shape_index >= self.shapes.len() {
            return 0;
        }
        shape_get_user_data(&self.world, self.shapes[shape_index]) as u32
    }

    // cast_ray_closest lives in event_ops.rs (Events tip).

    /// (b2World_CastRay) collecting hits. Ignores shapes with user_data==1.
    /// `mode`: 0 any, 1 closest, 2 multiple, 3 sorted.
    /// Returns flat `[count, f,px,py,nx,ny,shapeIdx, …]`.
    pub fn cast_ray_hits(&mut self, ox: f32, oy: f32, tx: f32, ty: f32, mode: i32) -> Vec<f32> {
        let mut raw: Vec<Hit> = Vec::new();
        let filter = default_query_filter();
        let ignored = self.ignored_shapes();

        world_cast_ray(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            Vec2 { x: tx, y: ty },
            filter,
            |shape_id, point, normal, fraction| {
                if ignored.contains(&shape_id) {
                    return -1.0;
                }
                collect_hit(
                    &mut raw,
                    (
                        fraction,
                        point.x as f32,
                        point.y as f32,
                        normal.x,
                        normal.y,
                        shape_id,
                    ),
                    mode,
                )
            },
        );
        let mut out = vec![raw.len() as f32];
        for h in raw {
            let idx = shape_demo_index(&self.shapes, h.5);
            out.extend_from_slice(&[h.0, h.1, h.2, h.3, h.4, idx as f32]);
        }
        out
    }

    /// (b2World_CastShape). Same return layout as cast_ray_hits.
    pub fn cast_shape_hits(
        &mut self,
        ox: f32,
        oy: f32,
        pts: &[f32],
        radius: f32,
        tx: f32,
        ty: f32,
        mode: i32,
    ) -> Vec<f32> {
        let proxy = proxy_from_flat(pts, radius);
        let mut raw: Vec<Hit> = Vec::new();
        let filter = default_query_filter();
        let ignored = self.ignored_shapes();

        world_cast_shape(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            &proxy,
            Vec2 { x: tx, y: ty },
            filter,
            |shape_id, point, normal, fraction| {
                if ignored.contains(&shape_id) {
                    return -1.0;
                }
                collect_hit(
                    &mut raw,
                    (
                        fraction,
                        point.x as f32,
                        point.y as f32,
                        normal.x,
                        normal.y,
                        shape_id,
                    ),
                    mode,
                )
            },
        );
        let mut out = vec![raw.len() as f32];
        for h in raw {
            let idx = shape_demo_index(&self.shapes, h.5);
            out.extend_from_slice(&[h.0, h.1, h.2, h.3, h.4, idx as f32]);
        }
        out
    }

    /// (b2World_OverlapShape). Returns demo shape indices (cap 16).
    pub fn overlap_shape_hits(&mut self, ox: f32, oy: f32, pts: &[f32], radius: f32) -> Vec<i32> {
        let proxy = proxy_from_flat(pts, radius);
        let mut raw: Vec<ShapeId> = Vec::new();
        let ignored = self.ignored_shapes();
        world_overlap_shape(
            &mut self.world,
            Pos {
                x: ox as _,
                y: oy as _,
            },
            &proxy,
            default_query_filter(),
            |shape_id| {
                if ignored.contains(&shape_id) {
                    return true;
                }
                if raw.len() < 16 {
                    raw.push(shape_id);
                }
                true
            },
        );
        raw.into_iter()
            .map(|id| shape_demo_index(&self.shapes, id))
            .collect()
    }
}

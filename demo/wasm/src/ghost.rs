//! Ghost Culling from sample_character.cpp.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use crate::SimWorld;
use box2d_rust::{
    body::create_body,
    collision::Manifold,
    constants::linear_slop,
    geometry::{make_box, make_offset_box},
    id::ShapeId,
    math_functions::{distance, dot, neg, Pos, Vec2, ROT_IDENTITY},
    shape::create_polygon_shape,
    types::{default_body_def, default_shape_def, BodyType},
    world::world_set_pre_solve_callbacks,
};
use std::cell::Cell;

// Pre-solve runs on the stepping thread. Only immutable input and a counter
// cross the callback boundary. No references to a mutably borrowed world.
thread_local! {
    static VELOCITY:Cell<Vec2>=const {Cell::new(Vec2{x:0.,y:0.})};
    static FLOOR:Cell<[u64;20]>=const {Cell::new([0;20])};
    static REJECTED:Cell<u32>=const {Cell::new(0)};
}

fn discrete(a: ShapeId, b: ShapeId, m: &mut Manifold, player: u64) {
    if m.point_count != 2 {
        return;
    }
    let normal = if a.store() == player {
        m.normal
    } else if b.store() == player {
        neg(m.normal)
    } else {
        return;
    };
    if dot(normal, VELOCITY.get()) < 0. {
        return;
    }
    if distance(m.points[0].anchor_a, m.points[1].anchor_a) < 4. * linear_slop() {
        m.point_count = 0;
        REJECTED.set(REJECTED.get() + 1);
    }
}

fn continuous(a: ShapeId, b: ShapeId, _: Pos, normal: Vec2, player: u64) -> bool {
    if normal.y.abs() > 0.1 {
        return true;
    }
    let other = if a.store() == player {
        b
    } else if b.store() == player {
        a
    } else {
        return true;
    };
    !FLOOR.get().contains(&other.store())
}

pub struct Ghost {
    floor: [u64; 20],
    pub speed: f32,
    pub rejected: u32,
    pub players: [usize; 2],
}
impl Ghost {
    pub fn new(s: &mut SimWorld) -> Self {
        let ground = s.add_body(0., 0., 0., 0);
        let id = s.body_id_at(ground);
        let mut sd = default_shape_def();
        sd.material.friction = 0.;
        let mut floor = [0; 20];
        for (row, h) in [3., 0.].into_iter().enumerate() {
            for i in 0..=10 {
                let wall = i == 10;
                sd.material.custom_color = if !wall && i % 2 == 0 {
                    0x808080
                } else {
                    0xa9a9a9
                };
                sd.material.user_material_id = if wall { 0 } else { 42 };
                let tile = if wall {
                    make_offset_box(
                        0.25,
                        1.25,
                        Vec2 {
                            x: 10.25,
                            y: h + 1.25,
                        },
                        ROT_IDENTITY,
                    )
                } else {
                    make_offset_box(
                        1.,
                        0.25,
                        Vec2 {
                            x: -9. + 2. * i as f32,
                            y: h - 0.25,
                        },
                        ROT_IDENTITY,
                    )
                };
                let tile_id = create_polygon_shape(&mut s.world, id, &sd, &tile);
                if !wall {
                    floor[10 * row + i] = tile_id.store();
                }
            }
        }
        let mut ghost = Self {
            floor,
            speed: 20.,
            rejected: 0,
            players: [usize::MAX; 2],
        };
        ghost.launch(s);
        ghost
    }
    pub fn launch(&mut self, s: &mut SimWorld) {
        self.rejected = 0;
        for (i, y) in [3.5, 0.5].into_iter().enumerate() {
            if self.players[i] != usize::MAX {
                s.destroy_body(self.players[i]);
            }
            let mut bd = default_body_def();
            bd.type_ = BodyType::Dynamic;
            bd.position = Pos { x: -9., y };
            bd.linear_velocity.x = self.speed;
            bd.motion_locks.angular_z = true;
            bd.enable_contact_recycling = false;
            let id = create_body(&mut s.world, &bd);
            self.players[i] = s.track_body(id);
            let mut sd = default_shape_def();
            sd.material.friction = 0.;
            sd.enable_pre_solve_events = i == 1;
            let shape = create_polygon_shape(&mut s.world, id, &sd, &make_box(0.5, 0.5));
            if i == 1 {
                world_set_pre_solve_callbacks(
                    &mut s.world,
                    Some(discrete),
                    Some(continuous),
                    shape.store(),
                );
            }
        }
    }
    pub fn step(&mut self, s: &mut SimWorld, dt: f32, n: i32) -> [f32; 2] {
        let v = s.get_linear_velocity(self.players[1]);
        VELOCITY.set(Vec2 { x: v[0], y: v[1] });
        FLOOR.set(self.floor);
        REJECTED.set(0);
        s.step(dt, n);
        self.rejected += REJECTED.get();
        self.players.map(|id| s.get_linear_velocity(id)[0])
    }
}

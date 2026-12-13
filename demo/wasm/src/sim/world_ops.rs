//! World setting toggles used by C samples / Sample.cpp Step.
//! Mouse grab and debug-draw live on the harness `interact/` surface — do not
//! reimplement them here.

use super::SimWorld;
use box2d_rust::world::{
    world_enable_continuous, world_enable_sleeping, world_enable_speculative,
    world_enable_warm_starting, world_get_gravity, world_get_profile,
    world_get_restitution_threshold, world_is_warm_starting_enabled, world_set_contact_tuning,
    world_set_restitution_threshold,
};
use wasm_bindgen::prelude::*;

#[wasm_bindgen]
impl SimWorld {
    /// (b2World_EnableSleeping)
    pub fn set_sleeping(&mut self, flag: bool) {
        world_enable_sleeping(&mut self.world, flag);
    }

    /// (b2World_EnableWarmStarting)
    pub fn set_warm_starting(&mut self, flag: bool) {
        world_enable_warm_starting(&mut self.world, flag);
    }

    /// (b2World_IsWarmStartingEnabled)
    pub fn is_warm_starting_enabled(&self) -> bool {
        world_is_warm_starting_enabled(&self.world)
    }

    /// (b2World_EnableContinuous) — also exposed as `set_continuous`.
    pub fn set_continuous_collision(&mut self, flag: bool) {
        world_enable_continuous(&mut self.world, flag);
    }

    /// (b2World_EnableSpeculative)
    pub fn set_speculative(&mut self, flag: bool) {
        world_enable_speculative(&mut self.world, flag);
    }

    /// (b2World_SetContactTuning)
    pub fn set_contact_tuning(&mut self, hertz: f32, damping_ratio: f32, push_velocity: f32) {
        world_set_contact_tuning(&mut self.world, hertz, damping_ratio, push_velocity);
    }

    /// (b2World_SetRestitutionThreshold) — Continuous Restitution Threshold sample.
    pub fn set_restitution_threshold(&mut self, value: f32) {
        world_set_restitution_threshold(&mut self.world, value);
    }

    /// (b2World_GetRestitutionThreshold)
    pub fn get_restitution_threshold(&self) -> f32 {
        world_get_restitution_threshold(&self.world)
    }

    /// (b2World_GetGravity) as [gx, gy]
    pub fn get_gravity(&self) -> Vec<f32> {
        let g = world_get_gravity(&self.world);
        vec![g.x, g.y]
    }

    /// `b2Profile.step` from the last `world_step`, in milliseconds.
    /// (`b2World_GetProfile`)
    pub fn get_profile_step(&self) -> f32 {
        world_get_profile(&self.world).step
    }
}

impl SimWorld {
    pub fn restitution_settings(&mut self, iterations: i32, propagate: bool) {
        box2d_rust::world::world_set_restitution_iterations(&mut self.world, iterations);
        box2d_rust::world::world_enable_restitution_propagation(&mut self.world, propagate);
    }
    /// Attach a square whose negative filter group excludes its peers.
    pub fn attach_isolated_square(&mut self, index: usize, friction: f32, restitution: f32) {
        let mut def = box2d_rust::types::default_shape_def();
        def.material.friction = friction;
        def.material.restitution = restitution;
        def.filter.group_index = -1;
        let b = self.body_id_at(index);
        box2d_rust::shape::create_polygon_shape(
            &mut self.world,
            b,
            &def,
            &box2d_rust::geometry::make_box(0.5, 0.5),
        );
    }
}

impl SimWorld {
    pub fn first_contact_overlap(&self, id: usize) -> f32 {
        let contacts = box2d_rust::body::body_get_contact_data(&self.world, self.body_id_at(id), 1);
        let Some(c) = contacts.first() else {
            return 0.;
        };
        let m = &c.manifold;
        m.points[..m.point_count as usize]
            .iter()
            .map(|p| -p.separation)
            .fold(0., f32::max)
    }
    pub fn ghost_ramp(&mut self, ground: usize, bevel: f32, friction: f32) {
        use box2d_rust::{
            geometry::make_offset_polygon,
            hull::compute_hull,
            math_functions::{make_rot, Vec2},
            shape::create_polygon_shape,
            types::default_shape_def,
        };
        use std::f32::consts::{FRAC_1_SQRT_2 as M, FRAC_PI_4};
        let mut def = default_shape_def();
        def.material.friction = friction;
        let b = 4. + bevel;
        let corners = if bevel > 0. {
            vec![
                (b, 0.2),
                (4., 0.25),
                (-4., 0.25),
                (-b, 0.2),
                (-b, -0.2),
                (-4., -0.25),
                (4., -0.25),
                (b, -0.2),
            ]
        } else {
            vec![(4., 0.25), (-4., 0.25), (-4., -0.25), (4., -0.25)]
        };
        let hull = compute_hull(
            &corners
                .into_iter()
                .map(|(x, y)| Vec2 { x, y })
                .collect::<Vec<_>>(),
        );
        let body = self.body_id_at(ground);
        for side in [-1., 0., 1.] {
            let mut x = if side == 0. {
                -8.
            } else {
                side * (12. + 4. * M + 0.25 * M)
            };
            let mut y = if side == 0. {
                0.
            } else {
                0.25 + 4. * M - 0.25 * M
            };
            for _ in 0..3 {
                let p = make_offset_polygon(&hull, Vec2 { x, y }, make_rot(side * FRAC_PI_4));
                create_polygon_shape(&mut self.world, body, &def, &p);
                x += if side == 0. { 8. } else { side * 8. * M };
                if side != 0. {
                    y += 8. * M;
                }
            }
        }
    }
}

impl SimWorld {
    pub fn attach_terrain_polygon(
        &mut self,
        index: usize,
        p: &box2d_rust::collision::Polygon,
        friction: f32,
    ) {
        let mut def = box2d_rust::types::default_shape_def();
        def.material.friction = friction;
        let id = self.body_id_at(index);
        box2d_rust::shape::create_polygon_shape(&mut self.world, id, &def, p);
    }
}

impl SimWorld {
    pub fn hertz(&self) -> f32 {
        self.hertz
    }
    pub fn dt(&self) -> f32 {
        1. / self.hertz
    }
    pub fn set_hertz(&mut self, hz: f32) {
        self.hertz = hz.clamp(5., 240.);
    }
    pub fn worker_count(&self) -> i32 {
        box2d_rust::world::world_get_worker_count(&self.world)
    }
    pub fn set_worker_count(&mut self, n: i32) {
        box2d_rust::world::world_set_worker_count(&mut self.world, n);
    }
    pub fn recycle_distance(&self) -> f32 {
        box2d_rust::world::world_get_contact_recycle_distance(&self.world)
    }
    pub fn set_recycle_distance(&mut self, d: f32) {
        box2d_rust::world::world_set_contact_recycle_distance(&mut self.world, d);
    }
    pub fn sleep_enabled(&self) -> bool {
        box2d_rust::world::world_is_sleeping_enabled(&self.world)
    }
    pub fn continuous_enabled(&self) -> bool {
        box2d_rust::world::world_is_continuous_enabled(&self.world)
    }
    pub fn bounce_iterations(&self) -> i32 {
        box2d_rust::world::world_get_restitution_iterations(&self.world)
    }
    pub fn bounce_propagation(&self) -> bool {
        box2d_rust::world::world_is_restitution_propagation_enabled(&self.world)
    }
    pub fn simd_width(&self) -> usize {
        box2d_rust::world::world_get_simd_width(&self.world)
    }
    pub fn force_sse2(&mut self, enabled: bool) {
        box2d_rust::world::world_enable_sse2_fallback(&mut self.world, enabled);
    }
}

impl SimWorld {
    /// Replace the scene without losing the user's solver settings.
    pub fn rebuild_scene(&mut self, gravity: f32) {
        let mut next = Self::new(gravity);
        next.set_hertz(self.hertz());
        next.set_worker_count(self.worker_count());
        next.set_recycle_distance(self.recycle_distance());
        next.set_sleeping(self.sleep_enabled());
        next.set_warm_starting(self.is_warm_starting_enabled());
        next.set_continuous_collision(self.continuous_enabled());
        next.restitution_settings(self.bounce_iterations(), self.bounce_propagation());
        if box2d_rust::core::get_simd_width() == 8 {
            next.force_sse2(self.simd_width() == 4);
        }
        *self = next;
    }
}

impl SimWorld {
    /// The restitution samples keep slot zero (the floor) and discard
    /// every subsequent demo handle before recreating the experiment.
    pub fn clear_experiment_bodies(&mut self) {
        self.mouse_up();
        for i in 1..self.bodies.len() {
            self.destroy_body(i);
        }
        self.bodies.truncate(1);
    }
}

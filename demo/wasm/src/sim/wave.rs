//! Seeded creation order and filters from shared/wave_drop.c.
use super::SimWorld;
use box2d_rust::{
    body::create_body,
    collision::{Capsule, Circle},
    events::BodyMoveEvent,
    geometry::{make_box, make_rounded_box},
    math_functions::{to_pos, Vec2},
    shape::{create_capsule_shape, create_circle_shape, create_polygon_shape},
    types::{default_body_def, default_shape_def, BodyType},
    world::world_get_body_events,
};
impl SimWorld {
    pub fn movement_events(&self) -> &[BodyMoveEvent] {
        world_get_body_events(&self.world)
    }
    pub fn wave_bodies(
        &mut self,
        kind: usize,
        collide: bool,
        solo: Option<usize>,
        mut seed: u32,
    ) -> Vec<(usize, usize)> {
        let mut random = |a: f32| {
            seed ^= seed << 13;
            seed ^= seed >> 17;
            seed ^= seed << 5;
            (2. * a) * ((seed & 32767) as f32 / 32767.) - a
        };
        let mut body = default_body_def();
        body.type_ = BodyType::Dynamic;
        let mut shape = default_shape_def();
        shape.material.rolling_resistance = if kind == 1 || kind == 3 { 0.4 } else { 0.1 };
        if !collide {
            shape.filter.category_bits = 2;
            shape.filter.mask_bits = 1;
        }
        let rectangle = make_box(0.02, 0.2);
        let rounded = make_rounded_box(0.03, 0.17, 0.02);
        let capsule = Capsule {
            center1: Vec2 { x: 0., y: -0.2 },
            center2: Vec2 { x: 0., y: 0.2 },
            radius: 0.05,
        };
        let circle = Circle {
            center: Vec2::default(),
            radius: 0.05,
        };
        let mut result = vec![];
        for index in 0..1024 {
            body.linear_velocity = Vec2 {
                x: random(1.),
                y: random(1.),
            };
            body.angular_velocity = random(5.);
            if solo.is_some_and(|i| index != i) {
                continue;
            }
            body.position = to_pos(Vec2 {
                x: 0.5 * ((index / 32) as f32 - 16.),
                y: 5. + 0.5 * (index % 32) as f32,
            });
            body.user_data = index as u64 + 1;
            let id = create_body(&mut self.world, &body);
            match kind {
                0 => create_polygon_shape(&mut self.world, id, &shape, &rectangle),
                1 => create_capsule_shape(&mut self.world, id, &shape, &capsule),
                2 => create_polygon_shape(&mut self.world, id, &shape, &rounded),
                _ => create_circle_shape(&mut self.world, id, &shape, &circle),
            };
            result.push((index, self.track_body(id)));
        }
        result
    }
}

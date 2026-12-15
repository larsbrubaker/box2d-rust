//! Terrain chunks and tracked vehicle from sample_world.cpp.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::SimWorld;
use box2d_rust::{
    body::create_body,
    chain_builder::compute_chains,
    constants::linear_slop,
    geometry::make_offset_box,
    math_functions::{make_rot, Vec2},
    shape::{create_chain, create_polygon_shape},
    types::{
        default_body_def, default_chain_def, default_shape_def, default_surface_material, BodyType,
    },
};

const COLORS: [u32; 6] = [0xffd700, 0x00bfff, 0xda70d6, 0x32cd32, 0xff6347, 0x7fffd4];

fn height(x: f32) -> i32 {
    12 + (4. * (std::f32::consts::TAU / 40. * x).cos()).round() as i32
}

// Split edges at both chunk boundaries. The adjacent column on each side
// supplies real ghost vertices even on a vertical step at a boundary.
fn trim(
    vertices: &[Vec2],
    lo: f32,
    hi: f32,
    mut emit: impl FnMut(Vec<Vec2>, Option<(Vec2, Vec2)>),
) {
    let mut points = vec![];
    let mut keep = vec![];
    for (i, &a) in vertices.iter().enumerate() {
        let b = vertices[(i + 1) % vertices.len()];
        points.push(a);
        for cut in if a.x < b.x { [lo, hi] } else { [hi, lo] } {
            if a.x.min(b.x) + 2. * linear_slop() < cut && cut < a.x.max(b.x) - 2. * linear_slop() {
                keep.push((lo..hi).contains(&(0.5 * (points.last().unwrap().x + cut))));
                let t = (cut - a.x) / (b.x - a.x);
                points.push(Vec2 {
                    x: cut,
                    y: a.y + t * (b.y - a.y),
                });
            }
        }
        keep.push((lo..hi).contains(&(0.5 * (points.last().unwrap().x + b.x))));
    }
    let n = points.len();
    if keep.iter().all(|&k| k) {
        emit(points, None);
        return;
    }
    for i in 0..n {
        if !keep[i] || keep[(i + n - 1) % n] {
            continue;
        }
        let mut end = i + 1;
        while keep[end % n] {
            end += 1;
        }
        emit(
            (i..=end).map(|j| points[j % n]).collect(),
            Some((points[(i + n - 1) % n], points[(end + 1) % n])),
        );
    }
}

impl SimWorld {
    pub fn terrain_chunk(
        &mut self,
        index: usize,
        count: usize,
        chains: bool,
    ) -> (usize, usize, usize, usize) {
        let x = (index * 40) as f32 - count as f32 * 20.;
        let id = self.add_body(x, 0., 0., 0);
        let body = self.body_id_at(id);
        let color = COLORS[index % 6];
        let mut def = default_shape_def();
        def.invoke_contact_creation = false;
        def.material.custom_color = color;
        let mut polys = vec![];
        let mut tiles = 0;
        let halo_left = chains && index > 0;
        let halo_right = chains && index + 1 < count;
        for col in -(halo_left as i32)..40 + halo_right as i32 {
            for row in 0..height(x + col as f32) {
                let center = Vec2 {
                    x: col as f32,
                    y: row as f32,
                };
                tiles += 1;
                if chains {
                    polys.push(make_offset_box(0.5, 0.5, center, make_rot(0.)));
                } else {
                    let mut p = make_offset_box(0.4, 0.4, center, make_rot(0.));
                    p.radius = 0.1;
                    create_polygon_shape(&mut self.world, body, &def, &p);
                }
            }
        }
        if !chains {
            return (id, tiles, 0, 0);
        }
        let result = compute_chains(&polys, linear_slop());
        let lo = if halo_left { -0.5 } else { f32::MIN };
        let hi = if halo_right { 39.5 } else { f32::MAX };
        let mut runs = 0;
        let mut mat = default_surface_material();
        mat.custom_color = color;
        for vertices in &result.chains {
            trim(vertices, lo, hi, |points, ghosts| {
                let mut d = default_chain_def();
                d.points = points;
                d.materials = vec![mat];
                d.is_loop = ghosts.is_none();
                if let Some((a, b)) = ghosts {
                    d.ghost1 = a;
                    d.ghost2 = b;
                }
                create_chain(&mut self.world, body, &d);
                runs += 1;
            });
        }
        (id, tiles, result.chains.len(), runs)
    }

    pub fn tile_car(&mut self, x: f32) -> (usize, [usize; 2]) {
        self.sample_car(x, 40., 10., 2., 2000.)
    }
    pub fn sample_car(
        &mut self,
        x: f32,
        y: f32,
        scale: f32,
        hz: f32,
        torque: f32,
    ) -> (usize, [usize; 2]) {
        let chassis = self.add_body(x, y + scale, 0., 2);
        let vertices = [
            -1.5, -0.5, 1.5, -0.5, 1.5, 0., 0., 0.9, -1.15, 0.9, -1.5, 0.2,
        ]
        .map(|n| n * (0.85 * scale));
        self.attach_polygon(chassis, &vertices, 0.15 * scale, 1. / scale, 0.2, 0.);
        let mut def = default_body_def();
        def.type_ = BodyType::Dynamic;
        def.allow_fast_rotation = true;
        let pivots = [
            (x - scale, f64::from(y) + f64::from(0.35 * scale)),
            (x + scale, f64::from(y) + f64::from(0.4 * scale)),
        ];
        let wheels = pivots.map(|(x, y)| {
            def.position = box2d_rust::Pos {
                x: x as _,
                y: y as _,
            };
            let b = create_body(&mut self.world, &def);
            let wheel = self.track_body(b);
            self.attach_circle_mat(wheel, 0., 0., 0.4 * scale, 2. / scale, 1.5, 0., 0.1, 0.);
            wheel
        });
        let joints = [0, 1].map(|i| {
            let (px, py) = pivots[i];
            self.add_wheel_joint_at(
                chassis,
                wheels[i],
                px.into(),
                py,
                0.,
                1.,
                true,
                -0.25 * scale,
                0.25 * scale,
                true,
                0.,
                torque,
                true,
                hz,
                0.7,
                false,
            )
        });
        (chassis, joints)
    }
    pub fn tile_donut(&mut self, x: f32) {
        self.sample_donut(x, 12., 0.75);
    }
    pub fn sample_donut(&mut self, x: f32, y: f32, scale: f32) {
        let delta = std::f32::consts::TAU / 7.;
        let h = 0.5 * std::f32::consts::TAU * scale / 7.;
        let mut angle = 0f32;
        let parts: [_; 7] = std::array::from_fn(|_| {
            let id = self.add_body_at(
                f64::from(x) + f64::from(scale * angle.cos()),
                f64::from(y) + f64::from(scale * angle.sin()),
                angle,
                2,
            );
            self.attach_capsule(id, 0., -h, 0., h, 0.25 * scale, 1., 0.3, 0.);
            let part = (id, angle);
            angle += delta;
            part
        });
        for i in 0..7 {
            let (a, qa) = parts[(i + 6) % 7];
            let (b, qb) = parts[i];
            self.add_weld_joint_local(a, b, 0., h, 0., -h, qa, qb, 0., 5., 0., 0., false);
        }
    }
}

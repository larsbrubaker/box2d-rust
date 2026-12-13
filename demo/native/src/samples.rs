use super::*;
use box2d_wasm::TreeDemo;
pub struct Sample {
    pub sim: SimWorld,
    pub home: [f64; 3],
    pub gravity: f32,
    pub lines: Vec<[f32; 4]>,
    pub points: Vec<[f32; 2]>,
    pub mover: Option<[f32; 2]>,
    pub info: String,
    name: &'static str,
    group: &'static str,
    tree: Option<TreeDemo>,
    player: Option<usize>,
    pub water: [f32; 3],
    pub wake: bool,
    pub merged: bool,
    events: [u64; 5],
    record: Vec<Vec<u8>>,
}
impl Default for Sample {
    fn default() -> Self {
        Self {
            sim: SimWorld::new(-10.),
            home: [0., 5., 10.],
            gravity: -10.,
            lines: vec![],
            points: vec![],
            mover: None,
            info: String::new(),
            name: "",
            group: "",
            tree: None,
            player: None,
            water: [6., 2., 0.],
            wake: true,
            merged: false,
            events: [0; 5],
            record: vec![],
        }
    }
}
impl Sample {
    pub fn new(g: usize, i: usize) -> Self {
        let (name, home, gravity, data) = SCENES[g][i];
        let group = GROUPS[g];
        let mut a = Self {
            sim: SimWorld::new(gravity),
            home,
            name,
            group,
            ..Default::default()
        };
        let s = &mut a.sim;
        recipe::apply(s, data);
        match (group, name) {
            (_, "Buoyancy") => {
                a.home = [0., 6., 9.];
                let tank = s.add_body(0., 0., 0., 0);
                s.attach_segment(tank, -10., 0., 10., 0.);
                for x in [-10., 10.] {
                    s.attach_segment(tank, x, 0., x, 14.);
                }
                let mut seed = 12345u32;
                let mut random = || {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    (seed % 32768) as f32 / 32767.
                };
                for _ in 0..if group == "Benchmark" { 160 } else { 20 } {
                    let id = s.add_body(
                        16. * random() - 8.,
                        12. + 4. * random(),
                        std::f32::consts::PI * (2. * random() - 1.),
                        2,
                    );
                    let d = [0.5, 1., 1.5, 3.][(random() * 4.) as usize % 4];
                    let kind = (random() * 5.) as usize;
                    let r = 0.25 + 0.35 * random();
                    match kind {
                        0 => s.attach_circle(id, 0., 0., r, d, 0.6, 0.),
                        1 => s.attach_capsule(id, -r, 0., r, 0., 0.5 * r, d, 0.6, 0.),
                        2 => s.attach_box(id, 2. * r, 0.5 * r, 0., 0., 0., d, 0.6, 0.),
                        3 => s.attach_rounded_box(id, r, 0.5 * r, 0.25 * r, d, 0.6, 0.),
                        _ => s.attach_polygon(
                            id,
                            &[-r, -r, r, -r, 1.5 * r, 0., 0., 1.5 * r, -r, r],
                            0.,
                            d,
                            0.6,
                            0.,
                        ),
                    }
                }
            }
            ("Benchmark", "Many Tumblers") => {
                a.home = [-4., -4., 11.];
                for x in [-8., 0.] {
                    for y in [-8., 0.] {
                        for k in 0..36 {
                            s.add_circle(
                                x + (k % 6) as f32 * 0.32 - 0.8,
                                y + (k / 6) as f32 * 0.32,
                                0.15,
                                1.,
                            );
                        }
                    }
                }
            }
            ("Benchmark", "Capacity") => {
                a.home = [0., 25., 32.];
                for i in 0..600 {
                    s.add_box((i % 30) as f32 - 15., (i / 30) as f32 + 10., 0.49, 0.49, 1.);
                }
            }
            ("Character", "Geometric Mover") => {
                a.home = [6., 5., 9.];
                a.mover = Some([2., 8.]);
            }
            ("Character", _) => {
                floor(s);
                for k in 0..9 {
                    let x = k as f32 * 2. - 6.;
                    if name == "Ghost Culling" {
                        s.add_segment(x, 1., x + 2., 1.);
                    } else {
                        s.add_static_box(x, k as f32 * 0.35, 1., 0.3);
                    }
                }
                let id = s.add_capsule(-8., 3., 0.55, 0.35, 1., 1.5707964);
                s.set_motion_locks(id, false, false, true);
                a.player = Some(id);
            }
            ("Collision", "Dynamic Tree") => {
                let mut t = TreeDemo::new();
                t.set_rows(28);
                t.set_columns(28);
                t.build_tree();
                let b = t.root_bounds();
                a.home = [
                    (b[0] + b[2]) as f64 / 2.,
                    (b[1] + b[3]) as f64 / 2.,
                    (b[3] - b[1]) as f64 * 0.6,
                ];
                a.tree = Some(t);
            }
            ("Collision", "Time of Impact") => {
                let out = box2d_wasm::collision_time_of_impact();
                a.info = format!("Impact at {:.4} of sweep", out[1]);
                a.home = [-16., 45., 3.];
                a.lines.push([out[9], out[10], out[17], out[18]]);
                a.points.push([out[13], out[14]]);
                s.add_static_box(-16., 45., 0.25, 0.25);
            }
            ("Collision", "Shape Cast" | "Shape Distance") => {
                a.home = [0., 0., 4.];
                s.add_static_box(0., 0., 1., 1.);
                s.add_circle(-3., 0.6, 0.45, 1.);
            }
            ("Collision", "Manifold" | "Smooth Manifold") => {
                a.home = [0., 1., 4.];
                s.set_gravity(0., -10.);
                if name == "Manifold" {
                    s.add_circle(0., 0., 0.5, 1.);
                    floor(s);
                } else {
                    s.add_chain(
                        &[7., 0., 4., 0., 1., -0.3, -2., 0., -5., 2., -8., 2.],
                        false,
                    );
                }
                s.add_circle(-0.3, 3., 0.5, 1.);
            }
            ("Collision", "Ray Cast" | "Cast World") | ("Benchmark", "Queries") => {
                a.home = [0., 5., 10.];
                s.set_gravity(0., 0.);
                let n = if name == "Queries" { 500 } else { 12 };
                for j in 0..n {
                    let angle = j as f32 * 2.4;
                    let d = 3. + (j % 6) as f32;
                    s.add_box_rotated(d * angle.cos(), 5. + d * angle.sin(), 0.6, 0.4, 1., angle);
                }
            }
            ("Continuous", "Safety Factor") => {
                a.home = [0., 3., 6.];
                floor(s);
                let id = s.add_box(0., 0.8, 0.5, 0.5, 1.);
                s.set_safety_factor(id, 0.1);
            }
            ("Continuous", "Wave Drop" | "Rough Wave Drop" | "Polygon Chains") => {
                let mut v = vec![];
                for j in (0..=64).rev() {
                    let x = j as f32 * 0.5 - 16.;
                    let y = x.sin()
                        + if name == "Rough Wave Drop" {
                            (j % 2) as f32 * 0.24
                        } else {
                            0.
                        };
                    v.extend([x, y]);
                }
                s.add_chain(&v, false);
                for j in 0..15 {
                    let x = j as f32 * 1.45 - 10.;
                    let id = if name == "Polygon Chains" {
                        s.add_box_rotated(x, 10., 0.65, 0.3, 1., x)
                    } else {
                        s.add_circle(x, 10., 0.4, 1.)
                    };
                    s.set_linear_velocity(id, 0., -45.);
                }
            }
            ("Geometry", "Chain Builder") => {
                a.home = [0., 0., 0.5];
                a.chain_outline(false);
            }
            ("Geometry", "Convex Hull") => {
                a.home = [0., 0., 12.];
                box2d_wasm::geometry_hull_reset();
            }
            ("Issues", "Bullet Thin Plate") => {
                s.add_static_box(0., 5., 0.035, 4.);
                s.add_bullet(-10., 5., 0.1, 180., 0.);
            }
            ("Joints", "Desk Lamp") => {
                floor(s);
                let base = s.add_static_box(0., 0.5, 2., 0.5);
                let lower = s.add_box_rotated(-1.5, 3., 0.25, 2.5, 1., 0.6435011);
                let upper = s.add_box_rotated(-1., 6.5, 2.5, 0.22, 1., 0.6435011);
                let shade = s.add_box(2., 8., 1.2, 0.7, 0.5);
                for (l, r, x, y) in [
                    (base, lower, 0., 1.),
                    (lower, upper, -3., 5.),
                    (upper, shade, 1., 8.),
                ] {
                    s.add_revolute_joint(
                        l, r, x, y, false, 0., 0., false, 0., 0., true, 3., 0.7, false,
                    );
                }
            }
            ("Joints", "Locked Joints") => {
                let b = s.add_static_box(0., 9., 6., 0.2);
                for j in 0..5 {
                    let x = j as f32 * 2. - 4.;
                    let id = s.add_box(x, 6., 0.6, 2., 1.);
                    s.add_revolute_joint(
                        b, id, x, 9., true, 0., 0., false, 0., 0., false, 0., 0., false,
                    );
                }
            }
            ("Joints", "Theo Jansen") => walker(s),
            ("Replay", "Viewer") => {
                floor(s);
                for j in 0..8 {
                    s.add_bouncy_ball(j as f32 * 1.5 - 5., j as f32 + 3., 0.6, 0.85);
                }
                for _ in 0..240 {
                    a.record.push(s.snapshot());
                    s.step(DT, 4);
                }
                s.restore(&a.record[0]);
            }
            ("Restitution", _) if data.is_empty() => {
                floor(s);
                let n = match name {
                    "Circle Stack Restitution" => 7,
                    "Restitution Propagation" => 12,
                    "Two Box Restitution" | "Circle Restitution" => 2,
                    _ => 1,
                };
                for j in 0..n {
                    let y = if j == n - 1 {
                        (j + 7) as f32
                    } else {
                        j as f32 + 0.5
                    };
                    if name.contains("Box") {
                        let id = s.add_body(
                            0.,
                            y,
                            if name.starts_with("Rotated") {
                                0.55
                            } else {
                                0.
                            },
                            2,
                        );
                        s.attach_box(id, 0.5, 0.5, 0., 0., 0., 1., 0.4, 0.9);
                    } else {
                        s.add_bouncy_ball(
                            0.,
                            y,
                            0.5,
                            if name == "Circle Restitution" {
                                1.
                            } else {
                                0.85
                            },
                        );
                    }
                }
                a.home = [0., 8., 11.];
            }
            ("Shapes", "Tangent Speed") => {
                for j in 0..12 {
                    s.add_box(j as f32 * 1.2, 0., 0.4, 0.4, 1.);
                }
            }
            _ => {}
        }
        a.gravity = a.sim.get_gravity()[1];
        a
    }
    pub fn chain_outline(&mut self, merged: bool) {
        use box2d_rust::{
            chain_builder::compute_chains,
            geometry::{make_box, make_offset_box},
            math_functions::{Vec2, ROT_IDENTITY},
        };
        self.merged = merged;
        self.lines.clear();
        self.points.clear();
        let shapes = [
            make_box(0.5, 0.1),
            make_offset_box(0.2, 0.1, Vec2 { x: 0., y: 0.2 }, ROT_IDENTITY),
        ];
        let loops = if merged {
            compute_chains(&shapes, 0.).chains
        } else {
            shapes
                .iter()
                .map(|p| p.vertices[..p.count as usize].to_vec())
                .collect()
        };
        for points in loops {
            for (i, p) in points.iter().enumerate() {
                let q = points[(i + 1) % points.len()];
                self.lines.push([p.x, p.y, q.x, q.y]);
                if merged {
                    self.points.push([p.x, p.y]);
                }
            }
        }
    }
    pub fn advance(&mut self, keys: [bool; 3], frame: u64, substeps: i32) {
        let s = &mut self.sim;
        let axis = keys[1] as i32 - keys[0] as i32;
        let time = frame as f32 * DT;
        if !self.record.is_empty() {
            let i = (frame as usize + 1) % self.record.len();
            s.restore(&self.record[i]);
            self.info = format!("Playback  {} / {}", i + 1, self.record.len());
            return;
        }
        if let Some(id) = self.player {
            let v = s.get_linear_velocity(id);
            s.set_linear_velocity(
                id,
                axis as f32 * 6.,
                if keys[2] && v[1].abs() < 0.02 {
                    8.
                } else {
                    v[1]
                },
            );
        }
        if self.name == "Driving" {
            for j in s.joint_count() - 2..s.joint_count() {
                s.wheel_set_motor_speed(j, -axis as f32 * 38.);
            }
        }
        if self.name == "Pinball" {
            s.revolute_set_motor_speed(0, if keys[0] { 25. } else { -12. });
            s.revolute_set_motor_speed(1, if keys[1] { -25. } else { 12. });
        }
        if self.name == "Buoyancy" {
            let [level, density, current] = self.water;
            s.buoyancy_step(level, density, current, self.wake);
            self.wake = false;
        }
        match (self.group, self.name) {
            ("Bodies", "Kinematic") => s.set_target_transform(
                0,
                4. * time.cos(),
                2. * (2. * time).sin(),
                2. * time,
                DT,
                true,
            ),
            ("Joints", "Motor Joint") => {
                let t = time + DT;
                s.set_target_transform(1, 6. * (2. * t).sin(), 8. + 4. * t.sin(), 2. * t, DT, true);
            }
            ("Shapes", "Wind") => {
                for i in 1..=10 {
                    s.apply_wind_to_body(
                        i,
                        6. + 0.5 * (time * 3.).sin(),
                        0.5 * (time * 4.).cos(),
                        1.,
                        0.75,
                        true,
                    );
                }
            }
            ("Benchmark", "Shape Distance") => {
                s.set_transform(1, 1.3 * time.cos(), 1.3 * time.sin(), time);
            }
            _ => {}
        }
        s.step(DT, substeps);
        if self.mover.is_some() {
            let p = s.mover_update(DT, axis as f32, keys[2]);
            self.mover = Some([p[0], p[1]]);
        }
        match (self.group, self.name) {
            ("Events", _) => {
                for (total, n) in self.events.iter_mut().zip(s.event_counts()) {
                    *total += n as u64;
                }
                let [start, end, hits, enter, exit] = self.events;
                self.info = format!(
                    "Contacts +{start} / -{end}    Hits {hits}    Sensors +{enter} / -{exit}"
                );
                self.points = s
                    .hit_events()
                    .chunks_exact(3)
                    .map(|v| [v[0], v[1]])
                    .collect();
            }
            ("Collision", "Overlap World") => {
                let x = 10. * time.cos();
                let y = 9. + 6. * time.sin();
                let r = 4.;
                let hits = s.overlap_shape_hits(x, y, &[0., 0.], r);
                self.info = format!("{} overlaps", hits.len());
                self.lines.clear();
                self.points.clear();
                let poses = s.positions();
                for i in hits {
                    if let Some(p) = poses.get(3 * i.max(0) as usize..).filter(|p| p.len() >= 2) {
                        self.points.push([p[0], p[1]]);
                    }
                }
                let f = |i: i32| {
                    let a = std::f32::consts::TAU * i as f32 / 48.;
                    (x + r * a.cos(), y + r * a.sin())
                };
                for i in 0..48 {
                    let (x, y) = f(i);
                    let (u, v) = f(i + 1);
                    self.lines.push([x, y, u, v]);
                }
            }
            ("Geometry", "Convex Hull") => {
                if frame % 60 == 0 {
                    box2d_wasm::geometry_hull_key(71);
                }
                let v = box2d_wasm::geometry_hull_step(true);
                let n = 6 + 2 * v[1] as usize;
                self.points = v[6..n].chunks_exact(2).map(|p| [p[0], p[1]]).collect();
                self.lines.clear();
                let h = &v[n..];
                for j in (0..h.len()).step_by(2) {
                    let k = (j + 2) % h.len();
                    self.lines.push([h[j], h[j + 1], h[k], h[k + 1]]);
                }
            }
            ("Collision", "Dynamic Tree") => {
                let t = self.tree.as_mut().unwrap();
                t.step();
                let b = t.root_bounds();
                self.home = [
                    (b[0] + b[2]) as f64 / 2.,
                    (b[1] + b[3]) as f64 / 2.,
                    (b[3] - b[1]) as f64 * 0.6,
                ];
                self.lines.clear();
                for r in t.leaf_boxes().chunks_exact(4) {
                    let (x, y, u, v) = (r[0], r[1], r[2], r[3]);
                    self.lines
                        .extend([[x, y, u, y], [u, y, u, v], [u, v, x, v], [x, v, x, y]]);
                }
            }
            ("Collision", "Shape Distance" | "Shape Cast") => {
                let p = s.positions();
                let (x, y) = (p[3], p[4]);
                let a = [-1., -1., 1., -1., 1., 1., -1., 1.];
                let b = [0., 0.];
                if self.name == "Shape Distance" {
                    let q = box2d_wasm::collision_shape_distance(&a, 0., &b, 0.45, x, y, 0., true);
                    self.lines = vec![[q[0], q[1], q[2], q[3]]];
                    self.info = format!("Distance  {:.3} m", q[4]);
                } else {
                    let q = box2d_wasm::collision_shape_cast(
                        &a, 0., &b, 0.45, x, y, 0., 6., 0., 1., false,
                    );
                    self.lines = vec![[x, y, x + 6., y]];
                    self.points.clear();
                    if q[0] > 0. {
                        self.points.push([q[2], q[3]]);
                    }
                }
            }
            ("Collision", "Ray Cast" | "Cast World") | ("Benchmark", "Queries" | "Cast") => {
                self.lines.clear();
                self.points.clear();
                let n = if self.group == "Benchmark" { 128 } else { 1 };
                let [x, y, r] = self.home.map(|x| x as f32);
                for i in 0..n {
                    let t = time + i as f32 * 6.283185 / n as f32;
                    let (dx, dy) = (r * t.cos(), r * t.sin());
                    let q = s.cast_ray_closest(x, y, dx, dy);
                    self.lines.push([x, y, x + q[5] * dx, y + q[5] * dy]);
                    if q[0] > 0. {
                        self.points.push([q[1], q[2]]);
                    }
                }
            }
            ("Determinism", _) => self.info = s.state_hash(),
            _ => {}
        }
    }
}
fn floor(s: &mut SimWorld) {
    s.add_static_box(0., -1., 20., 1.);
}
fn walker(s: &mut SimWorld) {
    floor(s);
    let frame = s.add_box(0., 5., 2.5, 0.4, 1.);
    let wheel = s.add_circle(0., 5., 1., 1.);
    s.add_revolute_joint(
        frame, wheel, 0., 5., false, 0., 0., true, 2., 200., false, 0., 0., false,
    );
    for d in [-1., 1.] {
        for offset in [-0.6, 0.6] {
            let x = d * (2. + offset);
            let leg = s.add_box(x, 3., 0.15, 2., 1.);
            s.add_hinge_joint(frame, leg, x, 5.);
            s.add_distance_joint(wheel, leg, offset, 5., x, 2.);
        }
    }
}

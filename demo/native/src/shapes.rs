//! Live controls and simulation hooks for the Shapes catalog.
use super::{fluids::Random, samples::Controls, Key, SimWorld};
use std::f32::consts::{PI, TAU};

pub fn panel(name: &str, s: &mut SimWorld) -> Option<Box<dyn Controls>> {
    Some(match name {
        "Compound Shapes" => Box::new(Compound {
            draw: false,
            lines: vec![],
        }),
        "Chain Shape" | "Chain Segment" => Box::new(Launch::new(name == "Chain Segment")),
        "Wind" => {
            let mut w = Wind {
                kind: 1,
                wind: [6., 0.],
                drag: 1.,
                lift: 0.75,
                bodies: vec![],
                noise: [0.; 2],
                rng: Random(12345),
            };
            w.rebuild(s, 10);
            Box::new(w)
        }
        "Tangent Speed" => Box::new(Belt {
            friction: 0.6,
            resistance: 0.3,
            balls: vec![],
        }),
        "Modify Geometry" => Box::new(Modify { kind: 0, scale: 1. }),
        "Recreate Static" => Box::new(Ground(None)),
        "Rolling Resistance" => {
            Rolling::build(s, 0.);
            Box::new(Rolling(None))
        }
        "Explosion" => Box::new(Blast {
            params: [7., 3., 10.],
            angle: 0.,
        }),
        "Filter" => Box::new(Filter),
        _ => return None,
    })
}
struct Wind {
    kind: usize,
    wind: [f32; 2],
    drag: f32,
    lift: f32,
    bodies: Vec<usize>,
    noise: [f32; 2],
    rng: Random,
}
impl Wind {
    fn rebuild(&mut self, s: &mut SimWorld, count: usize) {
        for id in self.bodies.drain(..) {
            s.destroy_body(id);
        }
        let mut prev = 0;
        for i in 0..count {
            let b = s.add_body_ex(0., 2. - 0.2 * i as f32, 0., 2, 0.5, false);
            match self.kind {
                0 => s.attach_circle(b, 0., 0., 0.1, 20., 0.6, 0.),
                1 => s.attach_capsule(b, 0., -0.1, 0., 0.1, 0.025, 20., 0.6, 0.),
                _ => s.attach_box(b, 0.025, 0.125, 0., 0., 0., 20., 0.6, 0.),
            }
            s.add_revolute_joint_local(
                prev,
                b,
                0.,
                if i == 0 { 2.1 } else { -0.1 },
                0.,
                0.1,
                false,
                0.,
                0.,
                false,
                0.,
                0.,
                true,
                0.1,
                0.,
                false,
            );
            self.bodies.push(b);
            prev = b;
        }
    }
}
impl Controls for Wind {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (
                format!("Shape    {}", ["Circle", "Capsule", "Box"][self.kind]),
                false,
            ),
            (format!("Wind X    {:.1}", self.wind[0]), false),
            (format!("Wind Y    {:.1}", self.wind[1]), false),
            (format!("Drag    {:.2}", self.drag), false),
            (format!("Lift    {:.2}", self.lift), false),
            (format!("Count    {}", self.bodies.len()), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        match i {
            0 => {
                self.kind = (self.kind + 1) % 3;
                self.rebuild(s, self.bodies.len());
            }
            1 | 2 => self.wind[i - 1] = 40. * t - 20.,
            3 => self.drag = t,
            4 => self.lift = 4. * t,
            _ => {
                let n = 1 + (59. * t).round() as usize;
                if n != self.bodies.len() {
                    self.rebuild(s, n);
                }
            }
        }
        i != 0
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, lines: &mut Vec<[f32; 4]>) {
        let [x, y] = self.wind;
        let speed = (x * x + y * y).sqrt();
        let mut wind = [0.; 2];
        for (i, v) in wind.iter_mut().enumerate() {
            if speed > f32::EPSILON {
                *v = speed * (self.wind[i] * (1. / speed) + self.noise[i]);
            }
            self.noise[i] = 0.95 * self.noise[i] + 0.05 * self.rng.range(-0.3, 0.3);
        }
        for &b in &self.bodies {
            s.apply_wind_to_body(b, wind[0], wind[1], self.drag, self.lift, true);
        }
        lines.clear();
        lines.push([0., 0., 0.2 * wind[0], 0.2 * wind[1]]);
    }
}
struct Belt {
    friction: f32,
    resistance: f32,
    balls: Vec<usize>,
}
impl Controls for Belt {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (format!("Friction    {:.2}", self.friction), false),
            (format!("Rolling    {:.2}", self.resistance), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i == 0 {
            self.friction = 2. * t;
        } else {
            self.resistance = t;
        }
        for b in self.balls.drain(..) {
            s.destroy_body(b);
        }
        true
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], frame: u64, _: &mut Vec<[f32; 4]>) {
        if frame.is_multiple_of(25) && self.balls.len() < 200 {
            let b = s.add_body(110., -30., 0., 2);
            s.attach_circle_rolling(b, 0., 0., 0.5, 1., self.friction, 0., self.resistance);
            self.balls.push(b);
        }
    }
}
struct Ground(Option<usize>);
impl Controls for Ground {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        if let Some(old) = self.0.take() {
            s.destroy_body(old);
        }
        let ground = s.add_body(0., 0., 0., 0);
        self.0 = Some(ground);
        s.attach_segment_invoke(ground, -10., 0., 10., 0.);
    }
}
struct Rolling(Option<f32>);
impl Controls for Rolling {
    fn details(&self) -> &str {
        "1   Flat      2   Uphill      3   Downhill"
    }
    fn input(&mut self, key: &Key) -> bool {
        self.0 = Some(match key {
            Key::Char('1') => 0.,
            Key::Char('2') => 5.,
            Key::Char('3') => -5.,
            _ => return false,
        });
        true
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        let Some(lift) = self.0.take() else {
            return;
        };
        s.rebuild_scene(-10.);
        Self::build(s, lift);
    }
}
impl Rolling {
    fn build(s: &mut SimWorld, lift: f32) {
        for i in 0..20 {
            let y = 2. * i as f32;
            s.add_segment(-40., y, 40., y + lift);
            let b = s.add_body(-39.5, y + 0.75, 0., 2);
            s.set_angular_velocity(b, -10.);
            s.set_linear_velocity(b, 5., 0.);
            s.attach_circle_rolling(b, 0., 0., 0.5, 1., 0.6, 0., 0.02 * i as f32);
        }
    }
}
struct Modify {
    kind: usize,
    scale: f32,
}
impl Controls for Modify {
    fn controls(&self, s: &SimWorld) -> Vec<(String, bool)> {
        let mut v: Vec<_> = ["Circle", "Capsule", "Segment", "Polygon"]
            .into_iter()
            .enumerate()
            .map(|(i, k)| (k.into(), self.kind == i))
            .collect();
        v.push((format!("Scale    {:.2}", self.scale), false));
        v.extend(
            ["Static", "Kinematic", "Dynamic"]
                .into_iter()
                .enumerate()
                .map(|(i, k)| (k.into(), s.get_body_type(2) == i as i32)),
        );
        v
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i > 4 {
            s.set_body_type(2, (i - 5) as i32);
            return false;
        }
        if i == 4 {
            self.scale = 0.1 + 9.9 * t;
        } else {
            self.kind = i;
        }
        let r = 0.5 * self.scale;
        match self.kind {
            0 => s.shape_set_circle(0, 0., 0., r),
            1 => s.shape_set_capsule(0, -r, 0., 0., r, r),
            2 => s.shape_set_segment(0, -r, 0., 1.5 * r, 0.),
            _ => s.shape_set_box(0, r, 1.5 * r),
        }
        s.body_apply_mass_from_shapes(2);
        i == 4
    }
}
struct Filter;
const TEAMS: [(usize, usize); 6] = [(1, 2), (1, 3), (2, 1), (2, 3), (3, 1), (3, 2)];
impl Controls for Filter {
    fn controls(&self, s: &SimWorld) -> Vec<(String, bool)> {
        TEAMS
            .iter()
            .map(|&(a, b)| {
                (
                    format!("Player {a}  /  Team {b}"),
                    s.shape_get_filter(a)[1] & (1 << b) != 0,
                )
            })
            .collect()
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        let (a, b) = TEAMS[i];
        let f = s.shape_get_filter(a);
        s.shape_set_filter(a, f[0], f[1] ^ (1 << b));
        false
    }
}
struct Blast {
    angle: f32,
    params: [f32; 3],
}
impl Controls for Blast {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let mut v = vec![("Explode".into(), false)];
        v.extend(
            ["Radius", "Falloff", "Impulse"]
                .into_iter()
                .zip(self.params)
                .map(|(k, x)| (format!("{k}    {x:.1}"), false)),
        );
        v
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i == 0 {
            let [r, f, j] = self.params;
            s.explode(0., 0., r, f, j);
            return false;
        }
        self.params[i - 1] = if i == 3 { 40. * t - 20. } else { 20. * t };
        true
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        self.angle += 60. * PI / 180. / s.hertz();
        if self.angle > PI {
            self.angle -= TAU;
        }
        for i in 0..12 {
            s.joint_set_frame_angle_a(i, self.angle);
        }
    }
    fn after_step(&mut self, _: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        *info = format!("Reference angle    {:.3}", self.angle);
    }
    fn overlay(&self, lines: &mut Vec<[f32; 4]>) {
        lines.clear();
        for r in [self.params[0], self.params[0] + self.params[1]] {
            let mut p = [r, 0.];
            for i in 1..=64 {
                let (y, x) = (TAU * i as f32 / 64.).sin_cos();
                lines.push([p[0], p[1], r * x, r * y]);
                p = [r * x, r * y];
            }
        }
    }
}

struct Launch {
    segment: bool,
    body: usize,
    shape: usize,
    kind: usize,
    friction: f32,
    restitution: f32,
    cursor: usize,
    points: [[f32; 2]; 35],
}
impl Launch {
    fn new(segment: bool) -> Self {
        Self {
            segment,
            body: 1,
            shape: 0,
            kind: 0,
            friction: if segment { 0.6 } else { 0.2 },
            restitution: 0.,
            cursor: 0,
            points: std::array::from_fn(|i| {
                let x = 25. - 50. * i as f32 / 34.;
                [x, 1.5 * (0.18 * x).sin()]
            }),
        }
    }
    fn mutate(&mut self, s: &mut SimWorld) {
        let k = self.cursor;
        self.cursor = (k + 1) % 32;
        self.points[k + 1][1] += 0.25;
        for i in [k, k.wrapping_sub(1), k + 1] {
            if i >= 32 {
                continue;
            }
            let v = &self.points[i..];
            s.shape_set_chain_segment(
                i, v[0][0], v[0][1], v[1][0], v[1][1], v[2][0], v[2][1], v[3][0], v[3][1],
            );
        }
    }
    fn launch(&mut self, s: &mut SimWorld) {
        s.destroy_body(self.body);
        let (x, y, r) = if self.segment {
            (-18., 5., 0.25)
        } else {
            (-55., 13.5, 0.5)
        };
        let b = s.add_body(x, y, 0., 2);
        self.body = b;
        let (f, e) = (self.friction, self.restitution);
        self.shape = match self.kind {
            0 => s.attach_circle_mat(b, 0., 0., r, 1., f, e, 0., 0.),
            1 => s.attach_capsule_mat(b, -0.5, 0., 0.5, 0., 0.25, 1., f, e, 0., 0.),
            _ => s.attach_box_mat(b, 0.5, 0.5, 0., 0., 0., 1., f, e, 0., 0.),
        };
    }
}
impl Controls for Launch {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let mut v = vec![(
            format!("Shape    {}", ["Circle", "Capsule", "Box"][self.kind]),
            false,
        )];
        if self.segment {
            v.extend([("Launch".into(), false), ("Mutate".into(), false)]);
        } else {
            v.extend([
                (format!("Friction    {:.2}", self.friction), false),
                (format!("Restitution    {:.2}", self.restitution), false),
                ("Launch".into(), false),
            ]);
        }
        v
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i == 0 {
            self.kind = (self.kind + 1) % 3;
        }
        if self.segment && i == 2 {
            self.mutate(s);
        } else if self.segment || i == 0 || i == 3 {
            self.launch(s);
        } else {
            if i == 1 {
                self.friction = t;
                s.chain_set_all_surfaces(0, t, self.restitution);
            } else {
                self.restitution = 2. * t;
            }
            s.shape_set_surface(self.shape, self.friction, self.restitution, 0., 0.);
            return true;
        }
        false
    }
}
struct Compound {
    draw: bool,
    lines: Vec<[f32; 4]>,
}
impl Controls for Compound {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![("Intrude".into(), false), ("Body AABBs".into(), self.draw)]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        if i == 1 {
            self.draw = !self.draw;
            return false;
        }
        for (j, t) in s
            .positions()
            .as_chunks::<3>()
            .0
            .iter()
            .enumerate()
            .skip(1)
            .take(4)
        {
            let b = s.add_body(t[0], t[1], t[2], 2);
            if j <= 2 {
                s.attach_box(b, 4., 0.1, 0., 3., 0., 1., 0.6, 0.);
            } else {
                s.attach_circle(b, 0., 2., 0.5, 1., 0.6, 0.);
            }
        }
        false
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, _: &mut String, _: &mut Vec<[f32; 2]>) {
        self.lines.clear();
        if self.draw {
            for i in 1..=4 {
                let b = s.body_compute_aabb(i);
                let (x, y, u, v) = (b[0], b[1], b[2], b[3]);
                self.lines
                    .extend([[x, y, u, y], [u, y, u, v], [u, v, x, v], [x, v, x, y]]);
            }
        }
    }
    fn overlay(&self, lines: &mut Vec<[f32; 4]>) {
        lines.clone_from(&self.lines);
    }
}

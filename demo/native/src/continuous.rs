//! Live launch controls from sample_continuous.cpp.
use super::{samples::Controls, SimWorld};
use std::f32::consts::{FRAC_1_SQRT_2 as M, FRAC_PI_2, SQRT_2};
const SHAPES: [&str; 3] = ["Circle", "Capsule", "Box"];
pub struct DropTest {
    name: &'static str,
    id: usize,
    frame: u64,
    seed: u32,
    kind: usize,
    events: bool,
    hits: Vec<(u64, [f32; 3])>,
    auto: bool,
    speed: f32,
    offset: f32,
    height: f32,
    safety: f32,
    overlap: f32,
}
impl DropTest {
    pub fn new(s: &mut SimWorld, name: &'static str) -> Self {
        let mut a = Self {
            name,
            id: 0,
            frame: 0,
            seed: 12345,
            kind: 0,
            events: true,
            hits: vec![],
            auto: false,
            speed: -42.,
            offset: -0.1,
            height: 0.3,
            safety: 0.1,
            overlap: 0.,
        };
        let ground = s.add_body(
            0.,
            match name {
                "Chain Drop" => -6.,
                "Safety Factor" => -1.,
                _ => 0.,
            },
            0.,
            0,
        );
        match name {
            "Bounce House" => {
                for [x, y, u, v] in [
                    [-10., -10., 10., -10.],
                    [10., -10., 10., 10.],
                    [10., 10., -10., 10.],
                    [-10., 10., -10., -10.],
                ] {
                    s.attach_segment(ground, x, y, u, v);
                }
            }
            "Chain Drop" => s.attach_chain(ground, &[-10., -2., 10., -2., 10., 1., -10., 1.], true),
            "Skinny Box" => {
                s.attach_segment_mat(ground, -10., 0., 10., 0., 0.9);
                s.attach_box(ground, 0.1, 1., 0., 1., 0., 1., 0.9, 0.);
            }
            _ => s.attach_box(ground, 20., 1., 0., 0., 0., 1., 0.6, 0.),
        }
        a.launch(s);
        a
    }
    fn launch(&mut self, s: &mut SimWorld) {
        if self.id != 0 {
            s.destroy_body(self.id);
        }
        self.id = match self.name {
            "Bounce House" => {
                let id = s.add_body_ccd(0., 0., 0., 2, 0., true, self.kind == 0, true);
                s.set_linear_velocity(id, 10., 20.);
                match self.kind {
                    0 => s.attach_circle(id, 0., 0., 0.5, 1., 0., 1.),
                    1 => s.attach_capsule(id, -0.5, 0., 0.5, 0., 0.25, 1., 0., 1.),
                    _ => s.attach_box(id, 2., 0.1, 0., 0., 0., 1., 0., 1.),
                }
                s.enable_body_hit_events(id, self.events);
                id
            }
            "Chain Drop" => {
                let id = s.add_body(0., 10. + self.offset, FRAC_PI_2, 2);
                s.set_linear_velocity(id, 0., self.speed);
                s.set_motion_locks(id, false, false, true);
                s.attach_circle(id, 0., 0., 0.5, 1., 0.6, 0.);
                id
            }
            "Skinny Box" => {
                let id = s.add_body(0., 8., 0., 2);
                self.seed ^= self.seed << 13;
                self.seed ^= self.seed >> 17;
                self.seed ^= self.seed << 5;
                s.set_angular_velocity(id, 100. * ((self.seed & 32767) as f32 / 32767.) - 50.);
                s.set_linear_velocity(id, 0., -100.);
                if self.kind == 1 {
                    s.attach_capsule(id, 0., -1., 0., 1., 0.1, 1., 0.9, 0.);
                } else {
                    s.attach_box(id, 2., 0.05, 0., 0., 0., 1., 0.9, 0.);
                }
                id
            }
            _ => {
                self.overlap = 0.;
                let id = s.add_body(0., self.height + 0.5, 0., 2);
                s.set_safety_factor(id, self.safety);
                s.attach_box(id, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.);
                id
            }
        };
    }
}
impl Controls for DropTest {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        match self.name {
            "Bounce House" => vec![
                (format!("Shape    {}", SHAPES[self.kind]), false),
                ("Hit events".into(), self.events),
            ],
            "Chain Drop" => vec![
                (format!("Speed    {:.0}", self.speed), false),
                (format!("Y Offset    {:.1}", self.offset), false),
                ("Launch".into(), false),
            ],
            "Skinny Box" => vec![
                ("Capsule".into(), self.kind == 1),
                ("Launch".into(), false),
                ("Auto Test".into(), self.auto),
            ],
            _ => vec![
                (format!("Height    {:.2}", self.height), false),
                (format!("Safety    {:.2}", self.safety), false),
                ("Drop".into(), false),
            ],
        }
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        match (self.name, i) {
            ("Bounce House", 0) => {
                self.kind = (self.kind + 1) % 3;
                self.launch(s);
            }
            ("Bounce House", 1) => {
                self.events = !self.events;
                s.enable_body_hit_events(self.id, self.events);
            }
            ("Skinny Box", 0) => self.kind ^= 1,
            ("Skinny Box", 2) => self.auto = !self.auto,
            ("Chain Drop", 0) => self.speed = (100. * t).round() - 100.,
            ("Chain Drop", 1) => self.offset = (20. * t - 10.).round() / 10.,
            ("Safety Factor", 0) => {
                self.height = (t * 200.).round() / 100.;
                self.launch(s);
            }
            ("Safety Factor", 1) => {
                self.safety = (t * 100.).round() / 100.;
                self.launch(s);
            }
            _ => self.launch(s),
        }
        i < 2 && matches!(self.name, "Chain Drop" | "Safety Factor")
    }
    fn after_step(
        &mut self,
        s: &mut SimWorld,
        _: i32,
        info: &mut String,
        points: &mut Vec<[f32; 2]>,
    ) {
        self.frame += 1;
        if self.auto && self.frame.is_multiple_of(60) {
            self.launch(s);
        }
        if self.name == "Bounce House" {
            for hit in s.hit_events_ex().as_chunks::<7>().0 {
                if self.hits.len() == 4 {
                    self.hits.remove(0);
                }
                self.hits.push((self.frame, [hit[0], hit[1], hit[2]]));
            }
            self.hits.retain(|(step, _)| self.frame <= step + 30);
            points.clear();
            info.clear();
            for (_, p) in &self.hits {
                points.push([p[0], p[1]]);
                info.push_str(&format!("Hit {:.1} m/s    ", p[2]));
            }
        } else if self.name == "Safety Factor" {
            self.overlap = self.overlap.max(s.first_contact_overlap(self.id));
            let v = s.get_linear_velocity(self.id);
            *info = format!(
                "Motion {:.3} m    Fast {:.3} m    Overlap {:.4} m",
                s.dt() * (v[0] * v[0] + v[1] * v[1]).sqrt(),
                self.safety * 0.5,
                self.overlap
            );
        }
    }
    fn overlay(&self, lines: &mut Vec<[f32; 4]>) {
        if self.name == "Safety Factor" {
            lines.clear();
            lines.push([-3., -self.overlap, 3., -self.overlap]);
        }
    }
}

pub struct Bumps {
    ground: Option<usize>,
    body: Option<usize>,
    shape: usize,
    chain: bool,
    bevel: f32,
    kind: usize,
    round: f32,
    friction: f32,
}
impl Bumps {
    pub fn new(s: &mut SimWorld) -> Self {
        let mut b = Self {
            ground: None,
            body: None,
            shape: 0,
            chain: true,
            bevel: 0.,
            kind: 0,
            round: 0.,
            friction: 0.2,
        };
        b.build(s);
        b.launch(s);
        b
    }
    fn build(&mut self, s: &mut SimWorld) {
        if let Some(g) = self.ground.take() {
            s.destroy_body(g);
        }
        let g = s.add_body(0., 0., 0., 0);
        self.ground = Some(g);
        if !self.chain {
            s.ghost_ramp(g, self.bevel, self.friction);
            return;
        }
        let d = 8. * M;
        let e = 0.5 * M;
        let a = d + 0.5 * (1. - M);
        let b = 8. + 0.5 * (SQRT_2 - 1.);
        let (mut x, mut y) = (-12., 0.25);
        let mut pts = vec![x, y];
        for (dx, dy) in [
            (-d, d),
            (-d, d),
            (-d, d),
            (-e, -e),
            (d, -d),
            (d, -d),
            (a, -a),
            (b, 0.),
            (8., 0.),
            (b, 0.),
            (a, a),
            (d, d),
            (d, d),
            (-e, e),
            (-d, -d),
            (-d, -d),
            (-d, -d),
            (-8., 0.),
            (-8., 0.),
        ] {
            x += dx;
            y += dy;
            pts.extend([x, y]);
        }
        s.attach_chain_ex(g, &pts, true, 0, 0, false, self.friction);
    }
    fn launch(&mut self, s: &mut SimWorld) {
        if let Some(i) = self.body.take() {
            s.destroy_body(i);
        }
        let id = s.add_body(-28., 18., 0., 2);
        self.body = Some(id);
        self.shape = match self.kind {
            0 => s.attach_circle_mat(id, 0., 0., 0.5, 1., self.friction, 0., 0., 0.),
            1 => s.attach_capsule_mat(id, -0.5, 0., 0.5, 0., 0.25, 1., self.friction, 0., 0., 0.),
            _ => {
                let h = 0.5 - self.round;
                s.attach_rounded_box_mat(id, h, 2. * h, self.round, 1., self.friction, 0., 0., 0.)
            }
        };
    }
    fn fields(&self) -> Vec<usize> {
        (0..6)
            .filter(|&i| !(i == 1 && self.chain || i == 3 && self.kind != 2))
            .collect()
    }
}
impl Controls for Bumps {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let labels = [
            "Chain".into(),
            format!("Bevel    {:.2}", self.bevel),
            format!("Shape    {}", SHAPES[self.kind]),
            format!("Round    {:.1}", self.round),
            format!("Friction    {:.1}", self.friction),
            "Launch".into(),
        ];
        self.fields()
            .into_iter()
            .map(|i| (labels[i].clone(), i == 0 && self.chain))
            .collect()
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        let field = self.fields()[i];
        match field {
            0 => {
                self.chain = !self.chain;
                self.build(s);
            }
            1 => {
                self.bevel = (t * 100.).round() / 100.;
                self.build(s);
            }
            2 => self.kind = (self.kind + 1) % 3,
            3 => self.round = (t * 4.).round() / 10.,
            4 => {
                self.friction = (t * 10.).round() / 10.;
                s.shape_set_friction(self.shape, self.friction);
                self.build(s);
            }
            _ => self.launch(s),
        }
        matches!(field, 1 | 3 | 4)
    }
}

#[derive(Default)]
pub struct BounceHumans {
    count: u32,
    time: f32,
    countdown: f32,
}
impl Controls for BounceHumans {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, lines: &mut Vec<[f32; 4]>) {
        if self.count < 5 && self.countdown <= 0. {
            s.create_human(0., 5., 1., 0., 1., 0.1, 1, true, 0);
            self.count += 1;
            self.countdown = 2.;
        }
        let x = box2d_rust::math_functions::compute_cos_sin(0.5 * self.time).sine;
        let y = box2d_rust::math_functions::compute_cos_sin(self.time).cosine;
        s.set_gravity(10. * x, 10. * y);
        lines.clear();
        lines.push([0., 0., 3. * x, 3. * y]);
        self.time += s.dt();
        self.countdown -= s.dt();
    }
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![]
    }
    fn adjust(&mut self, _: &mut SimWorld, _: usize, _: f32) -> bool {
        false
    }
}

#[derive(Default)]
pub struct DropScenes {
    active: usize,
    continuous: bool,
    slow: bool,
    frame: u64,
    steps: u64,
    ground: Option<usize>,
    human: Option<usize>,
    ids: Vec<usize>,
}
impl DropScenes {
    pub fn new(s: &mut SimWorld) -> Self {
        s.set_sleeping(false);
        let mut a = Self {
            continuous: true,
            ..Default::default()
        };
        a.scene(s, 1);
        a
    }
    fn clear(&mut self, s: &mut SimWorld) {
        for id in self.ids.drain(..) {
            s.destroy_body(id);
        }
        if let Some(h) = self.human.take() {
            s.destroy_human(h);
        }
        self.active = 0;
    }
    fn scene(&mut self, s: &mut SimWorld, n: usize) {
        self.clear(s);
        if let Some(g) = self.ground.take() {
            s.destroy_body(g);
        }
        let g = s.add_body(0., 0., 0., 0);
        self.ground = Some(g);
        self.active = n;
        self.frame = 1;
        if n == 1 || n == 3 {
            for j in 0..=40 {
                s.attach_box(g, 0.125, 0.05, -5. + j as f32 * 0.25, 0., 0., 1., 0.6, 0.);
            }
        } else {
            s.attach_segment(g, -5., 0., 5., 0.);
            if n == 4 {
                s.attach_segment(g, 3., 0., 3., 8.);
            }
        }
        match n {
            1 => {
                let id = s.add_body(0., 4., 0., 2);
                s.set_linear_velocity(id, 0., -100.);
                s.attach_circle(id, 0., 0., 0.125, 1., 0.6, 0.);
                self.ids.push(id);
            }
            2 => {
                let id = s.add_body(0., 4., FRAC_PI_2, 2);
                s.set_angular_velocity(id, -0.5);
                s.attach_box(id, 0.75, 0.01, 0., 0., 0., 1., 0.6, 0.);
                self.ids.push(id);
            }
            3 => self.human = Some(s.create_human(0., 40., 1., 0.03, 1., 0.5, 1, true, 0)),
            _ => {
                for i in 0..5 {
                    let id = s.add_body(
                        if i % 2 == 0 { 2.49 } else { 2.51 },
                        0.25 + 0.5 * i as f32,
                        0.,
                        2,
                    );
                    s.attach_box(id, 0.25, 0.25, 0., 0., 0., 1., 0.6, 0.);
                    self.ids.push(id);
                }
                let id = s.add_body(-7.7, 1.9, 0., 2);
                s.set_linear_velocity(id, 200., 0.);
                s.set_bullet(id, true);
                s.attach_circle(id, 0., 0., 0.125, 4., 0.6, 0.);
                self.ids.push(id);
            }
        }
    }
}
impl Controls for DropScenes {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let mut rows: Vec<_> = ["1   Circle", "2   Thin box", "3   Ragdoll", "4   Stack"]
            .into_iter()
            .enumerate()
            .map(|(i, n)| (n.into(), self.active == i + 1))
            .collect();
        rows.push(("C   Continuous".into(), self.continuous));
        rows.push(("S   Slow motion".into(), self.slow));
        rows
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        match i {
            0..=3 => self.scene(s, i + 1),
            4 => {
                self.clear(s);
                self.continuous = !self.continuous;
                s.set_continuous(self.continuous);
            }
            5 => self.slow = !self.slow,
            _ => (),
        }
        false
    }
    fn skip(&mut self) -> bool {
        let skip = self.slow && !self.frame.is_multiple_of(60);
        self.frame += 1;
        if !skip {
            self.steps += 1;
        }
        skip
    }
    fn run_state(&self) -> Option<(u64, bool)> {
        Some((self.steps, false))
    }
}

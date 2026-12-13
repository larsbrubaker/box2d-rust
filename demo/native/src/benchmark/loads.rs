//! Body creation, motors, custom sensor filtering and compound grids.
use super::{Controls, SimWorld, DEBUG};
use crate::fluids::Random;
use box2d_rust::math_functions::{
    compute_cos_sin, inv_rotate_vector, make_rot, rotate_vector, Rot, Vec2, PI,
};

pub(super) fn build(name: &str, s: &mut SimWorld) -> Option<Box<dyn Controls>> {
    match name {
        "Barrel" | "Compounds" => {
            walls(s, 40, 100);
            let mut barrel = Barrel {
                kind: 3,
                rng: Random(12345),
                bodies: vec![],
                humans: vec![],
            };
            let interactive = name == "Barrel";
            barrel.spawn(s, if interactive { 100. } else { 5. });
            if interactive {
                return Some(Box::new(barrel));
            }
        }
        "Barrel 2.4" => {
            s.add_static_box(0., 0., 25., 1.2);
            for x in [25., -25.] {
                let b = s.add_body(x, 50., 0.5 * PI, 0);
                s.attach_box(b, 50., 1.2, 0., 0., 0., 1., 0.6, 0.);
            }
            for i in 0..26 {
                for j in 0..if cfg!(all(debug_assertions, target_env = "msvc")) {
                    5
                } else {
                    130
                } {
                    let b = s.add_body(i as f32 - 13., j as f32 + 2.5, 0., 2);
                    s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.5, 0.);
                }
            }
        }
        "Kinematic" => {
            let b = s.add_body(0., 0., 0., 1);
            s.set_angular_velocity(b, 1.);
            s.benchmark_grid(b, if DEBUG { 20 } else { 100 }, true);
        }
        "Large Compounds" => {
            let g = s.add_body(0., 0., 0., 0);
            let (n, span) = if DEBUG { (100, 5) } else { (200, 20) };
            for sign in [1., -1.] {
                for i in 0..n {
                    for j in i..n {
                        s.attach_box(g, 0.5, 0.5, sign * j as f32, i as f32, 0., 1., 0.6, 0.);
                    }
                }
            }
            for m in 0..5 {
                for n in 0..5 {
                    let b = s.add_body(
                        (n as f32 - 2.5) * span as f32,
                        (100 + m * span) as f32,
                        0.,
                        2,
                    );
                    s.benchmark_grid(b, span, false);
                }
            }
        }
        "Junkyard" => return Some(Box::new(Pusher::new(s))),
        "Sensor" => return Some(Box::new(Sensors::new(s))),
        "Spinner" => spinner(s),
        "Tumbler" => tumbler(s),
        "Washer" => {
            washer(s);
            return Some(Box::new(Washer));
        }
        _ => {}
    }
    None
}
fn walls(s: &mut SimWorld, width: i32, height: i32) {
    let g = s.add_body(0., 0., 0., 0);
    for i in -width..=width {
        s.attach_box(g, 0.55, 0.5, i as f32, 0., 0., 1., 0.6, 0.);
    }
    for x in [-width, width] {
        for y in 1..=height {
            s.attach_box(g, 0.5, 0.55, x as f32, y as f32, 0., 1., 0.6, 0.);
        }
    }
    if width == 40 {
        s.attach_segment(g, -800., -80., 800., -80.);
    }
}

struct Barrel {
    kind: usize,
    rng: Random,
    bodies: Vec<usize>,
    humans: Vec<usize>,
}
impl Barrel {
    fn spawn(&mut self, s: &mut SimWorld, start: f32) {
        for b in self.bodies.drain(..) {
            s.destroy_body(b);
        }
        for h in self.humans.drain(..) {
            s.destroy_human(h);
        }
        s.finish_benchmark_batch();
        let cols = if DEBUG {
            10
        } else if self.kind == 3 {
            20
        } else {
            26
        };
        let rows = match (self.kind, DEBUG) {
            (4, true) => 5,
            (4, false) => 30,
            (_, true) => 40,
            _ => 150,
        };
        let (shift, extra, mut side) = match self.kind {
            3 => (2., 0.25, 0.25),
            4 => (2.5, 0.5, 0.55),
            _ => (1.15, 0.5, -0.1),
        };
        let center = shift * cols as f32 / 2. - if self.kind == 3 { 1. } else { 0. };
        let rng = &mut self.rng;
        for i in 0..cols {
            let x = i as f32 * shift - center;
            for j in 0..rows {
                let y =
                    j as f32 * (shift + extra) + 0.575 + if self.kind == 4 { 2. } else { start };
                let px = x + side;
                side = -side;
                let index = i * rows + j;
                if self.kind == 4 {
                    self.humans.push(s.create_human(
                        px,
                        y,
                        3.5,
                        0.05,
                        5.,
                        0.5,
                        index + 1,
                        false,
                        0,
                    ));
                    continue;
                }
                let b = s.add_body(px, y, 0., 2);
                self.bodies.push(b);
                let mut kind = self.kind;
                let rolling = if kind == 2 {
                    s.set_angular_damping(b, 0.3);
                    kind = (index % 3) as usize;
                    0.
                } else {
                    0.2
                };
                match kind {
                    0 => s.attach_circle_rolling(
                        b,
                        0.,
                        0.,
                        rng.range(0.25, 0.75),
                        1.,
                        0.5,
                        0.,
                        rolling,
                    ),
                    1 => {
                        let r = rng.range(0.25, 0.5);
                        let h = 0.5 * rng.range(0.25, 1.);
                        s.attach_capsule_mat(b, 0., -h, 0., h, r, 1., 0.5, 0., rolling, 0.);
                    }
                    2 => {
                        let w = rng.range(0.1, 0.5);
                        let h = rng.range(0.5, 0.75);
                        let r = 0.25 * rng.range(-1., 1.).max(0.);
                        s.attach_polygon(b, &[-w, -h, w, -h, w, h, -w, h], r, 1., 0.5, 0.);
                    }
                    _ => {
                        for sign in [-1., 1.] {
                            s.attach_polygon(
                                b,
                                &[sign, 0., -0.5 * sign, 1., 0., 2.],
                                0.,
                                1.,
                                0.5,
                                0.,
                            );
                        }
                    }
                }
            }
        }
    }
}
impl Controls for Barrel {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (
                format!(
                    "Shape   {}",
                    ["Circle", "Capsule", "Mix", "Compound", "Human"][self.kind]
                ),
                false,
            ),
            ("Reset scene".into(), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        if i == 0 {
            self.kind = (self.kind + 1) % 5;
        }
        self.spawn(s, 100.);
        false
    }
}

struct Pusher(usize);
impl Pusher {
    fn new(s: &mut SimWorld) -> Self {
        walls(s, 80, 50);
        let phi = PI * (5f32.sqrt() - 1.);
        let mut points = vec![];
        for i in 0..5 {
            let cs = compute_cos_sin(phi * i as f32);
            points.extend([0.25 * cs.cosine, 0.25 * cs.sine]);
        }
        let mut side = -0.1;
        for i in 0..200 {
            for j in 0..if DEBUG { 2 } else { 40 } {
                let b = s.add_body(0.375 * (2. * i as f32 - 200.) + side, 15. + j as f32, 0., 2);
                side = -side;
                s.attach_polygon(b, &points, 0., 1., 0.6, 0.);
            }
        }
        let b = s.add_body(0., 0., 0., 1);
        s.attach_box(b, 2., 4., 0., 4., 0., 1., 0.6, 0.);
        Self(b)
    }
}
impl Controls for Pusher {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], frame: u64, _: &mut Vec<[f32; 4]>) {
        let dt = 1. / 60.;
        let cs = compute_cos_sin(0.2 * (dt * frame as f32));
        s.set_target_transform(self.0, 60. * cs.sine, 0., 0., dt, true);
    }
}
fn spinner(s: &mut SimWorld) {
    let g = s.add_body(0., 0., 0., 0);
    let mut v = Vec2 { x: 40., y: 0. };
    let q = make_rot(-2. * PI / 360.);
    let mut points = Vec::with_capacity(720);
    for _ in 0..360 {
        points.extend([v.x, v.y + 32.]);
        v = rotate_vector(q, v);
    }
    s.attach_chain_ex(g, &points, true, 1, u32::MAX, false, 0.1);
    let b = s.add_body_ex(0., 12., 0., 2, 1., false);
    s.attach_rounded_box(b, 0.4, 20., 0.2, 1., 0., 0.);
    s.add_revolute_joint_local(
        g,
        b,
        0.,
        12.,
        0.,
        0.,
        false,
        0.,
        0.,
        true,
        5.,
        f32::MAX,
        false,
        0.,
        0.,
        false,
    );
    for i in 0..if DEBUG { 499 } else { 6076 } {
        let b = s.add_body(
            -23. + 0.5 * (i % 92) as f32,
            2. + 0.5 * (i / 92) as f32,
            0.,
            2,
        );
        match i % 3 {
            0 => s.attach_capsule(b, -0.25, 0., 0.25, 0., 0.25, 0.25, 0.1, 0.1),
            1 => s.attach_circle(b, 0., 0., 0.35, 0.25, 0.1, 0.1),
            _ => s.attach_box(b, 0.35, 0.35, 0., 0., 0., 0.25, 0.1, 0.1),
        }
    }
}
fn tumbler(s: &mut SimWorld) {
    let g = s.add_body(0., 0., 0., 0);
    let b = s.add_body(0., 10., 0., 2);
    for x in [10., -10.] {
        s.attach_box(b, 0.5, 10., x, 0., 0., 50., 0.6, 0.);
    }
    for y in [10., -10.] {
        s.attach_box(b, 10., 0.5, 0., y, 0., 50., 0.6, 0.);
    }
    s.add_revolute_joint_local(
        g,
        b,
        0.,
        10.,
        0.,
        0.,
        false,
        0.,
        0.,
        true,
        25f32.to_radians(),
        1e8,
        false,
        0.,
        0.,
        false,
    );
    fill(s, false);
}
fn washer(s: &mut SimWorld) {
    s.add_body(0., 0., 0., 0);
    let b = s.add_body(0., 10., 0., 1);
    s.set_angular_velocity(b, 25f32.to_radians());
    s.set_linear_velocity(b, 0.001, -0.002);
    let rotation = |a: f32| Rot {
        c: a.cos(),
        s: a.sin(),
    };
    let q = rotation(PI / 18.);
    let qo = rotation(0.1 * (PI / 18.));
    let start = Vec2 { x: 1., y: 0. };
    let mut u = start;
    let mut wedge = |a: Vec2, z: Vec2, r: f32| {
        let mut pts = vec![];
        for v in [a, z] {
            for scale in [r, r + 2.] {
                pts.extend([v.x * scale, v.y * scale]);
            }
        }
        s.attach_polygon(b, &pts, 0., 1., 0.6, 0.);
    };
    for i in 0..36 {
        let next = if i == 35 { start } else { rotate_vector(q, u) };
        wedge(inv_rotate_vector(qo, u), rotate_vector(qo, next), 16.);
        if i % 9 == 0 {
            wedge(u, next, 14.);
        }
        u = next;
    }
    fill(s, true);
}
fn fill(s: &mut SimWorld, washer: bool) {
    let n = if DEBUG {
        20
    } else if washer {
        90
    } else {
        45
    };
    let (start, step, h) = if washer {
        (-1.1 * 0.1 * n as f32, 2.1 * 0.1, 0.1)
    } else {
        (-0.2 * n as f32, 0.4, 0.125)
    };
    let mut y = start + 10.;
    for _ in 0..n {
        let mut x = start;
        for _ in 0..n {
            let b = s.add_body(x, y, 0., 2);
            s.attach_box(b, h, h, 0., 0., 0., 1., 0.6, 0.);
            if washer {
                s.enable_body_hit_events(b, true);
            }
            x += step;
        }
        y += step;
    }
}
struct Washer;
impl Controls for Washer {
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        *info = format!("Hits    {}", s.hit_events_ex().len() / 7);
    }
}
struct Sensors {
    rng: Random,
    frame: u64,
    begin: usize,
    end: usize,
}
impl Sensors {
    fn new(s: &mut SimWorld) -> Self {
        s.enable_sensor_row_filter(true, 20);
        let g = s.add_body(0., 0., 0., 0);
        for i in 0..81 {
            s.attach_sensor_ud(
                g,
                1.35,
                1.35,
                -120. + 3. * i as f32,
                0.,
                0.,
                0.,
                true,
                true,
                false,
                1,
                0,
            );
        }
        for j in 0..40 {
            for i in 0..40 {
                s.attach_sensor_ud(
                    g,
                    0.5,
                    0.5,
                    5. * i as f32 - 100.,
                    10. + 5. * j as f32,
                    0.,
                    0.1,
                    true,
                    true,
                    j == 20,
                    2 * j,
                    if j == 20 { 0xff00ff } else { 0 },
                );
            }
        }
        Self {
            rng: Random(42),
            frame: 0,
            begin: 0,
            end: 0,
        }
    }
}
impl Controls for Sensors {
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        let begin = s.sensor_begin_events();
        let end = s.sensor_end_events();
        let mut doomed = std::collections::BTreeSet::new();
        for &[sensor, visitor] in begin.as_chunks::<2>().0 {
            if visitor < 0 {
                continue;
            }
            let v = visitor as usize;
            if sensor < 81 {
                let b = s.shape_body_index(v);
                if b >= 0 {
                    doomed.insert(b as usize);
                }
            } else {
                debug_assert_ne!((sensor - 81) / 40, 20);
                s.shape_set_custom_color(v, 0x00ff00);
            }
        }
        for &[_, v] in end.as_chunks::<2>().0 {
            if v >= 0 && s.shape_body_index(v as usize) >= 0 {
                s.shape_set_custom_color(v as usize, 0);
            }
        }
        for b in doomed {
            s.destroy_body(b);
        }
        self.frame += 1;
        if self.frame.is_multiple_of(32) {
            for i in 0..40 {
                let b = s.add_body_ex(
                    i as f32 * 5. - 100.,
                    210. + self.rng.range(-1., 1.),
                    0.,
                    2,
                    0.,
                    true,
                );
                s.set_linear_velocity(b, 0., -5.);
                s.attach_circle_ex(
                    b,
                    0.,
                    0.,
                    0.5,
                    1.,
                    0.6,
                    0.,
                    0.,
                    false,
                    true,
                    false,
                    false,
                    1,
                    u32::MAX,
                );
            }
        }
        self.begin = self.begin.max(begin.len() / 2);
        self.end = self.end.max(end.len() / 2);
        *info = format!("Peak begin    {}    Peak end    {}", self.begin, self.end);
    }
}

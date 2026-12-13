//! Workloads whose topology or body count changes during the run.
use super::{samples::Controls, SimWorld};
use web_time::Instant;
mod distance;
mod loads;
mod queries;

const DEBUG: bool = cfg!(debug_assertions);
pub fn panel(name: &str, s: &mut SimWorld) -> Option<Box<dyn Controls>> {
    match name {
        "Queries" => Some(Box::new(queries::Batch::mixed(s))),
        "Cast" => Some(Box::new(queries::Batch::cast(s))),
        "Shape Distance" => Some(Box::new(distance::Distances::new())),
        "Many Tumblers" => Some(Box::new(Tumblers::new(s))),
        "Capacity" => Some(Box::new(Capacity::default())),
        "Sleep" => Some(Box::new(Sleep::new(s))),
        "CreateDestroy" => {
            s.add_static_box(0., 0., 100., 1.);
            Some(Box::new(Churn::default()))
        }
        "Rain" => Some(Box::new(Rain::new(s))),
        "Joint Grid" => {
            grid(s);
            None
        }
        "Large Pyramid" => {
            s.set_sleeping(false);
            s.add_static_box(0., -1., 100., 1.);
            let n = if DEBUG { 20 } else { 100 };
            pyramid(s, n, -0.5 * n as f32, 0., false);
            None
        }
        "Many Pyramids" => {
            s.set_sleeping(false);
            let n = if DEBUG { 5 } else { 20 };
            let w = 5.5 * n as f32;
            let g = s.add_body(0., 0., 0., 0);
            for i in 0..n {
                let y = 11. * i as f32;
                s.attach_segment(g, -w, y, w, y);
            }
            for i in 0..n {
                for j in 0..n {
                    pyramid(s, 10, -w + 11. * j as f32 + 0.5, 11. * i as f32, false);
                }
            }
            None
        }
        "Smash" => {
            s.set_gravity(0., 0.);
            let b = s.add_body(-20., 0., 0., 2);
            s.set_linear_velocity(b, 40., 0.);
            s.attach_box(b, 4., 4., 0., 0., 0., 8., 0.6, 0.);
            let (cols, rows) = if DEBUG { (20, 10) } else { (120, 80) };
            for i in 0..cols {
                for j in 0..rows {
                    s.smash_block(i as f32 * 0.4 + 30., (j as f32 - rows as f32 / 2.) * 0.4);
                }
            }
            None
        }
        _ => loads::build(name, s),
    }
}

fn grid(s: &mut SimWorld) {
    s.set_sleeping(false);
    let n: usize = if DEBUG { 20 } else { 100 };
    for k in 0..n {
        for i in 0..n {
            let fixed = i == 0 && k.abs_diff(n / 2) <= 3;
            let b = s.add_body(k as f32, -(i as f32), 0., if fixed { 0 } else { 2 });
            let shape = s.attach_circle_mat(b, 0., 0., 0.4, 1., 0.6, 0., 0., 0.);
            s.shape_set_filter(shape, 2, !2);
            if i > 0 {
                s.add_revolute_joint_local(
                    b - 1,
                    b,
                    0.,
                    -0.5,
                    0.,
                    0.5,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                );
            }
            if k > 0 {
                s.add_revolute_joint_local(
                    b - n,
                    b,
                    0.5,
                    0.,
                    -0.5,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                    0.,
                    0.,
                    false,
                );
            }
        }
    }
}
fn pyramid(s: &mut SimWorld, n: usize, left: f32, base: f32, sleep: bool) -> [usize; 2] {
    let mut pair = [0; 2];
    for i in 0..n {
        let y = base + i as f32 + 0.5;
        for j in i..n {
            let x = 0.5 * (i + 1) as f32 + (j - i) as f32 + left;
            let b = if sleep {
                s.add_body_sleep_threshold(x, y, 0., 2, 1.)
            } else {
                s.add_body(x, y, 0., 2)
            };
            s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.);
            if j == i {
                if let Some(slot) = pair.get_mut(i) {
                    *slot = b;
                }
            }
        }
    }
    pair
}

struct Sleep([[usize; 2]; 10]);
impl Sleep {
    fn new(s: &mut SimWorld) -> Self {
        let n = if DEBUG { 8 } else { 60 };
        let pitch = n as f32 + 4.;
        let half = 4.5 * pitch;
        s.add_static_box(0., -1., half + n as f32, 1.);
        Self(std::array::from_fn(|i| {
            pyramid(s, n, -half + i as f32 * pitch - 0.5 * n as f32, 0., true)
        }))
    }
}
impl Controls for Sleep {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        for [a, b] in self.0 {
            if s.wake_sleep_pyramid(a, b) {
                break;
            }
        }
    }
}

#[derive(Default)]
struct Churn {
    ids: Vec<usize>,
    summary: String,
}
impl Controls for Churn {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        let (n, iterations) = if DEBUG { (40, 1) } else { (100, 10) };
        let (mut create, mut destroy) = (0., 0.);
        for _ in 0..iterations {
            let start = Instant::now();
            for id in self.ids.drain(..) {
                s.destroy_body(id);
            }
            s.finish_benchmark_batch();
            destroy += start.elapsed().as_secs_f64() * 1000.;
            let start = Instant::now();
            for i in 0..n {
                for j in i..n {
                    let b = s.add_body(
                        0.5 * i as f32 + (j - i) as f32 - n as f32 / 2.,
                        1.5 + i as f32,
                        0.,
                        2,
                    );
                    s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.5, 0.);
                    self.ids.push(b);
                }
            }
            create += start.elapsed().as_secs_f64() * 1000.;
            s.step(1. / 60., 4);
        }
        let us = 1000. / (iterations * self.ids.len()) as f64;
        self.summary = format!(
            "Create {create:.2} ms    Destroy {destroy:.2} ms     {:.2} / {:.2} us per body",
            create * us,
            destroy * us
        );
    }
    fn details(&self) -> &str {
        &self.summary
    }
}
#[derive(Default)]
struct Capacity {
    slow: u32,
    step: u64,
}
impl Controls for Capacity {
    fn after_step(&mut self, s: &mut SimWorld, _: i32, _: &mut String, _: &mut Vec<[f32; 2]>) {
        if self.slow > 60 {
            return;
        }
        self.step += 1;
        self.slow = if s.get_profile_step() > 20. {
            self.slow + 1
        } else {
            0
        };
        if self.slow <= 60 && self.step & 31 == 31 {
            for i in 0..200 {
                let b = s.add_body(-200. + 2. * i as f32, 200.5 + 0.5 * i as f32, 0., 2);
                s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.);
            }
        }
    }
}

struct Tumblers {
    dims: [usize; 2],
    speed: f32,
    frames: u64,
    boxes: Vec<(usize, f32, f32)>,
    capsules: Vec<usize>,
}
impl Tumblers {
    fn new(s: &mut SimWorld) -> Self {
        s.add_body(0., 0., 0., 0);
        let mut a = Self {
            dims: [if DEBUG { 2 } else { 19 }; 2],
            speed: 25.,
            frames: 0,
            boxes: vec![],
            capsules: vec![],
        };
        a.build(s);
        a
    }
    fn build(&mut self, s: &mut SimWorld) {
        for b in self.capsules.drain(..) {
            s.destroy_body(b);
        }
        for (b, _, _) in self.boxes.drain(..) {
            s.destroy_body(b);
        }
        s.finish_benchmark_batch();
        let [rows, cols] = self.dims;
        for i in 0..rows {
            for j in 0..cols {
                let x = -4. * rows as f32 + 8. * i as f32;
                let y = -4. * cols as f32 + 8. * j as f32;
                let b = s.add_body(x, y, 0., 1);
                s.set_angular_velocity(b, self.speed.to_radians());
                for dx in [2., -2.] {
                    s.attach_box(b, 0.25, 2., dx, 0., 0., 50., 0.6, 0.);
                }
                for dy in [2., -2.] {
                    s.attach_box(b, 2., 0.25, 0., dy, 0., 50., 0.6, 0.);
                }
                self.boxes.push((b, x, y));
            }
        }
    }
}
impl Controls for Tumblers {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (format!("Rows    {}", self.dims[0]), false),
            (format!("Columns    {}", self.dims[1]), false),
            (format!("Speed    {:.0}", self.speed), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i < 2 {
            let n = 1 + (31. * t).round() as usize;
            if self.dims[i] != n {
                self.dims[i] = n;
                self.build(s);
            }
        } else {
            self.speed = 100. * t;
            for &(b, _, _) in &self.boxes {
                s.set_angular_velocity(b, self.speed.to_radians());
                s.set_awake(b, true);
            }
        }
        true
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, _: &mut String, _: &mut Vec<[f32; 2]>) {
        self.frames += 1;
        if self.frames & 7 == 0
            && self.capsules.len() < self.boxes.len() * if DEBUG { 8 } else { 50 }
        {
            for &(_, x, y) in &self.boxes {
                let b = s.add_body(x, y, 0., 2);
                s.attach_capsule(b, -0.1, 0., 0.1, 0., 0.075, 1., 0.6, 0.);
                self.capsules.push(b);
            }
        }
    }
}
const ROWS: usize = if DEBUG { 3 } else { 5 };
const COLS: usize = if DEBUG { 10 } else { 40 };
const SPAN: f32 = if DEBUG { 100. } else { 250. };
struct Rain {
    groups: Vec<Vec<usize>>,
    column: usize,
}
impl Rain {
    fn new(s: &mut SimWorld) -> Self {
        let g = s.add_body(0., 0., 0., 0);
        for i in 0..ROWS {
            for j in 0..=2 * SPAN as i32 {
                s.attach_box(
                    g,
                    0.25,
                    0.25,
                    -0.5 * SPAN + 0.5 * j as f32,
                    45. * i as f32,
                    0.,
                    1.,
                    0.6,
                    0.,
                );
            }
        }
        Self {
            groups: vec![vec![]; ROWS * COLS],
            column: 0,
        }
    }
}
impl Controls for Rain {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], frame: u64, _: &mut Vec<[f32; 4]>) {
        if !frame.is_multiple_of(if DEBUG { 32 } else { 8 }) {
            return;
        }
        for i in 0..ROWS {
            let group = &mut self.groups[i * COLS + self.column];
            for h in group.drain(..) {
                s.destroy_human(h);
            }
            let x = -0.5 * SPAN + (SPAN / COLS as f32) * (self.column as f32 + 0.5);
            for j in 0..if DEBUG { 2 } else { 5 } {
                group.push(s.create_human(
                    x + 0.5 * j as f32,
                    40. + 45. * i as f32,
                    1.,
                    0.05,
                    5.,
                    0.5,
                    j + 1,
                    false,
                    0,
                ));
            }
        }
        self.column = (self.column + 1) % COLS;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn sample(name: &str) -> crate::samples::Sample {
        let i = crate::SCENES[0].iter().position(|a| a.0 == name).unwrap();
        crate::samples::Sample::new(0, i)
    }
    #[test]
    fn release_and_debug_sizes() {
        for (name, debug, release) in [
            ("Smash", 201, 9601),
            ("Joint Grid", 400, 10000),
            ("Sleep", 361, 18301),
            ("Large Pyramid", 211, 5051),
            ("Many Pyramids", 1376, 22001),
            ("Large Compounds", 26, 26),
            ("Kinematic", 1, 1),
            ("Barrel", 401, 3001),
            ("Compounds", 401, 3001),
            (
                "Barrel 2.4",
                if cfg!(target_env = "msvc") { 133 } else { 3383 },
                3383,
            ),
            ("Junkyard", 402, 8002),
            ("Washer", 402, 8102),
            ("Tumbler", 402, 2027),
            ("Spinner", 501, 6078),
            ("Buoyancy", 401, 8001),
            ("Many Tumblers", 5, 362),
            ("Sensor", 1, 1),
            ("Shape Distance", 0, 0),
            ("Capacity", 1, 1),
            ("Rain", 1, 1),
        ] {
            let mut a = sample(name);
            assert_eq!(
                a.sim.body_count(),
                if DEBUG { debug } else { release },
                "{name}"
            );
            a.advance([false; 4], 0, 4);
            assert!(a.sim.positions().iter().all(|x| x.is_finite()), "{name}");
        }
    }
    #[test]
    fn live_controls() {
        let mut a = sample("Barrel");
        for i in [0, 1, 0, 0, 0, 0] {
            a.controls.as_mut().unwrap().adjust(&mut a.sim, i, 0.);
            a.advance([false; 4], 0, 4);
        }
        assert_eq!(a.sim.body_count(), if DEBUG { 401 } else { 3001 });
        let mut a = sample("Many Tumblers");
        for i in 0..3 {
            a.controls.as_mut().unwrap().adjust(&mut a.sim, i, 0.);
        }
        for i in 0..16 {
            a.advance([false; 4], i, 4);
        }
        assert_eq!(a.sim.body_count(), 4);
        let mut a = sample("Capacity");
        for i in 0..31 {
            a.advance([false; 4], i, 4);
        }
        assert_eq!(a.sim.body_count(), 201);
        let mut a = sample("Sensor");
        for i in 0..96 {
            a.advance([false; 4], i, 4);
        }
        assert_eq!(a.sim.body_count(), 121);
        assert!(!a.info.contains("begin    0"));
    }
}

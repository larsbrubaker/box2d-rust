//! Static water sample and the independently seeded sloshing benchmark.
use super::{samples::Controls, SimWorld};
use box2d_rust::math_functions::{compute_cos_sin, Vec2};
use std::f32::consts::PI;

pub struct Random(pub u32);
impl Random {
    pub fn int(&mut self) -> usize {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 % 32768) as usize
    }
    pub fn range(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * (self.int() as f32 / 32767.)
    }
}
pub struct Tank {
    bench: bool,
    rng: Random,
    params: [f32; 5],
    slope: f32,
    wake: bool,
    count: usize,
}
impl Tank {
    pub fn new(s: &mut SimWorld, bench: bool) -> Self {
        let (w, h, level) = if bench {
            (100., 100., 25.)
        } else {
            (10., 14., 6.)
        };
        let tank = s.add_body(0., 0., 0., 0);
        s.attach_segment(tank, -w, 0., w, 0.);
        for x in [-w, w] {
            s.attach_segment(tank, x, 0., x, h);
        }
        let mut a = Self {
            bench,
            rng: Random(12345),
            params: [level, 2., 0., 4., 4.],
            slope: 0.,
            wake: true,
            count: 0,
        };
        if bench {
            s.set_sleeping(false);
            a.grid(s);
        } else {
            a.drop_batch(s);
        }
        a
    }
    fn grid(&mut self, s: &mut SimWorld) {
        let mut state = 12345u32;
        let mut rand = |a: f32, b: f32| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            a + (b - a) * ((state >> 8) as f32 / 16777216.)
        };
        for i in 0..200 {
            let x = -100. + (i as f32 + 0.5) * 0.98 + 1.;
            for j in 0..if cfg!(debug_assertions) { 2 } else { 40 } {
                let id = s.add_body(x, 32. + j as f32 * 0.98, rand(-PI, PI), 2);
                let d = [0.5, 1., 1.5, 3.][rand(0., 3.999) as usize];
                let r = rand(0.15, 0.3);
                let kind = rand(0., 4.999) as usize;
                if kind == 4 {
                    let mut points = [0.; 12];
                    for (k, p) in points.as_chunks_mut::<2>().0.iter_mut().enumerate() {
                        let cs = compute_cos_sin(k as f32 * (PI / 3.));
                        let radius = r * rand(0.8, 1.2);
                        p[0] = radius * cs.cosine;
                        p[1] = radius * cs.sine;
                    }
                    s.attach_polygon(id, &points, 0., d, 0.6, 0.);
                } else {
                    Self::attach(s, id, d, r, kind, 1.5);
                }
                self.count += 1;
            }
        }
    }
    fn attach(s: &mut SimWorld, id: usize, d: f32, r: f32, kind: usize, width: f32) {
        match kind {
            0 => s.attach_circle(id, 0., 0., r, d, 0.6, 0.),
            1 => s.attach_capsule(id, -r, 0., r, 0., 0.5 * r, d, 0.6, 0.),
            2 => s.attach_box(id, width * r, 0.5 * r, 0., 0., 0., d, 0.6, 0.),
            _ => s.attach_rounded_box(id, r, 0.5 * r, 0.25 * r, d, 0.6, 0.),
        }
    }
    fn drop_batch(&mut self, s: &mut SimWorld) {
        let rng = &mut self.rng;
        for _ in 0..20.min(200 - self.count) {
            let id = s.add_body(
                rng.range(-8., 8.),
                rng.range(12., 16.),
                rng.range(-PI, PI),
                2,
            );
            let d = [0.5, 1., 1.5, 3.][rng.int() % 4];
            let kind = rng.int() % 5;
            let r = rng.range(0.25, 0.6);
            if kind == 4 {
                let e = 1.5 * r;
                let points: Vec<_> = (0..3 + rng.int() % 6)
                    .map(|_| Vec2 {
                        x: rng.range(-e, e),
                        y: rng.range(-e, e),
                    })
                    .collect();
                if box2d_rust::hull::compute_hull(&points).count == 0 {
                    s.attach_box(id, e, e, 0., 0., 0., d, 0.6, 0.);
                } else {
                    let vertices: Vec<_> = points.iter().flat_map(|v| [v.x, v.y]).collect();
                    s.attach_polygon(id, &vertices, 0., d, 0.6, 0.);
                }
            } else {
                Self::attach(s, id, d, r, kind, 2.);
            }
            self.count += 1;
        }
    }
}
impl Controls for Tank {
    fn water(&self) -> Option<[f32; 3]> {
        let w = if self.bench { 100. } else { 10. };
        Some([
            w,
            self.params[0] + w * self.slope,
            self.params[0] - w * self.slope,
        ])
    }
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        if self.bench {
            return vec![];
        }
        let mut rows: Vec<_> = ["Level", "Density", "Current", "Linear drag", "Angular drag"]
            .into_iter()
            .zip(self.params)
            .map(|(k, v)| (format!("{k}   {v:.2}"), false))
            .collect();
        rows.push((format!("Drop   {} / 200", self.count), false));
        rows
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i == 5 {
            self.drop_batch(s);
            return false;
        }
        self.params[i] = match i {
            0 => 12. * t,
            2 => 10. * t - 5.,
            _ => 5. * t,
        };
        self.wake |= i < 3;
        true
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], frame: u64, _: &mut Vec<[f32; 4]>) {
        let [level, density, current, linear, angular] = self.params;
        let wave = compute_cos_sin(0.5 * (frame as f32 / s.hertz()));
        let tilt = compute_cos_sin(if self.bench { 0.04 * wave.sine } else { 0. });
        self.slope = -tilt.sine / tilt.cosine;
        s.buoyancy_plane(
            level,
            density,
            current,
            linear,
            angular,
            -tilt.sine,
            tilt.cosine,
            self.wake,
        );
        self.wake = self.bench;
    }
}

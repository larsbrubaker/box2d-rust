//! Filtered ray, swept circle, and AABB benchmarks.
use super::{Controls, Instant, SimWorld, DEBUG};
use crate::fluids::Random;
struct Paddle {
    body: usize,
    x: f32,
}
struct Field {
    rows: usize,
    cols: usize,
    fill: f32,
    grid: f32,
    ratio: f32,
    top: bool,
}
pub struct Batch {
    field: Field,
    paddle: Option<Paddle>,
    mode: usize,
    draw: usize,
    rays: Vec<[f32; 4]>,
    totals: [usize; 3],
    best: f64,
    build: f64,
    summary: String,
    lines: Vec<[f32; 4]>,
}
impl Batch {
    fn empty() -> Self {
        let n = if DEBUG { 100 } else { 1000 };
        Self {
            field: Field {
                rows: n,
                cols: n,
                fill: 0.1,
                grid: 1.,
                ratio: 5.,
                top: false,
            },
            paddle: None,
            mode: 1,
            draw: 0,
            rays: vec![],
            totals: [0; 3],
            best: f64::INFINITY,
            build: 0.,
            summary: String::new(),
            lines: vec![],
        }
    }
    pub fn mixed(s: &mut SimWorld) -> Self {
        let mut a = Self::empty();
        let mut state = 1234u32;
        let mut rand = |lo: f32, hi: f32| {
            state = state.wrapping_mul(1664525).wrapping_add(1013904223);
            lo + (hi - lo) * ((state >> 8) as f32 / 16777216.)
        };
        let n = if DEBUG { 100 } else { 500 };
        let extent = n as f32;
        let (px, py) = (0.4 * extent, 0.3 * extent);
        for i in 0..n {
            for j in 0..n {
                let (x, y) = (j as f32, i as f32);
                let fill = rand(0., 1.);
                let ratio = rand(1., 5.);
                let w = rand(0.05, 0.25);
                let horizontal = rand(0., 1.) > 0.5;
                let cat = rand(0., 2.999) as u32;
                if fill > 0.1
                    || ((px - 10.0..=px + 50.).contains(&x) && (py - 10.0..=py + 60.).contains(&y))
                {
                    continue;
                }
                let b = s.add_body(x, y, 0., 0);
                let (hx, hy) = if horizontal {
                    (ratio * w, w)
                } else {
                    (w, ratio * w)
                };
                s.attach_box_filter(b, hx, hy, 1., 1 << cat, u32::MAX);
            }
        }
        s.add_segment(px - 10., py, px + 50., py);
        for j in 0..8 {
            s.add_sensor_box(px + 4. * j as f32, py + 2., 2., 2.);
        }
        let (rows, cols) = if DEBUG { (25, 20) } else { (50, 40) };
        for i in 0..rows {
            for j in 0..cols {
                let b = s.add_body(px + 0.55 * j as f32, py + 1. + 0.55 * i as f32, 0., 2);
                s.attach_box(b, 0.25, 0.25, 0., 0., 0., 1., 0.6, 0.);
            }
        }
        let b = s.add_body(px - 5., py + 1.2, 0., 1);
        s.set_linear_velocity(b, 5., 0.);
        s.attach_box(b, 1., 1., 0., 0., 0., 1., 0.6, 0.);
        a.paddle = Some(Paddle { body: b, x: px });
        a.rays = Self::rays(if DEBUG { 100 } else { 1000 }, || rand(0., extent));
        a
    }
    fn rays(n: usize, mut f: impl FnMut() -> f32) -> Vec<[f32; 4]> {
        (0..n)
            .map(|_| {
                let (x, y) = (f(), f());
                [x, y, f() - x, f() - y]
            })
            .collect()
    }
    pub fn cast(s: &mut SimWorld) -> Self {
        let mut a = Self::empty();
        let mut r = Random(1234);
        a.rays = Self::rays(if DEBUG { 100 } else { 10000 }, || {
            r.range(0., a.field.rows as f32)
        });
        a.rebuild(s);
        a
    }
    fn rebuild(&mut self, s: &mut SimWorld) {
        s.rebuild_scene(-10.);
        let start = Instant::now();
        let mut r = Random(1234);
        let f = &self.field;
        let mut y = 0.;
        for _ in 0..f.rows {
            let mut x = 0.;
            for _ in 0..f.cols {
                if r.range(0., 1.) <= f.fill {
                    let b = s.add_body(x, y, 0., 0);
                    let ratio = r.range(1., f.ratio);
                    let w = r.range(0.05, 0.25);
                    let (hx, hy) = if r.range(-1., 1.) > 0. {
                        (ratio * w, w)
                    } else {
                        (w, ratio * w)
                    };
                    let cat = r.int() % 3;
                    s.attach_box_category_color(
                        b,
                        hx,
                        hy,
                        1 << cat,
                        [0x30aebf, 0xffee8c, 0x8cc924][cat],
                    );
                }
                x += f.grid;
            }
            y += f.grid;
        }
        if f.top {
            s.rebuild_static_tree();
        }
        self.build = start.elapsed().as_secs_f64() * 1000.;
        self.best = f64::INFINITY;
    }
    fn run(&mut self, s: &mut SimWorld) {
        let start = Instant::now();
        if let Some(p) = &self.paddle {
            let x = s.body_world_point(p.body, 0., 0.)[0];
            if x > p.x + 30. {
                s.set_linear_velocity(p.body, -5., 0.);
            } else if x < p.x - 5. {
                s.set_linear_velocity(p.body, 5., 0.);
            }
            self.totals = [0; 3];
            for mask in [u32::MAX, 1] {
                for kind in 0..3 {
                    let counts = s.query_batch(&self.rays, kind, mask, usize::MAX);
                    for (total, n) in self.totals.iter_mut().zip(counts) {
                        *total += n;
                    }
                }
            }
        } else {
            self.totals = s.query_batch(&self.rays, self.mode, 1, 32);
        }
        let ms = start.elapsed().as_secs_f64() * 1000.;
        self.best = self.best.min(ms);
        let n = self.rays.len();
        self.summary = if self.paddle.is_some() {
            format!(
                "{n} per kind and filter    {ms:.2} ms    Best {:.2} ms",
                self.best
            )
        } else {
            format!(
                "Build {:.2} ms    {ms:.2} ms    Best {:.2} ms    {:.2} us/query",
                self.build,
                self.best,
                self.best * 1000. / n as f64
            )
        };
    }
}
impl Controls for Batch {
    fn details(&self) -> &str {
        &self.summary
    }
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        if self.paddle.is_some() {
            return vec![(format!("Draw    {}", self.draw), false)];
        }
        let f = &self.field;
        vec![
            (
                format!("Query    {}", ["Ray", "Circle", "Overlap"][self.mode]),
                false,
            ),
            (format!("Rows    {}", f.rows), false),
            (format!("Columns    {}", f.cols), false),
            (format!("Fill    {:.2}", f.fill), false),
            (format!("Grid    {:.2}", f.grid), false),
            (format!("Ratio    {:.2}", f.ratio), false),
            ("Top down".into(), f.top),
            ("Draw next".into(), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if self.paddle.is_some() {
            self.draw = ((self.rays.len() - 1) as f32 * t).round() as usize;
            return true;
        }
        let f = &mut self.field;
        match i {
            0 => self.mode = (self.mode + 1) % 3,
            1 => f.rows = (1000. * t).round() as usize,
            2 => f.cols = (1000. * t).round() as usize,
            3 => f.fill = t,
            4 => f.grid = ((0.5 + 1.5 * t) * 100.).round_ties_even() / 100.,
            5 => f.ratio = 1. + 9. * t,
            6 => f.top = !f.top,
            _ => {
                self.draw = (self.draw + 1) % self.rays.len();
                return false;
            }
        }
        self.rebuild(s);
        (1..=5).contains(&i)
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        if self.paddle.is_some() {
            self.run(s);
        }
    }
    fn after_step(
        &mut self,
        s: &mut SimWorld,
        _: i32,
        info: &mut String,
        points: &mut Vec<[f32; 2]>,
    ) {
        let mixed = self.paddle.is_some();
        if !mixed {
            self.run(s);
        }
        let [hits, nodes, leaves] = self.totals;
        *info = format!("{hits} hits    {nodes} node visits    {leaves} leaf visits");
        let [x, y, dx, dy] = self.rays[self.draw];
        self.lines.clear();
        points.clear();
        if mixed || self.mode != 2 {
            self.lines.push([x, y, x + dx, y + dy]);
            points.extend([[x, y], [x + dx, y + dy]]);
        }
        if mixed || self.mode == 2 {
            let (a, b, u, v) = (x - 5., y - 5., x + 5., y + 5.);
            self.lines
                .extend([[a, b, u, b], [u, b, u, v], [u, v, a, v], [a, v, a, b]]);
        }
        if mixed {
            return;
        }
        match self.mode {
            0 => {
                let r = s.cast_ray_closest_mask(x, y, dx, dy, 1);
                if r[0] > 0. {
                    points.push([r[1], r[2]]);
                }
            }
            1 => {
                let r = s.cast_circle_closest_mask(x, y, 0.1, dx, dy, 1);
                if r[0] > 0. {
                    points.push([r[1], r[2]]);
                    let (u, v) = (x + dx * r[3], y + dy * r[3]);
                    let mut p = [u + 0.1, v];
                    for j in 1..=24 {
                        let (sn, cs) = (std::f32::consts::TAU * j as f32 / 24.).sin_cos();
                        let q = [u + 0.1 * cs, v + 0.1 * sn];
                        self.lines.push([p[0], p[1], q[0], q[1]]);
                        p = q;
                    }
                }
            }
            _ => points.extend_from_slice(
                s.overlap_aabb_centers_mask(x, y, 5., 5., 1)[3..]
                    .as_chunks::<2>()
                    .0,
            ),
        }
    }
    fn overlay(&self, l: &mut Vec<[f32; 4]>) {
        l.clone_from(&self.lines);
    }
}
#[test]
fn query_oracle() {
    let mut s = SimWorld::new(-10.);
    let mut a = Batch::mixed(&mut s);
    let (bodies, hits) = if DEBUG { (1105, 2044) } else { (26595, 21107) };
    assert_eq!(s.body_count(), bodies);
    // StepQueries in shared/benchmarks.c, FP contraction off. The first
    // step rebuilds the dynamic tree and changes subsequent visit counts.
    for frame in 0..5 {
        a.run(&mut s);
        let (nodes, leaves) = match (DEBUG, frame) {
            (true, 0) if cfg!(feature = "double-precision") => (12253, 2209),
            (true, _) if cfg!(feature = "double-precision") => (12260, 2215),
            (false, _) if cfg!(feature = "double-precision") => (
                if frame == 0 { 257286 } else { 257169 },
                [23198, 23191, 23189, 23191, 23192][frame],
            ),
            (true, 0) => (12275, 2201),
            (true, _) => (12282, 2207),
            (false, 0) => (257233, 23172),
            (false, 4) => (257116, 23166),
            (false, _) => (257116, 23165),
        };
        assert_eq!(a.totals, [hits, nodes, leaves]);
        s.step(1. / 60., 4);
    }
}

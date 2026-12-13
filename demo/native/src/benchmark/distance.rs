use super::{Controls, Instant, SimWorld, DEBUG};
use crate::fluids::Random;
use box2d_rust::{
    distance::{make_proxy, shape_distance, DistanceInput, SimplexCache},
    hull::compute_hull,
    math_functions::{
        inv_mul_transforms, make_rot, rotate_vector, transform_point, Transform, Vec2, PI,
        TRANSFORM_IDENTITY,
    },
};

pub struct Distances {
    pairs: Vec<[Transform; 2]>,
    input: DistanceInput,
    draw: usize,
    best: f64,
    summary: String,
    lines: [[f32; 4]; 2],
}
impl Distances {
    pub fn new(s: &mut SimWorld) -> Self {
        let mut pts = [Vec2 { x: 0.5, y: 0. }; 8];
        let q = make_rot(2. * PI / 8.);
        for i in 1..8 {
            pts[i] = rotate_vector(q, pts[i - 1]);
        }
        let hull = compute_hull(&pts);
        let vertices = &hull.points[..hull.count as usize];
        let input = DistanceInput {
            proxy_a: make_proxy(vertices, 0.),
            proxy_b: make_proxy(vertices, 0.1),
            transform: TRANSFORM_IDENTITY,
            use_radii: true,
        };
        let mut rng = Random(42);
        let mut xf = |a, b| Transform {
            p: Vec2 {
                x: rng.range(a, b),
                y: rng.range(a, b),
            },
            q: make_rot(rng.range(-PI, PI)),
        };
        let pairs: Vec<_> = (0..if DEBUG { 100 } else { 10000 })
            .map(|_| [xf(-0.1, 0.1), xf(0.25, 2.)])
            .collect();
        let points: Vec<_> = pts.iter().flat_map(|v| [v.x, v.y]).collect();
        for (t, r) in pairs[0].iter().zip([0., 0.1]) {
            let b = s.add_body(t.p.x, t.p.y, 0., 1);
            s.attach_polygon(b, &points, r, 1., 0.6, 0.);
        }
        Self {
            pairs,
            input,
            draw: 0,
            best: f64::INFINITY,
            summary: String::new(),
            lines: [[0.; 4]; 2],
        }
    }
}
impl Controls for Distances {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![(format!("Draw index   {}", self.draw), false)]
    }
    fn adjust(&mut self, _: &mut SimWorld, _: usize, t: f32) -> bool {
        self.draw = ((self.pairs.len() - 1) as f32 * t).round() as usize;
        true
    }
    fn details(&self) -> &str {
        &self.summary
    }
    fn after_step(
        &mut self,
        s: &mut SimWorld,
        _: i32,
        info: &mut String,
        points: &mut Vec<[f32; 2]>,
    ) {
        let start = Instant::now();
        let mut iterations = 0;
        let mut result = Default::default();
        for (i, &[a, b]) in self.pairs.iter().enumerate() {
            self.input.transform = inv_mul_transforms(a, b);
            let output = shape_distance(&self.input, &mut SimplexCache::default(), None);
            iterations += output.iterations;
            if i == self.draw {
                result = output;
            }
        }
        self.best = self.best.min(start.elapsed().as_secs_f64() * 1000.);
        let n = self.pairs.len();
        self.summary = format!(
            "{n} pairs    Best {:.3} ms    {:.2} us/pair",
            self.best,
            self.best * 1000. / n as f64
        );
        *info = format!(
            "Distance {:.6}    Average iterations {:.2}",
            result.distance,
            iterations as f32 / n as f32
        );
        let pair = self.pairs[self.draw];
        for (i, t) in pair.into_iter().enumerate() {
            s.set_transform(
                i,
                t.p.x,
                t.p.y,
                box2d_rust::math_functions::rot_get_angle(t.q),
            );
        }
        let a = transform_point(pair[0], result.point_a);
        let b = transform_point(pair[0], result.point_b);
        let normal = rotate_vector(pair[0].q, result.normal);
        self.lines = [
            [a.x, a.y, b.x, b.y],
            [a.x, a.y, a.x + 0.5 * normal.x, a.y + 0.5 * normal.y],
        ];
        points.clear();
        points.extend([[a.x, a.y], [b.x, b.y]]);
    }
    fn overlay(&self, lines: &mut Vec<[f32; 4]>) {
        lines.clear();
        lines.extend(self.lines);
    }
}

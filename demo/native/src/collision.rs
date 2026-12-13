//! Interactive geometry queries in sample_collision.cpp. These examples
//! operate on shape proxies directly, outside a simulated world.
mod manifolds;
pub mod world;
use box2d_rust::{
    distance::{
        make_proxy, shape_cast, shape_distance, DistanceInput, ShapeCastPairInput, ShapeProxy,
        Simplex, SimplexCache,
    },
    geometry::{make_box, make_polygon},
    hull::compute_hull,
    math_functions::{
        add, make_rot, mul_add, sub, transform_point, Transform, Vec2, PI, TRANSFORM_IDENTITY,
    },
};
use box2d_wasm::{collision_ray_cast_shapes, collision_time_of_impact};
const GREEN: u32 = 0x16ab78;
const BLUE: u32 = 0x328bdc;
const RED: u32 = 0xe34468;
const PLUM: u32 = 0x9b59df;
const GOLD: u32 = 0xf1a333;

fn v(x: f32, y: f32) -> Vec2 {
    Vec2 { x, y }
}
#[derive(Clone, Copy)]
enum Drag {
    Move(Vec2),
    Rotate(f32),
    Ray,
    Sweep,
}
#[derive(Default)]
pub struct Diagram {
    pub shapes: Vec<(Vec<Vec2>, f32, u32)>,
    pub labels: Vec<(Vec2, String)>,
    pub info: String,
}
impl Diagram {
    fn shape(&mut self, points: &[Vec2], xf: Transform, r: f32, color: u32, indices: bool) {
        let points: Vec<_> = points.iter().map(|&p| transform_point(xf, p)).collect();
        if indices {
            for (i, p) in points.iter().enumerate() {
                self.labels.push((*p, i.to_string()));
            }
        }
        self.shapes.push((points, r, color));
    }
    fn line(&mut self, a: Vec2, b: Vec2, c: u32) {
        self.shapes.push((vec![a, b], 0., c));
    }
    fn dot(&mut self, a: Vec2, c: u32) {
        self.shapes.push((vec![a], 0., c));
    }
}

pub struct Query {
    manifold: manifolds::Settings,
    name: &'static str,
    pos: Vec2,
    angle: f32,
    start: Vec2,
    end: Vec2,
    translation: Vec2,
    types: [usize; 2],
    radius: [f32; 2],
    indices: bool,
    option: bool,
    simplex: bool,
    index: usize,
    count: usize,
    cache: SimplexCache,
    drag: Option<(Vec2, Drag)>,
    pub slider: Option<usize>,
}
impl Query {
    pub fn new(name: &'static str) -> Self {
        let cast = name == "Shape Cast";
        let mut manifold = manifolds::Settings::default();
        if name == "Manifold" {
            manifold.round = 0.1;
            manifold.flags[4] = true;
        }
        Self {
            name,
            manifold,
            pos: match name {
                "Manifold" => v(0.17, 1.12),
                "Smooth Manifold" => v(0., 20.),
                "Shape Cast" => v(-0.6, 0.),
                _ => v(0., 0.),
            },
            angle: 0.,
            start: v(0., 30.),
            end: v(0., 0.),
            translation: v(2., 0.),
            types: [3, if cast { 0 } else { 3 }],
            radius: [0., if cast { 0.2 } else { 0. }],
            indices: false,
            option: false,
            simplex: false,
            index: 0,
            count: 0,
            cache: SimplexCache::default(),
            drag: None,
            slider: None,
        }
    }
    pub fn down(&mut self, [x, y]: [f32; 2], shift: bool, ctrl: bool) {
        let origin = v(x, y);
        let drag = match self.name {
            "Time of Impact" => return,
            "Ray Cast" if ctrl => Drag::Rotate(self.angle),
            "Ray Cast" if shift => Drag::Move(self.pos),
            "Ray Cast" => {
                self.start = origin;
                Drag::Ray
            }
            "Shape Cast" if ctrl => Drag::Sweep,
            _ if shift => Drag::Rotate(self.angle),
            _ => Drag::Move(self.pos),
        };
        self.drag = Some((origin, drag));
    }
    pub fn motion(&mut self, [x, y]: [f32; 2]) {
        let Some((start, mode)) = self.drag else {
            return;
        };
        let d = sub(v(x, y), start);
        match mode {
            Drag::Move(base) => {
                self.pos = mul_add(
                    base,
                    if self.name == "Smooth Manifold" {
                        1.
                    } else {
                        0.5
                    },
                    d,
                )
            }
            Drag::Rotate(base) => {
                self.angle =
                    (base + d.x * if self.name == "Ray Cast" { 0.5 } else { 1. }).clamp(-PI, PI)
            }
            Drag::Ray => self.end = v(x, y),
            Drag::Sweep => self.translation = d,
        }
    }
    pub fn up(&mut self) {
        self.drag = None;
        self.slider = None;
    }
    pub fn controls(&self) -> Vec<(usize, String, bool)> {
        if self.name.ends_with("Manifold") {
            return self.manifold_controls();
        }
        let mut rows = vec![];
        if self.name == "Time of Impact" {
            return rows;
        }
        if self.name != "Ray Cast" {
            for (i, label) in ["A", "B"].into_iter().enumerate() {
                let kind = ["Point", "Segment", "Triangle", "Box"][self.types[i]];
                rows.push((2 * i, format!("Shape {label}    {kind}  ›"), false));
                rows.push((
                    2 * i + 1,
                    format!("Radius {label}    {:.2}", self.radius[i]),
                    false,
                ));
            }
        }
        rows.extend([
            (4, format!("X offset    {:.2}", self.pos.x), false),
            (5, format!("Y offset    {:.2}", self.pos.y), false),
            (6, format!("Angle    {:.2}", self.angle), false),
        ]);
        if self.name == "Ray Cast" {
            rows.push((7, "Show fraction".into(), self.indices));
            rows.push((11, "Reset transform".into(), false));
        } else {
            rows.push((7, "Show indices".into(), self.indices));
            rows.push((
                8,
                if self.name == "Shape Cast" {
                    "Encroach"
                } else {
                    "Use cache"
                }
                .into(),
                self.option,
            ));
            if self.name == "Shape Distance" {
                rows.push((9, "Draw simplex".into(), self.simplex));
                if self.simplex {
                    rows.push((
                        10,
                        format!("Index    {} / {}", self.index, self.count.saturating_sub(1)),
                        false,
                    ));
                }
            }
        }
        rows
    }
    pub fn adjust(&mut self, i: usize, t: f32) {
        let f = t.clamp(0., 1.);
        self.slider = matches!(i, 1 | 3..=6 | 10 | 18).then_some(i);
        let hundredths = |x: f32| (100. * x).round_ties_even() / 100.;
        match i {
            0 | 2 => {
                self.types[i / 2] = (self.types[i / 2] + 1) % 4;
                self.cache.count = 0;
            }
            1 | 3 => self.radius[i / 2] = hundredths(0.5 * f),
            4 => self.pos.x = hundredths(4. * f - 2.),
            5 => self.pos.y = hundredths(4. * f - 2.),
            6 => self.angle = hundredths(PI * (2. * f - 1.)),
            7 => self.indices = !self.indices,
            8 => self.option = !self.option,
            9 => {
                self.simplex = !self.simplex;
                self.index = 0;
            }
            10 => self.index = (f * self.count.saturating_sub(1) as f32).round() as usize,
            11 => {
                self.pos = v(0., 0.);
                self.angle = 0.;
            }
            12..=17 => self.manifold.flags[i - 12] ^= true,
            18 => self.manifold.round = (4. * f).round_ties_even() / 10.,
            _ => unreachable!(),
        }
    }
    pub fn diagram(&mut self) -> Diagram {
        let mut d = Diagram {
            shapes: vec![],
            labels: vec![],
            info: String::new(),
        };
        match self.name {
            "Manifold" => self.manifolds(&mut d),
            "Smooth Manifold" => self.smooth(&mut d),
            "Time of Impact" => Self::toi(&mut d),
            "Ray Cast" => self.ray(&mut d),
            "Shape Cast" => self.pair(&mut d, true),
            _ => self.pair(&mut d, false),
        }
        d
    }
    fn toi(d: &mut Diagram) {
        let q = collision_time_of_impact();
        d.info = format!("TOI {:.6}", q[1]);
        if q[0] == 3. {
            d.info += &format!("    Distance {:.6}", q[2]);
        }
        d.shape(
            &make_box(0.25, 0.25).vertices[..4],
            Transform {
                p: v(-16., 45.),
                ..TRANSFORM_IDENTITY
            },
            0.,
            0x8995ac,
            false,
        );
        for (i, r, c) in [(7, 0.03, GREEN), (11, 0., GOLD), (15, 0.03, RED)] {
            let p = v(q[i + 2], q[i + 3]);
            let axis = v(-q[i + 1], q[i]);
            d.shapes.push((
                vec![mul_add(p, -0.125, axis), mul_add(p, 0.125, axis)],
                r,
                c,
            ));
        }
    }
    fn ray(&self, d: &mut Diagram) {
        let a = self.start;
        let b = self.end;
        let hits =
            collision_ray_cast_shapes(self.pos.x, self.pos.y, self.angle, a.x, a.y, b.x, b.y);
        for i in 0..5 {
            let xf = Transform {
                p: add(self.pos, v(-20. + 10. * i as f32, 20.)),
                q: make_rot(self.angle),
            };
            match i {
                0 => d.shape(&[v(0., 0.)], xf, 2., GOLD, false),
                1 => d.shape(&[v(-1., 1.), v(1., -1.)], xf, 1.5, GOLD, false),
                2 => d.shape(&make_box(2., 2.).vertices[..4], xf, 0., GOLD, false),
                3 => d.shape(&[v(-2., 0.), v(2., 0.), v(2., 3.)], xf, 0., GOLD, false),
                _ => d.shape(&[v(-3., 0.), v(3., 0.)], xf, 0., GOLD, false),
            }
        }
        let hit = hits
            .as_chunks::<6>()
            .0
            .iter()
            .rev()
            .filter(|h| h[0] > 0.)
            .min_by(|a, b| a[1].total_cmp(&b[1]));
        if let Some(h) = hit {
            let point = v(h[2], h[3]);
            if h[1] > 0. {
                d.line(a, point, BLUE);
                d.dot(a, GREEN);
                d.line(point, add(point, v(h[4], h[5])), PLUM);
            }
            d.dot(point, RED);
            if self.indices {
                d.labels.push((point, format!("{:.2}", h[1])));
            }
        } else {
            d.line(a, b, BLUE);
            d.dot(a, GREEN);
            d.dot(b, RED);
        }
    }
    fn proxy(&self, i: usize, cast: bool) -> ShapeProxy {
        let r = self.radius[i];
        match self.types[i] {
            0 => make_proxy(&[v(0., 0.)], r),
            1 => make_proxy(&[v(if cast { 0. } else { -0.5 }, 0.), v(0.5, 0.)], r),
            2 => {
                let p = make_polygon(&compute_hull(&[v(-0.5, 0.), v(0.5, 0.), v(0., 1.)]), 0.);
                make_proxy(&p.vertices[..3], r)
            }
            _ => make_proxy(
                &make_box(if cast { 8.984375 } else { 0.5 }, 0.5).vertices[..4],
                r,
            ),
        }
    }
    fn pair(&mut self, d: &mut Diagram, cast: bool) {
        let proxy_a = self.proxy(0, cast);
        let proxy_b = self.proxy(1, cast);
        let mut transform = Transform {
            p: self.pos,
            q: make_rot(self.angle),
        };
        let b = &proxy_b.points[..proxy_b.count as usize];
        d.shape(
            &proxy_a.points[..proxy_a.count as usize],
            TRANSFORM_IDENTITY,
            self.radius[0],
            BLUE,
            self.indices,
        );
        d.shape(
            b,
            transform,
            self.radius[1],
            if cast { GREEN } else { GOLD },
            self.indices,
        );
        if cast {
            let hit = shape_cast(&ShapeCastPairInput {
                proxy_a,
                proxy_b,
                transform,
                translation_b: self.translation,
                max_fraction: 1.,
                can_encroach: self.option,
            });
            d.shape(
                b,
                Transform {
                    p: add(self.pos, self.translation),
                    ..transform
                },
                self.radius[1],
                RED,
                false,
            );
            transform.p = mul_add(
                self.pos,
                if hit.hit { hit.fraction } else { 1. },
                self.translation,
            );
            if hit.hit {
                d.shape(b, transform, self.radius[1], PLUM, false);
                d.dot(hit.point, GOLD);
                if hit.fraction > 0. {
                    d.line(hit.point, mul_add(hit.point, 0.5, hit.normal), GOLD);
                }
            }
            d.info = format!(
                "Hit {}    Iterations {}    Fraction {:.4}",
                hit.hit, hit.iterations, hit.fraction
            );
        }
        let input = DistanceInput {
            proxy_a,
            proxy_b,
            transform,
            use_radii: !cast && self.radius.iter().any(|&r| r > 0.),
        };
        if !self.option || cast {
            self.cache.count = 0;
        }
        let mut simplexes = [Simplex::default(); 20];
        let result = shape_distance(&input, &mut self.cache, Some(&mut simplexes));
        if cast {
            d.info += &format!("    Distance {:.4}", result.distance);
            return;
        }
        self.count = result.simplex_count as usize;
        self.index = self.index.min(self.count.saturating_sub(1));
        d.info = format!(
            "Distance {:.5}    Iterations {}",
            result.distance, result.iterations
        );
        if self.simplex && self.count > 0 {
            let s = simplexes[self.index];
            let mut a = v(0., 0.);
            let mut b = v(0., 0.);
            for (u, color) in [s.v1, s.v2, s.v3]
                .iter()
                .take(s.count as usize)
                .zip([RED, GREEN, BLUE])
            {
                d.dot(u.w_a, color);
                d.dot(u.w_b, color);
                a = mul_add(a, u.a, u.w_a);
                b = mul_add(b, u.a, u.w_b);
            }
            if self.index > 0 {
                d.line(a, b, PLUM);
                d.dot(a, PLUM);
                d.dot(b, PLUM);
            }
        } else {
            d.line(result.point_a, result.point_b, PLUM);
            d.dot(result.point_a, BLUE);
            d.dot(result.point_b, RED);
            d.line(
                result.point_a,
                mul_add(result.point_a, 0.5, result.normal),
                GOLD,
            );
        }
    }
}

#[test]
fn direct_distance_and_sweep() {
    let mut q = Query::new("Shape Distance");
    q.down([0., 0.], false, false);
    q.motion([4., 0.]);
    q.up();
    assert!(q.diagram().info.starts_with("Distance 1.00000"));
    q.adjust(1, 0.5);
    q.adjust(8, 0.);
    q.adjust(9, 0.);
    assert!(q.diagram().info.starts_with("Distance 0.75000"));
    for _ in 0..4 {
        q.adjust(0, 0.);
        for _ in 0..4 {
            q.adjust(2, 0.);
            q.diagram();
            q.adjust(10, 1.);
            assert!(!q.diagram().shapes.is_empty());
        }
    }
    let mut q = Query::new("Shape Cast");
    q.down([0., 0.], false, true);
    q.motion([0., -3.]);
    q.up();
    assert_eq!(q.translation, v(0., -3.));
    q.down([0., 0.], false, false);
    q.motion([0., 4.]);
    q.up();
    assert!(q.diagram().info.starts_with("Hit true"));
}

#[test]
fn ray_first_hit_and_modifiers() {
    let mut q = Query::new("Ray Cast");
    q.adjust(7, 0.);
    let d = q.diagram();
    assert_eq!(d.labels[0].1, "0.27");
    q.down([0., 0.], true, false);
    q.motion([4., 4.]);
    q.up();
    assert_eq!(q.pos, v(2., 2.));
    q.down([0., 0.], false, true);
    q.motion([-1., 0.]);
    q.up();
    assert_eq!(q.angle, -0.5);
    q.adjust(11, 0.);
    q.down([-25., 20.], false, false);
    q.motion([25., 20.]);
    q.up();
    assert_eq!(q.diagram().labels[0].1, "0.06");
    assert_eq!(Query::new("Time of Impact").diagram().shapes.len(), 4);
}

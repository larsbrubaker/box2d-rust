//! Cast World and Overlap World share a circular buffer of 64 bodies.
use super::*;
use box2d_rust::math_functions::rotate_vector;
use box2d_wasm::SimWorld;
use std::f32::consts::SQRT_2;

pub struct WorldQuery {
    overlap: bool,
    bodies: [Option<(usize, usize)>; 64],
    next: usize,
    seed: u32,
    start: Vec2,
    end: Vec2,
    angle: f32,
    drag: Option<(Vec2, bool, f32)>,
    pub simple: bool,
    pub kind: usize,
    pub mode: usize,
    pub radius: f32,
    pub sliding: bool,
    pub diagram: Diagram,
}
impl WorldQuery {
    pub fn new(s: &mut SimWorld, overlap: bool) -> Self {
        let mut w = Self {
            overlap,
            bodies: [None; 64],
            next: 0,
            seed: 12345,
            start: v(if overlap { 0. } else { -20. }, 10.),
            end: v(20., 10.),
            angle: 0.,
            drag: None,
            simple: false,
            kind: usize::from(overlap),
            mode: 1,
            radius: 0.5,
            sliding: false,
            diagram: Diagram::default(),
        };
        if overlap {
            for _ in 0..10 {
                w.create(s, 0);
            }
        }
        w.update(s, false);
        w
    }
    pub fn names(&self) -> &'static [&'static str] {
        if self.overlap {
            &[
                "Polygon 1",
                "Polygon 2",
                "Polygon 3",
                "Box",
                "Circle",
                "Capsule",
                "Segment",
            ]
        } else {
            &["Polygon", "Box", "Circle", "Capsule", "Segment", "Chain"]
        }
    }
    fn random(&mut self, a: f32, b: f32) -> f32 {
        let mut x = self.seed;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        self.seed = x;
        (b - a) * ((x & 32767) as f32 / 32767.) + a
    }
    fn create(&mut self, s: &mut SimWorld, index: usize) {
        let slot = self.next;
        if let Some((id, _)) = self.bodies[slot].take() {
            s.destroy_body(id);
        }
        let id = s.add_body(
            self.random(-20., 20.),
            self.random(0., 20.),
            self.random(-PI, PI),
            if self.overlap { 0 } else { (slot % 3) as i32 },
        );
        if !self.overlap && slot % 3 == 2 {
            s.set_gravity_scale(id, 0.);
        }
        let kind = if self.overlap {
            index
        } else if index == 0 {
            1 + slot % 2
        } else {
            index + 2
        };
        match kind {
            0 | 1 => {
                let x = if kind == 0 { 0.5 } else { 0.1 };
                s.attach_polygon(id, &[-x, 0., x, 0., 0., 1.5], 0., 1., 0.6, 0.);
            }
            2 => {
                let b = 1. / (2. + SQRT_2);
                let z = SQRT_2 * b;
                let a = z * 0.5;
                s.attach_polygon(
                    id,
                    &[
                        a,
                        0.,
                        0.5,
                        b,
                        0.5,
                        b + z,
                        a,
                        1.,
                        -a,
                        1.,
                        -0.5,
                        b + z,
                        -0.5,
                        b,
                        -a,
                        0.,
                    ],
                    0.,
                    1.,
                    0.6,
                    0.,
                );
            }
            3 => s.attach_box(id, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.),
            4 => s.attach_circle(id, 0., 0., 0.5, 1., 0.6, 0.),
            5 => s.attach_capsule(id, -0.5, 0., 0.5, 0., 0.25, 1., 0.6, 0.),
            6 => s.attach_segment(id, -1., 0., 1., 0.),
            _ => s.attach_chain(id, &[1., 0., -1., 0., -1., -1., 1., -1.], true),
        }
        self.bodies[slot] = Some((id, s.register_query_body(id, slot == 7)));
        self.next = (slot + 1) % 64;
    }
    pub fn act(&mut self, s: &mut SimWorld, i: usize, f: f32) {
        match i {
            0..=13 => {
                for _ in 0..if i.is_multiple_of(2) { 1 } else { 10 } {
                    self.create(s, i / 2);
                }
            }
            14 => {
                if let Some(entry) = self.bodies.iter_mut().find(|e| e.is_some()) {
                    s.destroy_body(entry.take().unwrap().0);
                }
            }
            15 => self.simple = !self.simple,
            16 => {
                self.kind = if self.overlap {
                    self.kind % 3 + 1
                } else {
                    (self.kind + 1) % 4
                }
            }
            17 => self.mode = (self.mode + 1) % 4,
            18 => {
                self.sliding = true;
                self.radius = 2. * f.clamp(0., 1.);
            }
            _ => unreachable!(),
        }
        self.update(s, false);
    }
    pub fn down(&mut self, [x, y]: [f32; 2], shift: bool) {
        self.drag = Some((v(x, y), shift, self.angle));
        if !shift {
            self.start = v(x, y);
            self.end = self.start;
        }
    }
    pub fn motion(&mut self, [x, y]: [f32; 2]) {
        if let Some((origin, rotate, a)) = self.drag {
            if rotate {
                self.angle = a + (x - origin.x);
            } else if self.overlap {
                self.start = v(x, y);
            } else {
                self.end = v(x, y);
            }
        }
    }
    pub fn active(&self) -> bool {
        self.drag.is_some()
    }
    pub fn up(&mut self) {
        self.drag = None;
        self.sliding = false;
    }
    pub fn update(&mut self, s: &mut SimWorld, destroy: bool) {
        let kind = if self.simple { 0 } else { self.kind };
        let a = self.start;
        let t = sub(self.end, a);
        let q = make_rot(self.angle);
        let mut pts = vec![];
        let mut radius = self.radius;
        match kind {
            1 => {
                pts.push(v(0., 0.));
                if self.overlap {
                    radius = 1.;
                }
            }
            2 => {
                let h = if self.overlap {
                    radius = 0.5;
                    1.
                } else {
                    0.25
                };
                pts.extend([v(-h, 0.), v(h, 0.)]);
            }
            3 => {
                let b = if self.overlap {
                    radius = 0.;
                    make_box(2., 0.5)
                } else {
                    make_box(0.125, 0.25)
                };
                pts.extend(&b.vertices[..4]);
            }
            _ => {}
        }
        let flat: Vec<_> = pts
            .iter()
            .flat_map(|&p| {
                let u = rotate_vector(q, p);
                [u.x, u.y]
            })
            .collect();
        let d = &mut self.diagram;
        d.shapes.clear();
        d.labels.clear();
        if let Some((id, _)) = self.bodies[7] {
            let p = s.body_world_point(id, 0., 0.);
            d.labels.push((v(p[0] - 0.2, p[1]), "skip".into()));
        }
        if self.overlap {
            d.shape(&pts, Transform { p: a, q }, radius, BLUE, false);
            let hits = s.overlap_shape_hits(a.x, a.y, &flat, radius);
            d.info = format!("{} overlaps    Shape 7 is ignored", hits.len());
            if destroy {
                for hit in hits {
                    if let Some(slot) = self
                        .bodies
                        .iter_mut()
                        .find(|s| s.is_some_and(|(_, i)| i == hit as usize))
                    {
                        s.destroy_body(slot.take().unwrap().0);
                    }
                }
            }
            return;
        }
        let hits = if self.simple {
            let r = s.cast_ray_closest(a.x, a.y, t.x, t.y);
            if r[0] > 0. {
                vec![1., r[5], r[1], r[2], r[3], r[4], 0.]
            } else {
                vec![0.]
            }
        } else if kind == 0 {
            s.cast_ray_hits(a.x, a.y, t.x, t.y, self.mode as i32)
        } else {
            s.cast_shape_hits(a.x, a.y, &flat, radius, t.x, t.y, self.mode as i32)
        };
        d.info = format!(
            "{} hits    {}",
            hits[0] as usize,
            if self.simple {
                "Simple ray includes shape 7"
            } else {
                "Shape 7 is ignored"
            }
        );
        d.dot(a, GREEN);
        if kind != 0 {
            d.shape(&pts, Transform { p: a, q }, radius, BLUE, false);
        }
        if hits[0] == 0. {
            d.line(a, self.end, BLUE);
            if kind != 0 {
                d.shape(&pts, Transform { p: self.end, q }, radius, RED, false);
            }
        }
        for (i, h) in hits[1..].as_chunks::<6>().0.iter().enumerate() {
            let p = v(h[1], h[2]);
            let end = mul_add(a, h[0], t);
            d.line(a, end, BLUE);
            if kind != 0 {
                d.shape(&pts, Transform { p: end, q }, radius, PLUM, false);
            }
            d.dot(p, RED);
            d.line(p, add(p, v(h[3], h[4])), GOLD);
            d.labels.push((p, format!("{i}   {:.2}", h[0])));
        }
    }
}

#[test]
fn query_slots_and_filters() {
    for overlap in [false, true] {
        let mut s = SimWorld::new(0.);
        let mut w = WorldQuery::new(&mut s, overlap);
        for i in 0..w.names().len() {
            w.act(&mut s, 2 * i + 1, 0.);
        }
        w.act(&mut s, 1, 0.);
        assert_eq!(w.bodies.iter().flatten().count(), 64);
        let (id, slot) = w.bodies[7].unwrap();
        assert_eq!(s.shape_get_user_data(slot), 1);
        let p = s.body_world_point(id, 0., 0.);
        w.down([p[0], p[1]], false);
        w.motion([p[0], p[1]]);
        w.update(&mut s, true);
        assert!(w.bodies[7].is_some());
        for i in 0..4 {
            w.act(&mut s, 16, 0.);
            w.act(&mut s, 17, 0.);
            w.motion([10., i as f32]);
            w.update(&mut s, true);
        }
        w.act(&mut s, 14, 0.);
        assert!(w.bodies[0].is_none());
    }
}

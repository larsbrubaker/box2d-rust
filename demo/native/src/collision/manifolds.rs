//! Manifold and Smooth Manifold from sample_collision.cpp.
// SPDX-FileCopyrightText: 2024 Erin Catto
// SPDX-License-Identifier: MIT
use super::*;
use box2d_rust::{
    collision::{Capsule, ChainSegment, Circle, LocalManifold, Polygon, Segment},
    geometry::{make_offset_box, make_rounded_box, make_square},
    manifold::*,
    math_functions::inv_mul_transforms,
};

#[derive(Default)]
pub(super) struct Settings {
    pub round: f32,
    pub flags: [bool; 6],
    caches: [SimplexCache; 4],
}

fn chain([ghost1, point1, point2, ghost2]: [Vec2; 4]) -> ChainSegment {
    ChainSegment {
        ghost1,
        ghost2,
        segment: Segment { point1, point2 },
        chain_id: -1,
    }
}

#[derive(Clone, Copy)]
enum Shape {
    Ball(Circle),
    Cap(Capsule),
    Edge(Segment),
    Poly(Polygon),
    Chain(ChainSegment),
}
use Shape::*;

impl Shape {
    fn draw(self, d: &mut Diagram, t: Transform, c: u32) {
        match self {
            Ball(s) => d.shape(&[s.center], t, s.radius, c, false),
            Cap(s) => d.shape(&[s.center1, s.center2], t, s.radius, c, false),
            Edge(s) => d.shape(&[s.point1, s.point2], t, 0., c, false),
            Poly(s) => d.shape(&s.vertices[..s.count as usize], t, s.radius, c, false),
            Chain(s) => {
                d.shape(&[s.ghost1, s.segment.point1], t, 0., 0x8791aa, false);
                d.shape(&[s.segment.point2, s.ghost2], t, 0., 0x8791aa, false);
                Edge(s.segment).draw(d, t, c);
            }
        }
    }
    fn collide(self, b: Self, t: Transform, cache: &mut SimplexCache) -> LocalManifold {
        match (self, b) {
            (Ball(a), Ball(b)) => collide_circles(&a, &b, t),
            (Cap(a), Ball(b)) => collide_capsule_and_circle(&a, &b, t),
            (Edge(a), Ball(b)) => collide_segment_and_circle(&a, &b, t),
            (Poly(a), Ball(b)) => collide_polygon_and_circle(&a, &b, t),
            (Cap(a), Cap(b)) => collide_capsules(&a, &b, t),
            (Poly(a), Cap(b)) => collide_polygon_and_capsule(&a, &b, t),
            (Edge(a), Cap(b)) => collide_segment_and_capsule(&a, &b, t),
            (Edge(a), Poly(b)) => collide_segment_and_polygon(&a, &b, t),
            (Poly(a), Poly(b)) => collide_polygons(&a, &b, t),
            (Chain(a), Ball(b)) => collide_chain_segment_and_circle(&a, &b, t),
            (Chain(a), Poly(b)) => collide_chain_segment_and_polygon(&a, &b, t, cache),
            (Chain(a), Cap(b)) => collide_chain_segment_and_capsule(&a, &b, t, cache),
            _ => unreachable!(),
        }
    }
}
fn circle(r: f32) -> Shape {
    Ball(Circle {
        center: v(0., 0.),
        radius: r,
    })
}
fn cap(a: f32, b: f32, r: f32) -> Shape {
    Cap(Capsule {
        center1: v(a, 0.),
        center2: v(b, 0.),
        radius: r,
    })
}
fn rounded(r: f32) -> Shape {
    Poly(make_rounded_box(0.5 - r, 0.5 - r, r))
}
fn triangle(points: [Vec2; 3], r: f32) -> Shape {
    Poly(make_polygon(&compute_hull(&points), r))
}

impl Query {
    pub(super) fn manifold_controls(&self) -> Vec<(usize, String, bool)> {
        let smooth = self.name == "Smooth Manifold";
        let mut rows = vec![];
        let f = self.manifold.flags;
        if smooth {
            rows.push((
                17,
                if f[5] {
                    "Shape    Circle  ›"
                } else {
                    "Shape    Box  ›"
                }
                .into(),
                false,
            ));
        }
        rows.extend([
            (4, format!("X offset    {:.2}", self.pos.x), false),
            (5, format!("Y offset    {:.2}", self.pos.y), false),
            (6, format!("Angle    {:.2}", self.angle), false),
            (18, format!("Round    {:.2}", self.manifold.round), false),
        ]);
        for (i, key) in [
            "Show count",
            "Show IDs",
            "Show separation",
            "Show anchors",
            "Enable caching",
        ]
        .into_iter()
        .enumerate()
        {
            if !smooth || (1..=3).contains(&i) {
                rows.push((12 + i, key.into(), f[i]));
            }
        }
        rows.push((11, "Reset transform".into(), false));
        rows
    }
    fn contacts(&self, d: &mut Diagram, m: LocalManifold, o: Vec2) {
        let [count, ids, sep, anchors, _, _] = self.manifold.flags;
        if count {
            d.labels
                .push((mul_add(o, 0.5, self.pos), m.point_count.to_string()));
        }
        for p in &m.points[..m.point_count as usize] {
            let a = add(o, p.point);
            d.line(a, mul_add(a, 0.5, m.normal), PLUM);
            d.dot(
                a,
                if self.name == "Smooth Manifold" {
                    GREEN
                } else if anchors {
                    RED
                } else {
                    BLUE
                },
            );
            if ids {
                d.labels.push((a, format!("0x{:04x}", p.id)));
            }
            if sep {
                d.labels.push((
                    add(a, v(0., if ids { 0.65 } else { 0. })),
                    format!("{:.3}", p.separation),
                ));
            }
        }
    }
    pub(super) fn smooth(&self, d: &mut Diagram) {
        let t = Transform {
            p: self.pos,
            q: make_rot(self.angle),
        };
        let b = if self.manifold.flags[5] {
            circle(0.5)
        } else {
            rounded(self.manifold.round)
        };
        let points = smooth_points();
        b.draw(d, t, PLUM);
        for i in 0..36 {
            let s = chain([
                points[(i + 35) % 36],
                points[i],
                points[(i + 1) % 36],
                points[(i + 2) % 36],
            ]);
            Edge(s.segment).draw(d, TRANSFORM_IDENTITY, GOLD);
            d.dot(points[i], GOLD);
            self.contacts(
                d,
                Chain(s).collide(b, t, &mut SimplexCache::default()),
                v(0., 0.),
            );
        }
    }
    pub(super) fn manifolds(&mut self, d: &mut Diagram) {
        let r = self.manifold.round;
        if !self.manifold.flags[4] {
            self.manifold.caches.fill(SimplexCache::default());
        }
        let mut bx = make_square(0.5);
        bx.radius = r;
        let square = Poly(make_square(0.5));
        let capsule = cap(-0.5, 0.5, 0.25);
        let ball = circle(0.5);
        let edge = Edge(Segment {
            point1: v(-1., 0.),
            point2: v(1., 0.),
        });
        let rox = rounded(r);
        let wedge = triangle([v(-0.1, -0.5), v(0.1, -0.5), v(0., 0.5)], r);
        let a = Chain(chain([v(2., 1.), v(1., 1.), v(-1., 0.), v(-2., 0.)]));
        let b = Chain(chain([v(3., 1.), v(2., 1.), v(1., 1.), v(-1., 0.)]));
        let cases = [
            (ball, circle(1.)),
            (capsule, ball),
            (edge, ball),
            (Poly(bx), ball),
            (capsule, cap(0.25, 1., 0.1)),
            (
                Poly(make_offset_box(0.25, 1., v(1., -1.), make_rot(0.25 * PI))),
                cap(-0.4, -0.1, 0.1),
            ),
            (edge, capsule),
            (square, square),
            (Poly(make_box(2., 0.1)), Poly(make_square(0.25))),
            (square, rox),
            (rox, rox),
            (edge, rox),
            (wedge, wedge),
            (
                triangle(
                    [
                        v(0.17574084, 0.22493666),
                        v(-0.30129397, 0.1940214),
                        v(-0.105151534, -0.43215734),
                    ],
                    0.1587985,
                ),
                triangle(
                    [
                        v(-0.42788476, -0.22502822),
                        v(0.056657612, -0.12877285),
                        v(0.17662585, 0.33892334),
                    ],
                    0.20590076,
                ),
            ),
            (
                Poly(make_square(1.)),
                triangle([v(-0.05, 0.), v(0.05, 0.), v(0., 0.1)], 0.),
            ),
            (a, ball),
            (a, rox),
            (b, rox),
            (a, capsule),
            (b, capsule),
        ];
        for (i, (first, second)) in cases.into_iter().enumerate() {
            let o = if i < 14 {
                v(-10. + 4. * (i % 7) as f32, if i < 7 { -5. } else { 0. })
            } else {
                v([-10., -6., 2., 2., 10., 10.][i - 14], 5.)
            };
            let ta = Transform {
                p: o,
                ..TRANSFORM_IDENTITY
            };
            let tb = Transform {
                p: add(o, self.pos),
                q: make_rot(self.angle),
            };
            let xf = inv_mul_transforms(ta, tb);
            let mut scratch = SimplexCache::default();
            let cache = if i >= 16 {
                &mut self.manifold.caches[i - 16]
            } else {
                &mut scratch
            };
            let m = first.collide(second, xf, cache);
            first.draw(d, ta, GOLD);
            second.draw(d, tb, GREEN);
            self.contacts(d, m, o);
        }
    }
}

#[allow(clippy::excessive_precision)]
fn smooth_points() -> [Vec2; 36] {
    [
        v(-20.58325, 14.54175),
        v(-21.90625, 15.8645),
        v(-24.552, 17.1875),
        v(-27.198, 11.89575),
        v(-29.84375, 15.8645),
        v(-29.84375, 21.15625),
        v(-25.875, 23.802),
        v(-20.58325, 25.125),
        v(-25.875, 29.09375),
        v(-20.58325, 31.7395),
        v(-11.0089998, 23.2290001),
        v(-8.67700005, 21.15625),
        v(-6.03125, 21.15625),
        v(-7.35424995, 29.09375),
        v(-3.38549995, 29.09375),
        v(1.90625, 30.41675),
        v(5.875, 17.1875),
        v(11.16675, 25.125),
        v(9.84375, 29.09375),
        v(13.8125, 31.7395),
        v(21.75, 30.41675),
        v(28.3644981, 26.448),
        v(25.71875, 18.5105),
        v(24.3957481, 13.21875),
        v(17.78125, 11.89575),
        v(15.1355, 7.92700005),
        v(5.875, 9.25),
        v(1.90625, 11.89575),
        v(-3.25, 11.89575),
        v(-3.25, 9.9375),
        v(-4.70825005, 9.25),
        v(-8.67700005, 9.25),
        v(-11.323, 11.89575),
        v(-13.96875, 11.89575),
        v(-15.29175, 14.54175),
        v(-19.2605, 14.54175),
    ]
}

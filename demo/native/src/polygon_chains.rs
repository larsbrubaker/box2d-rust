//! Comparison of tiled polygons and welded chain loops from sample_continuous.cpp.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::{samples::Controls, SimWorld};
use box2d_rust::{
    chain_builder::{compute_chains, ChainStatus},
    collision::Polygon,
    constants::linear_slop,
    geometry::{make_offset_box, make_polygon},
    hull::compute_hull,
    math_functions::{
        add, distance, dot, left_perp, length, lerp, make_rot, mul_add, mul_sv, normalize, sub,
        Vec2, PI,
    },
};
fn v(x: f32, y: f32) -> Vec2 {
    Vec2 { x, y }
}
const NAMES: [&str; 14] = [
    "Sliding Box",
    "Misaligned Tiles",
    "Tilted Box",
    "Fast Landing",
    "Marble",
    "Slope Tiles",
    "Slope Triangles",
    "Tile Wall",
    "Cliff Pit",
    "Wall Slide",
    "Vehicle Crest",
    "Small Gaps",
    "Parabola Crates",
    "Tile Hole",
];
#[derive(Default)]
struct Terrain(Vec<Polygon>);
impl Terrain {
    fn rectangle(&mut self, x: f32, y: f32, r: f32, t: f32) {
        self.0.push(make_offset_box(
            (r - x) * 0.5,
            (t - y) * 0.5,
            v((x + r) * 0.5, (y + t) * 0.5),
            make_rot(0.),
        ));
    }
    fn block(&mut self, [x, y, r, t]: [f32; 4], nx: usize, ny: usize) {
        let w = (r - x) / nx as f32;
        let h = (t - y) / ny as f32;
        for i in 0..nx {
            for j in 0..ny {
                self.rectangle(
                    x + i as f32 * w,
                    y + j as f32 * h,
                    x + (i + 1) as f32 * w,
                    y + (j + 1) as f32 * h,
                );
            }
        }
    }
    fn floor(&mut self, x: f32, n: usize, w: f32, y: f32, step: f32) {
        for i in 0..n {
            let t = if i % 2 == 1 { y + step } else { y };
            self.rectangle(x + i as f32 * w, t - 0.5, x + (i + 1) as f32 * w, t);
        }
    }
    fn polygon(&mut self, p: &[Vec2]) {
        self.0.push(make_polygon(&compute_hull(p), 0.));
    }
    fn parabola(&mut self) -> Vec<Vec2> {
        let widths = [
            1., 1.3, 0.8, 1.15, 0.9, 1.25, 0.85, 1.1, 1.35, 0.95, 1.2, 0.8, 1.05, 1.3,
        ];
        let skews = [
            0.06, -0.08, 0.1, -0.05, 0.09, -0.1, 0.04, 0.12, -0.07, 0.08, -0.09, 0.05, -0.06, 0.1,
            -0.04,
        ];
        let sum: f32 = widths.iter().sum();
        let mut x = -3.5;
        let mut bottom = vec![];
        let mut top = vec![];
        let f = |x: f32| 0.125 * x * x;
        for (i, dx) in skews.into_iter().enumerate() {
            bottom.push(v(x, f(x)));
            top.push(v(x + dx, f(x + dx) + 0.4));
            if i < 14 {
                x += widths[i] * 7. / sum;
            }
        }
        for i in 0..14 {
            self.polygon(&[bottom[i], bottom[i + 1], top[i + 1], top[i]]);
        }
        for x in [-3.7, 3.7] {
            self.0
                .push(make_offset_box(0.1, 1., v(x, f(-3.5) + 1.), make_rot(0.)));
        }
        top
    }
}
#[derive(Default)]
struct Metrics {
    path: Vec<Vec2>,
    rest: f32,
    start: f32,
    end: f32,
    hop: f32,
    sink: f32,
    kick: f32,
    snags: u32,
    last: f32,
}
impl Metrics {
    fn flat(&mut self, a: Vec2, b: Vec2, rest: f32, start: f32, end: f32) {
        self.path = vec![a, b];
        self.rest = rest;
        self.start = start;
        self.end = end;
    }
    fn update(&mut self, p: Vec2, velocity: Vec2) -> String {
        if self.path.is_empty() {
            return format!("Position ({:.2}, {:.2})", p.x, p.y);
        }
        let (mut best, mut dist, mut progress, mut total) = (0, f32::MAX, 0., 0.);
        for (i, pair) in self.path.windows(2).enumerate() {
            let a = pair[0];
            let d = sub(pair[1], a);
            let len = length(d);
            let s = dot(sub(p, a), d) / (len * len);
            let sep = distance(p, mul_add(a, s.clamp(0., 1.), d));
            if sep < dist {
                best = i;
                dist = sep;
                progress = total + s * len;
            }
            total += len;
        }
        let a = self.path[best];
        let tangent = normalize(sub(self.path[best + 1], a));
        let n = left_perp(tangent);
        let h = dot(sub(p, a), n);
        let speed = dot(velocity, tangent);
        if (self.start..=self.end).contains(&progress) {
            self.hop = self.hop.max(h - self.rest);
            self.sink = self.sink.max(self.rest - h);
            self.kick = self.kick.max(dot(velocity, n));
            if self.last > 1. && speed < 0.9 * self.last {
                self.snags += 1;
            }
        }
        self.last = speed;
        format!(
            "{progress:.2}/{:.2}    Hop {:.4}   Sink {:.4}   Kick {:.3}   Snags {}",
            self.end, self.hop, self.sink, self.kick, self.snags
        )
    }
}
#[derive(Default)]
pub struct Comparison {
    scene: usize,
    chains: bool,
    weld: f32,
    speed: f32,
    gravity: f32,
    knob: f32,
    ids: Option<[usize; 2]>,
    push: f32,
    metrics: Metrics,
    summary: String,
}
impl Comparison {
    pub fn new(s: &mut SimWorld) -> Self {
        let mut a = Self {
            weld: linear_slop(),
            ..Self::default()
        };
        a.defaults();
        a.rebuild(s);
        a
    }
    fn defaults(&mut self) {
        self.speed = [
            10., 10., 10., 40., 25., 5., 5., 10., 10., 2., 8., 10., 6., 10.,
        ][self.scene];
        self.gravity = if self.scene == 4 { 2. } else { 1. };
        self.knob = match self.scene {
            1 => 0.001,
            2 => 10.,
            11 => 0.05,
            _ => 0.,
        };
    }
    fn rebuild(&mut self, s: &mut SimWorld) {
        if let Some(ids) = self.ids.take() {
            for id in ids {
                s.destroy_body(id);
            }
        }
        self.push = 0.;
        self.metrics = Metrics::default();
        let m = &mut self.metrics;
        let mut t = Terrain::default();
        let mut friction = 0.;
        let mut p = v(-22., 0.5);
        let mut vel = v(self.speed, 0.);
        let mut spin = 0.;
        let mut angle = 0.;
        match self.scene {
            0..=2 => {
                t.floor(
                    -24.,
                    24,
                    2.,
                    0.,
                    if self.scene == 1 { self.knob } else { 0. },
                );
                if self.scene == 2 {
                    angle = self.knob * PI / 180.;
                    let q = make_rot(angle);
                    p.y = 0.5 * (q.s.abs() + q.c);
                }
                m.flat(v(-22., 0.), v(24., 0.), p.y, 0.5, 40.);
            }
            3 => {
                t.floor(-24., 96, 0.5, 0., 0.);
                p.y = 3.;
                vel.y = -15.;
                m.flat(
                    v(-22., 0.),
                    v(24., 0.),
                    0.5,
                    0.3 * self.speed,
                    (3. * self.speed).min(40.),
                );
            }
            4 => {
                friction = 0.01;
                t.block([-10., -1., 10., 0.], 20, 1);
                p = v(-9.5, 0.2);
                m.flat(v(-6., 0.), v(10., 0.), 0.2, -3., 14.);
            }
            5 | 6 => {
                angle = -30. * PI / 180.;
                let down = v(angle.cos(), angle.sin());
                let origin = v(-13., 10.);
                let at = |i: i32| mul_add(origin, i as f32, down);
                for i in 0..30 {
                    let (a, b) = (at(i), at(i + 1));
                    if self.scene == 5 {
                        t.polygon(&[a, b, sub(b, v(0., 0.5)), sub(a, v(0., 0.5))]);
                    } else {
                        t.polygon(&[a, b, v(a.x, b.y)]);
                    }
                }
                p = mul_add(add(origin, down), 0.5, left_perp(down));
                vel = mul_sv(self.speed, down);
                m.flat(origin, at(30), 0.5, 1.5, 26.);
            }
            7 => {
                t.floor(-12., 12, 2., 0., 0.);
                t.block([2., 0., 3.5, 1.], 3, 4);
                p.x = -10.;
                self.push = 20.;
                m.flat(v(-10., 0.), v(12., 0.), 0.5, 0.5, 14.);
            }
            8 => {
                t.floor(-16., 6, 2., 0., 0.);
                t.block([-6., -3.5, -4., -0.5], 1, 6);
                t.block([-4., -3.5, 0., -3.], 2, 1);
                t.block([0., -3.5, 2., -0.5], 1, 6);
                t.floor(0., 8, 2., 0., 0.);
                p.x = -14.;
            }
            9 => {
                t.block([-4., 0., -3., 10.], 1, 20);
                t.block([-5., -0.5, 5., 0.], 5, 1);
                p = v(-2.5, 9.);
                vel = v(0., -self.speed);
                self.push = -20.;
                m.flat(v(-3., 9.), v(-3., 0.), 0.5, 0.3, 7.5);
            }
            10 => {
                let crest = v(-6., 0.);
                let foot = v(-6. + 2. / (20. * PI / 180.).tan(), -2.);
                t.floor(-20., 7, 2., 0., 0.);
                for i in 0..3 {
                    let a = lerp(crest, foot, i as f32 / 3.);
                    let b = lerp(crest, foot, (i + 1) as f32 / 3.);
                    t.polygon(&[a, b, v(b.x, -2.5), v(a.x, -2.5)]);
                }
                t.floor(foot.x, 10, 2., -2., 0.);
                p = v(-16., 0.4);
            }
            11 => {
                let mut x = -22.;
                for _ in 0..20 {
                    t.rectangle(x, -0.5, x + 2., 0.);
                    x += 2. + self.knob;
                }
                p.x = -20.;
                m.flat(v(-20., 0.), v(20., 0.), 0.5, 0.5, 30.);
            }
            12 => {
                friction = 1.;
                let top = t.parabola();
                let tangent = normalize(sub(top[1], top[0]));
                p = mul_add(lerp(top[0], top[1], 0.5), 0.25, left_perp(tangent));
                vel = mul_sv(self.speed, tangent);
                spin = -self.speed / 0.25;
                m.rest = 0.25;
                m.start = 0.5;
                m.end = top[..14].windows(2).map(|ab| distance(ab[0], ab[1])).sum();
                m.path = top;
            }
            _ => {
                for i in 0..20 {
                    for j in 0..8 {
                        if !(2..18).contains(&i) || !(2..6).contains(&j) {
                            t.rectangle(-10. + i as f32, j as f32, -9. + i as f32, j as f32 + 1.);
                        }
                    }
                }
                p = v(-7., 2.5);
                m.flat(v(-7., 2.), v(8., 2.), 0.5, 0.5, 13.);
            }
        }
        let id = s.add_body_ccd(p.x, p.y, 0., 2, self.gravity, self.scene == 4, false, false);
        s.set_motion_locks(id, false, false, !matches!(self.scene, 4..=6 | 10 | 12));
        s.set_linear_velocity(id, vel.x, vel.y);
        s.set_angular_velocity(id, spin);
        match self.scene {
            4 => s.attach_circle(id, 0., 0., 0.2, 1., 0.01, 0.1),
            10 => {
                for x in [-1.5, 1.5] {
                    s.attach_circle(id, x, 0., 0.4, 1., 0., 0.);
                }
                s.attach_box(id, 2., 0.3, 0., 0.9, 0., 0.2, 0., 0.);
            }
            12 => s.attach_circle(id, 0., 0., 0.25, 1., 0.6, 0.),
            _ => s.attach_box(
                id,
                0.5,
                0.5,
                0.,
                0.,
                angle,
                1.,
                if matches!(self.scene, 5 | 6) { 0.1 } else { 0. },
                0.,
            ),
        }
        let ground = s.add_body(0., 0., 0., 0);
        self.ids = Some([ground, id]);
        self.summary = format!("{} polygons", t.0.len());
        if self.chains {
            let result = compute_chains(&t.0, self.weld);
            let mut count = 0;
            for chain in &result.chains {
                count += chain.len();
                let pts: Vec<_> = chain.iter().flat_map(|p| [p.x, p.y]).collect();
                s.attach_chain_ex(ground, &pts, true, 0, 0, false, friction);
            }
            let warning = match result.status {
                ChainStatus::Success => "",
                ChainStatus::CornerTouch => "   Corner touch",
                ChainStatus::Overlap => "   Overlap",
            };
            self.summary.push_str(&format!(
                "   {} loops   {count} points{warning}",
                result.chains.len()
            ));
        } else {
            for poly in &t.0 {
                s.attach_terrain_polygon(ground, poly, friction);
            }
        }
    }
    fn knob_info(&self) -> (&'static str, f32) {
        match self.scene {
            1 => ("Step height", 0.05),
            2 => ("Tilt (deg)", 45.),
            11 => ("Gap", 0.2),
            _ => ("", 0.),
        }
    }
    fn fields(&self) -> Vec<usize> {
        (0..8)
            .filter(|&i| (i != 2 || self.chains) && (i != 5 || self.knob_info().1 > 0.))
            .collect()
    }
}
impl Controls for Comparison {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let labels = [
            NAMES[self.scene].into(),
            "Chains".into(),
            format!("Weld   {:.4}", self.weld),
            format!("Speed   {:.1}", self.speed),
            format!("Gravity   {:.1}", self.gravity),
            format!("{}   {:.4}", self.knob_info().0, self.knob),
            "Relaunch".into(),
            "Defaults".into(),
        ];
        self.fields()
            .into_iter()
            .map(|i| (labels[i].clone(), i == 1 && self.chains))
            .collect()
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        let field = self.fields()[i];
        match field {
            0 => {
                self.scene = (self.scene + 1) % 14;
                self.defaults();
            }
            1 => self.chains = !self.chains,
            2 => self.weld = (linear_slop() * 50f32.powf(t) * 10000.).round() / 10000.,
            3 => self.speed = (1000. * t).round() / 10.,
            4 => self.gravity = (100f32.powf(t) * 10.).round() / 10.,
            5 => self.knob = (self.knob_info().1 * t * 10000.).round() / 10000.,
            7 => self.defaults(),
            _ => (),
        }
        self.rebuild(s);
        matches!(field, 2..=5)
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        if self.push != 0. {
            let id = self.ids.unwrap()[1];
            s.apply_force_to_center(id, self.push * s.get_mass(id), 0., true);
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        let id = self.ids.unwrap()[1];
        let p = s.body_world_point(id, 0., 0.);
        let u = s.get_linear_velocity(id);
        *info = self.metrics.update(v(p[0], p[1]), v(u[0], u[1]));
    }
    fn details(&self) -> &str {
        &self.summary
    }
}

#[test]
fn all_chain_scenarios() {
    let mut s = SimWorld::new(-10.);
    let mut c = Comparison::new(&mut s);
    for scene in 0..14 {
        for chains in [false, true] {
            assert_eq!((c.scene, c.chains), (scene, chains));
            assert_eq!(s.body_count(), 2);
            if scene == 13 && chains {
                assert!(c.summary.contains("2 loops"), "{}", c.summary);
            }
            if scene == 6 && chains {
                assert!(c.summary.contains("Corner touch"));
            }
            for frame in 0..120 {
                c.before_step(&mut s, [false; 4], frame, &mut vec![]);
                s.step(super::DT, 4);
                c.after_step(&mut s, 4, &mut String::new(), &mut vec![]);
            }
            let p = s.body_world_point(c.ids.unwrap()[1], 0., 0.);
            assert!(p.iter().all(|x| x.is_finite()));
            if scene == 7 {
                if chains {
                    assert!((p[0] - 1.5).abs() < 0.02, "{p:?}");
                } else {
                    assert_eq!(
                        p[0],
                        if cfg!(feature = "double-precision") {
                            -6.4999294
                        } else {
                            -6.4999304
                        }
                    );
                }
            }
            c.adjust(&mut s, 1, 0.);
        }
        c.adjust(&mut s, 0, 0.);
    }
}

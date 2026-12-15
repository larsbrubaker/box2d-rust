//! Continuous / Wave Drop and Rough Wave Drop.
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::{samples::Controls, Key, SimWorld};
use box2d_rust::{
    constants::linear_slop,
    geometry::{make_box, make_rounded_box},
    math_functions::{
        compute_cos_sin, dot, left_perp, normalize, sub, transform_world_point, Vec2,
    },
};
use std::f32::consts::TAU;

pub struct Wave {
    rough: bool,
    amplitude: f32,
    collide: bool,
    kind: usize,
    auto: bool,
    seed: u32,
    requested: u32,
    editing: Option<String>,
    solo: [i32; 2],
    run: u32,
    frame: u64,
    failed: Option<String>,
    ground: Option<usize>,
    ids: Vec<(usize, usize)>,
    heights: Vec<f32>,
    w: f32,
    probes: Vec<Vec2>,
    radius: f32,
    bound: f32,
    deepest: Option<(usize, f32, u64)>,
}
impl Wave {
    pub fn new(s: &mut SimWorld, rough: bool) -> Self {
        Self::seeded(s, rough, 0)
    }
    pub(crate) fn seeded(s: &mut SimWorld, rough: bool, requested: u32) -> Self {
        let mut a = Self {
            rough,
            amplitude: if rough { 0.015 } else { 0.5 },
            collide: false,
            kind: 0,
            auto: false,
            seed: 0,
            requested,
            editing: None,
            solo: [-1; 2],
            run: 0,
            frame: 0,
            failed: None,
            ground: None,
            ids: vec![],
            heights: vec![],
            w: 1.,
            probes: vec![],
            radius: 0.,
            bound: 0.,
            deepest: None,
        };
        a.terrain(s);
        a.generate(s);
        a
    }
    fn terrain(&mut self, s: &mut SimWorld) {
        if let Some(old) = self.ground.take() {
            s.destroy_body(old);
        }
        let (n, w, f, g) = if self.rough {
            (640, 0.03125, 4.7, 5.9)
        } else {
            (40, 1., 0.1, 0.2)
        };
        self.w = w;
        let extent = 0.5 * n as f32 * w;
        self.heights = (0..=n)
            .map(|i| {
                self.amplitude
                    * compute_cos_sin(TAU * f * w * i as f32).sine
                    * compute_cos_sin(TAU * g * w * i as f32).sine
            })
            .collect();
        let mut pts = vec![];
        for i in (0..=n).rev() {
            pts.extend([-extent + i as f32 * w, self.heights[i]]);
        }
        pts.extend([-extent, -1., extent, -1.]);
        let ground = s.add_body(0., 0., 0., 0);
        s.attach_chain(ground, &pts, true);
        for x in [-extent, extent] {
            s.attach_box(ground, 0.1, 1., x, 1., 0., 1., 0.6, 0.);
        }
        self.ground = Some(ground);
    }
    fn generate(&mut self, s: &mut SimWorld) {
        for (_, id) in self.ids.drain(..) {
            s.destroy_body(id);
        }
        self.run += 1;
        self.frame = 0;
        self.deepest = None;
        self.failed = None;
        self.seed = if self.requested == 0 {
            (web_time::SystemTime::now()
                .duration_since(web_time::UNIX_EPOCH)
                .unwrap_or_default()
                .as_nanos() as u32)
                .max(1)
        } else {
            self.requested
        };
        let [x, y] = self.solo;
        let solo = (x >= 0 && y >= 0).then_some((32 * x + y) as usize);
        self.ids = s.wave_bodies(self.kind, self.collide, solo, self.seed);
        (self.probes, self.radius) = match self.kind {
            0 | 2 => {
                let p = if self.kind == 0 {
                    make_box(0.02, 0.2)
                } else {
                    make_rounded_box(0.03, 0.17, 0.02)
                };
                (p.vertices[..4].to_vec(), p.radius)
            }
            1 => (vec![Vec2 { x: 0., y: -0.2 }, Vec2 { x: 0., y: 0.2 }], 0.05),
            _ => (vec![Vec2::default()], 0.05),
        };
        self.bound = self.radius
            + self
                .probes
                .iter()
                .map(|v| dot(*v, *v).sqrt())
                .fold(0., f32::max);
    }
    fn distance(&self, p: Vec2) -> f32 {
        let n = self.heights.len() - 1;
        let origin = -0.5 * n as f32 * self.w;
        let i = (((p.x - origin) / self.w).floor() as usize).min(n - 1);
        let at = |j: usize| Vec2 {
            x: origin + j as f32 * self.w,
            y: self.heights[j],
        };
        let a = at(i);
        dot(normalize(left_perp(sub(at(i + 1), a))), sub(p, a))
    }
    fn measure(&mut self, s: &SimWorld) {
        self.frame += 1;
        for event in s.movement_events() {
            if !(1..=1024).contains(&event.user_data) {
                continue;
            }
            let index = event.user_data as usize - 1;
            let y = box2d_rust::math_functions::to_vec2(event.transform.p).y;
            if y - self.bound > self.amplitude {
                continue;
            }
            if y < -2. && self.failed.is_none() {
                self.failed = Some(format!("Tunnel ({}, {})", index / 32, index % 32));
                self.auto = false;
            }
            for probe in &self.probes {
                let p = transform_world_point(event.transform, *probe);
                let depth = self.radius
                    - self.distance(Vec2 {
                        x: p.x as f32,
                        y: p.y as f32,
                    });
                if self.deepest.is_none_or(|(_, d, _)| depth > d) {
                    self.deepest = Some((index, depth, self.frame));
                }
            }
        }
    }
}
impl Controls for Wave {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let seed = self
            .editing
            .as_ref()
            .map(|t| format!("{t}|"))
            .unwrap_or_else(|| self.requested.to_string());
        vec![
            (
                format!(
                    "Type   {}",
                    ["Box", "Capsule", "Rounded", "Circle"][self.kind]
                ),
                false,
            ),
            ("Rough".into(), self.rough),
            (format!("Amplitude   {:.3}", self.amplitude), false),
            ("Collide".into(), self.collide),
            (format!("Seed   {seed}"), self.editing.is_some()),
            (format!("Solo X    {}", self.solo[0]), false),
            (format!("Solo Y    {}", self.solo[1]), false),
            ("Generate".into(), false),
            (
                (if self.auto {
                    "Stop Auto Generate"
                } else {
                    "Auto Generate"
                })
                .into(),
                self.auto,
            ),
        ]
    }
    fn input(&mut self, key: &Key) -> bool {
        let Some(t) = &mut self.editing else {
            return false;
        };
        match key {
            Key::Char(c) if c.is_ascii_digit() => {
                let v = format!("{t}{c}");
                if v.parse::<u32>().is_ok() {
                    *t = v;
                }
            }
            Key::Backspace => {
                t.pop();
            }
            Key::Enter => {
                self.requested = t.parse().unwrap_or(0);
                self.editing = None;
            }
            Key::Escape => self.editing = None,
            _ => return false,
        }
        true
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        if let Some(v) = self.editing.take() {
            self.requested = v.parse().unwrap_or(0);
        }
        match i {
            0 => self.kind = (self.kind + 1) % 4,
            1 => {
                self.rough = !self.rough;
                self.amplitude = if self.rough { 0.015 } else { 0.5 };
                self.terrain(s);
            }
            2 => {
                let a = (t * if self.rough { 50. } else { 1000. }).round() / 1000.;
                if a == self.amplitude {
                    return true;
                }
                self.amplitude = a;
                self.terrain(s);
            }
            3 => self.collide = !self.collide,
            4 => {
                self.editing = Some(String::new());
                return false;
            }
            5 | 6 => {
                self.solo[i - 5] = (t * 32.).round() as i32 - 1;
                return true;
            }
            7 => (),
            8 => {
                self.auto = !self.auto;
                self.frame = 0;
                return false;
            }
            _ => return false,
        }
        self.generate(s);
        i == 2
    }
    fn after_step(
        &mut self,
        s: &mut SimWorld,
        steps: i32,
        info: &mut String,
        _: &mut Vec<[f32; 2]>,
    ) {
        self.measure(s);
        if self.auto {
            if s.movement_events().is_empty() {
                self.generate(s);
            }
            for _ in 0..20 {
                s.step(s.dt(), steps);
                self.measure(s);
                if !self.auto {
                    break;
                }
            }
            if self.frame > if self.kind == 1 { 3000 } else { 1000 } {
                self.failed = Some("Still awake".into());
                self.auto = false;
            }
        }
        *info = format!("Run {}   Seed {}", self.run, self.seed);
        if let Some(reason) = &self.failed {
            info.push_str(&format!("   FAILED   {reason}"));
        } else if let Some((i, d, frame)) = self.deepest {
            info.push_str(&format!(
                "   Deepest ({}, {})   {:.1} slop at {}",
                i / 32,
                i % 32,
                d / linear_slop(),
                frame
            ));
        }
    }
    fn run_state(&self) -> Option<(u64, bool)> {
        Some((self.frame, self.failed.is_some()))
    }
}

// Hash of 1,024 world transforms at steps 60, 120 and 180, computed
// with shared/wave_drop.c at upstream 1b7aa84, seed 12345.
#[test]
fn wave_oracle() {
    for (rough, expected, deepest) in [
        (
            false,
            [0x94262b55, 0xb1ef2499, 0xc4fd3c7d],
            (691, 0.09991582, 99),
        ),
        (
            true,
            [0xe26ef741, 0xa134ef38, 0x35ce6df9],
            (438, 0.06508618, 115),
        ),
    ] {
        let (expected, deepest) = if cfg!(feature = "double-precision") {
            if rough {
                ([0x9af39bd7, 0x6d559dc5, 0x72c850a8], (438, 0.06583172, 115))
            } else {
                ([0x973f4c6c, 0x219c9efb, 0xe6e6dbad], (691, 0.09991467, 99))
            }
        } else {
            (expected, deepest)
        };
        let mut s = SimWorld::new(-10.);
        let mut wave = Wave::seeded(&mut s, rough, 12345);
        let indices: Vec<_> = wave.ids.iter().map(|p| p.1 as u32).collect();
        for hash in expected {
            for _ in 0..60 {
                s.step(s.dt(), 4);
                wave.measure(&s);
            }
            assert_eq!(s.hash_body_transforms(&indices), hash);
        }
        assert_eq!(wave.deepest, Some(deepest));
    }
}

#[test]
fn solo_uses_the_full_grid_random_sequence() {
    let mut s = SimWorld::new(-10.);
    let mut w = Wave::seeded(&mut s, true, 12345);
    let id = w.ids[800].1;
    let velocity = s.get_linear_velocity(id);
    let spin = s.get_angular_velocity(id);
    w.adjust(&mut s, 4, 0.);
    for c in "12345".chars() {
        assert!(w.input(&Key::Char(c)));
    }
    w.input(&Key::Enter);
    w.adjust(&mut s, 5, 26. / 32.);
    w.adjust(&mut s, 6, 1. / 32.);
    w.adjust(&mut s, 7, 0.);
    assert_eq!(s.body_count(), 2);
    assert_eq!(w.ids[0].0, 800);
    assert_eq!(s.get_linear_velocity(w.ids[0].1), velocity);
    assert_eq!(s.get_angular_velocity(w.ids[0].1), spin);
    w.adjust(&mut s, 8, 0.);
    s.step(s.dt(), 4);
    w.after_step(&mut s, 4, &mut String::new(), &mut vec![]);
    assert_eq!(w.frame, 21);
}

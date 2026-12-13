// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
//! Experiments and measurements from samples/sample_restitution.cpp.
use super::*;
#[derive(Clone, Copy)]
pub enum Setting {
    Bounce,
    Spin,
    Stack,
    Gravity,
    Friction,
    Safety,
    Shape,
    Iterations,
    Propagation,
}
use Setting::*;
#[derive(Default)]
pub struct Experiment {
    pub bounce: f32,
    pub spin: f32,
    pub stack: usize,
    pub gravity: bool,
    pub boxes: bool,
    pub friction: f32,
    pub safety: f32,
    pub iterations: i32,
    pub propagate: bool,
    start: f32,
    peak: f32,
    max_y: f32,
    hit: bool,
    first: Option<f32>,
    kick: f32,
    apex: [f32; 3],
    done: [bool; 3],
    count: usize,
    pub details: Vec<String>,
}
fn energy(s: &SimWorld, id: usize) -> [f32; 3] {
    let m = s.get_mass_data(id);
    let v = s.get_linear_velocity(id);
    let w = s.get_angular_velocity(id);
    let g = s.get_gravity();
    let p = s.body_world_center(id);
    [
        0.5 * m[0] * (v[0] * v[0] + v[1] * v[1]),
        0.5 * m[3] * w * w,
        -m[0] * (g[0] * p[0] + g[1] * p[1]),
    ]
}
fn total(s: &SimWorld, count: usize) -> [f32; 3] {
    let mut sum = [0.; 3];
    for i in 1..=count {
        let e = energy(s, i);
        for j in 0..3 {
            sum[j] += e[j];
        }
    }
    sum
}
impl Experiment {
    pub fn new(name: &str) -> Self {
        Self {
            bounce: if name == "Circle Stack Restitution" {
                1.
            } else {
                0.9
            },
            stack: 2,
            safety: 0.5,
            iterations: 2,
            ..Default::default()
        }
    }
    pub fn controls(&self, name: &str) -> Vec<(Setting, String, bool)> {
        let mut rows = vec![
            (
                Iterations,
                format!("Iterations  {}", self.iterations),
                false,
            ),
            (Propagation, "Propagate".into(), self.propagate),
        ];
        if matches!(
            name,
            "Box Restitution"
                | "Rotated Box Restitution"
                | "Restitution Propagation"
                | "Circle Stack Restitution"
        ) {
            rows.push((Bounce, format!("Restitution  {:.2}", self.bounce), false));
        }
        match name {
            "Varying" => rows.push((
                Shape,
                if self.boxes { "Box" } else { "Circle" }.into(),
                false,
            )),
            "Circle Stack Restitution" => {
                rows.push((Stack, format!("Stack  {}", self.stack), false));
                rows.push((Gravity, "Gravity".into(), self.gravity));
            }
            "Box Restitution" => rows.push((Spin, format!("Spin  {:.2}", self.spin), false)),
            "Rotated Box Restitution" => {
                rows.push((Friction, format!("Friction  {:.2}", self.friction), false));
                rows.push((Safety, format!("Safety  {:.2}", self.safety), false));
            }
            _ => {}
        }
        rows
    }
    pub fn adjust(&mut self, key: Setting, t: f32, rotated: bool) -> bool {
        let scale = if rotated { 10. } else { 100. };
        let prior = (
            self.bounce,
            self.spin,
            self.stack,
            self.gravity,
            self.friction,
            self.safety,
            self.boxes,
            self.iterations,
            self.propagate,
        );
        match key {
            Bounce => self.bounce = (t * scale).round_ties_even() / scale,
            Spin => self.spin = (t * 200.).round() / 100.,
            Stack => self.stack = (t * 3.).round() as usize,
            Gravity => self.gravity = !self.gravity,
            Friction => self.friction = (t * scale).round_ties_even() / scale,
            Safety => self.safety = ((0.01 + 0.49 * t) * 100.).round_ties_even() / 100.,
            Shape => self.boxes = !self.boxes,
            Iterations => self.iterations = (t * 8.).round() as i32,
            Propagation => self.propagate = !self.propagate,
        }
        prior
            != (
                self.bounce,
                self.spin,
                self.stack,
                self.gravity,
                self.friction,
                self.safety,
                self.boxes,
                self.iterations,
                self.propagate,
            )
    }
    pub fn build(&mut self, name: &str, s: &mut SimWorld, lines: &mut Vec<[f32; 4]>) {
        self.hit = false;
        self.first = None;
        self.apex = [0.; 3];
        self.done = [false; 3];
        self.kick = 0.;
        self.details.clear();
        lines.clear();
        let weightless =
            name == "Box Restitution" || (name == "Circle Stack Restitution" && !self.gravity);
        let create_ground = s.body_count() == 0;
        if !create_ground {
            s.clear_experiment_bodies();
        }
        s.set_gravity(0., if weightless { 0. } else { -10. });
        s.restitution_settings(self.iterations, self.propagate);
        match name {
            "Varying" | "Circle Restitution" => {
                let varying = name == "Varying";
                let n = if varying { 40 } else { 10 };
                let h = if varying { 40. } else { 20. };
                if create_ground {
                    s.add_segment(-h, 0., h, 0.);
                }
                let mut e = 0f32;
                for i in 0..n {
                    let x = (2 * i + 1 - n) as f32;
                    let heights: &[f32] = if varying { &[40.] } else { &[1., 4.] };
                    for &y in heights {
                        let b = s.add_body(x, y, 0., 2);
                        s.body_set_name(b, &format!("{e:.2}"));
                        if varying && self.boxes {
                            s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0., e);
                        } else {
                            s.attach_circle(b, 0., 0., 0.5, 1., if varying { 0. } else { 0.6 }, e);
                        }
                    }
                    e += 1. / (n - 1) as f32;
                }
                if varying {
                    lines.push([-40., 40.5, 40., 40.5]);
                }
            }
            "Single Box Restitution" | "Single Circle Restitution" => {
                if create_ground {
                    s.add_segment(-4., 0., 4., 0.);
                }
                let circle = name == "Single Circle Restitution";
                let y = if circle { 10. } else { 5. };
                self.max_y = y;
                let b = s.add_body(0., y, 0., 2);
                s.set_safety_factor(b, 0.01);
                if circle {
                    s.attach_circle(b, 0., 0., 0.5, 1., 0., 1.);
                } else {
                    s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0., 1.);
                }
                s.enable_body_hit_events(b, true);
                lines.push([-4., y + 0.5, 4., y + 0.5]);
            }
            "Two Box Restitution" => {
                if create_ground {
                    s.add_segment(-10., 0., 10., 0.);
                }
                for (x, y) in [(0., 0.5), (0.1, 6.)] {
                    let b = s.add_body(x, y, 0., 2);
                    s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.9);
                }
            }
            "Rotated Box Restitution" => {
                if create_ground {
                    s.add_segment(-25., 0., 25., 0.);
                }
                for i in 0..12 {
                    let b = s.add_body(
                        2. * i as f32 - 11.,
                        10.,
                        i as f32 * (std::f32::consts::FRAC_PI_2 / 12.),
                        2,
                    );
                    s.set_safety_factor(b, self.safety);
                    s.attach_isolated_square(b, self.friction, self.bounce);
                }
                lines.push([-12., 10.5, 12., 10.5]);
            }
            "Restitution Propagation" => {
                if create_ground {
                    let floor = s.add_body(0., -1., 0., 0);
                    s.attach_box(floor, 40., 1., 0., 0., 0., 1., 0.6, 0.);
                }
                for i in 0..3 {
                    let x = 4. * (i as f32 - 1.);
                    for k in 0..i {
                        let b = s.add_body(x, 0.5 + k as f32, 0., 2);
                        s.enable_body_sleep(b, false);
                        s.attach_box(b, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.);
                    }
                    let b = s.add_body(x, 5.5 + i as f32, 0., 2);
                    s.enable_body_sleep(b, false);
                    s.attach_circle(b, 0., 0., 0.5, 1., 0.6, self.bounce);
                }
            }
            "Circle Stack Restitution" | "Box Restitution" => {
                if create_ground {
                    let floor = s.add_body(0., -1., 0., 0);
                    s.attach_box(floor, 40., 1., 0., 0., 0., 1., 0., 0.);
                }
                let b = if name == "Box Restitution" {
                    let b = s.add_body(0., 0.25 + 2.5 * s.dt(), 0., 2);
                    s.attach_box(b, 1., 0.25, 0., 0., 0., 1., 0., self.bounce);
                    s.set_angular_velocity(b, self.spin);
                    b
                } else {
                    for i in 0..self.stack {
                        let b = s.add_body(0., 0.5 + i as f32, 0., 2);
                        s.enable_body_sleep(b, false);
                        s.attach_circle(b, 0., 0., 0.5, 1., 0., 0.);
                    }
                    let b = s.add_body(0., 0.5 + self.stack as f32 + 2.5 * s.dt(), 0., 2);
                    s.attach_circle(b, 0., 0., 0.5, 1., 0., self.bounce);
                    b
                };
                s.enable_body_sleep(b, false);
                s.enable_body_hit_events(b, true);
                s.set_linear_velocity(b, 0., -5.);
            }
            _ => unreachable!("unknown restitution experiment"),
        }
        self.count = s.body_count() - 1;
        self.start = total(s, self.count).iter().sum();
        self.peak = self.start;
    }
    pub fn measure(&mut self, name: &str, s: &SimWorld, lines: &mut Vec<[f32; 4]>) {
        self.details.clear();
        match name {
            "Circle Restitution" | "Varying" => return,
            "Restitution Propagation" => {
                lines.clear();
                for (col, b) in [1, 3, 6].into_iter().enumerate() {
                    let vy = s.get_linear_velocity(b)[1];
                    let rest = 0.5 + col as f32;
                    if !self.done[col] {
                        if vy > 0. {
                            self.apex[col] = self.apex[col].max(s.body_world_center(b)[1] - rest);
                        }
                        if self.apex[col] > 0. && vy < 0. {
                            self.done[col] = true;
                        }
                    }
                    let x = 4. * (col as f32 - 1.);
                    lines.push([x - 1., rest + 5., x + 1., rest + 5.]);
                    if self.apex[col] > 0. {
                        let h = rest + self.apex[col];
                        lines.push([x - 1., h, x + 1., h]);
                    }
                    self.details.push(format!(
                        "{col} crates    apex {:.2} m    {:.0}%",
                        self.apex[col],
                        20. * self.apex[col]
                    ));
                }
                for b in [2, 4, 5] {
                    let v = s.get_linear_velocity(b);
                    self.kick = self.kick.max((v[0] * v[0] + v[1] * v[1]).sqrt());
                }
                self.details
                    .push(format!("Peak crate speed    {:.2} m/s", self.kick));
                return;
            }
            "Rotated Box Restitution" => {
                let mut lo = f32::MAX;
                let mut hi = f32::MIN;
                for i in 1..=12 {
                    let pct = 100. * energy(s, i).iter().sum::<f32>() / (self.start / 12.);
                    lo = lo.min(pct);
                    hi = hi.max(pct);
                }
                self.details
                    .push(format!("Energy range    {lo:.1}% – {hi:.1}%"));
                return;
            }
            "Single Box Restitution" | "Single Circle Restitution" => {
                let y = s.body_world_center(1)[1];
                self.max_y = if s.hit_events().len() == 3 {
                    y
                } else {
                    self.max_y.max(y)
                };
                self.details
                    .push(format!("Max height    {:.2} m", self.max_y));
            }
            "Box Restitution" | "Circle Stack Restitution" => {
                self.hit |= !s.hit_events().is_empty();
                let vy = s.get_linear_velocity(self.count)[1];
                if self.hit && vy > 0. {
                    self.first.get_or_insert(vy / 5.);
                }
                self.details.push(format!(
                    "Vertical speed    {vy:.3} m/s    coefficient {:.4}",
                    vy / 5.
                ));
                if let Some(first) = self.first {
                    self.details.push(format!("First rebound    {first:.4}"));
                }
                if name == "Box Restitution" {
                    self.details.push(format!(
                        "Spin out    {:.4} rad/s",
                        s.get_angular_velocity(1)
                    ));
                } else {
                    let support = (1..self.count)
                        .map(|b| s.get_linear_velocity(b)[1].abs())
                        .fold(0f32, f32::max);
                    self.details
                        .push(format!("Support speed    {support:.4} m/s"));
                }
            }
            _ => {}
        }
        let [l, a, p] = total(s, self.count);
        let t = l + a + p;
        self.peak = self.peak.max(t);
        self.details.push(format!(
            "Linear {l:.3} J    Angular {a:.3} J    Potential {p:.3} J"
        ));
        if self.start > 0. {
            self.details.push(format!(
                "Total {t:.3} J    {:.2}% of start    peak {:.2}%",
                100. * t / self.start,
                100. * self.peak / self.start
            ));
        }
    }
}

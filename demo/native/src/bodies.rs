//! Interactive behavior from sample_bodies.cpp.
use super::*;
use std::f32::consts::{PI, TAU};

pub struct Bodies {
    name: &'static str,
    magnitude: f32,
    invoker: Option<usize>,
    touching: [bool; 2],
    time: f32,
}
impl Bodies {
    pub fn new(name: &'static str) -> Self {
        Self {
            name,
            magnitude: 8.,
            invoker: None,
            touching: [false; 2],
            time: 0.,
        }
    }
    pub fn controls(&self, s: &SimWorld) -> Vec<(String, bool)> {
        match self.name {
            "Body Type" => vec![
                ("Static".into(), s.get_body_type(3) == 0),
                ("Kinematic".into(), s.get_body_type(3) == 1),
                ("Dynamic".into(), s.get_body_type(3) == 2),
                ("Enable".into(), s.is_body_enabled(1)),
            ],
            "Sleep" => vec![
                (
                    format!("Sleep velocity    {:.2}", s.get_sleep_threshold(6)),
                    false,
                ),
                (
                    format!("Angular damping    {:.2}", s.get_angular_damping(6)),
                    false,
                ),
                (
                    if self.invoker.is_some() {
                        "Destroy"
                    } else {
                        "Create"
                    }
                    .into(),
                    false,
                ),
            ],
            "Weeble" => vec![
                ("Teleport".into(), false),
                ("Explode".into(), false),
                (format!("Magnitude    {:.1}", self.magnitude), false),
            ],
            "Wake Touching" => vec![("Wake Touching".into(), false)],
            _ => vec![],
        }
    }
    pub fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        match (self.name, i) {
            ("Body Type", 0..=2) => {
                for id in [3, 2, 5, 6, 8] {
                    s.set_body_type(id, i as i32);
                    if i == 1 && (id == 3 || id == 2) {
                        s.set_linear_velocity(id, if id == 3 { -3. } else { 0. }, 0.);
                        s.set_angular_velocity(id, 0.);
                    }
                }
            }
            ("Body Type", 3) => {
                let enabled = s.is_body_enabled(1);
                for id in [1, 5, 8] {
                    if enabled {
                        s.disable_body(id);
                    } else {
                        s.enable_body(id);
                    }
                }
            }
            ("Sleep", 0) => {
                s.set_sleep_threshold(6, t);
                s.set_awake(6, true);
                return true;
            }
            ("Sleep", 1) => {
                s.set_angular_damping(6, 2. * t);
                return true;
            }
            ("Sleep", 2) => {
                if let Some(id) = self.invoker.take() {
                    s.destroy_body(id);
                } else {
                    let id = s.add_body(-10.5, 3., 0., 0);
                    s.attach_offset_rounded_box(
                        id,
                        2.,
                        0.1,
                        0.,
                        0.,
                        PI * 0.25,
                        0.,
                        1.,
                        0.6,
                        0.,
                        true,
                    );
                    self.invoker = Some(id);
                }
            }
            ("Weeble", 0) => s.set_transform(1, 0., 5., 0.95 * PI),
            ("Weeble", 1) => s.explode(0., 0., 2., 0.1, self.magnitude),
            ("Weeble", 2) => {
                self.magnitude = 200. * t - 100.;
                return true;
            }
            ("Wake Touching", 0) => s.wake_touching(0),
            _ => unreachable!(),
        }
        false
    }
    pub fn before(
        &mut self,
        s: &mut SimWorld,
        lines: &mut Vec<[f32; 4]>,
        points: &mut Vec<[f32; 2]>,
    ) {
        match self.name {
            "Body Type" if s.get_body_type(3) == 1 => {
                let x = s.body_world_point(3, 0., 0.)[0];
                let v = s.get_linear_velocity(3);
                if x < -14. && v[0] < 0. || x > 6. && v[0] > 0. {
                    s.set_linear_velocity(3, -v[0], v[1]);
                }
            }
            "Kinematic" => {
                let t = self.time;
                let x = 4. * t.cos();
                let y = 2. * (2. * t).sin();
                let r = box2d_rust::math_functions::make_rot(2. * t);
                lines.clear();
                points.clear();
                lines.push([x + 0.5 * r.s, y - 0.5 * r.c, x - 0.5 * r.s, y + 0.5 * r.c]);
                points.push([x, y]);
                s.set_target_transform(0, x, y, 2. * t, s.dt(), true);
                self.time += s.dt();
            }
            _ => {}
        }
    }
    pub fn after(&mut self, s: &mut SimWorld, lines: &mut Vec<[f32; 4]>, info: &mut String) {
        match self.name {
            "Bad" => {
                *info = "The massless dynamic body behaves like a kinematic body".into();
                s.apply_force_to_center(1, 0., 10., true);
            }
            "Pivot" => {
                let v = s.get_local_point_velocity(1, 0., -3.);
                *info = format!("Pivot velocity    {:.4}, {:.4}", v[0], v[1]);
            }
            "Set Velocity" => {
                s.set_linear_velocity(1, 0., -20.);
                let p = s.body_world_point(1, 0., 0.);
                *info = format!("Position    {:.3}, {:.3}", p[0], p[1]);
            }
            "Weeble" => {
                lines.clear();
                let at = |i: i32| {
                    let a = TAU * i as f32 / 64.;
                    [2. * a.cos(), 2. * a.sin()]
                };
                for i in 0..64 {
                    let [x, y] = at(i);
                    let [u, v] = at(i + 1);
                    lines.push([x, y, u, v]);
                }
                let p = s.body_world_point(1, 0., 2.);
                for (offset, v) in [
                    (0., s.get_local_point_velocity(1, 0., 2.)),
                    (0.05, s.get_world_point_velocity(1, p[0], p[1])),
                ] {
                    lines.push([p[0] + offset, p[1], p[0] + offset + v[0], p[1] + v[1]]);
                }
            }
            "Sleep" => {
                for (pairs, on) in [
                    (s.sensor_begin_events(), true),
                    (s.sensor_end_events(), false),
                ] {
                    for &[id, visitor] in pairs.as_chunks::<2>().0 {
                        if visitor == 0 && (1..=2).contains(&id) {
                            self.touching[id as usize - 1] = on;
                        }
                    }
                }
                *info = format!(
                    "Ground sensors    0  {}      1  {}",
                    self.touching[0], self.touching[1]
                );
            }
            _ => {}
        }
    }
}

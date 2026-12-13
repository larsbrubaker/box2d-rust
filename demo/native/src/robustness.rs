//! Live contact and constraint tuning from sample_robustness.cpp.
use super::{samples::Controls, SimWorld};

pub struct Tuning {
    scene: Scene,
    values: Vec<f32>,
    bodies: Vec<usize>,
}
#[derive(Clone, Copy)]
enum Scene {
    Overlap,
    Cart,
    Prismatic,
}
impl Tuning {
    pub fn new(s: &mut SimWorld, name: &str) -> Self {
        let (scene, values) = match name {
            "Overlap Recovery" => {
                s.add_segment(-40., 0., 40., 0.);
                (Scene::Overlap, vec![0.5, 4., 0.25, 3., 30., 10.])
            }
            "Cart" => {
                s.add_static_box(0., -1., 20., 1.);
                (Scene::Cart, vec![240., 10., 0.5, 240., 0.])
            }
            _ => {
                s.set_grab_force_scale(100000.);
                let mut prev = s.add_body(0., 0., 0., 0);
                for i in 0..6 {
                    let id = s.add_body(0., 0.6 + 1.2 * i as f32, 0., 2);
                    s.attach_box(id, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0.);
                    s.add_prismatic_joint_local(
                        prev,
                        id,
                        0.,
                        if i == 0 { 0. } else { 0.6 },
                        0.,
                        -0.6,
                        1.,
                        0.,
                        true,
                        -6.,
                        6.,
                        false,
                        0.,
                        0.,
                        false,
                        0.,
                        0.,
                        false,
                    );
                    prev = id;
                }
                (Scene::Prismatic, vec![60., 2.])
            }
        };
        let mut a = Self {
            scene,
            values,
            bodies: vec![],
        };
        a.rebuild(s);
        a
    }
    fn rebuild(&mut self, s: &mut SimWorld) {
        for id in self.bodies.drain(..) {
            s.destroy_body(id);
        }
        let v = &self.values;
        match self.scene {
            Scene::Overlap => {
                let h = v[0];
                let base = v[1] as i32;
                let spacing = (1. - v[2]) * h;
                s.set_contact_tuning(v[4], v[5], v[3]);
                let mut y = h;
                for i in 0..base {
                    let mut x = spacing * (i - base) as f32;
                    for _ in i..base {
                        let id = s.add_body(x, y, 0., 2);
                        s.attach_box(id, h, h, 0., 0., 0., 1., 0.6, 0.);
                        self.bodies.push(id);
                        x += 2. * spacing;
                    }
                    y += 2. * spacing;
                }
            }
            Scene::Cart => {
                s.set_contact_tuning(v[0], v[1], v[2]);
                let chassis = s.add_body(0., 2., 0., 2);
                s.attach_box(chassis, 1., 0.25, 0., 0.25, 0., 1000., 0.6, 0.);
                self.bodies.push(chassis);
                for x in [-0.9, 0.9] {
                    let wheel = s.add_body(x, 1.85, 0., 2);
                    s.attach_circle_mat(wheel, 0., 0., 0.1, 50., 0.6, 0., 0.02, 0.);
                    self.bodies.push(wheel);
                }
                for (&wheel, x) in self.bodies[1..].iter().zip([-0.9, 0.9]) {
                    let j = s.add_revolute_joint_local(
                        chassis, wheel, x, -0.15, 0., 0., false, 0., 0., false, 0., 0., false, 0.,
                        0., false,
                    );
                    s.joint_set_constraint_tuning(j, v[3], v[4]);
                }
            }
            Scene::Prismatic => {
                for i in 0..6 {
                    s.joint_set_constraint_tuning(i, v[0], v[1]);
                }
            }
        }
    }
    fn fields(&self) -> &'static [(&'static str, f32, f32, usize)] {
        match self.scene {
            Scene::Overlap => &[
                ("Extent", 0.1, 1., 1),
                ("Base Count", 1., 10., 0),
                ("Overlap", 0., 1., 2),
                ("Speed", 0., 10., 1),
                ("Hertz", 0., 240., 0),
                ("Damping Ratio", 0., 20., 1),
            ],
            Scene::Cart => &[
                ("Contact Hertz", 0., 240., 0),
                ("Contact Damping", 0., 100., 0),
                ("Speed", 0., 5., 1),
                ("Joint Hertz", 0., 240., 0),
                ("Joint Damping", 0., 20., 0),
            ],
            Scene::Prismatic => &[("Hertz", 0., 480., 0), ("Damping Ratio", 0., 100., 0)],
        }
    }
}
impl Controls for Tuning {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let mut r: Vec<_> = self
            .fields()
            .iter()
            .zip(&self.values)
            .map(|(&(name, _, _, n), v)| (format!("{name}    {v:.n$}"), false))
            .collect();
        if !matches!(self.scene, Scene::Prismatic) {
            r.push(("Reset Scene".into(), false));
        }
        r
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let field = self.fields().get(i);
        if let Some(&(_, lo, hi, n)) = field {
            let scale = 10f32.powi(n as i32);
            let value = ((lo + (hi - lo) * t.clamp(0., 1.)) * scale).round() / scale;
            if self.values[i] == value {
                return true;
            }
            self.values[i] = value;
        }
        self.rebuild(s);
        field.is_some()
    }
}

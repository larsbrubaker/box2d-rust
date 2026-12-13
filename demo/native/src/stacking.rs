//! Interactive scenes from sample_stacking.cpp.
use super::{samples::Controls, SimWorld};
pub struct Stack {
    rows: usize,
    columns: usize,
    count: usize,
    circles: bool,
    boxes: bool,
    seed: u32,
    bodies: Vec<Option<usize>>,
    shots: Vec<usize>,
}
impl Stack {
    pub fn new(s: &mut SimWorld) -> Self {
        let ground = s.add_body(0., 0., 0., 0);
        s.attach_segment(ground, 10., 0., 10., 80.);
        s.attach_segment(ground, -100., 0., 100., 0.);
        let mut a = Self {
            rows: 12,
            columns: 1,
            count: 1,
            circles: false,
            boxes: false,
            seed: 12345,
            bodies: vec![],
            shots: vec![],
        };
        a.reset(s);
        a
    }
    fn reset(&mut self, s: &mut SimWorld) {
        for id in self.shots.drain(..).chain(self.bodies.drain(..).flatten()) {
            s.destroy_body(id);
        }
        for j in 0..self.columns {
            let x = 8. - 3. * j as f32;
            for i in 0..self.rows {
                let shift = if self.circles {
                    0.
                } else if i % 2 == 0 {
                    -0.01
                } else {
                    0.01
                };
                let id = s.add_body(x + shift, 0.5 + i as f32, 0., 2);
                if self.circles {
                    s.attach_circle(id, 0., 0., 0.5, 1., 0.3, 0.);
                } else {
                    s.attach_rounded_box(id, 0.45, 0.45, 0.05, 1., 0.3, 0.);
                }
                self.bodies.push(Some(id));
            }
        }
    }
    fn fire(&mut self, s: &mut SimWorld) {
        for id in self.shots.drain(..) {
            s.destroy_body(id);
        }
        for i in 0..self.count {
            let id = s.add_body(-26.7 - i as f32, 6., 0., 2);
            self.seed ^= self.seed << 13;
            self.seed ^= self.seed >> 17;
            self.seed ^= self.seed << 5;
            s.set_linear_velocity(id, 200. + 100. * ((self.seed & 32767) as f32 / 32767.), 0.);
            s.set_bullet(id, true);
            if self.boxes {
                s.attach_box(id, 0.25, 0.25, 0., 0., 0., 4., 0.6, 0.);
            } else {
                s.attach_circle(id, 0., 0., 0.25, 4., 0.6, 0.);
            }
            self.shots.push(id);
        }
    }
}
impl Controls for Stack {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        let shape = |circle| if circle { "Circle" } else { "Box" };
        vec![
            format!("Shape     {}", shape(self.circles)),
            format!("Rows    {}", self.rows),
            format!("Columns    {}", self.columns),
            format!("Bullets    {}", self.count),
            format!("Bullet shape    {}", shape(!self.boxes)),
            "Fire Bullets    B".into(),
            "Destroy Body".into(),
            "Reset Stack".into(),
        ]
        .into_iter()
        .map(|l| (l, false))
        .collect()
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let n = |max: f32| 1 + ((max - 1.) * t.clamp(0., 1.)).round() as usize;
        match i {
            0 => self.circles = !self.circles,
            1 if self.rows != n(160.) => self.rows = n(160.),
            2 if self.columns != n(10.) => self.columns = n(10.),
            1 | 2 => return true,
            3 => {
                self.count = n(8.);
                return true;
            }
            4 => {
                self.boxes = !self.boxes;
                return false;
            }
            5 => {
                self.fire(s);
                return false;
            }
            6 => {
                for column in self.bodies.chunks_mut(self.rows) {
                    if let Some(id) = column.iter_mut().find_map(Option::take) {
                        s.destroy_body(id);
                    }
                }
                return false;
            }
            7 => (),
            _ => return false,
        }
        self.reset(s);
        i == 1 || i == 2
    }
}

#[derive(Default)]
pub struct Cliff {
    flip: bool,
    ids: Vec<usize>,
}
impl Cliff {
    pub fn new(s: &mut SimWorld) -> Self {
        let g = s.add_body(0., 0., 0., 0);
        s.attach_box(g, 100., 1., 0., -1., 0., 0., 0.6, 0.);
        s.attach_segment(g, -14., 4., -8., 4.);
        s.attach_box(g, 3., 0.5, 0., 4., 0., 0., 0.6, 0.);
        s.attach_capsule(g, 8.5, 4., 13.5, 4., 0.5, 0., 0.6, 0.);
        let mut a = Self::default();
        a.create(s);
        a
    }
    fn create(&mut self, s: &mut SimWorld) {
        for id in self.ids.drain(..) {
            s.destroy_body(id);
        }
        let sign = if self.flip { -1. } else { 1. };
        for (kind, speed) in [2., 2.5, 1.5].into_iter().enumerate() {
            for x in [-11., 0., 11.] {
                let y = if x < 0. { 4.5 } else { 5. };
                let id = s.add_body(
                    x + (2. - 2. * kind as f32) * sign,
                    if kind == 0 { y - 0.25 } else { y },
                    0.,
                    2,
                );
                s.set_linear_velocity(id, speed * sign, 0.);
                match kind {
                    0 => s.attach_capsule(id, -0.25, 0., 0.25, 0., 0.25, 1., 0.01, 0.),
                    1 => s.attach_box(id, 0.5, 0.5, 0., 0., 0., 1., 0.01, 0.),
                    _ => s.attach_circle(id, 0., 0., 0.5, 1., 0.2, 0.),
                }
                self.ids.push(id);
            }
        }
    }
}
impl Controls for Cliff {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![("Flip".into(), self.flip)]
    }
    fn adjust(&mut self, s: &mut SimWorld, _: usize, _: f32) -> bool {
        self.flip = !self.flip;
        self.create(s);
        false
    }
}

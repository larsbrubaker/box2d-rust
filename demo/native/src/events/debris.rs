use super::{fraction, Controls, SimWorld};
use crate::DT;
use std::f32::consts::{PI, TAU};

enum Item {
    Human(usize),
    Ring([usize; 7]),
}
pub(super) struct Funnel {
    slots: [Option<Item>; 32],
    ring: bool,
    side: f32,
    wait: f32,
}
impl Funnel {
    pub(super) fn new(s: &mut SimWorld) -> Self {
        let mut a = Self {
            slots: std::array::from_fn(|_| None),
            ring: false,
            side: -15.,
            wait: 0.5,
        };
        a.spawn(s);
        a
    }
    fn spawn(&mut self, s: &mut SimWorld) {
        let Some(index) = self.slots.iter().position(Option::is_none) else {
            return;
        };
        let data = index as u32 + 1;
        self.slots[index] = Some(if self.ring {
            let h = 0.5 * TAU / 7.;
            let mut angle = 0f32;
            let parts: [_; 7] = std::array::from_fn(|_| {
                let id = s.add_body(self.side + angle.cos(), 29.5 + angle.sin(), angle, 2);
                s.body_set_user_data(id, data);
                s.attach_capsule_ex(
                    id, 0., -h, 0., h, 0.25, 1., 0.3, 0., false, true, false, 0, 0,
                );
                let p = (id, angle);
                angle += TAU / 7.;
                p
            });
            for i in 0..7 {
                let (a, qa) = parts[(i + 6) % 7];
                let (b, qb) = parts[i];
                s.add_weld_joint_local(a, b, 0., h, 0., -h, qa, qb, 0., 5., 0., 0., false);
            }
            Item::Ring(parts.map(|p| p.0))
        } else {
            let h = s.create_human(
                self.side,
                29.5,
                2.,
                0.05,
                6.,
                0.5,
                index as i32 + 1,
                true,
                data,
            );
            s.human_enable_sensor_events(h, true);
            Item::Human(h)
        });
        self.side = -self.side;
    }
    fn remove(&mut self, s: &mut SimWorld, i: usize) {
        match self.slots[i].take() {
            Some(Item::Human(h)) => s.destroy_human(h),
            Some(Item::Ring(ids)) => {
                for id in ids {
                    s.destroy_body(id);
                }
            }
            None => (),
        }
    }
}
impl Controls for Funnel {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![("Donut".into(), self.ring), ("Human".into(), !self.ring)]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        for j in 0..32 {
            self.remove(s, j);
        }
        self.ring = i == 0;
        false
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        let mut marked = [false; 32];
        for ud in s.sensor_begin_user_data_for(0) {
            if (1..=32).contains(&ud) {
                marked[ud as usize - 1] = true;
            }
        }
        for (i, remove) in marked.into_iter().enumerate() {
            if remove {
                self.remove(s, i);
            }
        }
        self.wait -= DT;
        if self.wait < 0. {
            self.wait += 0.5;
            self.spawn(s);
        }
        *info = format!("Active    {}", self.slots.iter().flatten().count());
    }
}
pub(super) struct Debris {
    slots: [Option<usize>; 20],
    wait: f32,
    seed: u32,
    force: f32,
    lines: Vec<[f32; 4]>,
}
impl Debris {
    pub(super) fn new() -> Self {
        Self {
            slots: [None; 20],
            wait: 0.5,
            seed: 12345,
            force: 200.,
            lines: vec![],
        }
    }
    fn spawn(&mut self, s: &mut SimWorld) {
        let Some(i) = self.slots.iter().position(Option::is_none) else {
            return;
        };
        let mut range = |r: f32| 2. * r * fraction(&mut self.seed) - r;
        let id = s.add_body(range(38.), range(38.), range(PI), 2);
        self.slots[i] = Some(id);
        s.set_linear_velocity(id, range(5.), range(5.));
        s.set_angular_velocity(id, range(1.));
        s.set_gravity_scale(id, 0.);
        s.body_set_user_data(id, i as u32 + 1);
        if (i + 1).is_multiple_of(3) {
            s.attach_circle(id, 0., 0., 0.5, 1., 0.6, 0.8);
        } else if i % 2 == 1 {
            s.attach_capsule(id, 0., -0.25, 0., 0.25, 0.25, 1., 0.6, 0.8);
        } else {
            s.attach_box(id, 0.4, 0.6, 0., 0., 0., 1., 0.6, 0.8);
        }
    }
}
impl Controls for Debris {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![(format!("Force   {:.1}", self.force), false)]
    }
    fn adjust(&mut self, _: &mut SimWorld, _: usize, t: f32) -> bool {
        self.force = 100. + (4000. * t.clamp(0., 1.)).round() / 10.;
        true
    }
    fn before_step(&mut self, s: &mut SimWorld, k: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        let p = s.body_world_point(1, 0., 0.);
        for (i, (x, y)) in [(-1., 0.), (1., 0.), (0., 1.), (0., -1.)]
            .into_iter()
            .enumerate()
        {
            if k[i] {
                s.apply_force(1, self.force * x, self.force * y, p[0], p[1], true);
            }
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        let mut attach = vec![];
        let mut detach = vec![];
        self.lines.clear();
        pts.clear();
        for (&[a, b, sa, sb], &[_, _, i, g]) in s
            .contact_begin_bodies()
            .as_chunks::<4>()
            .0
            .iter()
            .zip(s.contact_begin_events().as_chunks::<4>().0)
        {
            let (other, shape) = if a == 1 {
                (b, sa)
            } else if b == 1 {
                (a, sb)
            } else {
                continue;
            };
            let m = s.contact_draw_data(i, g as u32);
            if m.len() > 5 {
                for &[x, y, j] in m[5..].as_chunks::<3>().0 {
                    pts.push([x, y]);
                    self.lines.push([x, y, x + j * m[2], y + j * m[3]]);
                }
            }
            if let Some(idx) = self
                .slots
                .iter()
                .position(|&slot| slot == Some(other as usize))
            {
                if !attach.contains(&idx) {
                    attach.push(idx);
                }
            } else if shape > 0 && !detach.contains(&shape) {
                detach.push(shape);
            }
        }
        for i in attach {
            if let Some(id) = self.slots[i].take() {
                s.absorb_body_shapes(1, id);
            }
        }
        if !detach.is_empty() {
            for shape in detach {
                s.destroy_shape(shape as usize, false);
            }
            s.apply_mass_from_shapes(1);
        }
        self.wait -= DT;
        if self.wait < 0. {
            self.spawn(s);
            self.wait += 0.5;
        }
        *info = format!(
            "W A S D    Debris {}    Mass {:.2}",
            self.slots.iter().flatten().count(),
            s.get_mass(1)
        );
    }
    fn overlay(&self, l: &mut Vec<[f32; 4]>) {
        l.clone_from(&self.lines);
    }
}

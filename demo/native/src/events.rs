//! Sample-specific use of Box2D sensor, contact, body and joint event streams.
use super::{samples::Controls, SimWorld};
use std::f32::consts::TAU;

mod debris;
pub fn panel(name: &str, s: &mut SimWorld) -> Option<Box<dyn Controls>> {
    Some(match name {
        "Sensor Funnel" => Box::new(debris::Funnel::new(s)),
        "Contact" => Box::new(debris::Debris::new()),
        "Body Move" => Box::new(Movement {
            seed: 12345,
            magnitude: 10.,
            count: 0,
            sleeping: [false; 50],
        }),
        "Sensor Bookend" => Box::new(Bookend::new(s)),
        "Sensor Hits" => {
            let mut a = Hits {
                seed: 12345,
                bullet: true,
                ..Default::default()
            };
            a.fire(s);
            Box::new(a)
        }
        "Foot Sensor" => Box::new(Foot::default()),
        "Sensor Types" => Box::new(Types::default()),
        "Circle Impulse" => Box::new(Impulse {
            id: 1,
            ..Default::default()
        }),
        "Joint" => Box::new(Joints),
        "Persistent Contact" => Box::new(Persistent::default()),
        "Projectile Event" => Box::new(Projectile::default()),
        _ => return None,
    })
}
fn random(seed: &mut u32) -> u32 {
    *seed ^= *seed << 13;
    *seed ^= *seed >> 17;
    *seed ^= *seed << 5;
    *seed & 32767
}
fn fraction(seed: &mut u32) -> f32 {
    random(seed) as f32 / 32767.
}

struct Movement {
    seed: u32,
    count: usize,
    sleeping: [bool; 50],
    magnitude: f32,
}
impl Controls for Movement {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            ("Explode".into(), false),
            (format!("Magnitude    {:.1}", self.magnitude), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        if i == 0 {
            s.explode(0., -5., 10., 0.1, self.magnitude);
            false
        } else {
            self.magnitude = (400. * t.clamp(0., 1.) - 200.).round() / 10.;
            true
        }
    }
    fn before_step(
        &mut self,
        s: &mut SimWorld,
        _: [bool; 4],
        frame: u64,
        lines: &mut Vec<[f32; 4]>,
    ) {
        if lines.is_empty() {
            let p = |i: usize| {
                let (y, x) = (i as f32 * TAU / 64.).sin_cos();
                [10. * x, 10. * y - 5.]
            };
            for i in 0..64 {
                let [x, y] = p(i);
                let [u, v] = p(i + 1);
                lines.push([x, y, u, v]);
            }
        }
        if frame & 15 != 15 || self.count == 50 {
            return;
        }
        for i in 0..10 {
            let id = s.add_body(-5. + i as f32, 10., 0., 2);
            s.set_bullet(id, self.count.is_multiple_of(12));
            s.body_set_user_data(id, (self.count + 1) as u32);
            match self.count % 4 {
                0 => s.attach_capsule(id, -0.25, 0., 0.25, 0., 0.25, 1., 0.6, 0.),
                1 => s.attach_circle(id, 0., 0., 0.35, 1., 0.6, 0.),
                2 => s.attach_box(id, 0.35, 0.35, 0., 0., 0., 1., 0.6, 0.),
                _ => {
                    let n = 3 + random(&mut self.seed) % 6;
                    let pts: Vec<_> = (0..n * 2)
                        .map(|_| 1.5 * fraction(&mut self.seed) - 0.75)
                        .collect();
                    s.attach_polygon(id, &pts, 0.1, 1., 0.6, 0.);
                }
            }
            self.count += 1;
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        for e in s.movement_events() {
            if (1..=50).contains(&e.user_data) {
                self.sleeping[e.user_data as usize - 1] = e.fell_asleep;
            }
        }
        *info = format!(
            "Sleep count    {}",
            self.sleeping.iter().filter(|&&a| a).count()
        );
    }
}
struct Bookend {
    bodies: [Option<usize>; 3],
    shapes: [usize; 3],
    visiting: [bool; 2],
    overlaps: i32,
}
impl Bookend {
    fn new(s: &mut SimWorld) -> Self {
        let mut a = Self {
            bodies: [None; 3],
            shapes: [0; 3],
            visiting: [false; 2],
            overlaps: 0,
        };
        for i in [1, 2, 0] {
            a.create(s, i);
        }
        a
    }
    fn create(&mut self, s: &mut SimWorld, i: usize) {
        let id = s.add_body([-4., -2., 2.][i], 1., 0., if i == 1 { 0 } else { 2 });
        self.shapes[i] = match i {
            0 => s.attach_circle_ex(
                id, 0., 0., 0.5, 1., 0.6, 0., 0., false, true, false, false, 0, 0,
            ),
            1 => s.attach_box_ex(
                id, 1., 1., 0., 0., 0., 1., 0.6, 0., true, true, false, false, false, 0, 0,
            ),
            _ => {
                let shape = s.attach_rounded_box_ex(id, 0.5, 0.5, 0.5, 1., true, true);
                s.attach_box_ex(
                    id, 0.5, 0.5, 0., 0., 0., 1., 0.6, 0., false, false, false, false, false, 0, 0,
                );
                shape
            }
        };
        self.bodies[i] = Some(id);
    }
    fn rows(&self) -> Vec<(usize, usize)> {
        (0..3)
            .flat_map(|i| (0..if self.bodies[i].is_some() { 3 } else { 1 }).map(move |j| (i, j)))
            .collect()
    }
}
impl Controls for Bookend {
    fn controls(&self, s: &SimWorld) -> Vec<(String, bool)> {
        self.rows()
            .into_iter()
            .map(|(i, j)| {
                let n = ["Visitor", "Sensor 1", "Sensor 2"][i];
                match (j, self.bodies[i]) {
                    (_, None) => (format!("Create {n}"), false),
                    (0, _) => (format!("Destroy {n}"), false),
                    (1, _) => (
                        format!("{n} events"),
                        s.shape_are_sensor_events_enabled(self.shapes[i]),
                    ),
                    (_, Some(id)) => (format!("Enable {n}"), s.is_body_enabled(id)),
                }
            })
            .collect()
    }
    fn adjust(&mut self, s: &mut SimWorld, row: usize, _: f32) -> bool {
        let (i, j) = self.rows()[row];
        let shape = self.shapes[i];
        match (j, self.bodies[i]) {
            (_, None) => self.create(s, i),
            (0, Some(id)) => {
                s.destroy_body(id);
                self.bodies[i] = None;
            }
            (1, _) => {
                s.shape_enable_sensor_events(shape, !s.shape_are_sensor_events_enabled(shape))
            }
            (_, Some(id)) => {
                if s.is_body_enabled(id) {
                    s.disable_body(id);
                } else {
                    s.enable_body(id);
                }
            }
        }
        false
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        for (begin, ev) in [
            (true, s.sensor_begin_events()),
            (false, s.sensor_end_events()),
        ] {
            for &[sensor, visitor] in ev.as_chunks::<2>().0 {
                if visitor == self.shapes[0] as i32 {
                    self.visiting[usize::from(sensor == self.shapes[2] as i32)] = begin;
                } else {
                    self.overlaps += if begin { 1 } else { -1 };
                }
            }
        }
        *info = format!(
            "Visiting 1   {}    Visiting 2   {}    Sensor overlaps   {}",
            self.visiting[0], self.visiting[1], self.overlaps
        );
    }
}
#[derive(Default)]
struct Hits {
    body: Option<usize>,
    seed: u32,
    bullet: bool,
    begin: usize,
    end: usize,
    trail: Vec<[f32; 2]>,
}
impl Hits {
    fn fire(&mut self, s: &mut SimWorld) {
        if let Some(id) = self.body.take() {
            s.destroy_body(id);
        }
        let id = s.add_body(-26.7, 6., 0., 2);
        self.body = Some(id);
        s.set_linear_velocity(id, 200. + 100. * fraction(&mut self.seed), 0.);
        s.set_bullet(id, self.bullet);
        s.attach_circle_ex(
            id, 0., 0., 0.25, 1., 0.8, 0., 0.01, false, true, false, false, 0, 0,
        );
        self.begin = 0;
        self.end = 0;
        self.trail.clear();
    }
}
impl Controls for Hits {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            ("Bullet".into(), self.bullet),
            ("Launch    B".into(), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        if i == 0 {
            self.bullet = !self.bullet;
        } else {
            self.fire(s);
        }
        false
    }
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        let x = s.body_world_point(2, 0., 0.)[0];
        if x.abs() > 1. {
            s.set_linear_velocity(2, -0.5 * x.signum(), 0.);
        }
        let t = s.prismatic_get_translation(0);
        if t.abs() > 1. {
            s.prismatic_set_motor_speed(0, -0.5 * t.signum());
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        let events = s.sensor_begin_events();
        self.begin += events.len() / 2;
        self.end += s.sensor_end_events().len() / 2;
        for &[i, _] in events.as_chunks::<2>().0 {
            if i >= 0 {
                self.trail
                    .extend_from_slice(s.sensor_visitor_centers(i as usize).as_chunks::<2>().0);
            }
        }
        pts.clone_from(&self.trail);
        *info = format!("Begin touch    {}    End touch    {}", self.begin, self.end);
    }
}
#[derive(Default)]
struct Foot(i32);
impl Controls for Foot {
    fn before_step(&mut self, s: &mut SimWorld, k: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        for (down, f) in [(k[0], -50.), (k[1], 50.)] {
            if down {
                s.apply_force_to_center(1, f, 0., true);
            }
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        self.0 += (s.sensor_begin_events().len() as i32 - s.sensor_end_events().len() as i32) / 2;
        *pts = s.sensor_visitor_centers(1).as_chunks::<2>().0.to_vec();
        *info = format!("A / D    Overlaps {}    Sensor data {}", self.0, pts.len());
    }
}
#[derive(Default)]
struct Types(Vec<[f32; 4]>);
impl Controls for Types {
    fn before_step(&mut self, s: &mut SimWorld, _: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        let y = s.body_world_point(2, 0., 0.)[1];
        if !(0.0..=3.).contains(&y) {
            s.set_linear_velocity(2, 0., if y < 0. { 1. } else { -1. });
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        *info = [3, 4, 5]
            .map(|i| s.sensor_visitor_names(i))
            .join("    /    ");
        let r = s.cast_ray_closest(5., 1., -10., 0.);
        self.0 = vec![[5., 1., -5., 1.]];
        pts.clear();
        if r[0] != 0. {
            pts.push([r[1], r[2]]);
        }
    }
    fn overlay(&self, l: &mut Vec<[f32; 4]>) {
        l.clone_from(&self.0);
    }
}
struct Joints;
impl Controls for Joints {
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        for &[joint, _] in s.joint_events().as_chunks::<2>().0 {
            if joint >= 0 {
                s.destroy_joint_if_valid(joint as usize);
            }
        }
        *info = format!("{} joints remaining", s.joint_count());
    }
}
#[derive(Default)]
struct Persistent {
    contact: Option<(i32, u32)>,
    lines: Vec<[f32; 4]>,
}
impl Controls for Persistent {
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        if let Some(&[_, _, i, g]) = s.contact_begin_events().as_chunks::<4>().0.first() {
            self.contact = Some((i, g as u32));
        }
        for &[_, _, i, g] in s.contact_end_events().as_chunks::<4>().0 {
            if self.contact == Some((i, g as u32)) {
                self.contact = None;
            }
        }
        self.lines.clear();
        pts.clear();
        info.clear();
        if let Some((i, g)) = self.contact {
            let data = s.contact_draw_data(i, g);
            if data.is_empty() {
                self.contact = None;
                return;
            }
            for &[x, y, j] in data[5..].as_chunks::<3>().0 {
                pts.push([x, y]);
                self.lines.push([x, y, x + j * data[2], y + j * data[3]]);
                info.push_str(&format!("Impulse {j:.2}    "));
            }
        }
    }
    fn overlay(&self, l: &mut Vec<[f32; 4]>) {
        l.clone_from(&self.lines);
    }
}
#[derive(Default)]
struct Impulse {
    id: usize,
    gravity: bool,
    restitution: bool,
    history: Vec<String>,
}
impl Controls for Impulse {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            ("Gravity".into(), self.gravity),
            ("Restitution".into(), self.restitution),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, _: f32) -> bool {
        if i == 0 {
            self.gravity = !self.gravity;
        } else {
            self.restitution = !self.restitution;
        }
        self.history.clear();
        s.destroy_body(self.id);
        self.id = s.add_body(0., 5.5, 0., 2);
        s.set_gravity_scale(self.id, if self.gravity { 1. } else { 0. });
        s.set_linear_velocity(self.id, 0., -25.);
        s.attach_circle_ex(
            self.id,
            0.,
            0.,
            0.25,
            1.,
            0.,
            if self.restitution { 0.25 } else { 0. },
            0.,
            false,
            false,
            false,
            true,
            0,
            0,
        );
        s.set_mass_data_scale(self.id, 1.);
        false
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        pts.clear();
        for hit in s.hit_events_ex().as_chunks::<7>().0 {
            pts.push([hit[0], hit[1]]);
            let m = s.contact_manifold(hit[5] as i32, hit[6] as u32);
            if m.len() >= 7 {
                self.history.push(format!(
                    "Speed {:.2}   Momentum {:.2}   Final {:.2}   Total {:.2}",
                    hit[2], hit[2], m[5], m[6]
                ));
            }
        }
        *info = format!(
            "Mass 1    Gravity {}    Restitution {}",
            if self.gravity { 10 } else { 0 },
            if self.restitution { 0.25 } else { 0. }
        );
    }
    fn details(&self) -> &str {
        self.history.last().map_or("", String::as_str)
    }
}
#[derive(Default)]
struct Projectile {
    body: Option<(usize, usize)>,
    drag: Option<[[f32; 2]; 2]>,
}
impl Controls for Projectile {
    fn drag_start(&mut self, p: [f32; 2]) -> bool {
        self.drag = Some([p, p]);
        true
    }
    fn drag_move(&mut self, p: [f32; 2]) {
        if let Some(d) = &mut self.drag {
            d[1] = p;
        }
    }
    fn drag_end(&mut self, s: &mut SimWorld, cancel: bool) {
        if let Some([[x, y], [u, v]]) = self.drag.take() {
            if cancel {
                return;
            }
            if let Some((id, _)) = self.body.take() {
                s.destroy_body(id);
            }
            let id = s.add_body(x, y, 0., 2);
            s.set_bullet(id, true);
            s.set_linear_velocity(id, 4. * (u - x), 4. * (v - y));
            let shape = s.attach_circle_ex(
                id, 0., 0., 0.25, 1., 0.6, 0., 0., false, false, true, false, 0, 0,
            );
            self.body = Some((id, shape));
        }
    }
    fn after_step(&mut self, s: &mut SimWorld, _: i32, info: &mut String, pts: &mut Vec<[f32; 2]>) {
        *info = "Ctrl + drag to launch".into();
        pts.clear();
        if let Some([[x, y], [u, v]]) = self.drag {
            pts.extend([[x, y], [u, v]]);
        }
        let Some((id, shape)) = self.body else {
            return;
        };
        for &[a, b, i, g] in s.contact_begin_events().as_chunks::<4>().0 {
            if a == shape as i32 || b == shape as i32 {
                let data = s.contact_draw_data(i, g as u32);
                if data.len() >= 8 {
                    s.explode(data[5], data[6], 1., 0., 20.);
                    s.destroy_body(id);
                    self.body = None;
                }
                break;
            }
        }
    }
    fn overlay(&self, l: &mut Vec<[f32; 4]>) {
        l.clear();
        if let Some([[x, y], [u, v]]) = self.drag {
            l.push([x, y, u, v]);
        }
    }
}

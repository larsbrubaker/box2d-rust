//! Polygon and chain continuous collision comparison from sample_issues.cpp.
use super::{samples::Controls, SimWorld};
pub struct Plates {
    radius: f32,
    speed: f32,
    lateral: f32,
    auto: bool,
    fired_radius: f32,
    frames: u64,
    ids: [Option<usize>; 2],
    crossed: [bool; 2],
    counts: [usize; 2],
    shots: usize,
}
impl Plates {
    pub fn new(s: &mut SimWorld) -> Self {
        let a = s.add_body(-6., 1., 0., 0);
        s.body_set_name(a, "polygon plate");
        s.attach_box(a, 5., 0.0125, 0., -0.0125, 0., 1., 0., 0.);
        let b = s.add_body(6., 1., 0., 0);
        s.body_set_name(b, "chain plate");
        s.attach_chain_ex(
            b,
            &[-5., -0.025, 5., -0.025, 5., 0., -5., 0.],
            true,
            0,
            0,
            false,
            0.,
        );
        let mut p = Self {
            radius: 0.01,
            speed: 300.,
            lateral: 30.,
            auto: true,
            fired_radius: 0.,
            frames: 0,
            ids: [None; 2],
            crossed: [false; 2],
            counts: [0; 2],
            shots: 0,
        };
        p.fire(s);
        p
    }
    fn fire(&mut self, s: &mut SimWorld) {
        for (i, x) in [-10., 2.].into_iter().enumerate() {
            if let Some(id) = self.ids[i] {
                s.destroy_body(id);
            }
            let id = s.add_body(x, 3., 0., 2);
            s.set_bullet(id, true);
            s.enable_body_sleep(id, false);
            s.set_linear_velocity(id, self.lateral, -self.speed);
            s.attach_circle(id, 0., 0., self.radius, 1., 0., 0.);
            self.ids[i] = Some(id);
        }
        self.fired_radius = self.radius;
        self.frames = 0;
        self.shots += 1;
        self.crossed = [false; 2];
    }
}
impl Controls for Plates {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (format!("Radius    {:.3} m", self.radius), false),
            (format!("Speed    {:.0} m/s", self.speed), false),
            (format!("Lateral    {:.0} m/s", self.lateral), false),
            ("Auto Fire".into(), self.auto),
            ("Fire".into(), false),
            ("Clear Counts".into(), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        match i {
            0 => self.radius = 0.005 + 0.095 * t,
            1 => self.speed = 10. + 990. * t,
            2 => self.lateral = 100. * t,
            3 => self.auto = !self.auto,
            4 => self.fire(s),
            5 => {
                self.shots = 0;
                self.counts = [0; 2];
            }
            _ => (),
        }
        i < 3
    }
    fn after_step(
        &mut self,
        s: &mut SimWorld,
        substeps: i32,
        info: &mut String,
        points: &mut Vec<[f32; 2]>,
    ) {
        for (i, end) in [-1., 11.].into_iter().enumerate() {
            let p = s.body_world_point(self.ids[i].unwrap(), 0., 0.);
            if !self.crossed[i] && p[0] < end && p[1] + self.fired_radius < 0.975 {
                self.crossed[i] = true;
                self.counts[i] += 1;
            }
        }
        self.frames += 1;
        if self.auto && self.frames >= 60 {
            self.fire(s);
        }
        points.clear();
        for id in self.ids.iter().flatten() {
            let p = s.body_world_point(*id, 0., 0.);
            points.push([p[0], p[1]]);
        }
        *info=format!("Crossings   polygon {}/{}    chain {}/{}    thickness 0.025 m    travel {:.3} m/substep",self.counts[0],self.shots,self.counts[1],self.shots,self.speed*super::DT/substeps as f32);
    }
    fn point_color(&self, i: usize) -> u32 {
        if self.crossed[i] {
            0xe13964
        } else {
            0x24bb42
        }
    }
}

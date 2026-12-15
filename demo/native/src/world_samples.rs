//! Sample controls for the large-world tests.
use super::{samples::Controls, SimWorld};
pub const CYCLES: usize = if cfg!(debug_assertions) { 10 } else { 600 };
pub struct Tiles {
    ground: Vec<usize>,
    chassis: usize,
    axles: [usize; 2],
    cycle: usize,
    speed: f32,
    x: f32,
    explosion_x: f32,
    explode: bool,
    follow: bool,
    chains: bool,
    summary: String,
}
impl Tiles {
    pub fn new(s: &mut SimWorld) -> Self {
        let start = -20. * CYCLES as f32;
        let mut a = Self {
            ground: vec![],
            chassis: 0,
            axles: [0; 2],
            cycle: 0,
            speed: 0.,
            x: start,
            explosion_x: start + 20.,
            explode: true,
            follow: false,
            chains: false,
            summary: String::new(),
        };
        a.terrain(s);
        let mut group = 0;
        for i in 0..CYCLES {
            let center = (i as f32 + 0.5) * 40. + start;
            match i % 3 {
                0 => {
                    let mut x = f64::from(center - 3.);
                    for _ in 0..10 {
                        for j in 0..5 {
                            let id = s.add_body_at(x, 10. + j as f64 * 0.5, 0., 2);
                            s.attach_box(id, 0.3, 0.2, 0., 0., 0., 1., 0.6, 0.);
                        }
                        x += f64::from(0.6f32);
                        #[cfg(not(feature = "double-precision"))]
                        {
                            x = f64::from(x as f32);
                        }
                    }
                }
                1 => {
                    for j in 0..5 {
                        group += 1;
                        s.create_human(
                            center - 2. + j as f32,
                            10.,
                            1.5,
                            0.05,
                            0.,
                            0.,
                            group,
                            false,
                            0,
                        );
                    }
                }
                _ => {
                    for j in 0..5 {
                        s.tile_donut(center - 4. + 2. * j as f32);
                    }
                }
            }
        }
        (a.chassis, a.axles) = s.tile_car(start + 20.);
        a
    }
    fn terrain(&mut self, s: &mut SimWorld) {
        for id in self.ground.drain(..) {
            s.destroy_body(id);
        }
        let start = web_time::Instant::now();
        let (mut tiles, mut loops, mut runs) = (0, 0, 0);
        for i in 0..CYCLES {
            let (id, n, l, r) = s.terrain_chunk(i, CYCLES, self.chains);
            self.ground.push(id);
            tiles += n;
            loops += l;
            runs += r;
        }
        self.summary = if self.chains {
            format!(
                "{tiles} tiles   {loops} loops   {runs} chains   {:.1} ms",
                start.elapsed().as_secs_f32() * 1000.
            )
        } else {
            format!("{tiles} tiles   A / S / D drive")
        };
    }
}
impl Controls for Tiles {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            (format!("Speed    {:.0}", self.speed), false),
            ("Stop".into(), false),
            ("Explode".into(), self.explode),
            ("Follow car".into(), self.follow),
            ("Chains".into(), self.chains),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        match i {
            0 => self.speed = (800. * t.clamp(0., 1.) - 400.).round(),
            1 => self.speed = 0.,
            2 => self.explode = !self.explode,
            3 => self.follow = !self.follow,
            4 => {
                self.chains = !self.chains;
                self.terrain(s);
            }
            _ => (),
        }
        i == 0
    }
    fn before_step(
        &mut self,
        s: &mut SimWorld,
        keys: [bool; 4],
        frame: u64,
        lines: &mut Vec<[f32; 4]>,
    ) {
        let span = CYCLES as f32 * 20.;
        self.x = (self.x + self.speed * s.dt()).clamp(-span, span);
        lines.clear();
        if self.explode {
            if frame % 2 == 1 {
                self.explosion_x = (0.5 + self.cycle as f32) * 40. - span;
                s.explode(self.explosion_x, 7., 2., 0.1, 1.);
                self.cycle = (self.cycle + 1) % CYCLES;
            }
            let point = |i: i32| {
                let (y, x) = (i as f32 * std::f32::consts::TAU / 32.).sin_cos();
                (self.explosion_x + 2. * x, 7. + 2. * y)
            };
            for i in 0..32 {
                let (x, y) = point(i);
                let (u, v) = point(i + 1);
                lines.push([x, y, u, v]);
            }
        }
        for (down, speed) in [(keys[0], 20.), (keys[3], 0.), (keys[1], -5.)] {
            if down {
                for j in self.axles {
                    s.wheel_set_motor_speed(j, speed);
                }
                s.joint_wake_bodies(self.axles[0]);
            }
        }
    }
    fn camera(&self, s: &SimWorld, camera: &mut [f64; 3]) {
        if self.speed != 0. {
            camera[0] = self.x as f64;
            camera[1] = 15.;
        }
        if self.follow {
            camera[0] = s.body_world_point(self.chassis, 0., 0.)[0] as f64;
        }
    }
    fn after_step(&mut self, _: &mut SimWorld, _: i32, info: &mut String, _: &mut Vec<[f32; 2]>) {
        *info = format!("{} km   {}", CYCLES as f32 * 0.04, self.summary);
    }
}

pub struct Gate {
    enabled: bool,
    speed: f32,
    torque: f32,
}
impl Gate {
    pub fn new() -> Self {
        Self {
            enabled: true,
            speed: -0.3,
            torque: 80.,
        }
    }
    fn set_speed(&mut self, s: &mut SimWorld, v: f32) {
        self.speed = v.clamp(-0.3, 0.3);
        s.revolute_set_motor_speed(0, self.speed);
        s.joint_wake_bodies(0);
    }
}
impl Controls for Gate {
    fn controls(&self, _: &SimWorld) -> Vec<(String, bool)> {
        vec![
            ("Motor".into(), self.enabled),
            (format!("Max Torque    {:.0}", self.torque), false),
            (format!("Speed    {:.2}   A / D", self.speed), false),
        ]
    }
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool {
        let t = t.clamp(0., 1.);
        match i {
            0 => {
                self.enabled = !self.enabled;
                s.revolute_enable_motor(0, self.enabled);
            }
            1 => {
                self.torque = (100. * t).round();
                s.revolute_set_max_motor_torque(0, self.torque);
            }
            2 => self.set_speed(s, (60. * t - 30.).round() / 100.),
            _ => (),
        }
        s.joint_wake_bodies(0);
        i != 0
    }
    fn before_step(&mut self, s: &mut SimWorld, keys: [bool; 4], _: u64, _: &mut Vec<[f32; 4]>) {
        if keys[0] {
            self.set_speed(s, self.speed - 0.01);
        }
        if keys[1] {
            self.set_speed(s, self.speed + 0.01);
        }
    }
}

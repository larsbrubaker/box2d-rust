use super::*;
use crate::tree::TreePanel;
pub trait Controls {
    fn skip(&mut self) -> bool {
        false
    }
    fn details(&self) -> &str {
        ""
    }
    fn overlay(&self, _lines: &mut Vec<[f32; 4]>) {}
    fn input(&mut self, _key: &Key) -> bool {
        false
    }
    fn run_state(&self) -> Option<(u64, bool)> {
        None
    }
    fn before_step(
        &mut self,
        _s: &mut SimWorld,
        _keys: [bool; 4],
        _frame: u64,
        _lines: &mut Vec<[f32; 4]>,
    ) {
    }
    fn camera(&self, _s: &SimWorld, _camera: &mut [f64; 3]) {}
    fn controls(&self, s: &SimWorld) -> Vec<(String, bool)>;
    fn adjust(&mut self, s: &mut SimWorld, i: usize, t: f32) -> bool;
    fn after_step(
        &mut self,
        _s: &mut SimWorld,
        _substeps: i32,
        _info: &mut String,
        _points: &mut Vec<[f32; 2]>,
    ) {
    }
    fn point_color(&self, _i: usize) -> u32 {
        0xe13964
    }
}
pub struct Sample {
    pub controls: Option<Box<dyn Controls>>,

    pub hinges: Option<determinism::Hinges>,
    pub joint_panel: Option<joint_controls::Panel>,
    pub dynamic: Option<box2d_wasm::DynamicMover>,
    pub speed_scale: f32,
    pub experiment: Option<restitution::Experiment>,
    pub sim: SimWorld,
    pub home: [f64; 3],
    pub gravity: f32,
    pub lines: Vec<[f32; 4]>,
    pub points: Vec<[f32; 2]>,
    pub mover: Option<[f32; 2]>,
    pub info: String,
    name: &'static str,
    group: &'static str,
    pub world_query: Option<collision::world::WorldQuery>,
    pub query: Option<collision::Query>,
    pub tree: Option<TreePanel>,
    pub bodies: Option<bodies::Bodies>,
    pub geometric: Option<character::Geometric>,
    pub ghost: Option<box2d_wasm::Ghost>,
    pub water: [f32; 3],
    pub locks: [bool; 3],
    pub wake: bool,
    pub merged: bool,
    events: [u64; 5],
    pub replay: Option<box2d_wasm::SimPlayer>,
}
impl Default for Sample {
    fn default() -> Self {
        Self {
            joint_panel: None,
            experiment: None,
            dynamic: None,
            speed_scale: 1.,
            sim: SimWorld::new(-10.),
            home: [0., 5., 10.],
            gravity: -10.,
            lines: vec![],
            points: vec![],
            mover: None,
            info: String::new(),
            name: "",
            group: "",
            world_query: None,
            query: None,
            tree: None,
            controls: None,
            bodies: None,
            hinges: None,
            geometric: None,
            ghost: None,
            water: [6., 2., 0.],
            locks: [false, false, true],
            wake: true,
            merged: false,
            events: [0; 5],
            replay: None,
        }
    }
}
impl Sample {
    pub fn new(g: usize, i: usize) -> Self {
        let (name, home, gravity, data) = SCENES[g][i];
        let group = GROUPS[g];
        let mut a = Self {
            sim: SimWorld::new(gravity),
            home,
            name,
            group,
            ..Default::default()
        };
        let s = &mut a.sim;
        recipe::apply(s, data);
        if group == "Determinism" {
            a.hinges = Some(determinism::Hinges::new(s, name == "Rollback"));
        }
        if group == "Bodies" {
            a.bodies = Some(bodies::Bodies::new(name));
        }
        if group == "Joints" {
            a.joint_panel = joint_controls::Panel::new(name, s);
        }
        match (group, name) {
            (_, "Buoyancy") => {
                a.home = [0., 6., 9.];
                let tank = s.add_body(0., 0., 0., 0);
                s.attach_segment(tank, -10., 0., 10., 0.);
                for x in [-10., 10.] {
                    s.attach_segment(tank, x, 0., x, 14.);
                }
                let mut seed = 12345u32;
                let mut random = || {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    (seed % 32768) as f32 / 32767.
                };
                for _ in 0..if group == "Benchmark" { 160 } else { 20 } {
                    let id = s.add_body(
                        16. * random() - 8.,
                        12. + 4. * random(),
                        std::f32::consts::PI * (2. * random() - 1.),
                        2,
                    );
                    let d = [0.5, 1., 1.5, 3.][(random() * 4.) as usize % 4];
                    let kind = (random() * 5.) as usize;
                    let r = 0.25 + 0.35 * random();
                    match kind {
                        0 => s.attach_circle(id, 0., 0., r, d, 0.6, 0.),
                        1 => s.attach_capsule(id, -r, 0., r, 0., 0.5 * r, d, 0.6, 0.),
                        2 => s.attach_box(id, 2. * r, 0.5 * r, 0., 0., 0., d, 0.6, 0.),
                        3 => s.attach_rounded_box(id, r, 0.5 * r, 0.25 * r, d, 0.6, 0.),
                        _ => s.attach_polygon(
                            id,
                            &[-r, -r, r, -r, 1.5 * r, 0., 0., 1.5 * r, -r, r],
                            0.,
                            d,
                            0.6,
                            0.,
                        ),
                    }
                }
            }
            ("Benchmark", "Many Tumblers") => {
                a.home = [-4., -4., 11.];
                for x in [-8., 0.] {
                    for y in [-8., 0.] {
                        for k in 0..36 {
                            s.add_circle(
                                x + (k % 6) as f32 * 0.32 - 0.8,
                                y + (k / 6) as f32 * 0.32,
                                0.15,
                                1.,
                            );
                        }
                    }
                }
            }
            ("Benchmark", "Capacity") => {
                a.home = [0., 25., 32.];
                for i in 0..600 {
                    s.add_box((i % 30) as f32 - 15., (i / 30) as f32 + 10., 0.49, 0.49, 1.);
                }
            }
            ("Character", "Geometric Mover") => {
                a.geometric = Some(character::Geometric::new());
                a.mover = Some([0., 8.]);
            }
            ("Character", "Dynamic Mover") => {
                a.dynamic = Some(box2d_wasm::DynamicMover::new(s));
            }
            ("Character", "Ghost Culling") => {
                a.ghost = Some(box2d_wasm::Ghost::new(s));
            }
            ("Collision", "Dynamic Tree") => {
                a.home = [500., 500., 525.];
                a.tree = Some(TreePanel::new());
            }
            (
                "Collision",
                "Manifold" | "Smooth Manifold" | "Time of Impact" | "Ray Cast" | "Shape Distance"
                | "Shape Cast",
            ) => {
                a.query = Some(collision::Query::new(name));
            }
            ("Collision", "Cast World" | "Overlap World") => {
                a.world_query = Some(collision::world::WorldQuery::new(
                    s,
                    name == "Overlap World",
                ));
            }
            ("Benchmark", "Queries") => {
                a.home = [0., 5., 10.];
                s.set_gravity(0., 0.);
                let n = 500;
                for j in 0..n {
                    let angle = j as f32 * 2.4;
                    let d = 3. + (j % 6) as f32;
                    s.add_box_rotated(d * angle.cos(), 5. + d * angle.sin(), 0.6, 0.4, 1., angle);
                }
            }
            ("Continuous", "Safety Factor" | "Bounce House" | "Skinny Box" | "Chain Drop") => {
                if name == "Safety Factor" {
                    a.home = [0., 3., 6.];
                }
                a.controls = Some(Box::new(continuous::DropTest::new(s, name)));
            }
            ("Continuous", "Drop") => a.controls = Some(Box::new(continuous::DropScenes::new(s))),
            ("Continuous", "Bounce Humans") => {
                a.controls = Some(Box::new(continuous::BounceHumans::default()))
            }
            ("Continuous", "Ghost Bumps") => a.controls = Some(Box::new(continuous::Bumps::new(s))),
            ("Continuous", "Wave Drop" | "Rough Wave Drop") => {
                let rough = name == "Rough Wave Drop";
                a.home = [0., 5., if rough { 12. } else { 22. }];
                a.controls = Some(Box::new(wave::Wave::new(s, rough)));
            }
            ("Continuous", "Polygon Chains") => {
                a.home = [0., 10., 20.];
                a.controls = Some(Box::new(polygon_chains::Comparison::new(s)));
            }
            ("Geometry", "Chain Builder") => {
                a.home = [0., 0., 0.5];
                a.chain_outline(false);
            }
            ("Geometry", "Convex Hull") => {
                a.home = [0.5, 0., 7.5];
                a.show_hull(box2d_wasm::geometry_hull_reset());
            }
            ("Robustness", "Cart" | "Overlap Recovery" | "Multiple Prismatic") => {
                a.controls = Some(Box::new(robustness::Tuning::new(s, name)))
            }
            ("World", "Far Gate") => {
                a.controls = Some(Box::new(world_samples::Gate::new()));
                a.info = "Single precision   1000 km   grid 0.0625 m   teeth 0.12 m".into();
            }
            ("World", "Tiles") => {
                a.home[0] = -20. * world_samples::CYCLES as f64;
                a.controls = Some(Box::new(world_samples::Tiles::new(s)));
            }
            ("Issues", "Bullet Thin Plate") => {
                a.controls = Some(Box::new(thin_plate::Plates::new(s)))
            }
            ("Stacking", "Vertical Stack") => a.controls = Some(Box::new(stacking::Stack::new(s))),
            ("Stacking", "Cliff") => a.controls = Some(Box::new(stacking::Cliff::new(s))),
            ("Joints", "Desk Lamp") => s.desk_lamp(),
            ("Joints", "Locked Joints") => {
                let ground = s.add_body(0., 0., 0., 0);
                s.body_set_name(ground, "lock ground");
            }
            ("Joints", "Motion Lock Joint") => {
                let ground = s.add_segment(-20., 0., 20., 0.);
                for (x, label, lx, ly) in [
                    (-6., "point", true, true),
                    (0., "line x", false, true),
                    (6., "line y", true, false),
                ] {
                    let id = s.add_body(x, 4., 0., 2);
                    s.body_set_name(id, label);
                    s.enable_body_sleep(id, false);
                    s.attach_box(id, 1., 0.5, 0., 0., 0., 1., 0.6, 0.);
                    s.add_motion_lock(ground, id, lx, ly, true);
                }
                let platform = s.add_body(0., 8., 0., 2);
                s.body_set_name(platform, "platform");
                s.enable_body_sleep(platform, false);
                s.set_motion_locks(platform, false, false, true);
                s.attach_box(platform, 2., 0.05, 0., 0., 0., 1., 0.6, 0.);
                let md = s.get_mass_data(platform);
                s.set_mass_data(platform, 1., 0., 0., md[3] / md[0]);
                s.add_motion_lock(ground, platform, true, true, false);
                let ball = s.add_body(0., 9., 0., 2);
                s.enable_body_sleep(ball, false);
                s.attach_circle(ball, 0., 0., 0.5, 1., 0.6, 0.);
                let md = s.get_mass_data(ball);
                s.set_mass_data(ball, 10., 0., 0., 10. * md[3] / md[0]);
            }
            ("Joints", "Theo Jansen") => s.theo_jansen(),
            ("Replay", "Viewer") => {
                floor(s);
                for j in 0..8 {
                    s.add_bouncy_ball(j as f32 * 1.5 - 5., j as f32 + 3., 0.6, 0.85);
                }
                assert!(s.start_recording());
                for _ in 0..240 {
                    s.step(DT, 4);
                }
                a.replay = box2d_wasm::SimPlayer::open(&s.stop_recording());
            }
            ("Restitution", _) => {
                let mut experiment = restitution::Experiment::new(name);
                experiment.build(name, s, &mut a.lines);
                a.experiment = Some(experiment);
            }
            ("Shapes", "Tangent Speed") => {
                for j in 0..12 {
                    s.add_box(j as f32 * 1.2, 0., 0.4, 0.4, 1.);
                }
            }
            _ => {}
        }
        a.gravity = a.sim.get_gravity()[1];
        a
    }
    pub fn show_hull(&mut self, v: Vec<f32>) {
        let n = 6 + 2 * v[1] as usize;
        self.points = v[6..n].as_chunks::<2>().0.to_vec();
        let h = v[n..].as_chunks::<2>().0;
        self.lines.clear();
        for (j, &[x, y]) in h.iter().enumerate() {
            let [u, w] = h[(j + 1) % h.len()];
            self.lines.push([x, y, u, w]);
        }
        self.info = format!(
            "Generation {}   {} vertices   {} {} {}",
            v[0] as i32,
            h.len(),
            if v[2] == 0. { "Failed" } else { "" },
            if v[4] != 0. { "Auto" } else { "" },
            if v[5] != 0. { "Bulk" } else { "" }
        );
    }
    pub fn chain_outline(&mut self, merged: bool) {
        use box2d_rust::{
            chain_builder::compute_chains,
            geometry::{make_box, make_offset_box},
            math_functions::{Vec2, ROT_IDENTITY},
        };
        self.merged = merged;
        self.lines.clear();
        self.points.clear();
        let shapes = [
            make_box(0.5, 0.1),
            make_offset_box(0.2, 0.1, Vec2 { x: 0., y: 0.2 }, ROT_IDENTITY),
        ];
        let loops = if merged {
            compute_chains(&shapes, 0.).chains
        } else {
            shapes
                .iter()
                .map(|p| p.vertices[..p.count as usize].to_vec())
                .collect()
        };
        for points in loops {
            for (i, p) in points.iter().enumerate() {
                let q = points[(i + 1) % points.len()];
                self.lines.push([p.x, p.y, q.x, q.y]);
                if merged {
                    self.points.push([p.x, p.y]);
                }
            }
        }
    }
    pub fn toggle_lock(&mut self, i: usize) {
        self.locks[i] = !self.locks[i];
        let [x, y, rotation] = self.locks;
        let s = &mut self.sim;
        while s.joint_count() > 6 {
            s.remove_last_joint();
        }
        for b in 1..=6 {
            s.set_motion_locks(b, false, false, rotation);
            if x || y {
                s.add_motion_lock(7, b, x, y, false);
            }
            s.set_awake(b, true);
        }
    }
    pub fn advance(&mut self, keys: [bool; 4], frame: u64, substeps: i32) {
        let s = &mut self.sim;
        if self.query.is_some() {
            return;
        }
        let axis = keys[1] as i32 - keys[0] as i32;
        let time = frame as f32 * DT;
        if let Some(player) = &mut self.replay {
            player.step_frame();
            return;
        }
        if let Some(c) = &mut self.controls {
            if c.skip() {
                return;
            }
            c.before_step(s, keys, frame, &mut self.lines);
        }
        if let Some(m) = &mut self.dynamic {
            m.update(
                s,
                DT,
                axis as f32,
                self.speed_scale,
                keys[2],
                &mut self.lines,
            );
        }
        if let Some(m) = &mut self.geometric {
            m.elevator(s);
        }
        if let Some(g) = &mut self.ghost {
            let [x, y] = g.step(s, DT, substeps);
            self.info = format!(
                "Rejected {}     Horizontal velocity {x:.3} / {y:.3}",
                g.rejected
            );
            return;
        }
        if let Some(panel) = &mut self.joint_panel {
            panel.before_step(s, keys);
        }
        if self.group == "Continuous"
            && matches!(self.name, "Pixel Imperfect" | "Restitution Threshold")
        {
            self.info = format!(
                "p.x = {:.9}   v.y = {:.9}",
                s.body_world_point(1, 0., 0.)[0],
                s.get_linear_velocity(1)[1]
            );
        }

        if self.name == "Buoyancy" {
            let [level, density, current] = self.water;
            s.buoyancy_step(level, density, current, self.wake);
            self.wake = false;
        }
        match (self.group, self.name) {
            ("Shapes", "Wind") => {
                for i in 1..=10 {
                    s.apply_wind_to_body(
                        i,
                        6. + 0.5 * (time * 3.).sin(),
                        0.5 * (time * 4.).cos(),
                        1.,
                        0.75,
                        true,
                    );
                }
            }
            ("Benchmark", "Shape Distance") => {
                s.set_transform(1, 1.3 * time.cos(), 1.3 * time.sin(), time);
            }
            _ => {}
        }
        if keys[3] {
            match self.name {
                "Locked Joints" => s.apply_linear_impulse_to_center(1, 100., 0., true),
                "Motion Lock Joint" => {
                    for b in 1..=3 {
                        s.apply_linear_impulse_to_center(b, 5., 5., true);
                        s.apply_angular_impulse(b, 2.);
                    }
                }
                _ => {}
            }
        }
        if let Some(b) = &mut self.bodies {
            b.before(s, &mut self.lines, &mut self.points);
        }
        s.step(DT, substeps);
        if self.name == "Pinball" {
            let speed = if keys[0] { 20. } else { -10. };
            s.revolute_set_motor_speed(0, speed);
            s.revolute_set_motor_speed(1, -speed);
            self.info = "A   Flippers".into();
        }
        if let Some(c) = &mut self.controls {
            c.after_step(s, substeps, &mut self.info, &mut self.points);
            c.overlay(&mut self.lines);
        }
        if let Some(b) = &mut self.bodies {
            b.after(s, &mut self.lines, &mut self.info);
        }
        if self.name == "User Constraint" {
            let [a, b] = s.user_constraint(DT, &mut self.lines);
            self.info = format!("Forces {a:.2}, {b:.2} N");
        }
        if let Some(panel) = &mut self.joint_panel {
            self.info = match self.name {
                "Door" => format!("Max translation error {:.6}", panel.translation_error(s)),
                "Driving" => format!("{:.2} km/h", s.get_linear_velocity(27)[0] * 3.6),
                "Cantilever" => format!("Tip y {:.2}", s.body_world_point(8, 0., 0.)[1]),
                "Desk Lamp" => format!(
                    "Post / elbow {:.2} / {:.2} N m    Springs {:.2} / {:.2} N",
                    s.revolute_get_motor_torque(0),
                    s.revolute_get_motor_torque(4),
                    s.distance_spring_force(5),
                    s.distance_spring_force(6)
                ),
                "Motor Joint" => {
                    let f = s.joint_constraint_ft(0);
                    format!("Force ({:.0}, {:.0})    Torque {:.0}", f[0], f[1], f[2])
                }
                "Prismatic" => format!(
                    "Motor force {:.1}    Translation {:.1}    Speed {:.8}",
                    s.prismatic_get_motor_force(0),
                    s.prismatic_get_translation(0),
                    s.prismatic_get_current_speed(0)
                ),
                "Revolute" => format!(
                    "Angle {:.1}°    Motor torques {:.1} / {:.1}",
                    s.revolute_get_angle(0).to_degrees(),
                    s.revolute_get_motor_torque(0),
                    s.revolute_get_motor_torque(1)
                ),
                "Wheel" => format!("Motor torque {:.1}", s.wheel_get_motor_torque(0)),
                _ => String::new(),
            }
        }
        if let Some(m) = &self.dynamic {
            let p = s.body_world_center(1);
            self.lines
                .push([p[0], p[1], p[0] + m.velocity.x, p[1] + m.velocity.y]);
            self.info = format!(
                "Position {:.2}, {:.2}     Velocity {:.2}, {:.2}",
                p[0], p[1], m.velocity.x, m.velocity.y
            );
        }
        if let Some(e) = &mut self.experiment {
            e.measure(self.name, s, &mut self.lines);
        }
        if self.name == "Motion Lock Joint" {
            self.info = format!(
                "10 kg circle on 1 kg platform    gap {:.3} m",
                s.body_world_center(5)[1] - 8.55
            );
        }
        if let Some(m) = &mut self.geometric {
            self.mover = Some(m.update(
                s,
                axis as f32,
                keys[2],
                &mut self.lines,
                &mut self.points,
                &mut self.info,
            ));
        }
        match (self.group, self.name) {
            ("Events", _) => {
                for (total, n) in self.events.iter_mut().zip(s.event_counts()) {
                    *total += n as u64;
                }
                let [start, end, hits, enter, exit] = self.events;
                self.info = format!(
                    "Contacts +{start} / -{end}    Hits {hits}    Sensors +{enter} / -{exit}"
                );
                self.points = s
                    .hit_events()
                    .as_chunks::<3>()
                    .0
                    .iter()
                    .map(|v| [v[0], v[1]])
                    .collect();
            }
            ("Collision", "Cast World" | "Overlap World") => {
                self.world_query.as_mut().unwrap().update(s, true);
            }
            ("Geometry", "Convex Hull") => {
                self.show_hull(box2d_wasm::geometry_hull_step(true));
            }
            ("Collision", "Dynamic Tree") => {
                let t = self.tree.as_mut().unwrap();
                self.info = t.tick();
            }
            ("Benchmark", "Queries" | "Cast") => {
                self.lines.clear();
                self.points.clear();
                let n = if self.group == "Benchmark" { 128 } else { 1 };
                let [x, y, r] = self.home.map(|x| x as f32);
                for i in 0..n {
                    let t = time + i as f32 * std::f32::consts::TAU / n as f32;
                    let (dx, dy) = (r * t.cos(), r * t.sin());
                    let q = s.cast_ray_closest(x, y, dx, dy);
                    self.lines.push([x, y, x + q[5] * dx, y + q[5] * dy]);
                    if q[0] > 0. {
                        self.points.push([q[1], q[2]]);
                    }
                }
            }
            ("Determinism", _) => self
                .hinges
                .as_mut()
                .unwrap()
                .advance(s, frame, &mut self.info),
            _ => {}
        }
    }
}
fn floor(s: &mut SimWorld) {
    s.add_static_box(0., -1., 20., 1.);
}

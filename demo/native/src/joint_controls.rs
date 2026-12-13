//! Interactive parameters for the joint samples in sample_joints.cpp.
use super::SimWorld;

#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Field {
    Limit,
    Motor,
    Strength,
    Speed,
    Spring,
    Hertz,
    Damping,
    SpringTorque,
    Degrees,
    Translation,
    Length,
    Tension,
    Compression,
    Min,
    Max,
    Count,
    Impulse,
    Explode,
    ArmSpring,
    HeadSpring,
    SpringDamping,
    Post,
    Elbow,
    Head,
    Gravity,
    BreakForce,
    Magnitude,
    JointHz,
    JointDamping,
    Friction,
    LinearHz,
    AngularHz,
    LinearDamping,
    AngularDamping,
    GravityScale,
    Collide,
    Respawn,
    Scale,
}
use Field::*;
pub struct Control {
    pub field: Field,
    pub label: &'static str,
    pub value: f32,
    range: Option<(f32, f32)>,
}
impl Control {
    fn slider(field: Field, label: &'static str, value: f32, min: f32, max: f32) -> Self {
        Self {
            field,
            label,
            value,
            range: Some((min, max)),
        }
    }
    fn check(field: Field, label: &'static str, value: bool) -> Self {
        Self {
            field,
            label,
            value: value as u8 as f32,
            range: None,
        }
    }
    pub fn caption(&self) -> String {
        match self.range {
            None => self.label.into(),
            Some(_) if self.field == Count => format!("{}  {}", self.label, self.value),
            _ => format!("{}  {:.2}", self.label, self.value),
        }
    }
    pub fn checked(&self) -> bool {
        self.range.is_none() && self.value != 0.
    }
}

pub struct Panel {
    time: f32,
    throttle: f32,
    max_error: f32,
    name: &'static str,
    controls: Vec<Control>,
    links: Vec<(usize, usize)>,
}
impl Panel {
    pub fn new(name: &'static str, s: &mut SimWorld) -> Option<Self> {
        let slider = Control::slider;
        let check = Control::check;
        let mut links = vec![];
        let controls = match name {
            "Ragdoll" => vec![
                slider(Friction, "Friction", 0.03, 0., 1.),
                slider(Hertz, "Hertz", 5., 0., 10.),
                slider(Damping, "Damping", 0.5, 0., 4.),
                check(Respawn, "Respawn", false),
            ],
            "Scale Ragdoll" => vec![slider(Scale, "Scale", 1., 0.1, 10.)],
            "Bridge" => vec![
                slider(Friction, "Joint friction", 200., 0., 10000.),
                slider(Hertz, "Spring Hz", 2., 0., 30.),
                slider(Damping, "Spring damping", 0.7, 0., 2.),
                slider(JointHz, "Constraint Hz", 60., 15., 240.),
                slider(JointDamping, "Constraint damping", 0., 0., 10.),
            ],
            "Ball & Chain" => vec![slider(Friction, "Joint friction", 100., 0., 1000.)],
            "Cantilever" => vec![
                slider(LinearHz, "Linear Hertz", 15., 0., 20.),
                slider(LinearDamping, "Linear damping", 0.5, 0., 10.),
                slider(AngularHz, "Angular Hertz", 5., 0., 20.),
                slider(AngularDamping, "Angular damping", 0.5, 0., 10.),
                slider(GravityScale, "Gravity scale", 1., -1., 1.),
                check(Collide, "Collide connected", false),
            ],
            "Driving" => vec![
                slider(Hertz, "Spring Hertz", 5., 0., 20.),
                slider(Damping, "Damping ratio", 0.7, 0., 10.),
                slider(Speed, "Speed", 35., 0., 50.),
                slider(Strength, "Torque", 5., 0., 10.),
            ],
            "Scissor Lift" => vec![
                check(Motor, "Motor", false),
                slider(Strength, "Max force", 2000., 0., 3000.),
                slider(Speed, "Speed", 0.25, -0.3, 0.3),
            ],
            "Gear Lift" => vec![
                check(Motor, "Motor", true),
                slider(Strength, "Max torque", 80., 0., 100.),
                slider(Speed, "Speed", 0., -0.3, 0.3),
            ],
            "Door" => vec![
                check(Impulse, "Impulse", false),
                slider(Magnitude, "Magnitude", 50000., 1000., 100000.),
                slider(JointHz, "Hertz", 240., 15., 480.),
                slider(JointDamping, "Damping", 1., 0., 10.),
                check(Limit, "Limit", true),
            ],
            "Breakable" => vec![
                slider(BreakForce, "Break force", 1000., 0., 10000.),
                slider(Gravity, "Gravity", s.get_gravity()[1], -50., 50.),
            ],
            "Separation" => vec![
                slider(Gravity, "Gravity", s.get_gravity()[1], -500., 500.),
                slider(Magnitude, "Magnitude", 500., 0., 1000.),
                slider(JointHz, "Hertz", 60., 15., 120.),
                slider(JointDamping, "Damping", 2., 0., 10.),
                check(Impulse, "Impulse", false),
            ],
            "Desk Lamp" => vec![
                slider(ArmSpring, "Arm spring", 5., 0., 20.),
                slider(HeadSpring, "Head spring", 5., 0., 20.),
                slider(SpringDamping, "Spring damping", 4., 0., 5.),
                slider(Post, "Post friction", 100., 0., 20.),
                slider(Elbow, "Elbow friction", 100., 0., 60.),
                slider(Head, "Head", 0., -1.2, 1.2),
            ],
            "Theo Jansen" => vec![
                check(Motor, "Motor", true),
                slider(Speed, "Speed", 2., -5., 5.),
            ],
            "Motor Joint" => vec![
                slider(Speed, "Speed", 1., -5., 5.),
                slider(Strength, "Max force", 5000., 0., 10000.),
                slider(SpringTorque, "Max torque", 500., 0., 10000.),
                check(Impulse, "Apply impulse", false),
            ],
            "Top Down Friction" => vec![check(Explode, "Explode", false)],
            "Distance Joint" => {
                links.push((1, 0));
                vec![
                    slider(Length, "Length", 1., 0.1, 4.),
                    check(Spring, "Spring", false),
                    slider(Tension, "Tension", 2000., 0., 4000.),
                    slider(Compression, "Compression", 100., 0., 200.),
                    slider(Hertz, "Hertz", 5., 0., 15.),
                    slider(Damping, "Damping", 0.5, 0., 4.),
                    check(Limit, "Limit", false),
                    slider(Min, "Min length", 1., 0.1, 4.),
                    slider(Max, "Max length", 1., 0.1, 4.),
                    slider(Count, "Count", 1., 1., 10.),
                ]
            }
            "Revolute" | "Prismatic" | "Wheel" => {
                let wheel = name == "Wheel";
                let rev = name == "Revolute";
                let speed = if name == "Prismatic" { 40. } else { 20. };
                let mut fields = vec![
                    check(Limit, "Limit", !rev),
                    check(Motor, "Motor", wheel),
                    if wheel {
                        slider(Strength, "Torque", 5., 0., 20.)
                    } else if rev {
                        slider(Strength, "Max torque", 1000., 0., 5000.)
                    } else {
                        slider(Strength, "Max force", 25., 0., 200.)
                    },
                    slider(Speed, "Speed", if rev { 1. } else { 2. }, -speed, speed),
                    check(Spring, "Spring", wheel),
                    slider(
                        Hertz,
                        "Hertz",
                        if rev { 2. } else { 1. },
                        0.,
                        if rev { 30. } else { 10. },
                    ),
                    slider(Damping, "Damping", if wheel { 0.7 } else { 0.5 }, 0., 2.),
                ];
                if rev {
                    s.revolute_set_max_spring_torque(0, 5000.);
                    fields.push(slider(SpringTorque, "Spring torque", 5000., 0., 5000.));
                    fields.push(slider(Degrees, "Degrees", 45., -180., 180.));
                } else if !wheel {
                    fields.push(slider(Translation, "Translation", 0., -15., 15.));
                }
                fields
            }
            _ => return None,
        };
        Some(Self {
            time: 0.,
            throttle: 0.,
            max_error: 0.,
            name,
            controls,
            links,
        })
    }
    fn value(&self, key: Field) -> f32 {
        self.controls.iter().find(|c| c.field == key).unwrap().value
    }
    pub fn visible(&self) -> impl Iterator<Item = &Control> {
        self.controls.iter().filter(|c| match c.field {
            _ if !matches!(
                self.name,
                "Prismatic" | "Wheel" | "Revolute" | "Distance Joint"
            ) =>
            {
                true
            }
            Strength | Speed => self.value(Motor) != 0.,
            Hertz | Damping | SpringTorque | Degrees | Translation | Tension | Compression => {
                self.value(Spring) != 0.
            }
            Min | Max => self.value(Limit) != 0.,
            _ => true,
        })
    }
    pub fn walker_key(&mut self, s: &mut SimWorld, key: char) {
        match key {
            'a' => s.revolute_set_motor_speed(0, -self.value(Speed)),
            's' => s.revolute_set_motor_speed(0, 0.),
            'd' => s.revolute_set_motor_speed(0, self.value(Speed)),
            'f' => {
                self.change(s, Motor, 0.);
            }
            _ => return,
        }
        s.joint_wake_bodies(0);
    }
    pub fn advance_target(&mut self, s: &mut SimWorld, dt: f32) {
        self.time += self.value(Speed) * dt;
        let t = self.time;
        s.set_target_transform(1, 6. * (2. * t).sin(), 8. + 4. * t.sin(), 2. * t, dt, true);
    }
    fn rebuild(&mut self, s: &mut SimWorld, count: usize) {
        for &(_, joint) in &self.links {
            s.destroy_joint(joint);
        }
        for (body, _) in self.links.drain(..) {
            s.destroy_body(body);
        }
        let length = self.value(Length);
        let mut prev = 0;
        for i in 0..count {
            let x = length * (i + 1) as f32;
            let body = s.add_body(x, 20., 0., 2);
            s.set_angular_damping(body, 1.);
            s.attach_circle(body, 0., 0., 0.25, 20., 0.6, 0.);
            let joint = s.add_distance_joint_ex(
                prev,
                body,
                length * i as f32,
                20.,
                x,
                20.,
                length,
                self.value(Spring) != 0.,
                self.value(Hertz),
                self.value(Damping),
                self.value(Tension),
                self.value(Compression),
                self.value(Limit) != 0.,
                self.value(Min),
                self.value(Max),
                false,
            );
            prev = body;
            self.links.push((body, joint));
        }
    }
    pub fn change(&mut self, s: &mut SimWorld, key: Field, fraction: f32) -> bool {
        match key {
            Respawn => {
                s.destroy_human(0);
                s.create_human(
                    0.,
                    25.,
                    1.,
                    self.value(Friction),
                    self.value(Hertz),
                    self.value(Damping),
                    1,
                    false,
                    0,
                );
                return false;
            }
            Impulse if self.name == "Door" => {
                let p = s.body_world_point(1, 0., 1.5);
                s.apply_linear_impulse(1, self.value(Magnitude), 0., p[0], p[1], true);
                self.max_error = 0.;
                return false;
            }
            Impulse if self.name == "Separation" => {
                let m = self.value(Magnitude);
                for i in 1..=5 {
                    let p = s.body_world_point(i, 1., 1.);
                    s.apply_linear_impulse(i, m, -m, p[0], p[1], true);
                }
                return false;
            }
            Impulse => {
                s.apply_linear_impulse_to_center(2, 100., 0., true);
                return false;
            }
            Explode => {
                s.explode(0., 10., 10., 5., 10.);
                return false;
            }
            _ => {}
        }
        let c = self.controls.iter_mut().find(|c| c.field == key).unwrap();
        let drag = c.range.is_some();
        let mut v = match c.range {
            None => 1. - c.value,
            Some((lo, hi)) => lo + (hi - lo) * fraction.clamp(0., 1.),
        };
        if key == Count {
            v = v.round();
        } else if drag {
            // Round to the sample's slider display precision, including
            // ties to even and decimal midpoints represented as f32.
            let digits = match (self.name, key) {
                (_, Scale | ArmSpring | HeadSpring | Head)
                | ("Ragdoll", Friction)
                | ("Scissor Lift" | "Gear Lift", Speed) => 2,
                (_, Tension | Compression) => 3,
                ("Bridge" | "Driving", Hertz) => 0,
                ("Theo Jansen", Speed)
                | ("Driving", Strength)
                | ("Breakable", Gravity)
                | (
                    _,
                    BreakForce | GravityScale | Post | SpringDamping | Length | Min | Max | Hertz
                    | Damping | Translation | LinearDamping | AngularDamping | JointDamping,
                ) => 1,
                _ => 0,
            };
            v = format!("{v:.digits$}").parse().unwrap();
        }
        if v == c.value {
            return drag;
        }
        c.value = v;
        let on = v != 0.;
        if self.name == "Ragdoll" || self.name == "Scale Ragdoll" {
            match key {
                Scale => s.human_set_scale(0, v),
                Hertz => s.human_set_joint_spring_hertz(0, v),
                Damping => s.human_set_joint_damping_ratio(0, v),
                Friction => s.human_set_joint_friction_torque(0, v),
                _ => unreachable!(),
            }
            return drag;
        }
        if matches!(
            self.name,
            "Bridge"
                | "Ball & Chain"
                | "Cantilever"
                | "Driving"
                | "Scissor Lift"
                | "Gear Lift"
                | "Door"
                | "Breakable"
                | "Separation"
        ) {
            self.apply_linkage(s, key, v);
        } else if self.name == "Desk Lamp" {
            let id = match key {
                ArmSpring => {
                    s.distance_set_spring_hertz(5, v);
                    5
                }
                HeadSpring => {
                    s.distance_set_spring_hertz(6, v);
                    6
                }
                SpringDamping => {
                    s.distance_set_spring_damping(5, v);
                    s.joint_wake_bodies(5);
                    s.distance_set_spring_damping(6, v);
                    6
                }
                Post => {
                    s.revolute_set_max_motor_torque(0, v);
                    0
                }
                Elbow => {
                    s.revolute_set_max_motor_torque(4, v);
                    4
                }
                Head => {
                    s.revolute_set_target_angle(7, v);
                    7
                }
                _ => unreachable!(),
            };
            s.joint_wake_bodies(id);
        } else if self.name == "Motor Joint" {
            match key {
                Speed => {}
                Strength => s.motor_set_max_spring_force(0, v),
                SpringTorque => s.motor_set_max_spring_torque(0, v),
                _ => unreachable!(),
            }
        } else if key == Count {
            self.rebuild(s, v as usize);
        } else if self.name == "Distance Joint" {
            for &(_, j) in &self.links {
                match key {
                    Length => s.distance_set_length(j, v),
                    Spring => s.distance_enable_spring(j, on),
                    Tension | Compression => s.distance_set_spring_force_range(
                        j,
                        -self.value(Tension),
                        self.value(Compression),
                    ),
                    Hertz => s.distance_set_spring_hertz(j, v),
                    Damping => s.distance_set_spring_damping(j, v),
                    Limit => s.distance_enable_limit(j, on),
                    Min | Max => s.distance_set_length_range(j, self.value(Min), self.value(Max)),
                    _ => unreachable!(),
                }
                s.joint_wake_bodies(j);
            }
        } else {
            match (self.name, key) {
                ("Theo Jansen", Motor) => s.revolute_enable_motor(0, on),
                ("Theo Jansen", Speed) => s.revolute_set_motor_speed(0, v),
                ("Revolute", Limit) => s.revolute_enable_limit(0, on),
                ("Revolute", Motor) => s.revolute_enable_motor(0, on),
                ("Revolute", Strength) => s.revolute_set_max_motor_torque(0, v),
                ("Revolute", Speed) => s.revolute_set_motor_speed(0, v),
                ("Revolute", Spring) => s.revolute_enable_spring(0, on),
                ("Revolute", Hertz) => s.revolute_set_spring_hertz(0, v),
                ("Revolute", Damping) => s.revolute_set_spring_damping(0, v),
                ("Wheel", Limit) => s.wheel_enable_limit(0, on),
                ("Wheel", Motor) => s.wheel_enable_motor(0, on),
                ("Wheel", Strength) => s.wheel_set_max_motor_torque(0, v),
                ("Wheel", Speed) => s.wheel_set_motor_speed(0, v),
                ("Wheel", Spring) => s.wheel_enable_spring(0, on),
                ("Wheel", Hertz) => s.wheel_set_spring_hertz(0, v),
                ("Wheel", Damping) => s.wheel_set_spring_damping(0, v),
                ("Prismatic", Limit) => s.prismatic_enable_limit(0, on),
                ("Prismatic", Motor) => s.prismatic_enable_motor(0, on),
                ("Prismatic", Strength) => s.prismatic_set_max_motor_force(0, v),
                ("Prismatic", Speed) => s.prismatic_set_motor_speed(0, v),
                ("Prismatic", Spring) => s.prismatic_enable_spring(0, on),
                ("Prismatic", Hertz) => s.prismatic_set_spring_hertz(0, v),
                ("Prismatic", Damping) => s.prismatic_set_spring_damping(0, v),
                ("Revolute", Degrees) => {
                    s.revolute_set_target_angle(0, std::f32::consts::PI * v / 180.)
                }
                ("Revolute", SpringTorque) => s.revolute_set_max_spring_torque(0, v),
                ("Prismatic", Translation) => s.prismatic_set_target_translation(0, v),
                _ => unreachable!(),
            }
            s.joint_wake_bodies(0);
        }
        drag
    }
}

impl Panel {
    fn apply_linkage(&self, s: &mut SimWorld, key: Field, v: f32) {
        let joints = match self.name {
            "Bridge" => 0..161,
            "Ball & Chain" => 0..31,
            "Cantilever" => 0..8,
            "Driving" => 22..24,
            "Scissor Lift" => 11..12,
            "Gear Lift" | "Door" => 0..1,
            "Separation" => 0..5,
            _ => 0..0,
        };
        if key == Gravity {
            s.set_gravity(0., v);
            return;
        }
        if matches!(key, Magnitude | BreakForce) {
            return;
        }
        for j in joints {
            match (self.name, key) {
                (_, Friction) => s.revolute_set_max_motor_torque(j, v),
                (_, JointHz | JointDamping) => {
                    s.joint_set_constraint_tuning(j, self.value(JointHz), self.value(JointDamping))
                }
                ("Bridge", Hertz) => s.revolute_set_spring_hertz(j, v),
                ("Bridge", Damping) => s.revolute_set_spring_damping(j, v),
                ("Cantilever", LinearHz) => s.weld_set_linear_hertz(j, v),
                ("Cantilever", LinearDamping) => s.weld_set_linear_damping(j, v),
                ("Cantilever", AngularHz) => s.weld_set_angular_hertz(j, v),
                ("Cantilever", AngularDamping) => s.weld_set_angular_damping(j, v),
                ("Cantilever", GravityScale) => s.set_gravity_scale(j + 1, v),
                ("Cantilever", Collide) => s.joint_set_collide_connected(j, v != 0.),
                ("Driving", Speed) => s.wheel_set_motor_speed(j, self.throttle * v),
                ("Driving", Strength) => s.wheel_set_max_motor_torque(j, v),
                ("Driving", Hertz) => s.wheel_set_spring_hertz(j, v),
                ("Driving", Damping) => s.wheel_set_spring_damping(j, v),
                ("Gear Lift", Motor) => s.revolute_enable_motor(j, v != 0.),
                ("Gear Lift", Strength) => s.revolute_set_max_motor_torque(j, v),
                ("Gear Lift", Speed) => s.revolute_set_motor_speed(j, v),
                ("Scissor Lift", Motor) => s.distance_enable_motor(j, v != 0.),
                ("Scissor Lift", Strength) => s.distance_set_max_motor_force(j, v),
                ("Scissor Lift", Speed) => s.distance_set_motor_speed(j, v),
                ("Door", Limit) => s.revolute_enable_limit(j, v != 0.),
                _ => unreachable!(),
            }
            if self.name != "Cantilever" {
                s.joint_wake_bodies(j);
            }
        }
    }
    pub fn before_step(&mut self, s: &mut SimWorld, keys: [bool; 4]) {
        match self.name {
            "Driving" if keys[0] || keys[1] || keys[3] => {
                self.throttle = if keys[1] {
                    -1.
                } else if keys[3] {
                    0.
                } else {
                    1.
                };
                self.apply_linkage(s, Speed, self.value(Speed));
            }
            "Gear Lift" => {
                for (down, dv) in [(keys[0], -0.01), (keys[1], 0.01)] {
                    if down {
                        let speed = (self.value(Speed) + dv).clamp(-0.3, 0.3);
                        self.controls
                            .iter_mut()
                            .find(|c| c.field == Speed)
                            .unwrap()
                            .value = speed;
                        self.apply_linkage(s, Speed, speed);
                    }
                }
            }
            "Breakable" => {
                let limit = self.value(BreakForce);
                for j in 0..6 {
                    let f = s.joint_constraint_ft(j);
                    if f[0] * f[0] + f[1] * f[1] > limit * limit {
                        s.destroy_joint(j);
                    }
                }
            }
            "Motor Joint" => self.advance_target(s, s.dt()),
            _ => {}
        }
    }
    pub fn translation_error(&mut self, s: &SimWorld) -> f32 {
        self.max_error = self.max_error.max(s.joint_separations(0)[0]);
        self.max_error
    }
}

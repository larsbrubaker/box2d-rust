//! Generate repeated layouts using the sample's position and vector types.
//! Changing the order of operations here changes the initial contact manifolds.
use super::SimWorld;
use std::f32::consts::PI;

pub fn populate(s: &mut SimWorld, group: &str, name: &str) {
    match (group, name) {
        ("Robustness", "Tiny Pyramid") => {
            let extent = 0.025;
            for i in 0..30 {
                let y = (2. * i as f32 + 1.) * extent;
                for j in i..30 {
                    let x = (i as f32 + 1.) * extent + 2. * (j - i) as f32 * extent - 30. * extent;
                    let b = s.add_body(x, y, 0., 2);
                    s.attach_box(b, extent, extent, 0., 0., 0., 1., 0.6, 0.);
                }
            }
        }
        ("Stacking", "Tilted Stack") => {
            for col in 0..10 {
                let x = -22.5 + col as f32 * 5.;
                for i in 0..10 {
                    let b = s.add_body(x + 0.2 * i as f32, 0.5 + i as f32, 0., 2);
                    s.attach_rounded_box(b, 0.45, 0.45, 0.05, 1., 0.3, 0.);
                }
            }
        }
        ("Stacking", "Confined") => {
            for col in 0..25 {
                for row in 0..25 {
                    let b = s.add_body_ex(
                        -8.75 + col as f32 * 18. / 25.,
                        1.5 + row as f32 * 18. / 25.,
                        0.,
                        2,
                        0.,
                        true,
                    );
                    s.attach_circle(b, 0., 0., 0.5, 1., 0.6, 0.);
                }
            }
        }
        ("Stacking", "Card House") => {
            let mut card = |x, y, a| {
                let b = s.add_body(x, y, a, 2);
                s.attach_box(b, 0.001, 0.2, 0., 0., 0., 1., 0.7, 0.);
            };
            let mut start = 0.;
            let mut y = 0.2 - 0.02;
            let angle = 25. * PI / 180.;
            for n in (1..=5).rev() {
                let mut x = start;
                for i in 0..n {
                    if i != n - 1 {
                        card(x + 0.25, y + 0.2 - 0.015, 0.5 * PI);
                    }
                    card(x, y, -angle);
                    x += 0.175;
                    card(x, y, angle);
                    x += 0.175;
                }
                y += 0.2 * 2. - 0.03;
                start += 0.175;
            }
        }
        ("Shapes", "Explosion") => {
            for deg in (0..360).step_by(30) {
                let q = box2d_rust::math_functions::compute_cos_sin(deg as f32 * PI / 180.);
                let (x, y) = (8. * q.cosine, 8. * q.sine);
                let b = s.add_body_ex(x, y, 0., 2, 0., true);
                s.attach_box(b, 1., 0.1, 0., 0., 0., 1., 0.6, 0.);
                s.add_weld_joint(0, b, x, y, 0.5, 0.5, 0.7, 0.7, false);
            }
        }
        ("Joints", "Driving") => {
            s.sample_car(0., 0., 1., 5., 5.);
        }
        ("Joints", "Scissor Lift") => {
            s.sample_car(0., 5.5, 1., 3., 0.);
        }
        ("Joints", "Soft Body") => s.sample_donut(0., 10., 2.),
        ("Joints", "Top Down Friction") => scatter(s, false),
        ("Shapes", "Rounded") => scatter(s, true),
        ("Joints", "Gear Lift") | ("World", "Far Gate") => gate(s, name == "Far Gate"),
        ("Bodies", "Weeble") => {
            let mass = s.get_mass(1);
            let inertia = s.get_rotational_inertia(1);
            s.set_mass_data(1, mass, 0., -1.5, inertia + mass * 1.5 * 1.5);
        }
        ("Stacking", "Capsule Stack") => {
            for i in 0..20 {
                let b = s.add_body(0., 0.5 + 0.75 * i as f32, 0., 2);
                s.attach_capsule(b, -1., 0., 1., 0., 0.25, 1., 0.6, 0.);
            }
        }
        ("World", "Far Ragdolls") => {
            let mut rng = crate::fluids::Random(12345);
            for row in 0..5 {
                for column in 0..5 {
                    let x = 2.4f32 * (column as f32 - 2.) + rng.range(-0.3, 0.3);
                    let y = 2f32 + 2.2 * row as f32;
                    s.create_human_at(
                        10_000_000. + f64::from(x),
                        f64::from(y),
                        1.,
                        0.05,
                        1.,
                        0.5,
                        5 * row + column + 1,
                        false,
                        0,
                    );
                }
            }
        }
        ("World", "Far Pyramid") => {
            for i in 0..50 {
                for j in i..50 {
                    let x = (i as f32 + 1.) * 0.25 + 0.5 * (j - i) as f32 - 12.5;
                    let b = s.add_body_at(10_000_000. + f64::from(x), 0.5 * i as f64 + 0.25, 0., 2);
                    s.attach_box(b, 0.25, 0.25, 0., 0., 0., 1., 0.6, 0.);
                }
            }
        }
        ("Shapes", "Chain Segment") => {
            let pts: [_; 35] = std::array::from_fn(|i| {
                let x = 25. - 50. * i as f32 / 34.;
                [x, 1.5 * (0.18 * x).sin()]
            });
            for q in pts.windows(4) {
                s.attach_chain_segment(
                    0, q[0][0], q[0][1], q[1][0], q[1][1], q[2][0], q[2][1], q[3][0], q[3][1],
                );
            }
            let b = s.add_body(-18., 5., 0., 2);
            s.attach_circle(b, 0., 0., 0.25, 1., 0.6, 0.);
        }
        _ => {}
    }
}

fn scatter(s: &mut SimWorld, rounded: bool) {
    let mut rng = crate::fluids::Random(12345);
    for i in 0..100 {
        let x = (i % 10) as f32 - 5.;
        let row = (i / 10) as f32;
        let b = if rounded {
            s.add_body(x, 2. + row, 0., 2)
        } else {
            s.add_body_ex(x, 15. - row, 0., 2, 0., true)
        };
        match if rounded { 3 } else { i % 4 } {
            0 => s.attach_capsule(b, -0.25, 0., 0.25, 0., 0.25, 1., 0.6, 0.8),
            1 => s.attach_circle(b, 0., 0., 0.35, 1., 0.6, 0.8),
            2 => s.attach_box(b, 0.35, 0.35, 0., 0., 0., 1., 0.6, 0.8),
            _ => {
                let e = if rounded { 0.5 } else { 0.75 };
                let n = 3 + rng.int() % 6;
                let pts: Vec<_> = (0..2 * n).map(|_| rng.range(-e, e)).collect();
                if rounded {
                    s.attach_polygon_mat(b, &pts, rng.range(0.05, 0.25), 1., 0.6, 0., 0.3, 0.);
                } else {
                    s.attach_polygon(b, &pts, 0.1, 1., 0.6, 0.8);
                }
            }
        }
        if !rounded {
            s.add_motor_joint(0, b, 0., 0., 0., 0., 0., 0., 10., 10., true);
        }
    }
}

fn gate(s: &mut SimWorld, far: bool) {
    s.gate(far);
    let mut rng = crate::fluids::Random(12345);
    let mut y = 4.25;
    for _ in 0..20 {
        let mut x = -3.15f32;
        for _ in 0..10 {
            let count = 3 + rng.int() % 6;
            let points: Vec<_> = (0..count * 2).map(|_| rng.range(-0.1, 0.1)).collect();
            s.gate_gravel(
                if far {
                    1_000_000. + f64::from(x)
                } else {
                    f64::from(x)
                },
                y,
                &points,
                rng.range(0.01, 0.02),
                rng.int() % 5,
            );
            x += 0.2;
        }
        y += 0.2;
    }
}

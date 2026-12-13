// Submerged geometry and fluid forces from Box2D shape.c (#1141).
// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-License-Identifier: MIT
use super::get_shape_index;
use crate::body::{get_body_transform, wake_body};
use crate::collision::{Capsule, Circle, MassData, Polygon, ShapeGeometry};
use crate::math_functions::*;
use crate::solver_set::{AWAKE_SET, DISABLED_SET, FIRST_SLEEPING_SET};
use crate::{id::ShapeId, types::BodyType, world::World};

// Rotation table from the reference. Avoid host-specific trigonometry.
#[allow(clippy::excessive_precision, clippy::approx_constant)]
const ARC: [Rot; 17] = [
    Rot {
        c: 1.000000000,
        s: 0.000000000,
    },
    Rot {
        c: 0.980785280,
        s: 0.195090322,
    },
    Rot {
        c: 0.923879533,
        s: 0.382683432,
    },
    Rot {
        c: 0.831469612,
        s: 0.555570233,
    },
    Rot {
        c: 0.707106781,
        s: 0.707106781,
    },
    Rot {
        c: 0.555570233,
        s: 0.831469612,
    },
    Rot {
        c: 0.382683432,
        s: 0.923879533,
    },
    Rot {
        c: 0.195090322,
        s: 0.980785280,
    },
    Rot {
        c: 0.000000000,
        s: 1.000000000,
    },
    Rot {
        c: -0.195090322,
        s: 0.980785280,
    },
    Rot {
        c: -0.382683432,
        s: 0.923879533,
    },
    Rot {
        c: -0.555570233,
        s: 0.831469612,
    },
    Rot {
        c: -0.707106781,
        s: 0.707106781,
    },
    Rot {
        c: -0.831469612,
        s: 0.555570233,
    },
    Rot {
        c: -0.923879533,
        s: 0.382683432,
    },
    Rot {
        c: -0.980785280,
        s: 0.195090322,
    },
    Rot {
        c: -1.000000000,
        s: 0.000000000,
    },
];

// Triangle fan relative to the first vertex to retain precision. The mass
// field holds area, with polar inertia shifted to the submerged centroid.
fn outline(p: &[Vec2]) -> MassData {
    if p.len() < 3 {
        return MassData::default();
    }
    let mut area = 0.;
    let mut center = VEC2_ZERO;
    let mut inertia = 0.;
    for pair in p[1..].windows(2) {
        let a = sub(pair[0], p[0]);
        let b = sub(pair[1], p[0]);
        let d = cross(a, b);
        let tri = 0.5 * d;
        area += tri;
        center = mul_add(center, tri / 3., add(a, b));
        let x = a.x * a.x + b.x * a.x + b.x * b.x;
        let y = a.y * a.y + b.y * a.y + b.y * b.y;
        inertia += (0.25 / 3.) * d * (x + y);
    }
    if area <= 0. {
        return MassData::default();
    }
    center = mul_sv(1. / area, center);
    MassData {
        mass: area,
        center: add(p[0], center),
        rotational_inertia: (inertia - area * dot(center, center)).max(0.),
    }
}
fn clip(points: &[Vec2], plane: Plane) -> MassData {
    let mut out = [VEC2_ZERO; 65];
    let mut n = 0;
    let mut prev = points[points.len() - 1];
    let mut d = plane_separation(plane, prev);
    for &p in points {
        let e = plane_separation(plane, p);
        if (d < 0.) != (e < 0.) {
            out[n] = lerp(prev, p, d / (d - e));
            n += 1;
        }
        if e < 0. {
            out[n] = p;
            n += 1;
        }
        prev = p;
        d = e;
    }
    outline(&out[..n])
}
fn circle(c: &Circle, plane: Plane) -> MassData {
    let r = c.radius;
    let d = plane_separation(plane, c.center);
    let rr = r * r;
    if d >= r || r <= 0. {
        return MassData::default();
    }
    if d <= -r {
        return MassData {
            mass: PI * rr,
            center: c.center,
            rotational_inertia: 0.5 * rr * (PI * rr),
        };
    }
    // Circular segment measured from the downward normal.
    let cos = d / r;
    let sin = (1. - cos * cos).max(0.).sqrt();
    let angle = atan2(sin, cos);
    let area = rr * (angle - sin * cos);
    if area <= 0. {
        return MassData::default();
    }
    let offset = (2. / 3.) * rr * r * sin * sin * sin / area;
    let sector = 0.5 * angle * rr * rr;
    let tri = (rr * sin * cos / 6.) * (2. * rr + rr * (cos * cos - sin * sin));
    MassData {
        mass: area,
        center: mul_sub(c.center, offset, plane.normal),
        rotational_inertia: (sector - tri - area * offset * offset).max(0.),
    }
}
#[allow(clippy::excessive_precision)]
fn capsule(c: &Capsule, plane: Plane) -> MassData {
    let r = c.radius;
    let d = plane_separation(plane, c.center1);
    let e = plane_separation(plane, c.center2);
    if d.min(e) >= r {
        return MassData::default();
    }
    let mut length = 0.;
    let mut axis = get_length_and_normalize(&mut length, sub(c.center2, c.center1));
    if length == 0. {
        axis = Vec2 { x: 1., y: 0. };
    }
    let h = 0.5 * length;
    let center = lerp(c.center1, c.center2, 0.5);
    if d.max(e) <= -r {
        // Closed form for a rectangle and two halves of the 32-gon below.
        let rr = r * r;
        let rect = 4. * h * r;
        let inertia = rect * (4. * h * h + 4. * rr) / 12.;
        let half = 1.560722576 * rr;
        let half_i = 0.775363147 * rr * rr + half * (h * h + 2. * h * 0.423048766 * r);
        return MassData {
            mass: rect + 2. * half,
            center,
            rotational_inertia: inertia + 2. * half_i,
        };
    }
    let q = Rot {
        c: axis.x,
        s: axis.y,
    };
    let local = Plane {
        normal: inv_rotate_vector(q, plane.normal),
        offset: plane.offset - dot(plane.normal, center),
    };
    let mut p = [VEC2_ZERO; 34];
    for (i, t) in ARC.iter().enumerate() {
        p[i] = Vec2 {
            x: h + r * t.s,
            y: -r * t.c,
        };
        p[17 + i] = Vec2 {
            x: -h - r * t.s,
            y: r * t.c,
        };
    }
    let mut result = clip(&p, local);
    result.center = add(center, rotate_vector(q, result.center));
    result
}
fn polygon(p: &Polygon, plane: Plane) -> MassData {
    let count = p.count as usize;
    let v = &p.vertices[..count];
    let r = p.radius;
    let mut low = f32::MAX;
    let mut high = f32::MIN;
    for &point in v {
        let d = plane_separation(plane, point);
        low = low.min(d);
        high = high.max(d);
    }
    if low >= r {
        return MassData::default();
    }
    let mut rounded = [VEC2_ZERO; 64];
    let mut n = 0;
    let points = if r == 0. {
        v
    } else {
        for (i, &point) in v.iter().enumerate() {
            let a = p.normals[(i + count - 1) % count];
            let b = p.normals[i];
            rounded[n] = mul_add(point, r, a);
            n += 1;
            for &q in &ARC[1..16] {
                let direction = rotate_vector(q, a);
                if cross(direction, b) <= 0.049067674 {
                    break;
                }
                rounded[n] = mul_add(point, r, direction);
                n += 1;
            }
            rounded[n] = mul_add(point, r, b);
            n += 1;
        }
        &rounded[..n]
    };
    if high <= -r {
        outline(points)
    } else {
        clip(points, plane)
    }
}

/// Apply buoyancy and viscous drag below the water plane. The unit normal
/// points out of the fluid. Call once per step for each immersed shape.
#[allow(clippy::too_many_arguments)]
pub fn shape_apply_buoyancy(
    world: &mut World,
    id: ShapeId,
    normal: Vec2,
    position: Pos,
    density: f32,
    velocity: Vec2,
    linear_drag: f32,
    angular_drag: f32,
    wake: bool,
) {
    if world.inv_dt == 0.
        || world.locked
        || !is_valid_vec2(normal)
        || !is_normalized(normal)
        || !is_valid_position(position)
        || !is_valid_vec2(velocity)
        || [density, linear_drag, angular_drag]
            .iter()
            .any(|x| !x.is_finite() || *x < 0.)
    {
        return;
    }
    crate::recording::record_op(world, |rec, _| {
        crate::recording::write_buoyancy(
            rec,
            id,
            normal,
            position,
            density,
            velocity,
            linear_drag,
            angular_drag,
            wake,
        )
    });
    let shape = &world.shapes[get_shape_index(world, id) as usize];
    let index = shape.body_id;
    let body = &world.bodies[index as usize];
    if body.type_ != BodyType::Dynamic
        || body.set_index == DISABLED_SET
        || (body.set_index >= FIRST_SLEEPING_SET && !wake)
    {
        return;
    }
    let xf = get_body_transform(world, index);
    let plane = Plane {
        normal: inv_rotate_vector(xf.q, normal),
        offset: dot(normal, sub_pos(position, xf.p)),
    };
    let m = match &shape.geometry {
        ShapeGeometry::Circle(c) => circle(c, plane),
        ShapeGeometry::Capsule(c) => capsule(c, plane),
        ShapeGeometry::Polygon(p) => polygon(p, plane),
        _ => return,
    };
    if m.mass <= 0. {
        return;
    }
    if body.set_index != AWAKE_SET {
        wake_body(world, index);
    }
    let i = world.bodies[index as usize].local_index as usize;
    let set = &mut world.solver_sets[AWAKE_SET as usize];
    let sim = &mut set.body_sims[i];
    let state = &set.body_states[i];
    let displaced = density * m.mass;
    let lever = rotate_vector(xf.q, sub(m.center, sim.local_center));
    let lift = mul_sv(-displaced, world.gravity);
    let speed = add(
        state.linear_velocity,
        cross_sv(state.angular_velocity, lever),
    );
    let mut linear = linear_drag * displaced;
    let mut angular = angular_drag * density * m.rotational_inertia;
    // Limit the velocity change to at most one step of damping.
    let l2 = length_squared(lever);
    let k = sim.inv_mass + sim.inv_inertia * l2;
    if k > 0. {
        linear = linear.min(world.inv_dt / k);
    }
    if sim.inv_inertia > 0. {
        angular = angular.min((world.inv_dt / sim.inv_inertia - linear * l2).max(0.));
    }
    let force = add(lift, mul_sv(linear, sub(velocity, speed)));
    sim.force = add(sim.force, force);
    sim.torque += cross(lever, force) - angular * state.angular_velocity;
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn half_submerged_shapes() {
        let plane = Plane {
            normal: Vec2 { x: 0., y: 1. },
            offset: 0.,
        };
        let disk = Circle {
            center: VEC2_ZERO,
            radius: 1.,
        };
        let m = circle(&disk, plane);
        assert!((m.mass - PI * 0.5).abs() < 1e-5);
        assert!((m.center.y + 4. / (3. * PI)).abs() < 1e-5);
        let box_ = crate::geometry::make_box(2., 1.);
        let m = polygon(&box_, plane);
        assert_eq!(m.mass, 4.);
        assert_eq!(m.center, Vec2 { x: 0., y: -0.5 });
        let cap = Capsule {
            center1: Vec2 { x: -1., y: 0. },
            center2: Vec2 { x: 1., y: 0. },
            radius: 1.,
        };
        let full = Plane {
            offset: 3.,
            ..plane
        };
        let rounded = crate::geometry::make_rounded_box(1., 1., 0.2);
        for (half, whole) in [
            (capsule(&cap, plane), capsule(&cap, full)),
            (polygon(&rounded, plane), polygon(&rounded, full)),
        ] {
            assert!((half.mass * 2. - whole.mass).abs() < 1e-4);
            assert!(half.center.y < 0. && half.rotational_inertia > 0.);
        }
        assert_eq!(
            circle(
                &disk,
                Plane {
                    offset: -2.,
                    ..plane
                }
            )
            .mass,
            0.
        );
    }
}

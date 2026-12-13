use super::*;
pub struct Geometric {
    pub tuning: [f32; 10],
    pub push: bool,
    pub follow: bool,
    pub grounded: bool,
    time: f32,
    elevator: usize,
}
impl Geometric {
    pub fn new(s: &mut SimWorld) -> Self {
        Self {
            tuning: [10., 0.1, 6., 3., 20., 8., 30., 0.2, 5., 0.8],
            push: true,
            follow: true,
            grounded: false,
            time: 0.,
            elevator: s.geometric_course(),
        }
    }
    pub fn elevator(&mut self, s: &mut SimWorld) {
        s.set_target_transform(
            self.elevator,
            112.,
            4. * (self.time + std::f32::consts::PI).cos() + 10.,
            0.,
            s.dt(),
            true,
        );
        self.time += s.dt();
    }
    pub fn update(
        &mut self,
        s: &mut SimWorld,
        axis: f32,
        jump: bool,
        lines: &mut Vec<[f32; 4]>,
        points: &mut Vec<[f32; 2]>,
        info: &mut String,
    ) -> [f32; 2] {
        let p = s.mover_update(s.dt(), axis, jump);
        self.grounded = p[4] != 0.;
        let (x, y) = (p[0], p[1]);
        lines.clear();
        points.clear();
        let ray = s.mover_pogo_draw();
        if ray.len() >= 4 {
            lines.push([ray[0], ray[1], ray[2], ray[3]]);
        }
        for &[nx, ny, o] in s.mover_planes().as_chunks::<3>().0 {
            let a = x + (o - 0.3) * nx;
            let b = y + (o - 0.3) * ny;
            points.push([a, b]);
            lines.push([a, b, a + 0.1 * nx, b + 0.1 * ny]);
        }
        lines.push([x, y, x + p[2], y + p[3]]);
        *info = format!(
            "Position {x:.2}, {y:.2}    Velocity {:.2}, {:.2}    Iterations {}",
            p[2], p[3], p[6]
        );
        [x, y]
    }
}
impl samples::Sample {
    pub fn tune_character(&mut self, i: usize, t: f32) {
        let t = t.clamp(0., 1.);
        if let Some(m) = &mut self.dynamic {
            m.tune(&mut self.sim, i, t);
        }
        if let Some(g) = &mut self.ghost {
            if i == 0 {
                g.speed = ((1. + 99. * t) * 10.).round_ties_even() / 10.;
            } else {
                g.launch(&mut self.sim);
            }
        }
        if let Some(m) = &mut self.geometric {
            match i {
                10 => {
                    m.push = !m.push;
                    self.sim.mover_set_push_bodies(m.push);
                }
                11 => m.follow = !m.follow,
                _ => {
                    let max = if i == 6 {
                        100.
                    } else {
                        box2d_wasm::DynamicMover::CONTROLS[i].1
                    };
                    m.tuning[i] = box2d_wasm::DynamicMover::slider_value(i, max, t);
                    let [a, b, c, d, e, f, g, h, j, k] = m.tuning;
                    self.sim.mover_set_params(a, b, c, d, e, f, g, h, j, k);
                }
            }
        }
    }
}

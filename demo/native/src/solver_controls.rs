//! The shared solver panel reflects live world settings, including changes
//! made by a sample or a restored snapshot.
use super::*;
use Setting::*;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Setting {
    Substeps,
    Iterations,
    Hertz,
    Workers,
    Recycle,
    Sleep,
    Warm,
    Continuous,
    Propagation,
    Sse2,
}
impl Studio {
    pub(super) fn solver_rows(&self) -> Vec<(Setting, String, bool)> {
        let s = &self.sample.sim;
        let mut rows = vec![
            (Substeps, format!("Sub-steps    {}", self.substeps), false),
            (
                Iterations,
                format!("Bounce iterations    {}", s.bounce_iterations()),
                false,
            ),
            (Hertz, format!("Rate    {:.0} Hz", s.hertz()), false),
            (Workers, format!("Workers    {}", s.worker_count()), false),
            (
                Recycle,
                format!("Recycle    {:.1} cm", 100. * s.recycle_distance()),
                false,
            ),
            (Sleep, "Sleep".into(), s.sleep_enabled()),
            (Warm, "Warm starting".into(), s.is_warm_starting_enabled()),
            (Continuous, "Continuous".into(), s.continuous_enabled()),
            (
                Propagation,
                "Bounce propagation".into(),
                s.bounce_propagation(),
            ),
        ];
        if box2d_rust::core::get_simd_width() == 8 {
            rows.push((Sse2, "SSE2 fallback".into(), s.simd_width() == 4));
        }
        rows
    }

    pub(super) fn change_solver(&mut self, setting: Setting, x: f64) {
        let f = ((x - self.bounds.width + 202.) / 182.).clamp(0., 1.) as f32;
        let s = &mut self.sample.sim;
        let count = 1 + (31. * f).round() as i32;
        self.solver_drag =
            matches!(setting, Substeps | Iterations | Hertz | Recycle | Workers).then_some(setting);
        match setting {
            Substeps => self.substeps = count,
            Iterations | Propagation => {
                let iterations = if setting == Iterations {
                    (8. * f).round() as i32
                } else {
                    s.bounce_iterations()
                };
                let propagation = s.bounce_propagation() ^ (setting == Propagation);
                s.restitution_settings(iterations, propagation);
                if let Some(e) = &mut self.sample.experiment {
                    e.iterations = iterations;
                    e.propagate = propagation;
                }
            }
            Hertz => s.set_hertz((5. + 235. * f).round()),
            Workers => s.set_worker_count(
                1 + ((box2d_rust::tasks::worker_limit() - 1) as f32 * f).round() as i32,
            ),
            Recycle => s.set_recycle_distance(0.1 * f),
            Sleep => s.set_sleeping(!s.sleep_enabled()),
            Warm => s.set_warm_starting(!s.is_warm_starting_enabled()),
            Continuous => s.set_continuous_collision(!s.continuous_enabled()),
            Sse2 => s.force_sse2(s.simd_width() != 4),
        }
    }
}

#[test]
fn solver_changes_apply_to_running_world() {
    let mut a = Studio {
        bounds: Rect::new(0., 0., 1200., 750.),
        ..Default::default()
    };
    a.load(0, 0);
    a.advance();
    a.act(Action::SolverPanel);
    assert!(a.solver_panel);
    for k in [Substeps, Iterations, Hertz, Recycle] {
        a.change_solver(k, 1180.);
    }
    a.change_solver(Workers, 1016.);
    assert_eq!(a.substeps, 32);
    assert_eq!(a.step_duration(), 1. / 240.);
    assert_eq!(a.sample.sim.bounce_iterations(), 8);
    assert_eq!(a.sample.sim.worker_count(), 4);
    assert_eq!(a.sample.sim.recycle_distance(), 0.1);
    let rows = a.solver_rows();
    for key in [Sleep, Warm, Continuous, Propagation] {
        a.change_solver(key, 1000.);
        assert_ne!(
            rows.iter().find(|r| r.0 == key).unwrap().2,
            a.solver_rows().iter().find(|r| r.0 == key).unwrap().2
        );
    }
    a.advance();
    assert_eq!(a.steps, 2);
    assert!((a.elapsed - 1. / 60. - 1. / 240.).abs() < 1e-8);
    assert!(a.sample.sim.positions().iter().all(|n| n.is_finite()));
}

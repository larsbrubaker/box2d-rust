//! Headless upstream 1b7aa84, one worker, default settings, no input, 60 Hz.
//! At creation and after each of 120 Sample::Step calls, fold b2HashWorldState
//! and (separately) body, joint and contact counts. Wave Drop uses seed 12345.
//! Replay has no simulation until a file is supplied and is tested in playback.
use super::*;
use std::collections::BTreeMap;

macro_rules! fixture {
    ($path:literal) => {{
        #[cfg(feature = "double-precision")]
        {
            include_str!(concat!("double_", $path))
        }
        #[cfg(not(feature = "double-precision"))]
        {
            include_str!($path)
        }
    }};
}

fn fold(hash: u64, value: u64) -> u64 {
    (hash ^ value).wrapping_mul(1099511628211)
}

#[test]
fn upstream_trajectories() {
    let mut fixtures = BTreeMap::new();
    let overrides = if cfg!(debug_assertions) {
        ""
    } else {
        fixture!("upstream_release.txt")
    };
    for row in fixture!("upstream.txt").lines().chain(overrides.lines()) {
        let mut fields = row.splitn(3, ' ');
        let state = fields.next().unwrap();
        let counts = fields.next().unwrap();
        fixtures.insert(fields.next().unwrap(), (state, counts));
    }
    let mut differences = vec![];
    for (g, group) in SCENES.iter().enumerate() {
        if GROUPS[g] == "Replay" {
            continue;
        }
        for (i, scene) in group.iter().enumerate() {
            let name = format!("{}/{}", GROUPS[g], scene.0);
            let (expected, counts) = fixtures.remove(name.as_str()).unwrap();
            let mut s = samples::Sample::new(g, i);
            if scene.0.ends_with("Wave Drop") {
                s.sim = SimWorld::new(scene.2);
                s.controls = Some(Box::new(wave::Wave::seeded(
                    &mut s.sim,
                    scene.0.starts_with("Rough"),
                    12345,
                )));
            }
            let mut h = 14695981039346656037;
            let mut c = h;
            for frame in 0..=120 {
                if frame > 0 {
                    s.advance([false; 4], frame - 1, s.default_substeps());
                }
                h = fold(h, u64::from_str_radix(&s.sim.state_hash(), 16).unwrap());
                for n in s.sim.simulation_counts() {
                    c = fold(c, n as u64);
                }
            }
            if format!("{h:016x}") != expected || format!("{c:016x}") != counts {
                differences.push(format!("{name} {h:016x}/{expected} {c:016x}/{counts}"));
            }
        }
    }
    assert!(fixtures.is_empty());
    assert!(differences.is_empty(), "{}", differences.join("\n"));
}

// Hold each key for eight frames, then coast for eight. Dispatch through
// Studio so the comparison includes both key callbacks and held-key polling.
#[test]
fn upstream_keyboard() {
    let mut errors = vec![];
    let mut cases = BTreeMap::new();
    let overrides = if cfg!(debug_assertions) {
        ""
    } else {
        fixture!("input_release.txt")
    };
    for row in fixture!("input.txt").lines().chain(overrides.lines()) {
        let mut words = row.splitn(3, ' ');
        let state = words.next().unwrap();
        let counts = words.next().unwrap();
        cases.insert(words.next().unwrap(), (state, counts));
    }
    assert_eq!(cases.len(), 15);
    for (name, (state, counts)) in cases {
        let (group, scene) = name.split_once('/').unwrap();
        let g = GROUPS.iter().position(|&n| n == group).unwrap();
        let i = SCENES[g].iter().position(|n| n.0 == scene).unwrap();
        let mut a = Studio::default();
        a.load(g, i);
        let mut h = 14695981039346656037;
        let mut c = h;
        let mut check = |a: &Studio| {
            h = fold(
                h,
                u64::from_str_radix(&a.sample.sim.state_hash(), 16).unwrap(),
            );
            for n in a.sample.sim.simulation_counts() {
                c = fold(c, n as u64);
            }
        };
        check(&a);
        for ch in "ad wslbf1234cs\0".chars() {
            if ch != '\0' {
                a.on_event(&Event::KeyDown {
                    key: Key::Char(ch),
                    modifiers: Default::default(),
                });
            }
            for _ in 0..8 {
                a.advance();
                check(&a);
            }
            if ch != '\0' {
                a.on_event(&Event::KeyUp {
                    key: Key::Char(ch),
                    modifiers: Default::default(),
                });
            }
        }
        if format!("{h:016x}") != state || format!("{c:016x}") != counts {
            errors.push(name);
        }
    }
    assert!(errors.is_empty(), "{errors:?}");
}

// Default DrawControls actions from the headless reference, one at a time
// on fresh debug-size scenes. Select the next combo option or exercise the
// slider at 25% and 63%. Compare state and counts at activation and after
// each of ten steps. Text-entry and drawing have separate interaction tests.
#[cfg(debug_assertions)]
#[test]
fn upstream_control_trajectories() {
    let mut errors = vec![];
    for row in fixture!("controls.txt").lines() {
        let mut fields = row.split('|');
        let (group, scene) = fields.next().unwrap().split_once('/').unwrap();
        let k: usize = fields.next().unwrap().parse().unwrap();
        let label = fields.next().unwrap();
        let g = GROUPS.iter().position(|&n| n == group).unwrap();
        let i = SCENES[g].iter().position(|n| n.0 == scene).unwrap();
        for t in [0.25, 0.63] {
            let mut a = Studio {
                bounds: Rect::new(0., 0., 1200., 760.),
                ..Default::default()
            };
            a.load(g, i);
            a.mouse.x = 998. + 182. * t;
            let s = &mut a.sample;
            if scene.ends_with("Wave Drop") {
                s.sim = SimWorld::new(SCENES[g][i].2);
                s.controls = Some(Box::new(wave::Wave::seeded(
                    &mut s.sim,
                    scene.starts_with("Rough"),
                    12345,
                )));
            }
            if s.controls.is_some() || s.bodies.is_some() {
                let ix = match scene {
                    "Wind" if k > 1 => k + 1,
                    "Wave Drop" | "Rough Wave Drop" if k > 5 => k + 1,
                    _ => k,
                };
                a.act(Action::Body(ix));
            } else if let Some(q) = &s.query {
                let index = q.controls()[k].0;
                a.act(Action::Query(index));
            } else if let Some(panel) = &s.joint_panel {
                let field = panel.visible().nth(k).unwrap().field;
                a.act(Action::Joint(field));
            } else if let Some(e) = &s.experiment {
                if label == "Reset" {
                    a.act(Action::Reset)
                } else {
                    let field = e.controls(scene)[k + 2].0;
                    a.mouse.x = 122. * t;
                    a.adjust_experiment(field, 0.);
                }
            } else if group == "Character" {
                s.tune_character(k, t as f32);
            } else if scene == "Locked Joints" {
                s.toggle_lock(k);
            } else if scene == "Dynamic Tree" {
                a.act(Action::Tree(k));
            } else if scene == "Chain Builder" {
                s.chain_outline(!s.merged);
            } else if scene == "Cast World" {
                a.act(Action::WorldQuery(match k {
                    0..=2 => k + 15,
                    15 => 14,
                    _ => k - 3,
                }));
            } else if scene == "Overlap World" {
                if k < 15 {
                    a.act(Action::WorldQuery(k));
                } else {
                    s.world_query.as_mut().unwrap().kind = k - 14;
                }
            } else {
                panic!("{scene}");
            }

            let mut h = 14695981039346656037;
            for frame in 0..=10 {
                if frame > 0 {
                    a.advance();
                }
                h = fold(
                    h,
                    u64::from_str_radix(&a.sample.sim.state_hash(), 16).unwrap(),
                );
                for n in a.sample.sim.simulation_counts() {
                    h = fold(h, n as u64);
                }
            }
            let expected = fields.next().unwrap();
            if format!("{h:016x}") != expected {
                errors.push(format!("{group}/{scene}: {label} at {t}"));
            }
        }
    }
    assert!(errors.is_empty(), "{errors:?}");
}

#[test]
fn export_catalog() {
    let mut recorded = 0;
    for (g, list) in SCENES.iter().enumerate() {
        if GROUPS[g] == "Replay" {
            continue;
        }
        for (i, scene) in list.iter().enumerate() {
            let mut s = samples::Sample::new(g, i);
            let sub = s.default_substeps();
            for f in 0..10 {
                s.advance([false; 4], f, sub);
            }
            let callback = matches!(
                (GROUPS[g], scene.0),
                ("Benchmark", "Sensor")
                    | ("Character", "Ghost Culling" | "Dynamic Mover")
                    | ("Shapes", "Custom Filter")
            );
            assert_eq!(s.sim.start_recording(), !callback, "{}", scene.0);
            if callback {
                continue;
            }
            recorded += 1;
            for f in 10..20 {
                s.advance([false; 4], f, sub);
            }
            let data = s.sim.stop_recording();
            for validate in [false, true] {
                let out = box2d_rust::recording::export_upstream(&data, validate).expect(scene.0);
                if let Ok(dir) = std::env::var("BOX2D_EXPORT_DIR") {
                    let file = format!(
                        "{dir}/{}-{}-{}-{}.b2rec",
                        validate as u8, GROUPS[g], i, scene.0
                    );
                    std::fs::write(file, &out).unwrap();
                }
                let result = box2d_rust::recording::replay_buffer(&out);
                assert!(result.ok && !result.diverged, "{}/{}", GROUPS[g], scene.0);
            }
        }
    }
    assert_eq!(recorded, 150);
}

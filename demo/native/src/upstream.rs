//! Headless upstream 1b7aa84, one worker, default settings, no input, 60 Hz.
//! At creation and after each of 120 Sample::Step calls, fold b2HashWorldState
//! and (separately) body, joint and contact counts. Wave Drop uses seed 12345.
//! Replay has no simulation until a file is supplied and is tested in playback.
use super::*;
use std::collections::BTreeMap;

fn fold(hash: u64, value: u64) -> u64 {
    (hash ^ value).wrapping_mul(1099511628211)
}

#[test]
fn upstream_trajectories() {
    let mut fixtures = BTreeMap::new();
    let overrides = if cfg!(debug_assertions) {
        ""
    } else {
        include_str!("upstream_release.txt")
    };
    for row in include_str!("upstream.txt")
        .lines()
        .chain(overrides.lines())
    {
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
        include_str!("input_release.txt")
    };
    for row in include_str!("input.txt").lines().chain(overrides.lines()) {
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

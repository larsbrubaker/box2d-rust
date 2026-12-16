use super::*;
#[test]
fn recipes() {
    for group in catalog::SCENES {
        for &(name, _, g, data) in *group {
            eprintln!("{name}");
            let mut s = box2d_wasm::SimWorld::new(g);
            recipe::apply(&mut s, data);
            s.step(1. / 60., 4);
        }
    }
}
#[test]
fn accurate_pick() {
    let mut s = box2d_wasm::SimWorld::new(0.);
    s.add_circle(0., 0., 1., 1.);
    assert!(!s.mouse_down(0.9, 0.9));
    assert!(s.mouse_down(0., 0.));
    s.mouse_move(2., 0.);
    for _ in 0..30 {
        s.step(1. / 60., 4);
    }
    assert!(s.positions()[0] > 1.);
}
#[test]
fn catalog_runs() {
    for (g, list) in SCENES.iter().enumerate() {
        for (i, scene) in list.iter().enumerate() {
            eprintln!("{} / {}", GROUPS[g], scene.0);
            let mut s = samples::Sample::new(g, i);
            for f in 0..120 {
                s.advance([false, true, false, false], f, 4);
            }
            assert!(
                s.sim.body_count() > 0
                    || !s.lines.is_empty()
                    || s.query
                        .as_mut()
                        .is_some_and(|q| !q.diagram().shapes.is_empty())
                    || s.tree.as_ref().is_some_and(|t| !t.boxes.is_empty())
            );
            let [x, y, r] = s.home.map(|v| v as f32);
            s.sim.collect_draw(x - 2. * r, y - r, x + 2. * r, y + r);
            assert!(s.sim.positions().iter().all(|v| v.is_finite()));
        }
    }
}

#[test]
fn zoom_stays_under_cursor() {
    let mut app = Studio {
        bounds: Rect::new(0., 0., 1170., 750.),
        ..Default::default()
    };
    app.load(0, 0);
    let pos = Point { x: 472., y: 304. };
    let a = app.world(pos);
    app.zoom(pos, 0.5);
    let b = app.world(pos);
    for i in 0..2 {
        assert!((a[i] - b[i]).abs() < 1e-9);
    }
}

#[test]
fn matches_upstream_registrations() {
    let path = std::path::Path::new("../../box2d-cpp-reference/samples");
    if !path.is_dir() {
        return;
    }
    let mut upstream = vec![];
    for f in std::fs::read_dir(path).unwrap() {
        let f = f.unwrap().path();
        if !f.extension().is_some_and(|e| e == "cpp") {
            continue;
        }
        let src = std::fs::read_to_string(f).unwrap();
        for call in [
            "RegisterSample(",
            "RegisterSampleWithCapacity(",
            "RegisterReplay(",
        ] {
            for args in src.split(call).skip(1) {
                if !args.trim_start().starts_with('"') {
                    continue;
                }
                let mut parts = args.split('"');
                upstream.push((
                    parts.nth(1).unwrap().to_string(),
                    parts.nth(1).unwrap().to_string(),
                ));
            }
        }
    }
    let mut actual = vec![];
    for (g, list) in SCENES.iter().enumerate() {
        for scene in *list {
            actual.push((GROUPS[g].to_string(), scene.0.to_string()));
        }
    }
    actual.sort();
    upstream.sort();
    assert_eq!(upstream, actual);
}

fn studio_scene(group: &str, scene: &str) -> Studio {
    let g = GROUPS.iter().position(|&n| n == group).unwrap();
    let i = SCENES[g].iter().position(|s| s.0 == scene).unwrap();
    let mut app = Studio {
        substeps: 4,
        ..Default::default()
    };
    app.load(g, i);
    app
}
#[test]
fn live_recording_and_seek() {
    let mut app = studio_scene("Joints", "Motion Lock Joint");
    app.act(Action::Record);
    for i in 0..120 {
        app.keys[3] = i == 5;
        app.advance();
    }
    let end = app.sample.sim.positions();
    app.act(Action::Record);
    assert_eq!(app.steps, 0);
    app.seek(120);
    let player = app.sample.replay.as_ref().unwrap();
    assert_eq!(player.frame_count(), 120);
    assert_eq!(end, player.positions());
    assert!(!player.has_diverged());
    app.act(Action::Inspect([1, 0, -1, -1]));
    assert!(app
        .sample
        .replay
        .as_ref()
        .unwrap()
        .outline_page(false, 0, 64, false)
        .1
        .iter()
        .any(|r| r.0.contains("motion lock")));
    app.seek(7);
    app.seek(120);
    assert_eq!(app.sample.replay.as_ref().unwrap().positions(), end);
}
#[test]
fn locks_rebuild_in_place() {
    let mut app = studio_scene("Joints", "Locked Joints");
    for i in [0, 1, 2, 1, 0] {
        app.act(Action::Lock(i));
        app.keys[3] = true;
        app.advance();
        let [x, y, _] = app.sample.locks;
        assert_eq!(app.sample.sim.joint_count(), if x || y { 12 } else { 6 });
    }
}
#[test]
fn restitution_scenes() {
    for (name, n) in [
        ("Box Restitution", 2),
        ("Circle Restitution", 21),
        ("Circle Stack Restitution", 4),
        ("Restitution Propagation", 7),
        ("Rotated Box Restitution", 13),
        ("Single Box Restitution", 2),
        ("Single Circle Restitution", 2),
        ("Two Box Restitution", 3),
        ("Varying", 41),
    ] {
        let mut app = studio_scene("Restitution", name);
        assert_eq!(app.sample.sim.body_count(), n);
        for _ in 0..120 {
            app.advance();
        }
        assert!(app.sample.sim.positions().iter().all(|v| v.is_finite()));
    }
}
#[test]
fn dynamic_ground_and_jump() {
    let mut app = studio_scene("Character", "Dynamic Mover");
    for _ in 0..180 {
        app.advance();
    }
    let m = app.sample.dynamic.as_ref().unwrap();
    assert!(m.grounded && m.walkable);
    assert_eq!(app.camera[0], app.sample.sim.body_world_center(1)[0] as f64);
    app.keys[2] = true;
    app.advance();
    assert!(app.sample.dynamic.as_ref().unwrap().jumping);
    assert!(app.sample.sim.get_linear_velocity(1)[1] > 0.);
}

#[test]
fn live_joint_controls() {
    use joint_controls::Field::*;
    for name in ["Wheel", "Prismatic", "Revolute", "Distance Joint"] {
        let mut app = studio_scene("Joints", name);
        let panel = app.sample.joint_panel.as_mut().unwrap();
        let s = &mut app.sample.sim;
        for field in [Motor, Spring, Limit] {
            if panel.visible().any(|c| c.field == field && !c.checked()) {
                assert!(!panel.change(s, field, 0.));
            }
        }
        let fields: Vec<_> = panel.visible().map(|c| c.field).collect();
        for field in fields {
            if !matches!(field, Limit | Spring | Motor) {
                assert!(panel.change(s, field, 0.75));
            }
        }
        if name == "Distance Joint" {
            assert_eq!(s.joint_count(), 8);
            panel.change(s, Count, 0.);
            assert_eq!(s.joint_count(), 1);
        }
        for _ in 0..120 {
            app.advance();
        }
        assert!(app.sample.sim.positions().iter().all(|x| x.is_finite()));
    }
}

#[test]
fn export_reopen_and_seek() {
    let mut app = studio_scene("Joints", "Motor Joint");
    app.toggle_recording();
    for step in 0..90 {
        if step == 20 {
            app.act(Action::Joint(joint_controls::Field::Impulse));
        }
        app.advance();
    }
    let end = app.sample.sim.positions();
    app.toggle_recording();
    let data = app
        .sample
        .replay
        .as_ref()
        .unwrap()
        .recording_bytes()
        .to_vec();
    // The same fixed-width stream is written by Studio on wasm32.
    let mut portable = data.clone();
    portable[17] = 4;
    app.open_recording(&portable, true);
    assert_eq!(
        app.sample.replay.as_ref().unwrap().recording_bytes(),
        portable
    );
    portable[17] = 3;
    assert!(box2d_wasm::SimPlayer::open(&portable).is_none());
    app.adjust_policy(true, 0., 0.);
    app.adjust_policy(false, 0., 98.);
    app.seek(90);
    let r = app.sample.replay.as_ref().unwrap();
    assert_eq!(
        (r.keyframe_budget_mb(), r.keyframe_min_interval()),
        (128, 60)
    );
    assert_eq!(r.positions(), end);
    assert!(!r.has_diverged());
    app.open_recording(&data[..12], true);
    assert_eq!(app.sample.replay.as_ref().unwrap().frame(), 90);
}

#[test]
fn articulated_mechanisms() {
    let mut lamp = studio_scene("Joints", "Desk Lamp");
    assert_eq!(lamp.substeps, 8);
    assert_eq!(
        (lamp.sample.sim.body_count(), lamp.sample.sim.joint_count()),
        (7, 8)
    );
    let panel = lamp.sample.joint_panel.as_mut().unwrap();
    let fields: Vec<_> = panel.visible().map(|c| c.field).collect();
    assert_eq!(fields.len(), 6);
    for key in fields {
        panel.change(&mut lamp.sample.sim, key, 0.52);
    }
    for _ in 0..120 {
        lamp.advance();
    }
    assert!(lamp.sample.sim.distance_spring_force(5).is_finite());
    let mut walker = studio_scene("Joints", "Theo Jansen");
    assert_eq!(
        (
            walker.sample.sim.body_count(),
            walker.sample.sim.joint_count()
        ),
        (55, 31)
    );
    for key in ['d', 's', 'a', 'f', 'f'] {
        walker
            .sample
            .joint_panel
            .as_mut()
            .unwrap()
            .walker_key(&mut walker.sample.sim, key);
        for _ in 0..60 {
            walker.advance();
        }
        assert!(walker.sample.sim.positions().iter().all(|x| x.is_finite()));
    }
}

#[test]
fn linkage_controls_and_car_camera() {
    for name in [
        "Bridge",
        "Ball & Chain",
        "Cantilever",
        "Gear Lift",
        "Scissor Lift",
        "Door",
        "Driving",
        "Breakable",
        "Separation",
    ] {
        let mut app = studio_scene("Joints", name);
        let p = app.sample.joint_panel.as_mut().unwrap();
        let fields: Vec<_> = p.visible().map(|c| c.field).collect();
        assert!(!fields.is_empty());
        for key in fields {
            p.change(&mut app.sample.sim, key, 0.31);
        }
        for i in 0..45 {
            app.keys[1] = i < 15;
            app.keys[3] = i == 35;
            app.advance();
        }
        assert!(
            app.sample.sim.positions().iter().all(|v| v.is_finite()),
            "{name}"
        );
        if name == "Driving" {
            assert_eq!(
                app.camera[0],
                app.sample.sim.body_world_point(27, 0., 0.)[0] as f64
            );
        }
    }
}

#[test]
fn user_constraint_and_ragdolls() {
    let mut block = studio_scene("Joints", "User Constraint");
    for _ in 0..300 {
        block.advance();
    }
    assert_eq!(block.sample.lines.len(), 2);
    assert!(block.sample.sim.body_world_center(0)[1] > -2.);
    for name in ["Ragdoll", "Scale Ragdoll"] {
        let mut app = studio_scene("Joints", name);
        let count = app.sample.sim.body_count();
        let p = app.sample.joint_panel.as_mut().unwrap();
        let fields: Vec<_> = p.visible().map(|c| c.field).collect();
        for key in fields {
            p.change(&mut app.sample.sim, key, 0.25);
        }
        for _ in 0..120 {
            app.advance();
        }
        assert_eq!(app.sample.sim.body_count(), count);
        assert!(app.sample.sim.positions().iter().all(|x| x.is_finite()));
    }
}

#[test]
fn hull_stays_fixed_until_generation_requested() {
    let mut app = studio_scene("Geometry", "Convex Hull");
    let initial = app.sample.points.clone();
    assert_eq!(initial.len(), 8);
    for _ in 0..61 {
        app.advance();
    }
    assert_eq!(initial, app.sample.points);
    box2d_wasm::geometry_hull_key(71);
    app.advance();
    assert_ne!(initial, app.sample.points);
    box2d_wasm::geometry_hull_key(65);
    let generated = app.sample.points.clone();
    app.advance();
    assert_ne!(generated, app.sample.points);
}

#[test]
fn geometric_movement_and_jump() {
    let mut app = studio_scene("Character", "Geometric Mover");
    for _ in 0..90 {
        app.advance();
    }
    let p = app.sample.mover.unwrap();
    assert!(app.sample.geometric.as_ref().unwrap().grounded, "{p:?}");
    assert_eq!(app.camera[0], p[0] as f64);
    app.keys[2] = true;
    for _ in 0..10 {
        app.advance();
    }
    assert!(app.sample.mover.unwrap()[1] > p[1] + 0.5);
    app.sample.tune_character(10, 0.);
    assert!(!app.sample.geometric.as_ref().unwrap().push);
}

#[test]
fn ghost_tile_edges_and_wall() {
    let mut app = studio_scene("Character", "Ghost Culling");
    for _ in 0..90 {
        app.advance();
    }
    let g = app.sample.ghost.as_ref().unwrap();
    let x = app.sample.sim.body_world_point(g.players[1], 0., 0.)[0];
    assert!((9.4..9.6).contains(&x), "{x}");
    app.sample.tune_character(0, 1.);
    app.sample.tune_character(10, 0.);
    let g = app.sample.ghost.as_ref().unwrap();
    assert_eq!(g.rejected, 0);
    assert_eq!(app.sample.sim.get_linear_velocity(g.players[1])[0], 100.);
    for _ in 0..18 {
        app.advance();
    }
    let g = app.sample.ghost.as_ref().unwrap();
    let x = app.sample.sim.body_world_point(g.players[1], 0., 0.)[0];
    assert!((9.4..9.6).contains(&x), "{x}");
}

#[test]
fn body_controls() {
    let mut app = studio_scene("Bodies", "Body Type");
    app.act(Action::Body(1));
    assert_eq!(app.sample.sim.get_linear_velocity(3)[0], -3.);
    for _ in 0..230 {
        app.advance();
    }
    assert!(app.sample.sim.get_linear_velocity(3)[0] > 0.);
    for kind in [2, 0, 1] {
        app.act(Action::Body(kind));
        for id in [3, 2, 5, 6, 8] {
            assert_eq!(app.sample.sim.get_body_type(id), kind as i32);
        }
        for enabled in [false, true] {
            app.act(Action::Body(3));
            app.advance();
            assert_eq!(app.sample.sim.is_body_enabled(5), enabled);
        }
    }
    let mut app = studio_scene("Bodies", "Sleep");
    for count in [9, 8] {
        app.act(Action::Body(2));
        app.advance();
        assert_eq!(app.sample.sim.body_count(), count);
    }
    let mut app = studio_scene("Bodies", "Weeble");
    app.act(Action::Body(0));
    assert_eq!(app.sample.sim.body_world_point(1, 0., 0.)[1], 5.);
    let mut app = studio_scene("Bodies", "Set Velocity");
    app.advance();
    assert_eq!(app.sample.sim.get_linear_velocity(1)[1], -20.);
}

#[test]
fn determinism_reference_and_rollback() {
    for name in ["Falling Hinges", "Rollback"] {
        let mut app = studio_scene("Determinism", name);
        for _ in 0..338 {
            app.advance();
        }
        let expected = Some(if cfg!(feature = "double-precision") {
            (337, 0x7FCA93B8)
        } else {
            (299, 0x465F3DF4)
        });
        assert_eq!(app.sample.hinges.as_ref().unwrap().result, expected);
        if name == "Rollback" {
            for index in [6, 0, 14] {
                app.act(Action::PickFrame(index));
                app.act(Action::RollBack);
                assert_eq!(app.steps, index as u64 * 20);
                for _ in app.steps..338 {
                    app.advance();
                }
                let run = app.sample.hinges.as_ref().unwrap();
                assert_eq!(run.result, expected);
                assert_eq!(
                    run.snapshots.len(),
                    if cfg!(feature = "double-precision") {
                        17
                    } else {
                        16
                    }
                );
            }
        }
    }
}

#[test]
fn stack_and_plate_controls() {
    let mut a = studio_scene("Stacking", "Vertical Stack");
    let s = &mut a.sample.sim;
    let c = a.sample.controls.as_mut().unwrap();
    assert_eq!(s.body_count(), 13);
    c.adjust(s, 2, 1.);
    assert_eq!(s.body_count(), 121);
    c.adjust(s, 6, 0.);
    assert_eq!(s.body_count(), 111);
    c.adjust(s, 3, 1.);
    for _ in 0..2 {
        c.adjust(s, 5, 0.);
        assert_eq!(s.body_count(), 119);
    }
    c.adjust(s, 0, 0.);
    assert_eq!(s.body_count(), 121);
    let mut cliff = studio_scene("Stacking", "Cliff");
    cliff.act(Action::Body(0));
    assert_eq!(cliff.sample.sim.body_count(), 10);
    assert_eq!(cliff.sample.sim.get_linear_velocity(10)[0], -2.);
    let mut b = studio_scene("Issues", "Bullet Thin Plate");
    for _ in 0..60 {
        b.advance();
        // Upstream 1b7aa84. The thin surfaces must stop both bodies at full radius.
        if b.steps == 1 {
            for i in 2..4 {
                assert_eq!(b.sample.sim.body_world_point(i, 0., 0.)[1], 1.0100001);
            }
        }
        if b.steps == 2 {
            assert_eq!(b.sample.sim.body_world_point(2, 0., 0.)[1], 1.0099452);
            assert_eq!(b.sample.sim.body_world_point(3, 0., 0.)[1], 1.0099332);
        }
    }
    assert!(
        b.sample.info.contains("polygon 0/2    chain 0/2"),
        "{}",
        b.sample.info
    );
    b.act(Action::Body(3));
    b.act(Action::Body(5));
    for _ in 0..60 {
        b.advance();
    }
    assert!(b.sample.info.contains("polygon 0/0    chain 0/0"));
}

#[test]
fn robustness_tuning() {
    for (name, count, joints, substeps) in [
        ("Cart", 4, 2, 12),
        ("Overlap Recovery", 56, 0, 4),
        ("Multiple Prismatic", 7, 6, 4),
    ] {
        let mut app = studio_scene("Robustness", name);
        assert_eq!(app.substeps, substeps);
        if name == "Cart" {
            assert_eq!(app.sample.gravity, -22.);
        }
        let s = &mut app.sample.sim;
        let c = app.sample.controls.as_mut().unwrap();
        for i in 0..c.controls(s).len() {
            c.adjust(s, i, 1.);
            s.step(DT, substeps);
        }
        assert_eq!(s.body_count(), count);
        assert_eq!(s.joint_count(), joints);
    }
}

#[test]
fn tile_chains_and_far_gate() {
    let mut app = studio_scene("World", "Tiles");
    let count = app.sample.sim.body_count();
    assert_eq!(count, if cfg!(debug_assertions) { 483 } else { 28603 });
    app.act(Action::Body(4));
    app.act(Action::Body(3));
    app.keys[1] = true;
    for _ in 0..4 {
        app.advance();
    }
    assert!(app.sample.info.contains("chains"));
    assert!((app.camera[0] - app.home[0] - 20.).abs() < 1.);
    app.act(Action::Body(4));
    assert_eq!(app.sample.sim.body_count(), count);
    let mut gate = studio_scene("World", "Far Gate");
    gate.keys[1] = true;
    for _ in 0..3 {
        gate.advance();
    }
    let rows = gate
        .sample
        .controls
        .as_ref()
        .unwrap()
        .controls(&gate.sample.sim);
    assert!(rows[2].0.contains("-0.27"));
}

#[test]
fn continuous_launch_controls() {
    for name in [
        "Chain Drop",
        "Skinny Box",
        "Bounce House",
        "Safety Factor",
        "Ghost Bumps",
    ] {
        let mut app = studio_scene("Continuous", name);
        for _ in 0..35 {
            app.advance();
        }
        if name == "Bounce House" {
            assert!(!app.sample.points.is_empty());
        }
        let s = &mut app.sample.sim;
        let c = app.sample.controls.as_mut().unwrap();
        let order: &[usize] = match name {
            "Ghost Bumps" => &[0, 1, 2, 2, 3, 4, 5, 0],
            "Bounce House" => &[0, 1, 0, 0, 1],
            _ => &[0, 1, 2],
        };
        for &i in order {
            c.adjust(s, i, 0.7);
        }
        for _ in 0..120 {
            app.advance();
        }
        assert_eq!(app.sample.sim.body_count(), 2, "{name}");
    }
}

#[test]
fn drop_modes_and_bounce_humans() {
    let mut app = studio_scene("Continuous", "Drop");
    for (i, count) in [2, 2, 12, 7, 1].into_iter().enumerate() {
        app.act(Action::Body(i));
        assert_eq!(app.sample.sim.body_count(), count);
    }
    app.act(Action::Body(0));
    app.act(Action::Body(5));
    for _ in 0..60 {
        app.advance();
    }
    assert_eq!(app.steps, 1);
    let mut app = studio_scene("Continuous", "Bounce Humans");
    for _ in 0..500 {
        app.advance();
    }
    assert_eq!(app.sample.sim.body_count(), 56);
}

#[test]
fn event_samples() {
    let mut app = studio_scene("Events", "Sensor Bookend");
    app.sample.sim.set_transform(3, -2., 1., 0.);
    app.advance();
    assert!(
        app.sample.info.contains("Visiting 1   true"),
        "{}",
        app.sample.info
    );
    app.act(Action::Body(0));
    app.advance();
    assert!(app.sample.info.contains("Visiting 1   false"));
    app.act(Action::Body(0));
    app.advance();
    assert_eq!(app.sample.sim.body_count(), 4);
    for i in [1, 2, 2, 1, 4, 5, 5, 4, 7, 8, 8, 7] {
        app.act(Action::Body(i));
        app.advance();
    }
    let mut app = studio_scene("Events", "Body Move");
    for _ in 0..80 {
        app.advance();
    }
    assert_eq!(app.sample.sim.body_count(), 51);
    app.act(Action::Body(0));
    let mut app = studio_scene("Events", "Sensor Hits");
    for _ in 0..18 {
        app.advance();
    }
    assert_eq!(app.sample.sim.joint_count(), 1);
    assert!(
        app.sample.info.contains("Begin touch    3"),
        "{}",
        app.sample.info
    );
    let mut app = studio_scene("Events", "Circle Impulse");
    for _ in 0..40 {
        app.advance();
    }
    assert!(app
        .sample
        .controls
        .as_ref()
        .unwrap()
        .details()
        .contains("25.00"));
    let mut app = studio_scene("Events", "Sensor Funnel");
    assert_eq!(app.sample.sim.body_count(), 15);
    app.act(Action::Body(0));
    for _ in 0..32 {
        app.advance();
    }
    assert_eq!(app.sample.sim.body_count(), 11);
    let mut app = studio_scene("Events", "Projectile Event");
    let c = app.sample.controls.as_mut().unwrap();
    assert!(c.drag_start([-2., 1.]));
    c.drag_move([10., 1.]);
    c.drag_end(&mut app.sample.sim, false);
    assert_eq!(app.sample.sim.body_count(), 10);
    for _ in 0..30 {
        app.advance();
    }
    assert_eq!(app.sample.sim.body_count(), 9);
}

#[test]
fn shapes_controls() {
    fn adjust(a: &mut samples::Sample, i: usize, t: f32) {
        a.controls.as_mut().unwrap().adjust(&mut a.sim, i, t);
        a.advance([false; 4], 1, 4);
        assert!(a.sim.positions().iter().all(|x| x.is_finite()));
    }
    let mut a = studio_scene("Shapes", "Buoyancy").sample;
    for i in 0..5 {
        adjust(&mut a, i, 0.25);
    }
    assert_eq!(a.controls.as_ref().unwrap().water(), Some([10., 3., 3.]));
    for _ in 0..11 {
        adjust(&mut a, 5, 0.);
    }
    assert_eq!(a.sim.body_count(), 201);
    let mut a = studio_scene("Benchmark", "Buoyancy").sample;
    a.advance([false; 4], 90, 4);
    let [w, l, r] = a.controls.as_ref().unwrap().water().unwrap();
    assert!(w == 100. && l < 25. && r > 25.);
    assert_eq!(
        a.sim.body_count(),
        if cfg!(debug_assertions) { 401 } else { 8001 }
    );
    let mut a = studio_scene("Shapes", "Wind").sample;
    for t in [0., 1., 0.25] {
        adjust(&mut a, 0, t);
        adjust(&mut a, 5, t);
        assert_eq!(a.sim.body_count(), 2 + (59. * t).round() as usize);
        assert_eq!(a.sim.joint_count() + 1, a.sim.body_count());
    }
    let mut a = studio_scene("Shapes", "Tangent Speed").sample;
    for frame in 0..51 {
        a.advance([false; 4], frame, 4);
    }
    assert_eq!(a.sim.body_count(), 4);
    adjust(&mut a, 0, 0.5);
    assert_eq!(a.sim.body_count(), 1);
    let mut a = studio_scene("Shapes", "Filter").sample;
    for i in 0..6 {
        adjust(&mut a, i, 0.);
        assert!(!a.controls.as_ref().unwrap().controls(&a.sim)[i].1);
    }
    let mut a = studio_scene("Shapes", "Modify Geometry").sample;
    for i in [1, 2, 3, 0, 4, 5, 6, 7] {
        adjust(&mut a, i, 0.4);
    }
    assert_eq!(a.sim.get_body_type(2), 2);
    assert!(a.sim.get_mass(2) > 10.);
    let mut a = studio_scene("Shapes", "Chain Segment").sample;
    for _ in 0..34 {
        adjust(&mut a, 2, 0.);
    }
    for i in [0, 0, 0, 1] {
        adjust(&mut a, i, 0.);
    }
    assert_eq!(a.sim.body_count(), 2);
    let mut a = studio_scene("Shapes", "Chain Shape").sample;
    for i in [0, 1, 2, 3, 1] {
        adjust(&mut a, i, 0.5);
    }
    assert_eq!(a.sim.body_count(), 2);
    let mut a = studio_scene("Shapes", "Compound Shapes").sample;
    adjust(&mut a, 0, 0.);
    adjust(&mut a, 1, 0.);
    assert_eq!(a.sim.body_count(), 9);
    assert_eq!(a.lines.len(), 16);
    let mut a = studio_scene("Shapes", "Explosion").sample;
    adjust(&mut a, 0, 0.);
    assert_eq!(a.lines.len(), 128);
    assert!(a.sim.get_linear_velocity(1)[0] > 0.);
}

#[test]
fn tree_toggles_do_not_reset_simulation_and_leaves_select_across_groups() {
    let mut app = Studio::default();
    app.set_bounds(Rect::new(0., 0., 1280., 800.));
    let stacking = GROUPS.iter().position(|&name| name == "Stacking").unwrap();
    let benchmark = GROUPS.iter().position(|&name| name == "Benchmark").unwrap();
    app.load(stacking, 0);
    app.act(Action::Step);
    app.act(Action::Expand(false));
    app.act(Action::Group(stacking));
    app.act(Action::Group(benchmark));
    assert_eq!((app.group, app.steps), (stacking, 1));
    let washer = SCENES[benchmark]
        .iter()
        .position(|s| s.0 == "Washer")
        .unwrap();
    app.act(Action::Select(benchmark, washer));
    assert_eq!(app.name(), "Washer");
    assert!(app.library.open[stacking] && app.library.open[benchmark]);
}

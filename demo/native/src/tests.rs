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
    assert!(playback::outline(player)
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

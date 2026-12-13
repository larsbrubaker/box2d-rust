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
                s.advance([false, true, false], f, 4);
            }
            assert!(s.sim.body_count() > 0 || !s.lines.is_empty());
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

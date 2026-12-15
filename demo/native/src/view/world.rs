use super::*;
impl Studio {
    pub(super) fn draw_world(&mut self, c: &mut dyn DrawCtx, r: Rect, p: &Palette) {
        let scale = self.scale();
        let camera = self.camera;
        let cx = r.x + r.width / 2.;
        let cy = r.y + r.height / 2.;
        let xy = |x: f32, y: f32| {
            [
                cx + (x as f64 - camera[0]) * scale,
                cy + (y as f64 - camera[1]) * scale,
            ]
        };
        if let Some(t) = &self.sample.tree {
            draw_tree(c, r, p, t, xy);
            return;
        }
        if let Some([width, left, right]) = self.sample.controls.as_ref().and_then(|a| a.water()) {
            c.set_fill_color(rgb(if self.effective == Some(Theme::Dark) {
                0x143751
            } else {
                0xb0def8
            }));
            c.begin_path();
            let [x, y] = xy(-width, 0.);
            c.move_to(x, y);
            for [x, y] in [xy(width, 0.), xy(width, right), xy(-width, left)] {
                c.line_to(x, y);
            }
            c.close_path();
            c.fill();
        }
        if self.grid {
            let spacing = scale * 2f64.powf((42. / scale).log2().ceil());
            let mut x = r.x + (cx - r.x - camera[0] * scale).rem_euclid(spacing);
            while x < r.x + r.width {
                line(c, [x, r.y], [x, r.y + r.height], 1., p.grid);
                x += spacing;
            }
            let mut y = r.y + (cy - r.y - camera[1] * scale).rem_euclid(spacing);
            while y < r.y + r.height {
                line(c, [r.x, y], [r.x + r.width, y], 1., p.grid);
                y += spacing;
            }
        }
        let [x, y] = self.world(Point { x: r.x, y: r.y });
        let [u, v] = self.world(Point {
            x: r.x + r.width,
            y: r.y + r.height,
        });

        if let Some(q) = &mut self.sample.query {
            let mut d = q.diagram();
            self.sample.info = std::mem::take(&mut d.info);
            diagram::render(c, p, &d, scale, xy);
            return;
        }
        box2d_wasm::set_debug_flags(
            (if self.sample.dynamic.is_some() { 1 } else { 5 })
                | if self.contacts {
                    (1 << 9) | (1 << 10)
                } else {
                    0
                },
        );
        // Subtract large camera offsets before narrowing vertices to f32.
        let [ox, oy] = [camera[0], camera[1]].map(|v| if v.abs() > 8192. { v.trunc() } else { 0. });
        macro_rules! collect {
            ($s:expr) => {{
                let s = $s;
                s.collect_relative(x as f32, y as f32, u as f32, v as f32, ox, oy);
                (
                    s.draw_polygons(),
                    s.draw_circles(),
                    s.draw_capsules(),
                    s.draw_lines(),
                    s.draw_points(),
                )
            }};
        }
        let (polys, circles, capsules, lines, points) = if let Some(r) = &mut self.sample.replay {
            collect!(r)
        } else {
            collect!(&mut self.sample.sim)
        };
        let fill = |color: f32| match color as u32 {
            0xffc0cb => 0xff9462,
            0x98fb98 => 0x60c6ac,
            0x808080 => 0x89a8dd,
            0xfa8072 => 0xf45952,
            n => n,
        };

        let relative = |x: f32, y: f32| {
            [
                cx + (x as f64 - (camera[0] - ox)) * scale,
                cy + (y as f64 - (camera[1] - oy)) * scale,
            ]
        };
        let mut tiny = (polys.len() > 25000
            && scale < 6.
            && c.has_image_blit()
            && r.width > 0.
            && r.height > 0.)
            .then(|| tree_draw::PixelLayer::new(r));
        let mut data = &polys[..];
        while !data.is_empty() {
            let n = data[0] as usize * 2;
            let vertices = &data[1..1 + n];
            let color = fill(data[n + 1]);
            if tiny
                .as_mut()
                .is_some_and(|layer| layer.mark(vertices, color, relative))
            {
                data = &data[n + 2..];
                continue;
            }
            c.set_fill_color(rgb(color));
            c.set_stroke_color(rgb(p.edge));
            c.set_line_width(1.35);
            c.begin_path();
            for (i, v) in vertices.as_chunks::<2>().0.iter().enumerate() {
                let [x, y] = relative(v[0], v[1]);
                if i == 0 {
                    c.move_to(x, y)
                } else {
                    c.line_to(x, y)
                }
            }
            c.close_path();
            c.fill_and_stroke();
            data = &data[n + 2..];
        }
        if let Some(layer) = tiny {
            layer.paint(c);
        }
        for v in circles.as_chunks::<5>().0 {
            let a = relative(v[0], v[1]);
            let rad = v[2] as f64 * scale;
            dot(c, a, rad + 1., p.edge);
            dot(c, a, rad, fill(v[4]));
            line(
                c,
                a,
                relative(v[0] + v[2] * v[3].cos(), v[1] + v[2] * v[3].sin()),
                1.2,
                p.edge,
            );
        }
        let mut capsule = |a, b, r: f64, col| {
            for (radius, color) in [(r + 1., p.edge), (r, col)] {
                line(c, a, b, radius * 2., color);
                dot(c, a, radius, color);
                dot(c, b, radius, color);
            }
        };
        for v in capsules.as_chunks::<6>().0 {
            capsule(
                relative(v[0], v[1]),
                relative(v[2], v[3]),
                v[4] as f64 * scale,
                fill(v[5]),
            );
        }
        if let Some([x, y]) = self.sample.mover {
            capsule(
                xy(x, y - 0.5),
                xy(x, y + 0.5),
                0.3 * scale,
                if self.sample.geometric.as_ref().is_some_and(|m| m.grounded) {
                    0xff8750
                } else {
                    0x35c9bc
                },
            );
        }
        for v in lines.as_chunks::<5>().0 {
            line(c, relative(v[0], v[1]), relative(v[2], v[3]), 1.7, p.edge);
        }
        for v in points.as_chunks::<4>().0 {
            dot(c, relative(v[0], v[1]), 3., 0xe13964);
        }
        for v in &self.sample.lines {
            line(c, xy(v[0], v[1]), xy(v[2], v[3]), 1.6, p.accent);
        }
        if self.sample.group == "Shapes" {
            match self.name() {
                "Filter" | "Custom Filter" => {
                    let custom = self.name() == "Custom Filter";
                    for (i, v) in self
                        .sample
                        .sim
                        .positions()
                        .as_chunks::<3>()
                        .0
                        .iter()
                        .enumerate()
                        .skip(1)
                        .take(if custom { 10 } else { 3 })
                    {
                        let [x, y] = xy(v[0], v[1]);
                        let label = if custom {
                            (i - 1).to_string()
                        } else {
                            format!("Player {i}")
                        };
                        text(c, x - if custom { 4. } else { 23. }, y, 12., p.text, &label);
                    }
                }
                "Rolling Resistance" => {
                    for i in 0..20 {
                        let [x, y] = xy(-41.5, 2. * i as f32 + 1.);
                        text(c, x, y, 12., p.text, &format!("{:.2}", 0.02 * i as f32));
                    }
                }
                "Offset" | "Chain Shape" => {
                    let unit = if self.name() == "Offset" { 1. } else { 0.5 };
                    line(c, xy(0., 0.), xy(unit, 0.), 2., 0xe13964);
                    line(c, xy(0., 0.), xy(0., unit), 2., 0x309867);
                }
                _ => {}
            }
        }
        if self.sample.ghost.is_some() {
            for (y, label) in [(4.2, "Unfiltered"), (1.2, "Shallow contacts rejected")] {
                let [x, y] = xy(-9.8, y);
                text(c, x, y, 12., p.text, label);
            }
        }
        if let Some(q) = &self.sample.world_query {
            self.sample.info.clone_from(&q.diagram.info);
            diagram::render(c, p, &q.diagram, scale, xy);
        }
        if self.name() == "Convex Hull" {
            for (i, v) in self.sample.points.iter().enumerate() {
                dot(c, xy(v[0], v[1]), 3., p.accent);
                let [x, y] = xy(v[0] + 0.1, v[1] + 0.1);
                text(c, x, y, 12., p.text, &i.to_string());
            }
            for v in &self.sample.lines {
                dot(c, xy(v[0], v[1]), 3.5, 0x13986d);
            }
        } else {
            for (i, v) in self.sample.points.iter().enumerate() {
                let color = self
                    .sample
                    .controls
                    .as_ref()
                    .map_or(0xe13964, |c| c.point_color(i));
                dot(c, xy(v[0], v[1]), 5., color);
            }
        }
    }
}

#[cfg(feature = "double-precision")]
#[test]
fn far_body_keeps_sub_meter_geometry_and_grab_target() {
    let mut s = SimWorld::new(0.);
    let origin = 10_000_000.;
    let id = s.add_body_at(origin + 0.25, 0., 0., 2);
    s.attach_box(id, 0.125, 0.25, 0., 0., 0., 1., 0.6, 0.);
    s.collect_relative(9_999_990., -1., 10_000_010., 1., origin, 0.);
    let polygon = s.draw_polygons();
    assert_eq!(polygon[0], 4.);
    let xs: Vec<_> = polygon[1..9]
        .as_chunks::<2>()
        .0
        .iter()
        .map(|p| p[0])
        .collect();
    assert!(xs.contains(&0.125) && xs.contains(&0.375));
    assert!(!s.mouse_down(origin, 0.));
    assert!(s.mouse_down(origin + 0.25, 0.));
    s.mouse_move(origin + 0.75, 0.);
    s.mouse_up();
}

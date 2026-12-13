use super::*;
use agg_gui::Color;
fn rgb(c: u32) -> Color {
    Color::from_rgb8((c >> 16) as u8, (c >> 8) as u8, c as u8)
}
fn panel(c: &mut dyn DrawCtx, r: Rect, radius: f64, fill: u32) {
    c.set_fill_color(rgb(fill));
    c.begin_path();
    c.rounded_rect(r.x, r.y, r.width, r.height, radius);
    c.fill();
}
fn text(c: &mut dyn DrawCtx, x: f64, y: f64, size: f64, color: u32, label: &str) {
    c.set_fill_color(rgb(color));
    c.set_font_size(size);
    c.fill_text(label, x, y - size * 0.36);
}
fn line(c: &mut dyn DrawCtx, a: [f64; 2], b: [f64; 2], w: f64, col: u32) {
    c.set_stroke_color(rgb(col));
    c.set_line_width(w);
    c.begin_path();
    c.move_to(a[0], a[1]);
    c.line_to(b[0], b[1]);
    c.stroke();
}
fn dot(c: &mut dyn DrawCtx, p: [f64; 2], r: f64, col: u32) {
    c.set_fill_color(rgb(col));
    c.begin_path();
    c.circle(p[0], p[1], r);
    c.fill();
}
struct Palette {
    bar: u32,
    panel: u32,
    raised: u32,
    text: u32,
    sub: u32,
    accent: u32,
    sky: u32,
    grid: u32,
    edge: u32,
}
const LIGHT: Palette = Palette {
    bar: 0xffffff,
    panel: 0xf9fafc,
    raised: 0xe8edf5,
    text: 0x172644,
    sub: 0x526580,
    accent: 0x2655cb,
    sky: 0xf1f5fc,
    grid: 0xdce5f2,
    edge: 0x233854,
};
const DARK: Palette = Palette {
    bar: 0x161e2f,
    panel: 0x121a2a,
    raised: 0x25334c,
    text: 0xf4f7ff,
    sub: 0xadc0da,
    accent: 0x86abff,
    sky: 0x0b1321,
    grid: 0x1b2940,
    edge: 0xc2d9fc,
};
impl Studio {
    pub fn draw(&mut self, c: &mut dyn DrawCtx) {
        let p = if self.effective == Some(Theme::Dark) {
            DARK
        } else {
            LIGHT
        };
        let r = self.viewport();
        let w = self.bounds.width;
        let h = self.bounds.height;
        panel(c, self.bounds, 0., p.sky);
        c.save();
        c.clip_rect(r.x, r.y, r.width, r.height);
        self.draw_world(c, r, &p);
        c.restore();
        panel(c, Rect::new(0., 0., 232., h), 0., p.panel);
        panel(c, Rect::new(0., h - 60., w, 60.), 0., p.bar);
        panel(c, Rect::new(0., 0., w, 38.), 0., p.bar);
        panel(c, Rect::new(17., h - 41., 22., 22.), 5., p.accent);
        dot(c, [28., h - 30.], 6., p.bar);
        text(c, 52., h - 30., 20., p.text, "Box2D Studio");
        text(
            c,
            18.,
            h - 85.,
            11.,
            p.sub,
            &format!(
                "SAMPLES     /     {}",
                SCENES.iter().map(|s| s.len()).sum::<usize>()
            ),
        );
        self.buttons.clear();
        macro_rules! button {
            ($x:expr,$y:expr,$w:expr,$label:expr,$action:expr,$on:expr) => {{
                let r = Rect::new($x, $y, $w, 30.);
                let on = $on;
                let label = $label;
                self.buttons.push((r, $action));
                panel(
                    c,
                    r,
                    6.,
                    if on {
                        p.accent
                    } else if r.contains(self.mouse) {
                        p.grid
                    } else {
                        p.raised
                    },
                );
                c.set_font_size(13.);
                let width = c.measure_text(label).map_or(0., |m| m.width);
                text(
                    c,
                    r.x + (r.width - width) / 2.,
                    r.y + 15.,
                    13.,
                    if on { p.bar } else { p.text },
                    label,
                );
            }};
        }
        button!(
            12.,
            h - 132.,
            208.,
            if self.browse {
                "‹   Back to samples"
            } else {
                "All categories   ›"
            },
            Action::Browse,
            false
        );
        text(
            c,
            18.,
            h - 155.,
            14.,
            p.accent,
            if self.browse {
                "Categories"
            } else {
                GROUPS[self.group]
            },
        );
        let rows = self.rows();
        let n = self.count();
        let start = self.scroll.min(n.saturating_sub(rows));
        let end = (start + rows).min(n);
        text(
            c,
            155.,
            h - 155.,
            11.,
            p.sub,
            &format!("{}–{} / {}", start + 1, end, n),
        );
        for i in start..end {
            let y = h - 200. - (i - start) as f64 * 30.;
            let (name, a, on) = if self.browse {
                (GROUPS[i], Action::Group(i), self.group == i)
            } else {
                (SCENES[self.group][i].0, Action::Select(i), self.scene == i)
            };
            let row = Rect::new(12., y, 208., 28.);
            self.buttons.push((row, a));
            if on || row.contains(self.mouse) {
                panel(c, row, 5., p.raised);
            }
            if on {
                panel(c, Rect::new(12., y + 4., 3., 20.), 1., p.accent);
            }
            text(
                c,
                23.,
                y + 14.,
                if name.len() > 25 { 11. } else { 13. },
                if on { p.accent } else { p.text },
                name,
            );
            if self.browse {
                text(c, 188., y + 14., 12., p.sub, &SCENES[i].len().to_string());
            }
        }
        if start > 0 {
            button!(
                12.,
                51.,
                99.,
                "‹ Previous",
                Action::Page(-(rows as isize)),
                false
            );
        }
        if end < n {
            button!(
                118.,
                51.,
                102.,
                "More ›",
                Action::Page(rows as isize),
                false
            );
        }
        let y = h - 45.;
        button!(
            248.,
            y,
            84.,
            if self.paused { "Play" } else { "Pause" },
            Action::Play,
            true
        );
        button!(338., y, 64., "Step", Action::Step, false);
        button!(408., y, 66., "Reset", Action::Reset, false);
        for (i, label) in ["¼×", "½×", "1×", "2×"].iter().enumerate() {
            button!(
                490. + i as f64 * 43.,
                y,
                40.,
                label,
                Action::Speed(i),
                i == self.speed
            );
        }
        button!(
            681.,
            y,
            98.,
            &format!("{} substeps", self.substeps),
            Action::Substeps,
            false
        );
        if w >= 945. && self.sample.gravity != 0. && GROUPS[self.group] != "Replay" {
            button!(
                786.,
                y,
                76.,
                "Gravity",
                Action::Gravity,
                self.gravity && self.sample.gravity != 0.
            );
        }
        if w >= 960. {
            text(
                c,
                w - 82.,
                h - 30.,
                13.,
                p.sub,
                &format!("{:.0} FPS", self.fps),
            );
        }
        text(c, 254., h - 94., 21., p.text, self.name());
        text(
            c,
            254.,
            h - 119.,
            12.,
            p.sub,
            &format!(
                "Frame {}    /    {:.2} s     {}",
                self.steps,
                self.steps as f32 * DT,
                self.sample.info
            ),
        );
        button!(w - 249., h - 109., 62., "Grid", Action::Grid, self.grid);
        button!(
            w - 181.,
            h - 109.,
            88.,
            "Contacts",
            Action::Contacts,
            self.contacts
        );
        button!(w - 87., h - 109., 70., "Fit", Action::Home, false);
        button!(w - 95., 54., 34., "-", Action::Zoom(1.25), false);
        button!(w - 55., 54., 34., "+", Action::Zoom(0.8), false);
        if GROUPS[self.group] == "Determinism" {
            button!(249., 54., 106., "Save frame", Action::Checkpoint, false);
            if self.checkpoint.is_some() {
                button!(361., 54., 82., "Restore", Action::Restore, false);
            }
        } else if self.name() == "Chain Builder" {
            button!(
                249.,
                54.,
                134.,
                "Merge outline",
                Action::Chain,
                self.sample.merged
            );
        } else if GROUPS[self.group] != "Replay" {
            button!(249., 54., 94., "Drop ball", Action::Spawn, false);
        }
        if self.name() == "Buoyancy" {
            for (i, label) in ["Level", "Density", "Current"].iter().enumerate() {
                button!(
                    350. + i as f64 * 104.,
                    54.,
                    98.,
                    &format!("{}  {}", label, self.sample.water[i]),
                    Action::Water(i),
                    false
                );
            }
        }
        let hint = match self.name() {
            "Pinball" => "A / D    Flippers",
            "Driving" => "A / D    Drive",
            _ if GROUPS[self.group] == "Character" => "A / D    Move      W    Jump",
            _ => "Drag to grab or pan     Scroll to zoom     Shift + click to push",
        };

        for (i, (choice, label)) in [
            (None, "System"),
            (Some(Theme::Light), "Light"),
            (Some(Theme::Dark), "Dark"),
        ]
        .into_iter()
        .enumerate()
        {
            button!(
                10. + i as f64 * 72.,
                4.,
                68.,
                label,
                Action::Theme(choice),
                choice == self.theme
            );
        }
        let s = &self.sample.sim;
        text(
            c,
            250.,
            19.,
            12.,
            p.text,
            &format!(
                "{} bodies      {} awake      {} joints      {} contacts",
                s.body_count(),
                s.awake_body_count(),
                s.joint_count(),
                s.contact_count()
            ),
        );
        if w > 995. {
            text(c, w - 355., 19., 12., p.sub, hint);
        }
    }
    fn draw_world(&mut self, c: &mut dyn DrawCtx, r: Rect, p: &Palette) {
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
        if self.name() == "Buoyancy" {
            panel(
                c,
                Rect::new(
                    r.x,
                    r.y,
                    r.width,
                    (xy(0., self.sample.water[0])[1] - r.y).clamp(0., r.height),
                ),
                0.,
                if self.effective == Some(Theme::Dark) {
                    0x143751
                } else {
                    0xb0def8
                },
            );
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
        let s = &mut self.sample.sim;
        box2d_wasm::set_debug_flags(
            5 | if self.contacts {
                (1 << 9) | (1 << 10)
            } else {
                0
            },
        );
        s.collect_draw(x as f32, y as f32, u as f32, v as f32);
        let fill = |color: f32| match color as u32 {
            0xffc0cb => 0xff9462,
            0x98fb98 => 0x60c6ac,
            0x808080 => 0x89a8dd,
            0xfa8072 => 0xf45952,
            n => n,
        };
        let polys = s.draw_polygons();
        let mut data = &polys[..];
        while !data.is_empty() {
            let n = data[0] as usize * 2;
            let vertices = &data[1..1 + n];
            c.set_fill_color(rgb(fill(data[n + 1])));
            c.set_stroke_color(rgb(p.edge));
            c.set_line_width(1.35);
            c.begin_path();
            for (i, v) in vertices.chunks_exact(2).enumerate() {
                let [x, y] = xy(v[0], v[1]);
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
        for v in s.draw_circles().chunks_exact(5) {
            let a = xy(v[0], v[1]);
            let rad = v[2] as f64 * scale;
            dot(c, a, rad + 1., p.edge);
            dot(c, a, rad, fill(v[4]));
            line(
                c,
                a,
                xy(v[0] + v[2] * v[3].cos(), v[1] + v[2] * v[3].sin()),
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
        for v in s.draw_capsules().chunks_exact(6) {
            capsule(
                xy(v[0], v[1]),
                xy(v[2], v[3]),
                v[4] as f64 * scale,
                fill(v[5]),
            );
        }
        if let Some([x, y]) = self.sample.mover {
            capsule(xy(x, y - 0.5), xy(x, y + 0.5), 0.3 * scale, 0xff8750);
        }
        for v in s.draw_lines().chunks_exact(5) {
            line(c, xy(v[0], v[1]), xy(v[2], v[3]), 1.7, p.edge);
        }
        for v in s.draw_points().chunks_exact(4) {
            dot(c, xy(v[0], v[1]), 3., 0xe13964);
        }
        for v in &self.sample.lines {
            line(c, xy(v[0], v[1]), xy(v[2], v[3]), 1.6, p.accent);
        }
        for v in &self.sample.points {
            dot(c, xy(v[0], v[1]), 4., 0xe13964);
        }
    }
}

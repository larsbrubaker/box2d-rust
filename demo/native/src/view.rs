mod diagram;
mod tree_draw;
mod world;
use super::*;
use agg_gui::Color;
use tree_draw::draw_tree;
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
        if let Some(r) = &self.sample.replay {
            button!(
                681.,
                y,
                98.,
                &format!("Keys  {} f", r.keyframe_min_interval()),
                Action::Policy(false),
                false
            );
            button!(
                786.,
                y,
                98.,
                &format!("{} MB", r.keyframe_budget_mb()),
                Action::Policy(true),
                false
            );
            button!(891., y, 58., "Save", Action::Export, false);
        } else if self.sample.query.is_none() && self.sample.tree.is_none() {
            if w >= 945. {
                button!(
                    870.,
                    y,
                    74.,
                    if self.recording { "Stop" } else { "Record" },
                    Action::Record,
                    self.recording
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
        }
        if w >= 1040. {
            text(
                c,
                w - 82.,
                h - 30.,
                13.,
                p.sub,
                &format!("{:.0} FPS", self.fps),
            );
        }
        if self.sample.tree.is_some() {
            panel(c, Rect::new(244., h - 132., 180., 62.), 6., p.panel);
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
                self.steps as f32 * self.step_duration(),
                if self.name() == "Desk Lamp" || self.sample.tree.is_some() {
                    ""
                } else {
                    &self.sample.info
                }
            ),
        );
        if self.name() == "Desk Lamp" || self.sample.tree.is_some() {
            panel(c, Rect::new(246., 53., 425., 28.), 6., p.panel);
            text(c, 256., 67., 12., p.text, &self.sample.info);
        }
        button!(w - 249., h - 109., 62., "Grid", Action::Grid, self.grid);
        if self.sample.query.is_none() && self.sample.tree.is_none() {
            button!(
                w - 181.,
                h - 109.,
                88.,
                "Contacts",
                Action::Contacts,
                self.contacts
            );
        }
        button!(w - 87., h - 109., 70., "Fit", Action::Home, false);
        button!(w - 95., 54., 34., "-", Action::Zoom(1.25), false);
        button!(w - 55., 54., 34., "+", Action::Zoom(0.8), false);
        if let Some(player) = &self.sample.replay {
            let at = player.frame();
            let end = player.frame_count();
            for (i, (label, target)) in [("|<", 0), ("<", at - 1), (">", at + 1), (">|", end)]
                .into_iter()
                .enumerate()
            {
                button!(
                    249. + i as f64 * 45.,
                    54.,
                    40.,
                    label,
                    Action::Seek(target),
                    false
                );
            }
            button!(430., 54., 66., "Loop", Action::Loop, self.looping);
            let t = self.timeline();
            panel(c, Rect::new(t.x, t.y + 12., t.width, 6.), 3., p.grid);
            let fraction = at as f64 / end.max(1) as f64;
            panel(
                c,
                Rect::new(t.x, t.y + 12., t.width * fraction, 6.),
                3.,
                p.accent,
            );
            dot(c, [t.x + t.width * fraction, t.y + 15.], 6., p.accent);
            let label = if player.has_diverged() {
                format!("Diverged at frame {}", player.diverge_frame())
            } else {
                format!(
                    "{} of {}   •   {:.0} KB keyframes every {} frames   •   Drop a recording to open",
                    at,
                    end,
                    player.keyframe_kilobytes(),player.keyframe_interval()
                )
            };
            text(c, 249., 102., 12., p.text, &label);
            #[cfg(not(target_arch = "wasm32"))]
            button!(
                249.,
                h - 164.,
                116.,
                &format!("Workers  {}", player.workers()),
                Action::Workers,
                false
            );
            let rows = playback::outline(player);
            let count = ((h - 508.) / 34.).max(1.) as usize;
            self.outline = self.outline.min(rows.len().saturating_sub(count));
            let x = w - 245.;
            panel(c, Rect::new(x - 8., 125., 245., h - 263.), 8., p.panel);
            text(c, x + 6., h - 159., 12., p.sub, "OUTLINE");
            button!(
                x + 145.,
                h - 174.,
                34.,
                "‹",
                Action::Outline(-(count as isize)),
                false
            );
            button!(
                x + 184.,
                h - 174.,
                34.,
                "›",
                Action::Outline(count as isize),
                false
            );
            let selection = player.selection();
            for (i, (label, key)) in rows.iter().skip(self.outline).take(count).enumerate() {
                button!(
                    x,
                    h - 210. - i as f64 * 34.,
                    224.,
                    label,
                    Action::Inspect(*key),
                    key[..] == selection[..]
                );
            }
            for (i, l) in player.detail_text().lines().take(12).enumerate() {
                text(
                    c,
                    x + 4.,
                    312. - i as f64 * 16.,
                    11.,
                    p.text,
                    &l.chars().take(35).collect::<String>(),
                );
            }
        } else if let Some(q) = &self.sample.world_query {
            let x = w - 202.;
            let mut y = h - 164.;
            for (i, name) in q.names().iter().enumerate() {
                button!(x, y, 126., name, Action::WorldQuery(2 * i), false);
                button!(
                    x + 130.,
                    y,
                    52.,
                    "10×",
                    Action::WorldQuery(2 * i + 1),
                    false
                );
                y -= 34.;
            }
            button!(x, y, 182., "Destroy Shape", Action::WorldQuery(14), false);
            y -= 34.;
            let overlap = self.name() == "Overlap World";
            if !overlap {
                button!(x, y, 182., "Simple", Action::WorldQuery(15), q.simple);
                y -= 34.;
            }
            if !q.simple {
                let kind = [
                    "Ray",
                    "Circle",
                    "Capsule",
                    if overlap { "Box" } else { "Polygon" },
                ][q.kind];
                button!(
                    x,
                    y,
                    182.,
                    &format!("Type    {kind}  ›"),
                    Action::WorldQuery(16),
                    false
                );
                if !overlap {
                    y -= 34.;
                    let mode = ["Any", "Closest", "Multiple", "Sorted"][q.mode];
                    button!(
                        x,
                        y,
                        182.,
                        &format!("Mode    {mode}  ›"),
                        Action::WorldQuery(17),
                        false
                    );
                    if q.kind != 0 {
                        button!(
                            x,
                            y - 34.,
                            182.,
                            &format!("Radius    {:.2}", q.radius),
                            Action::WorldQuery(18),
                            false
                        );
                    }
                }
            }
        } else if let Some(q) = &self.sample.query {
            for (row, (i, label, checked)) in q.controls().into_iter().enumerate() {
                button!(
                    w - 202.,
                    h - 164. - row as f64 * 34.,
                    182.,
                    &label,
                    Action::Query(i),
                    checked
                );
            }
        } else if let Some(t) = &self.sample.tree {
            for (i, label) in tree::TreePanel::LABELS.iter().enumerate() {
                let value = t.values[i];
                let precision = if i < 2 { 0 } else { 2 };
                button!(
                    w - 202.,
                    h - 164. - i as f64 * 34.,
                    182.,
                    &format!("{label}  {value:.precision$}"),
                    Action::Tree(i),
                    false
                );
            }
        } else if let Some(panel) = &self.sample.joint_panel {
            for (i, control) in panel.visible().enumerate() {
                button!(
                    w - 202.,
                    h - 164. - i as f64 * 34.,
                    182.,
                    &control.caption(),
                    Action::Joint(control.field),
                    control.checked()
                );
            }
        } else if let Some(m) = &self.sample.dynamic {
            let x = w - 168.;
            for (i, (name, _)) in box2d_wasm::DynamicMover::CONTROLS.iter().enumerate() {
                button!(
                    x,
                    h - 164. - i as f64 * 34.,
                    148.,
                    &format!("{name}  {:.2}", m.tuning[i]),
                    Action::Mover(i),
                    false
                );
            }
            button!(x, h - 504., 148., "Side pogo", Action::Mover(10), m.side);
            button!(
                x,
                h - 538.,
                148.,
                "Lock camera",
                Action::Mover(11),
                m.follow
            );
            text(
                c,
                254.,
                h - 141.,
                12.,
                p.text,
                &format!(
                    "Pogo    length {:.2}    impulse {:.3}    speed {:.3}",
                    m.spring_length, m.impulse, m.spring_velocity
                ),
            );
            text(
                c,
                254.,
                h - 160.,
                12.,
                p.text,
                &format!(
                    "Grounded {}    Walkable {}    Jumping {} / {}",
                    m.grounded, m.walkable, m.jumping, m.ticks
                ),
            );
        } else if let Some(e) = &self.sample.experiment {
            if !self.recording {
                for (i, (key, label, on)) in e.controls(self.name()).into_iter().enumerate() {
                    let col = i % 4;
                    let row = i / 4;
                    button!(
                        249. + 128. * col as f64,
                        54. + 36. * row as f64,
                        122.,
                        &label,
                        Action::Experiment(key),
                        on
                    );
                }
            }
            for (i, l) in e.details.iter().enumerate() {
                text(c, 254., h - 143. - 17. * i as f64, 12., p.text, l);
            }
        } else if GROUPS[self.group] == "Determinism" {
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
        } else if self.name() == "Locked Joints" {
            for (i, label) in ["Lock Linear X", "Lock Linear Y", "Fixed Rotation"]
                .iter()
                .enumerate()
            {
                button!(
                    249. + i as f64 * 124.,
                    54.,
                    118.,
                    label,
                    Action::Lock(i),
                    self.sample.locks[i]
                );
            }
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
            "Cast World" => "Drag    Cast    Shift    Rotate",
            "Overlap World" => "Drag    Overlap    Shift    Rotate",
            "Ray Cast" => "Drag    Ray    Shift    Translate    Ctrl    Rotate",
            "Shape Distance" | "Manifold" | "Smooth Manifold" => {
                "Drag    Translate    Shift    Rotate"
            }
            "Shape Cast" => "Drag    Translate    Shift    Rotate    Ctrl    Sweep",
            "Time of Impact" => "Green    Start     Orange    Impact     Red    End",
            "Dynamic Tree" => "Drag    Ray    Shift + drag    Query    Right drag    Pan",
            "Convex Hull" => "G    Generate     A    Auto     B    Bulk",
            "Driving" => "A / D    Drive     S    Brake",
            "Gear Lift" => "A / D    Adjust speed",
            "Theo Jansen" => "A / D    Direction     S    Brake     F    Motor",
            _ if self.sample.experiment.is_some() || self.sample.joint_panel.is_some() => {
                "Drag across a value to adjust it"
            }
            "Dynamic Mover" => "A / D    Move     Space    Jump     Shift / Ctrl    Speed",
            "Viewer" => ", / .    Step     Shift    ×5     Esc    Deselect",
            "Motion Lock Joint" | "Locked Joints" => "L    Push",
            "Pinball" => "A / D    Flippers",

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
        if self.sample.query.is_some() || self.sample.tree.is_some() {
            text(c, 250., 19., 12., p.text, hint);
            return;
        }
        if let Some(r) = &self.sample.replay {
            text(
                c,
                250.,
                19.,
                12.,
                p.text,
                &format!(
                    "{} bodies      {} awake      {} queries      {} contacts",
                    r.body_count(),
                    r.awake_body_count(),
                    r.frame_query_count(),
                    r.contact_count()
                ),
            );
        } else {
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
        }
        if w > 995. {
            text(c, w - 355., 19., 12., p.sub, hint);
        }
    }
}

mod diagram;
mod tree_draw;
mod world;
use super::*;
mod drawing;
use drawing::*;
use tree_draw::draw_tree;
macro_rules! studio_button {
    ($app:expr,$ctx:expr,$palette:expr,$x:expr,$y:expr,$w:expr,$label:expr,$action:expr,$on:expr) => {{
        let r = Rect::new($x, $y, $w, 30.);
        let on = $on;
        let label = $label;
        $app.buttons.push((r, $action));
        panel(
            $ctx,
            r,
            6.,
            if on {
                $palette.accent
            } else if r.contains($app.mouse) {
                $palette.grid
            } else {
                $palette.raised
            },
        );
        $ctx.set_font_size(13.);
        let width = $ctx.measure_text(label).map_or(0., |m| m.width);
        text(
            $ctx,
            r.x + (r.width - width) / 2.,
            r.y + 15.,
            13.,
            if on { $palette.bar } else { $palette.text },
            label,
        );
    }};
}
mod replay;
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
        macro_rules! button {($($arg:tt)*)=>{studio_button!(self,c,p,$($arg)*)};}
        button!(
            12.,
            h - 132.,
            99.,
            "Expand all",
            Action::Expand(true),
            false
        );
        button!(
            117.,
            h - 132.,
            101.,
            "Collapse all",
            Action::Expand(false),
            false
        );
        let rows = self.rows();
        let top = self.tree_top();
        for (index, (g, item)) in self.library.visible(rows).enumerate() {
            let y = top - (index + 1) as f64 * crate::scene_tree::ROW;
            let r = Rect::new(9., y, 208., 25.);
            let active = g == self.group;
            let selected = active && item == Some(self.scene);
            let action = item.map_or(Action::Group(g), |i| Action::Select(g, i));
            self.buttons.push((r, action));
            let hot = r.contains(self.mouse);
            let focused = self.library.cursor == Some((g, item));
            if selected || hot || focused {
                panel(c, r, 5., if selected { p.grid } else { p.raised });
            }
            if focused {
                panel(
                    c,
                    Rect::new(r.x, r.y + 2., 3., r.height - 4.),
                    1.5,
                    p.accent,
                );
            }
            if let Some(i) = item {
                panel(
                    c,
                    Rect::new(21., y, if selected { 3. } else { 1. }, 26.),
                    0.,
                    if selected { p.accent } else { p.raised },
                );
                let name = SCENES[g][i].0;
                let mut size = 13.;
                while size > 9. {
                    c.set_font_size(size);
                    if c.measure_text(name).is_none_or(|m| m.width <= 177.) {
                        break;
                    }
                    size -= 0.5;
                }
                text(
                    c,
                    35.,
                    y + 13.,
                    size,
                    if selected { p.accent } else { p.text },
                    name,
                );
            } else {
                let ink = if active { p.accent } else { p.text };
                // Draw the disclosure mark directly so it works with every UI font.
                panel(c, Rect::new(17., y + 12., 9., 1.6), 0.8, ink);
                if !self.library.open[g] {
                    panel(c, Rect::new(20.7, y + 8.3, 1.6, 9.), 0.8, ink);
                }
                text(c, 35., y + 13., 13., ink, GROUPS[g]);
                text(c, 190., y + 13., 11., p.sub, &SCENES[g].len().to_string());
            }
        }
        if let Some((track, thumb)) = self.library.bar(top, rows) {
            panel(c, Rect::new(224., track.y, 1., track.height), 0., p.raised);
            panel(c, thumb, 2.5, p.sub);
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
        for (i, label) in ["¼×", "½×", "1×", "2×", "4×"].iter().enumerate() {
            button!(
                484. + i as f64 * 39.,
                y,
                36.,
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
            if w >= 945. && self.sample.sim.can_record() {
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
                &format!("Solver   {}×", self.substeps),
                Action::SolverPanel,
                self.solver_panel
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
        if self.sample.group == "Benchmark" {
            let extra = self
                .sample
                .controls
                .as_ref()
                .map_or(0, |cn| cn.details().len());
            let width = ((self.sample.info.len() + 26)
                .max(extra)
                .max(self.name().len() * 2) as f64
                * 7.
                + 18.)
                .clamp(168., (w - 506.).max(168.));
            let height = if extra > 0 { 88. } else { 62. };
            panel(
                c,
                Rect::new(244., h - 70. - height, width, height),
                6.,
                p.panel,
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
                if self.sample.replay.is_some() {
                    self.steps as f64 * self.step_duration() as f64
                } else {
                    self.elapsed
                },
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
        if let Some(cn) = &self.sample.controls {
            text(c, 254., h - 144., 12., p.sub, cn.details());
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
        if self.sample.replay.is_some() {
            self.replay_panel(c, &p);
        } else if self.solver_panel {
            #[cfg(target_arch = "wasm32")]
            if !self.recording {
                let target = if cfg!(feature = "double-precision") {
                    "Restart in single precision"
                } else {
                    "Restart in double precision"
                };
                button!(
                    w - 202.,
                    h - 504.,
                    182.,
                    target,
                    Action::ChangePrecision,
                    false
                );
            }
            for (i, (setting, label, on)) in self.solver_rows().into_iter().enumerate() {
                button!(
                    w - 202.,
                    h - 164. - 34. * i as f64,
                    182.,
                    &label,
                    Action::Solver(setting),
                    on
                );
            }
        } else if let Some(rows) = self
            .sample
            .controls
            .as_ref()
            .map(|c| c.controls(&self.sample.sim))
            .or_else(|| {
                self.sample
                    .bodies
                    .as_ref()
                    .map(|b| b.controls(&self.sample.sim))
            })
        {
            for (i, (label, on)) in rows.into_iter().enumerate() {
                button!(
                    w - 202.,
                    h - 164. - i as f64 * 34.,
                    182.,
                    &label,
                    Action::Body(i),
                    on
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
        } else if let Some(g) = &self.sample.ghost {
            button!(
                w - 168.,
                h - 164.,
                148.,
                &format!("Speed    {:.1}", g.speed),
                Action::Mover(0),
                false
            );
            button!(w - 168., h - 198., 148., "Launch", Action::Mover(10), false);
        } else if let Some(m) = &self.sample.geometric {
            let x = w - 168.;
            for (i, (name, _)) in box2d_wasm::DynamicMover::CONTROLS.iter().enumerate() {
                let label = if i == 6 { "Gravity" } else { name };
                button!(
                    x,
                    h - 164. - i as f64 * 34.,
                    148.,
                    &format!("{label}  {:.2}", m.tuning[i]),
                    Action::Mover(i),
                    false
                );
            }
            button!(x, h - 504., 148., "Push bodies", Action::Mover(10), m.push);
            button!(
                x,
                h - 538.,
                148.,
                "Lock camera",
                Action::Mover(11),
                m.follow
            );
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
        } else if let Some(run) = &self.sample.hinges {
            if let Some((sleep, hash)) = run.reference {
                let x = w - 192.;
                text(
                    c,
                    x,
                    h - 117.,
                    12.,
                    p.text,
                    &format!("Sleep {sleep}   0x{hash:08X}"),
                );
                let kb = run.snapshots.iter().map(|s| s.1.len()).sum::<usize>() / 1024;
                text(
                    c,
                    x,
                    h - 136.,
                    12.,
                    p.text,
                    &format!("{} snapshots, {kb} kB", run.snapshots.len()),
                );
                let page = run.selected / 8 * 8;
                for (i, (step, image)) in run.snapshots.iter().enumerate().skip(page).take(8) {
                    button!(
                        x,
                        h - 175. - 31. * (i - page) as f64,
                        166.,
                        &format!("Step {step}   {} kB", image.len() / 1024),
                        Action::PickFrame(i),
                        i == run.selected
                    );
                }
                if page > 0 {
                    button!(x, h - 425., 38., "<", Action::PickFrame(page - 8), false);
                }
                if page + 8 < run.snapshots.len() {
                    button!(
                        x + 128.,
                        h - 425.,
                        38.,
                        ">",
                        Action::PickFrame(page + 8),
                        false
                    );
                }
                if !self.recording {
                    button!(x + 40., h - 425., 86., "Roll Back", Action::RollBack, false);
                }
            } else if !run.snapshots.is_empty() {
                text(
                    c,
                    w - 185.,
                    h - 117.,
                    12.,
                    p.text,
                    &format!("Reference step {}", self.steps),
                );
            }
            if !self.recording {
                button!(249., 54., 106., "Save frame", Action::Checkpoint, false);
                if self.checkpoint.is_some() {
                    button!(361., 54., 82., "Restore", Action::Restore, false);
                }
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
        let hint = match self.name() {
            _ if self.library.cursor.is_some() => {
                "Arrows   Browse tree      Enter   Open      Esc / Tab   Control scene"
            }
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
            "Contact" => "Arrows or WASD    Move",
            "Driving" => "Left / Right or A / D    Drive     Down or S    Brake",
            "Gear Lift" => "Left / Right or A / D    Adjust speed",
            "Theo Jansen" => {
                "Left / Right or A / D    Direction     Down or S    Brake     F    Motor"
            }
            _ if self.sample.experiment.is_some() || self.sample.joint_panel.is_some() => {
                "Drag across a value to adjust it"
            }
            "Dynamic Mover" => {
                "Left / Right or A / D    Move     Up or Space    Jump     Shift / Ctrl    Speed"
            }
            "Viewer" => ", / .    Step     Shift    ×5     Esc    Deselect",
            "Motion Lock Joint" | "Locked Joints" => "L    Push",
            "Pinball" => "A    Flippers",

            "Geometric Mover" => "Left / Right or A / D    Move     Up or Space    Jump",
            "Ghost Culling" => "Adjust speed and press Launch",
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

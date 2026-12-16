#![cfg_attr(
    all(target_arch = "wasm32", feature = "threads"),
    feature(stdarch_wasm_atomic_wait)
)]
mod actions;
mod benchmark;
mod bodies;
mod catalog;
mod character;
mod collision;
mod continuous;
mod determinism;
mod events;
mod fluids;
mod joint_controls;
mod layouts;
mod playback;
mod polygon_chains;
mod recipe;
mod restitution;
mod robustness;
mod samples;
mod scene_tree;
mod shapes;
mod solver_controls;
mod stacking;
#[cfg(test)]
mod tests;
mod thin_plate;
mod tree;
#[cfg(test)]
mod upstream;
mod view;
mod wave;
#[cfg(all(target_arch = "wasm32", feature = "threads"))]
mod workers;
mod world_samples;
use agg_gui::{
    draw_ctx::DrawCtx,
    event::{Event, EventResult, Key, MouseButton},
    theme::{set_visuals, Visuals},
    App, Point, Rect, Size, Widget,
};
#[cfg(not(target_arch = "wasm32"))]
use agg_gui_shell::{
    winit::window::{Theme, Window},
    NoHost, RedrawPolicy, ShellConfig, ShellError,
};
use box2d_wasm::SimWorld;
use catalog::{GROUPS, SCENES};
use std::sync::Arc;
use web_time::Instant;
#[cfg(target_arch = "wasm32")]
#[derive(Clone, Copy, PartialEq)]
enum Theme {
    Light,
    Dark,
}
const SPEED: [f32; 5] = [0.25, 0.5, 1., 2., 4.];
#[cfg(test)]
const DT: f32 = 1. / 60.;
#[derive(Clone, Copy)]
enum Action {
    Theme(Option<Theme>),
    Expand(bool),
    Group(usize),
    Select(usize, usize),
    Play,
    Step,
    Reset,
    Home,
    Speed(usize),
    Grid,
    Contacts,
    Zoom(f64),
    Spawn,
    Chain,

    Lock(usize),
    Experiment(restitution::Setting),
    Mover(usize),
    WorldQuery(usize),
    Query(usize),
    Body(usize),
    Tree(usize),
    Joint(joint_controls::Field),
    Record,
    Loop,
    Seek(i32),
    Inspect([i32; 4]),
    Outline(isize),
    Details(isize),
    QueryList(bool),
    BuildKeys,

    Policy(bool),
    Export,
    ExportUpstream(bool),
    #[cfg(target_arch = "wasm32")]
    ChangePrecision,
    Workers,
    SolverPanel,
    Solver(solver_controls::Setting),
    Gravity,
    Checkpoint,
    Restore,
    PickFrame(usize),
    RollBack,
}
#[derive(Default)]
struct Studio {
    #[cfg(not(target_arch = "wasm32"))]
    window: std::sync::Weak<Window>,
    theme: Option<Theme>,
    effective: Option<Theme>,
    bounds: Rect,
    children: Vec<Box<dyn Widget>>,
    buttons: Vec<(Rect, Action)>,
    group: usize,
    scene: usize,
    library: scene_tree::SceneTree,
    camera: [f64; 3],
    home: [f64; 3],
    mouse: Point,
    pan: bool,
    sample: samples::Sample,
    paused: bool,
    recording: bool,
    looping: bool,
    scrubbing: bool,
    body_drag: Option<usize>,
    tree_drag: Option<usize>,
    joint_drag: Option<(joint_controls::Field, f64)>,
    policy_drag: Option<(bool, f64)>,
    tuning: Option<(usize, f64)>,
    adjust: Option<(restitution::Setting, f64)>,
    outline: usize,
    detail: usize,
    query_list: bool,
    reveal: bool,
    indexing: Option<i32>,
    grid: bool,
    contacts: bool,
    speed: usize,
    substeps: i32,
    solver_panel: bool,
    solver_drag: Option<solver_controls::Setting>,
    gravity: bool,
    last: Option<Instant>,
    time: f32,
    steps: u64,
    fps: f32,
    keys: [bool; 4],
    checkpoint: Option<(Vec<u8>, u64, f64)>,
    elapsed: f64,
}
impl Studio {
    fn sync_theme(&mut self) {
        #[cfg(not(target_arch = "wasm32"))]
        let t = self
            .theme
            .or_else(|| self.window.upgrade()?.theme())
            .unwrap_or(Theme::Light);
        #[cfg(target_arch = "wasm32")]
        let t = self.theme.unwrap_or_else(|| {
            if web_sys::window()
                .and_then(|w| w.match_media("(prefers-color-scheme: dark)").ok().flatten())
                .is_some_and(|q| q.matches())
            {
                Theme::Dark
            } else {
                Theme::Light
            }
        });
        if self.effective != Some(t) {
            self.effective = Some(t);
            set_visuals(if t == Theme::Dark {
                Visuals::dark()
            } else {
                Visuals::light()
            });
        }
    }
    fn name(&self) -> &'static str {
        SCENES[self.group][self.scene].0
    }
    fn load(&mut self, g: usize, i: usize) {
        self.solver_panel = false;
        self.solver_drag = None;
        self.recording = false;
        self.scrubbing = false;
        self.reset_inspector();
        self.adjust = None;
        self.tuning = None;
        self.body_drag = None;
        self.tree_drag = None;
        self.joint_drag = None;
        self.sample.replay = None;
        self.group = g;
        self.scene = i;
        self.sample = samples::Sample::new(g, i);
        #[cfg(target_arch = "wasm32")]
        self.sample
            .sim
            .set_worker_count(box2d_rust::tasks::worker_limit());
        self.substeps = self.sample.default_substeps();
        self.home = self.sample.home;
        self.camera = self.home;
        self.steps = 0;
        self.elapsed = 0.;
        self.time = 0.;
        self.last = None;
        self.pan = false;
        self.gravity = true;
        self.keys = [false; 4];
        self.checkpoint = None;
    }
    fn viewport(&self) -> Rect {
        Rect::new(
            232.,
            38.,
            (self.bounds.width - 232.).max(1.),
            (self.bounds.height - 98.).max(1.),
        )
    }
    fn scale(&self) -> f64 {
        let r = self.viewport();
        r.height.min(r.width / 1.25) / (2. * self.camera[2])
    }
    fn world(&self, p: Point) -> [f64; 2] {
        let r = self.viewport();
        [
            self.camera[0] + (p.x - r.x - r.width / 2.) / self.scale(),
            self.camera[1] + (p.y - r.y - r.height / 2.) / self.scale(),
        ]
    }
    fn zoom(&mut self, p: Point, f: f64) {
        let a = self.world(p);
        self.camera[2] = (self.camera[2] * f).clamp(self.home[2] / 80., self.home[2] * 20.);
        let b = self.world(p);
        self.camera[0] += a[0] - b[0];
        self.camera[1] += a[1] - b[1];
    }
    fn tree_top(&self) -> f64 {
        self.bounds.height - scene_tree::TOP
    }
    fn rows(&self) -> usize {
        ((self.tree_top() - 46.) / scene_tree::ROW).max(2.) as usize
    }
    fn advance(&mut self) {
        if let Some(c) = &self.sample.controls {
            c.camera(&self.sample.sim, &mut self.camera);
        }
        self.sample.advance(self.keys, self.steps, self.substeps);
        if self.name() == "Sensor Hits" && self.keys[3] {
            self.act(Action::Body(1));
        }
        if matches!(self.name(), "Far Pyramid" | "Far Ragdolls") {
            let prefix = if self.name() == "Far Ragdolls" {
                "25 ragdolls"
            } else {
                "View center"
            };
            self.sample.info = format!(
                "{} precision    {prefix}    {:.0} km from origin",
                if cfg!(feature = "double-precision") {
                    "Double"
                } else {
                    "Single"
                },
                self.camera[0] * 0.001
            );
        }
        if self.name() == "Driving" {
            self.camera[0] = self.sample.sim.body_world_point(27, 0., 0.)[0] as f64;
        }
        if self.sample.geometric.as_ref().is_some_and(|m| m.follow) {
            self.camera[0] = self.sample.mover.unwrap()[0] as f64;
        }
        if self.sample.dynamic.as_ref().is_some_and(|m| m.follow) {
            self.camera[0] = self.sample.sim.body_world_center(1)[0] as f64;
        }
        if let Some(player) = &mut self.sample.replay {
            self.steps = player.frame() as u64;
            if player.is_at_end() {
                if self.looping {
                    player.restart();
                    self.steps = 0;
                    self.elapsed = 0.;
                } else {
                    self.paused = true;
                }
            }
        } else {
            let previous = self.steps;
            self.steps += 1;
            if let Some((step, failed)) = self.sample.controls.as_ref().and_then(|c| c.run_state())
            {
                self.steps = step;
                self.paused |= failed;
            }
            if self.steps < previous {
                self.elapsed = 0.;
            }
            self.elapsed +=
                self.steps.saturating_sub(previous) as f64 * self.sample.sim.dt() as f64;
            if self.recording
                && self
                    .sample
                    .hinges
                    .as_ref()
                    .is_some_and(|h| h.result.is_some())
            {
                self.toggle_recording();
            }
        }
    }
    fn step_duration(&self) -> f32 {
        self.sample
            .replay
            .as_ref()
            .map(|p| p.metadata().time_step)
            .filter(|v| v.is_finite() && *v >= 0.0001)
            .unwrap_or_else(|| self.sample.sim.dt())
    }
    fn tick(&mut self) {
        if self.indexing.is_some() {
            self.build_keys();
            return;
        }
        let now = Instant::now();
        let Some(last) = self.last.replace(now) else {
            return;
        };
        let dt = (now - last).as_secs_f32();
        if dt > 0. {
            self.fps = self.fps * 0.92 + 0.08 / dt;
        }
        if !self.paused {
            self.time += dt.min(0.067) * SPEED[self.speed];
            let step = self.step_duration();
            if self.sample.tree.is_some() || self.sample.group == "Benchmark" {
                self.time = self.time.min(step * SPEED[self.speed].max(1.));
            }
            while self.time >= step && !self.paused {
                self.advance();
                self.time -= step;
            }
        }
    }
    fn adjust_experiment(&mut self, key: restitution::Setting, x: f64) {
        if self.recording {
            return;
        }
        let name = self.name();
        if let Some(e) = &mut self.sample.experiment {
            if !e.adjust(
                key,
                ((self.mouse.x - x) / 122.).clamp(0., 1.) as f32,
                name == "Rotated Box Restitution",
            ) {
                return;
            }
            if matches!(
                key,
                restitution::Setting::Iterations | restitution::Setting::Propagation
            ) {
                self.sample
                    .sim
                    .restitution_settings(e.iterations, e.propagate);
            } else {
                e.build(name, &mut self.sample.sim, &mut self.sample.lines);
                self.steps = 0;
                self.elapsed = 0.;
                self.gravity = true;
                self.time = 0.;
            }
        }
    }
}
impl Widget for Studio {
    fn type_name(&self) -> &'static str {
        "Box2D Studio"
    }
    fn bounds(&self) -> Rect {
        self.bounds
    }
    fn set_bounds(&mut self, b: Rect) {
        let first_layout = self.bounds.height == 0. && b.height > 0.;
        self.bounds = b;
        if first_layout {
            self.library.reveal(self.group, self.scene, self.rows());
        }
    }
    fn children(&self) -> &[Box<dyn Widget>] {
        &self.children
    }
    fn children_mut(&mut self) -> &mut Vec<Box<dyn Widget>> {
        &mut self.children
    }
    fn layout(&mut self, s: Size) -> Size {
        s
    }
    fn needs_draw(&self) -> bool {
        true
    }
    fn is_focusable(&self) -> bool {
        true
    }
    fn paint(&mut self, c: &mut dyn DrawCtx) {
        self.sync_theme();
        self.tick();
        c.save();
        c.set_font(agg_gui::font_settings::current_system_font().unwrap());
        self.draw(c);
        c.restore();
    }
    fn on_event(&mut self, e: &Event) -> EventResult {
        if self.library_event(e) {
            return EventResult::Consumed;
        }
        match e {
            #[cfg(not(target_arch = "wasm32"))]
            Event::FileDropped { paths, .. } if !self.recording => {
                if let Some(path) = paths.first() {
                    match std::fs::read(path) {
                        Ok(bytes) => self.open_recording(&bytes, true),
                        Err(_) => self.sample.info = "Cannot read file".into(),
                    }
                }
            }
            Event::FileDataDropped { files, .. } if !self.recording => {
                if let Some(file) = files.first() {
                    self.open_recording(&file.bytes, true);
                }
            }
            Event::MouseDown {
                pos,
                button,
                modifiers,
            } => {
                self.mouse = *pos;
                self.library.cursor = None;
                if self.library.press(*pos, self.tree_top(), self.rows()) {
                    return EventResult::Consumed;
                }
                if let Some((_, a)) = self.buttons.iter().copied().find(|(r, _)| r.contains(*pos)) {
                    self.act(a);
                } else if self.viewport().contains(*pos) {
                    let [wx, wy] = self.world(*pos);
                    let [x, y] = [wx as f32, wy as f32];
                    if self.sample.replay.is_some() {
                        if self.timeline().contains(*pos) {
                            self.scrubbing = true;
                            self.scrub(pos.x);
                        } else if *button == MouseButton::Left {
                            self.pan = self.sample.replay.as_mut().unwrap().pick_at(wx, wy)[0] == 0;
                            self.query_list = false;
                            self.reveal = !self.pan;
                            self.detail = 0;
                        } else {
                            self.pan = true;
                        }
                    } else if *button == MouseButton::Left
                        && modifiers.ctrl
                        && self
                            .sample
                            .controls
                            .as_mut()
                            .is_some_and(|c| c.drag_start([x, y]))
                    {
                        self.pan = false;
                    } else if let Some(q) = &mut self.sample.world_query {
                        if *button == MouseButton::Left {
                            q.down([x, y], modifiers.shift);
                            q.update(&mut self.sample.sim, false);
                        } else {
                            self.pan = true;
                        }
                    } else if let Some(q) = &mut self.sample.query {
                        if *button == MouseButton::Left {
                            q.down([x, y], modifiers.shift, modifiers.ctrl);
                        } else {
                            self.pan = true;
                        }
                    } else if let Some(t) = &mut self.sample.tree {
                        if *button == MouseButton::Left {
                            t.drag = Some((modifiers.shift, [x, y], [x, y]));
                            t.refresh();
                        } else {
                            self.pan = true;
                        }
                    } else if modifiers.shift {
                        self.sample
                            .sim
                            .explode_at(wx, wy, self.camera[2] as f32 * 0.35, 1., 10.);
                    } else {
                        self.pan =
                            *button != MouseButton::Left || !self.sample.sim.mouse_down(wx, wy);
                    }
                }
            }
            Event::MouseMove { pos } => {
                if self.library.drag(*pos, self.tree_top(), self.rows()) {
                    self.mouse = *pos;
                    return EventResult::Consumed;
                }
                let end = self.world(*pos).map(|v| v as f32);
                if let Some(c) = &mut self.sample.controls {
                    c.drag_move(end);
                    c.overlay(&mut self.sample.lines);
                }
                if let Some(q) = &mut self.sample.world_query {
                    if q.sliding {
                        q.act(
                            &mut self.sample.sim,
                            18,
                            ((pos.x - self.bounds.width + 202.) / 182.) as f32,
                        );
                    } else if q.active() {
                        q.motion(end);
                        q.update(&mut self.sample.sim, false);
                    }
                }
                if let Some(q) = &mut self.sample.query {
                    if let Some(i) = q.slider {
                        q.adjust(i, ((pos.x - self.bounds.width + 202.) / 182.) as f32);
                    }
                    q.motion(end);
                }
                if let Some(t) = &mut self.sample.tree {
                    if let Some((_, _, point)) = &mut t.drag {
                        *point = end;
                        t.refresh();
                    }
                    if let Some(i) = self.tree_drag {
                        t.tune(i, ((pos.x - self.bounds.width + 202.) / 182.) as f32);
                    }
                }
                if let Some(key) = self.solver_drag {
                    self.change_solver(key, pos.x);
                }
                if let Some(i) = self.body_drag {
                    self.mouse = *pos;
                    self.act(Action::Body(i));
                }
                if let Some((key, x)) = self.joint_drag {
                    if let Some(panel) = &mut self.sample.joint_panel {
                        panel.change(&mut self.sample.sim, key, ((pos.x - x) / 182.) as f32);
                    }
                } else if let Some((budget, x)) = self.policy_drag {
                    self.adjust_policy(budget, x, pos.x);
                } else if let Some((i, x)) = self.tuning {
                    self.sample.tune_character(i, ((pos.x - x) / 148.) as f32);
                } else if let Some((key, x)) = self.adjust {
                    self.mouse = *pos;
                    self.adjust_experiment(key, x);
                } else if self.scrubbing {
                    self.scrub(pos.x);
                } else if self.pan {
                    self.camera[0] -= (pos.x - self.mouse.x) / self.scale();
                    self.camera[1] -= (pos.y - self.mouse.y) / self.scale();
                }
                self.mouse = *pos;
                if self.sample.sim.mouse_active() {
                    let [x, y] = self.world(*pos);
                    self.sample.sim.mouse_move(x, y);
                }
            }
            Event::MouseUp { .. } | Event::FocusLost => {
                if let Some(c) = &mut self.sample.controls {
                    c.drag_end(&mut self.sample.sim, matches!(e, Event::FocusLost));
                    c.overlay(&mut self.sample.lines);
                }
                if let Some(q) = &mut self.sample.query {
                    q.up();
                }
                if let Some(q) = &mut self.sample.world_query {
                    q.up();
                }
                self.adjust = None;
                self.tuning = None;
                self.policy_drag = None;
                self.solver_drag = None;
                self.body_drag = None;
                self.tree_drag = None;
                self.joint_drag = None;
                if let Some(t) = &mut self.sample.tree {
                    t.drag = None;
                    t.hits.clear();
                }
                self.scrubbing = false;
                self.sample.sim.mouse_up();
                self.pan = false;
                self.library.release();
                if matches!(e, Event::FocusLost) {
                    self.keys = [false; 4];
                }
            }
            Event::MouseWheel { pos, delta_y, .. } => {
                if self.sample.replay.is_some()
                    && pos.x > self.bounds.width - 253.
                    && pos.y >= 125.
                    && pos.y <= self.bounds.height - 138.
                {
                    let direction = if *delta_y > 0. { -1 } else { 1 };
                    self.act(if pos.y < 338. {
                        Action::Details(3 * direction)
                    } else {
                        Action::Outline(3 * direction)
                    });
                } else if pos.x < 232. {
                    self.library.scroll(*delta_y, self.rows())
                } else {
                    self.zoom(*pos, (-*delta_y * 0.004).exp())
                }
            }
            Event::KeyDown { key, .. }
                if self.sample.controls.as_mut().is_some_and(|c| c.input(key)) => {}
            Event::KeyDown {
                key: Key::Escape, ..
            } if self.sample.replay.is_some() => self.act(Action::Inspect([0, -1, -1, -1])),
            Event::KeyDown {
                key: Key::Char(ch @ (',' | '.' | '<' | '>')),
                modifiers,
            } if self.sample.replay.is_some() => {
                let n = if modifiers.shift || matches!(*ch, '<' | '>') {
                    5
                } else {
                    1
                };
                self.seek(self.steps as i32 + if matches!(*ch, ',' | '<') { -n } else { n });
            }
            Event::KeyDown { key, modifiers } | Event::KeyUp { key, modifiers } => {
                // Use the same action path as the letter keys, including speed modifiers.
                // Keep arrows separate from unrelated shortcuts like hull generation and Drop.
                let k = match key {
                    Key::Char(c) => *c,
                    Key::ArrowLeft if self.name() != "Convex Hull" => 'a',
                    Key::ArrowRight => 'd',
                    Key::ArrowUp
                        if self.sample.dynamic.is_some() || self.sample.geometric.is_some() =>
                    {
                        ' '
                    }
                    Key::ArrowUp if self.name() == "Contact" => 'w',
                    Key::ArrowDown
                        if matches!(
                            self.name(),
                            "Driving" | "Tiles" | "Contact" | "Theo Jansen"
                        ) =>
                    {
                        's'
                    }
                    _ => return EventResult::Ignored,
                };
                let down = matches!(e, Event::KeyDown { .. });
                self.sample.speed_scale = if modifiers.ctrl {
                    0.25
                } else if modifiers.shift {
                    1.5
                } else {
                    1.
                };
                match k.to_ascii_lowercase() {
                    key @ ('1'..='4' | 's' | 'c') if down && self.name() == "Drop" => {
                        let i = match key {
                            'c' => 4,
                            's' => 5,
                            _ => key as usize - '1' as usize,
                        };
                        self.act(Action::Body(i));
                    }
                    'b' if self.name() == "Sensor Hits" => self.keys[3] = down,
                    'b' if down && self.name() == "Vertical Stack" => self.act(Action::Body(5)),
                    key @ ('a' | 'b' | 'g') if self.name() == "Convex Hull" => {
                        if down {
                            box2d_wasm::geometry_hull_key(key.to_ascii_uppercase() as u32);
                            self.sample.show_hull(box2d_wasm::geometry_hull_step(false));
                        }
                    }
                    key @ ('a' | 's' | 'd' | 'f') if self.name() == "Theo Jansen" => {
                        if down {
                            self.sample
                                .joint_panel
                                .as_mut()
                                .unwrap()
                                .walker_key(&mut self.sample.sim, key);
                        }
                    }
                    ' ' if self.sample.dynamic.is_some() || self.sample.geometric.is_some() => {
                        self.keys[2] = down
                    }
                    'a' => self.keys[0] = down,
                    'd' => self.keys[1] = down,
                    'w' if self.name() == "Contact" => self.keys[2] = down,
                    's' if matches!(self.name(), "Driving" | "Tiles" | "Contact") => {
                        self.keys[3] = down
                    }
                    'l' if matches!(self.name(), "Locked Joints" | "Motion Lock Joint") => {
                        self.keys[3] = down
                    }
                    _ if !down => {}
                    ' ' => self.act(Action::Play),
                    '.' => self.act(Action::Step),
                    'r' => self.act(Action::Reset),
                    'f' => self.act(Action::Home),

                    _ => return EventResult::Ignored,
                }
            }
            _ => return EventResult::Ignored,
        }
        EventResult::Consumed
    }
}
fn build(mut studio: Studio, requested: String) -> App {
    agg_gui::font_settings::set_system_font(Some(Arc::new(agg_gui::fonts::standard_ui_font())));
    studio.sync_theme();
    studio.grid = true;
    studio.speed = 2;
    studio.substeps = 4;
    let (g, i) = SCENES
        .iter()
        .enumerate()
        .find_map(|(g, list)| {
            list.iter()
                .position(|s| {
                    s.0.eq_ignore_ascii_case(&requested)
                        || format!("{}/{}", GROUPS[g], s.0).eq_ignore_ascii_case(&requested)
                })
                .map(|i| (g, i))
        })
        .unwrap_or_else(|| (GROUPS.iter().position(|x| *x == "Stacking").unwrap(), 0));
    studio.load(g, i);
    let mut app = App::new(Box::new(studio));
    app.focus_first();
    app
}
#[cfg(not(target_arch = "wasm32"))]
pub fn run() -> Result<(), ShellError> {
    let mut config = ShellConfig::new("Box2D Studio")
        .with_logical_size(1280., 800.)
        .with_min_logical_size(960., 620.)
        .with_redraw_policy(RedrawPolicy::Continuous);
    if let Some(path) = std::env::var_os("BOX2D_SCREENSHOT") {
        config = config.with_screenshot(path, 10);
    }
    agg_gui_shell::run(config, |init| {
        let studio = Studio {
            window: Arc::downgrade(init.window()),
            ..Default::default()
        };
        Ok((
            build(studio, std::env::var("BOX2D_SCENE").unwrap_or_default()),
            NoHost,
        ))
    })
}
#[cfg(target_arch = "wasm32")]
#[wasm_bindgen::prelude::wasm_bindgen]
pub fn start() -> Result<(), wasm_bindgen::JsValue> {
    use agg_gui_web_shell::{NoHost, RedrawPolicy, WebShellConfig};
    let config = WebShellConfig::new("studio")
        .with_app_name("Box2D Studio")
        .with_redraw_policy(RedrawPolicy::Continuous);
    agg_gui_web_shell::start(config, |_| {
        let requested = web_sys::window()
            .and_then(|w| w.location().search().ok())
            .and_then(|s| web_sys::UrlSearchParams::new_with_str(&s).ok())
            .and_then(|p| p.get("scene"))
            .unwrap_or_default();
        Ok((build(Studio::default(), requested), NoHost))
    })
    .map_err(|e| wasm_bindgen::JsValue::from_str(&e.to_string()))
}

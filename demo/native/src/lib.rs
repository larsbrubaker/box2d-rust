mod catalog;
mod collision;
mod joint_controls;
mod playback;
mod recipe;
mod restitution;
mod samples;
#[cfg(test)]
mod tests;
mod tree;
mod view;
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
const SPEED: [f32; 4] = [0.25, 0.5, 1., 2.];
const DT: f32 = 1. / 60.;
#[derive(Clone, Copy)]
enum Action {
    Theme(Option<Theme>),
    Browse,
    Group(usize),
    Select(usize),
    Page(isize),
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
    Water(usize),
    Lock(usize),
    Experiment(restitution::Setting),
    Mover(usize),
    WorldQuery(usize),
    Query(usize),
    Tree(usize),
    Joint(joint_controls::Field),
    Record,
    Loop,
    Seek(i32),
    Inspect([i32; 4]),
    Outline(isize),
    Policy(bool),
    Export,
    #[cfg(not(target_arch = "wasm32"))]
    Workers,
    Substeps,
    Gravity,
    Checkpoint,
    Restore,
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
    browse: bool,
    scroll: usize,
    camera: [f64; 3],
    home: [f64; 3],
    mouse: Point,
    pan: bool,
    sample: samples::Sample,
    paused: bool,
    recording: bool,
    looping: bool,
    scrubbing: bool,
    tree_drag: Option<usize>,
    joint_drag: Option<(joint_controls::Field, f64)>,
    policy_drag: Option<(bool, f64)>,
    tuning: Option<(usize, f64)>,
    adjust: Option<(restitution::Setting, f64)>,
    outline: usize,
    grid: bool,
    contacts: bool,
    speed: usize,
    substeps: i32,
    gravity: bool,
    last: Option<Instant>,
    time: f32,
    steps: u64,
    fps: f32,
    keys: [bool; 4],
    checkpoint: Option<(Vec<u8>, u64)>,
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
        self.recording = false;
        self.scrubbing = false;
        self.outline = 0;
        self.adjust = None;
        self.tuning = None;
        self.tree_drag = None;
        self.joint_drag = None;
        self.sample.replay = None;
        self.group = g;
        self.scene = i;
        self.scroll = i.saturating_sub(self.rows() / 2);
        self.browse = false;
        self.sample = samples::Sample::new(g, i);
        if self.name() == "Desk Lamp" {
            self.substeps = 8;
        }
        self.home = self.sample.home;
        self.camera = self.home;
        self.steps = 0;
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
    fn rows(&self) -> usize {
        ((self.bounds.height - 275.) / 30.).max(2.) as usize
    }
    fn count(&self) -> usize {
        if self.browse {
            GROUPS.len()
        } else {
            SCENES[self.group].len()
        }
    }
    fn advance(&mut self) {
        self.sample.advance(self.keys, self.steps, self.substeps);
        if self.name() == "Driving" {
            self.camera[0] = self.sample.sim.body_world_point(27, 0., 0.)[0] as f64;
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
                } else {
                    self.paused = true;
                }
            }
        } else {
            self.steps += 1;
        }
    }
    fn step_duration(&self) -> f32 {
        self.sample
            .replay
            .as_ref()
            .map(|p| p.metadata().time_step)
            .filter(|v| v.is_finite() && *v >= 0.0001)
            .unwrap_or(DT)
    }
    fn tick(&mut self) {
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
            if self.sample.tree.is_some() {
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
            e.adjust(key, ((self.mouse.x - x) / 122.).clamp(0., 1.) as f32);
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
                self.gravity = true;
                self.time = 0.;
            }
        }
    }
    fn act(&mut self, a: Action) {
        match a {
            Action::Theme(t) => {
                self.theme = t;
                #[cfg(not(target_arch = "wasm32"))]
                if let Some(w) = self.window.upgrade() {
                    w.set_theme(t)
                }
                self.sync_theme();
            }
            Action::Browse => {
                self.browse = !self.browse;
                self.scroll = 0;
            }
            Action::Group(g) => self.load(g, 0),
            Action::Select(i) => self.load(self.group, i),
            Action::Page(n) => {
                self.scroll = self
                    .scroll
                    .saturating_add_signed(n)
                    .min(self.count().saturating_sub(self.rows()))
            }
            Action::WorldQuery(i) => {
                if let Some(q) = &mut self.sample.world_query {
                    q.act(
                        &mut self.sample.sim,
                        i,
                        ((self.mouse.x - self.bounds.width + 202.) / 182.) as f32,
                    );
                }
            }
            Action::Query(i) => {
                if let Some(q) = &mut self.sample.query {
                    q.adjust(i, ((self.mouse.x - self.bounds.width + 202.) / 182.) as f32);
                }
            }
            Action::Tree(i) => {
                self.tree_drag = Some(i);
                if let Some(t) = &mut self.sample.tree {
                    t.tune(i, ((self.mouse.x - self.bounds.width + 202.) / 182.) as f32);
                }
            }
            Action::Joint(key) => {
                if let Some(panel) = &mut self.sample.joint_panel {
                    let x = self.bounds.width - 202.;
                    if panel.change(
                        &mut self.sample.sim,
                        key,
                        ((self.mouse.x - x) / 182.) as f32,
                    ) {
                        self.joint_drag = Some((key, x));
                    }
                    self.checkpoint = None;
                }
            }
            Action::Mover(i) => {
                if let Some((r, _)) = self.buttons.iter().find(|(r, _)| r.contains(self.mouse)) {
                    let x = r.x;
                    if let Some(m) = &mut self.sample.dynamic {
                        m.tune(&mut self.sample.sim, i, ((self.mouse.x - x) / 148.) as f32);
                    }
                    if i < 10 {
                        self.tuning = Some((i, x));
                    }
                }
            }
            Action::Experiment(k) => {
                if let Some((r, _)) = self.buttons.iter().find(|(r, _)| r.contains(self.mouse)) {
                    let x = r.x;
                    self.adjust_experiment(k, x);
                    if !matches!(
                        k,
                        restitution::Setting::Gravity
                            | restitution::Setting::Shape
                            | restitution::Setting::Propagation
                    ) {
                        self.adjust = Some((k, x));
                    }
                }
            }
            Action::Record => self.toggle_recording(),
            Action::Policy(budget) => {
                let x = if budget { 786. } else { 681. };
                self.policy_drag = Some((budget, x));
                self.adjust_policy(budget, x, self.mouse.x);
            }
            #[cfg(not(target_arch = "wasm32"))]
            Action::Workers => {
                if let Some(p) = &mut self.sample.replay {
                    let f = ((self.mouse.x - 249.) / 116.).clamp(0., 1.);
                    p.set_workers((32. * f).round() as i32);
                }
            }
            Action::Export => {
                if let Some(r) = &self.sample.replay {
                    self.sample.info =
                        playback::save(r.recording_bytes()).unwrap_or_else(|| "Save failed".into());
                }
            }
            Action::Loop => self.looping = !self.looping,
            Action::Seek(target) => self.seek(target),
            Action::Outline(d) => self.outline = self.outline.saturating_add_signed(d),
            Action::Inspect([kind, b, s, q]) => {
                if let Some(r) = &mut self.sample.replay {
                    r.set_selection(kind, b, s, q);
                }
            }
            Action::Play => {
                if self.paused && self.sample.replay.as_ref().is_some_and(|r| r.is_at_end()) {
                    self.seek(0);
                }
                self.paused = !self.paused;
            }
            Action::Step => {
                self.paused = true;
                self.advance();
            }
            Action::Reset if self.sample.replay.is_some() => self.seek(0),
            Action::Reset if self.sample.experiment.is_some() && !self.recording => {
                let name = self.name();
                self.sample.experiment.as_mut().unwrap().build(
                    name,
                    &mut self.sample.sim,
                    &mut self.sample.lines,
                );
                self.steps = 0;
                self.gravity = true;
                self.time = 0.;
            }
            Action::Reset => self.load(self.group, self.scene),
            Action::Home => self.camera = self.home,
            Action::Speed(i) => self.speed = i,
            Action::Grid => self.grid = !self.grid,
            Action::Contacts => self.contacts = !self.contacts,
            Action::Zoom(f) => {
                let r = self.viewport();
                self.zoom(
                    Point {
                        x: r.x + r.width / 2.,
                        y: r.y + r.height / 2.,
                    },
                    f,
                )
            }
            Action::Lock(i) => self.sample.toggle_lock(i),
            Action::Water(i) => {
                let v = &mut self.sample.water[i];
                *v += 1.;
                if *v > [12., 5., 5.][i] {
                    *v = [0., 0., -5.][i];
                }
                self.sample.wake = true;
            }
            Action::Chain => self.sample.chain_outline(!self.sample.merged),
            Action::Spawn => {
                self.checkpoint = None;
                self.sample.sim.add_bouncy_ball(
                    self.camera[0] as f32,
                    (self.camera[1] + self.camera[2] * 0.6) as f32,
                    (self.camera[2] * 0.05) as f32,
                    0.65,
                );
            }
            Action::Substeps => {
                self.substeps = if self.substeps >= 8 {
                    1
                } else {
                    self.substeps * 2
                }
            }
            Action::Gravity => {
                self.gravity = !self.gravity;
                self.sample.sim.set_gravity(
                    0.,
                    if self.gravity {
                        self.sample.gravity
                    } else {
                        0.
                    },
                );
            }
            Action::Checkpoint => {
                self.sample.sim.mouse_up();
                self.checkpoint = Some((self.sample.sim.snapshot(), self.steps));
            }
            Action::Restore => {
                if let Some((image, step)) = &self.checkpoint {
                    self.sample.sim.mouse_up();
                    if self.sample.sim.restore(image) {
                        self.steps = *step;
                        self.paused = true;
                        self.time = 0.;
                    }
                }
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
        self.bounds = b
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
                if let Some((_, a)) = self.buttons.iter().copied().find(|(r, _)| r.contains(*pos)) {
                    self.act(a);
                } else if self.viewport().contains(*pos) {
                    let [x, y] = self.world(*pos).map(|v| v as f32);
                    if self.sample.replay.is_some() {
                        if self.timeline().contains(*pos) {
                            self.scrubbing = true;
                            self.scrub(pos.x);
                        } else if *button == MouseButton::Left {
                            self.pan = self.sample.replay.as_mut().unwrap().pick_at(x, y)[0] == 0;
                        } else {
                            self.pan = true;
                        }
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
                            .explode(x, y, self.camera[2] as f32 * 0.35, 1., 10.);
                    } else {
                        self.pan =
                            *button != MouseButton::Left || !self.sample.sim.mouse_down(x, y);
                    }
                }
            }
            Event::MouseMove { pos } => {
                let end = self.world(*pos).map(|v| v as f32);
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
                if let Some((key, x)) = self.joint_drag {
                    if let Some(panel) = &mut self.sample.joint_panel {
                        panel.change(&mut self.sample.sim, key, ((pos.x - x) / 182.) as f32);
                    }
                } else if let Some((budget, x)) = self.policy_drag {
                    self.adjust_policy(budget, x, pos.x);
                } else if let Some((i, x)) = self.tuning {
                    if let Some(m) = &mut self.sample.dynamic {
                        m.tune(&mut self.sample.sim, i, ((pos.x - x) / 148.) as f32);
                    }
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
                    self.sample.sim.mouse_move(x as f32, y as f32);
                }
            }
            Event::MouseUp { .. } | Event::FocusLost => {
                if let Some(q) = &mut self.sample.query {
                    q.up();
                }
                if let Some(q) = &mut self.sample.world_query {
                    q.up();
                }
                self.adjust = None;
                self.tuning = None;
                self.policy_drag = None;
                self.tree_drag = None;
                self.joint_drag = None;
                if let Some(t) = &mut self.sample.tree {
                    t.drag = None;
                    t.hits.clear();
                }
                self.scrubbing = false;
                self.sample.sim.mouse_up();
                self.pan = false;
                if matches!(e, Event::FocusLost) {
                    self.keys = [false; 4];
                }
            }
            Event::MouseWheel { pos, delta_y, .. } => {
                if pos.x < 232. {
                    self.act(Action::Page(if *delta_y > 0. { -1 } else { 1 }))
                } else {
                    self.zoom(*pos, (-*delta_y * 0.004).exp())
                }
            }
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
            Event::KeyDown {
                key: Key::Char(k),
                modifiers,
            }
            | Event::KeyUp {
                key: Key::Char(k),
                modifiers,
            } => {
                let down = matches!(e, Event::KeyDown { .. });
                self.sample.speed_scale = if modifiers.ctrl {
                    0.25
                } else if modifiers.shift {
                    1.5
                } else {
                    1.
                };
                match k.to_ascii_lowercase() {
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
                    ' ' if self.sample.dynamic.is_some() => self.keys[2] = down,
                    'a' => self.keys[0] = down,
                    'd' => self.keys[1] = down,
                    'w' => self.keys[2] = down,
                    's' if self.name() == "Driving" => self.keys[3] = down,
                    'l' if self.name() != "Driving" => self.keys[3] = down,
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
#[wasm_bindgen::prelude::wasm_bindgen(start)]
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

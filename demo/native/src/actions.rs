use super::*;
impl Studio {
    pub(super) fn act(&mut self, a: Action) {
        if self.indexing.is_some()
            && !matches!(a, Action::BuildKeys | Action::Select(_) | Action::Group(_))
        {
            return;
        }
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
            Action::Body(i) => {
                if let Some(b) = &mut self.sample.controls {
                    if b.adjust(
                        &mut self.sample.sim,
                        i,
                        ((self.mouse.x - self.bounds.width + 202.) / 182.) as f32,
                    ) {
                        self.body_drag = Some(i);
                    }
                } else if let Some(b) = &mut self.sample.bodies {
                    if b.adjust(
                        &mut self.sample.sim,
                        i,
                        ((self.mouse.x - self.bounds.width + 202.) / 182.) as f32,
                    ) {
                        self.body_drag = Some(i);
                    }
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
                    self.sample
                        .tune_character(i, ((self.mouse.x - x) / 148.) as f32);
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
            Action::Workers => {
                if let Some(p) = &mut self.sample.replay {
                    let f = ((self.mouse.x - 249.) / 116.).clamp(0., 1.);
                    p.set_workers(
                        1 + ((box2d_rust::tasks::worker_limit() - 1) as f64 * f).round() as i32,
                    );
                }
            }
            Action::ExportUpstream(validation) => {
                if let Some(player) = &self.sample.replay {
                    self.sample.info = match box2d_rust::recording::export_upstream(
                        player.recording_bytes(),
                        validation,
                    ) {
                        Some(data) => playback::save(&data).unwrap_or_else(|| "Save failed".into()),
                        None => "Unsupported Box2D 4.1 operation. Use Save for Rust format.".into(),
                    };
                }
            }
            #[cfg(target_arch = "wasm32")]
            Action::ChangePrecision => {
                if let Some(window) = web_sys::window() {
                    let target = if cfg!(feature = "double-precision") {
                        "single"
                    } else {
                        "double"
                    };
                    let url = web_sys::Url::new(&window.location().href().unwrap_or_default());
                    if let Ok(url) = url {
                        let params = url.search_params();
                        params.set("precision", target);
                        params.set("scene", &format!("{}/{}", GROUPS[self.group], self.name()));
                        let _ = window.location().set_href(&url.href());
                    }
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
            Action::Details(d) => self.detail = self.detail.saturating_add_signed(d),
            Action::QueryList(queries) => {
                self.query_list = queries;
                self.outline = 0;
                self.reveal = false;
            }
            Action::BuildKeys => self.toggle_keys(),
            Action::Outline(d) => self.outline = self.outline.saturating_add_signed(d),
            Action::Inspect([kind, b, s, q]) => {
                if let Some(r) = &mut self.sample.replay {
                    self.detail = 0;
                    let collapse = kind == 1 && r.selection()[1] == b;
                    if collapse {
                        r.set_selection(0, -1, -1, -1);
                    } else {
                        r.set_selection(kind, b, s, q);
                    }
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
                self.elapsed = 0.;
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
            Action::SolverPanel => self.solver_panel = !self.solver_panel,
            Action::Solver(k) => self.change_solver(k, self.mouse.x),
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
                self.checkpoint = Some((self.sample.sim.snapshot(), self.steps, self.elapsed));
            }
            Action::PickFrame(i) => {
                if let Some(h) = self
                    .sample
                    .hinges
                    .as_mut()
                    .filter(|h| i < h.snapshots.len())
                {
                    h.selected = i;
                }
            }
            Action::RollBack => {
                if let Some(h) = self
                    .sample
                    .hinges
                    .as_mut()
                    .filter(|h| !self.recording && h.reference.is_some())
                {
                    let (frame, image) = &h.snapshots[h.selected];
                    self.sample.sim.mouse_up();
                    if self.sample.sim.restore(image) {
                        self.steps = *frame;
                        self.elapsed = *frame as f64 * self.sample.sim.dt() as f64;
                        self.sample.info = format!("Resimulating from step {frame}");
                        self.time = 0.;
                        self.paused = false;
                        h.resume(self.steps);
                    }
                }
            }
            Action::Restore => {
                if let Some((image, step, elapsed)) = &self.checkpoint {
                    self.sample.sim.mouse_up();
                    if self.sample.sim.restore(image) {
                        self.steps = *step;
                        self.elapsed = *elapsed;
                        if let Some(h) = &mut self.sample.hinges {
                            h.resume(*step);
                            self.sample.info.clear();
                        }
                        self.paused = true;
                        self.time = 0.;
                    }
                }
            }
        }
    }
}

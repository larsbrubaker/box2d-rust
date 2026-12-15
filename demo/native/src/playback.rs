//! Transport and selection shared by native and browser builds.
use super::*;
use box2d_wasm::SimPlayer;
impl Studio {
    pub(super) fn reset_inspector(&mut self) {
        self.detail = 0;
        self.query_list = false;
        self.outline = 0;
        self.reveal = false;
        self.indexing = None;
        self.policy_drag = None;
    }
    pub(super) fn toggle_keys(&mut self) {
        if let Some(frame) = self.indexing.take() {
            self.seek(frame);
            return;
        }
        if let Some(r) = self.sample.replay.as_mut() {
            self.paused = true;
            self.time = 0.;
            self.indexing = Some(r.frame());
            r.restart();
        }
    }
    // Bound each chunk by elapsed time, allowing both hosts to paint progress
    // and cancel between chunks without spawning a browser thread.
    pub(super) fn build_keys(&mut self) {
        let Some(r) = &mut self.sample.replay else {
            self.indexing = None;
            return;
        };
        let start = Instant::now();
        while !r.is_at_end() && r.valid() && start.elapsed().as_millis() < 8 {
            if !r.step_frame() {
                break;
            }
        }
        self.steps = r.frame() as u64;
        if !r.valid() || r.has_diverged() {
            self.sample.info = format!("Index stopped at frame {}", self.steps);
            self.indexing = None;
        } else if r.is_at_end() || r.frame() == r.frame_count() {
            self.indexing = None;
            self.seek(0);
            self.last = None;
        }
    }

    pub(super) fn timeline(&self) -> Rect {
        Rect::new(510., 54., (self.bounds.width - 625.).max(1.), 30.)
    }
    pub(super) fn scrub(&mut self, x: f64) {
        if let Some(p) = &self.sample.replay {
            let t = self.timeline();
            self.seek(
                (((x - t.x) / t.width).clamp(0., 1.) * p.frame_count() as f64).round() as i32,
            );
        }
    }
    pub(super) fn seek(&mut self, frame: i32) {
        if let Some(p) = &mut self.sample.replay {
            p.seek_frame(frame.clamp(0, p.frame_count()));
            self.steps = p.frame() as u64;
            self.paused = true;
            self.time = 0.;
        }
    }
    pub(super) fn toggle_recording(&mut self) {
        self.sample.sim.mouse_up();
        if !self.recording {
            self.recording = self.sample.sim.start_recording();
            self.checkpoint = None;
            return;
        }
        self.recording = false;
        let data = self.sample.sim.stop_recording();
        self.open_recording(&data, false);
    }
    pub(super) fn adjust_policy(&mut self, budget: bool, x: f64, pos: f64) {
        let f = ((pos - x) / 98.).clamp(0., 1.);
        if let Some(r) = &mut self.sample.replay {
            let mut mb = r.keyframe_budget_mb();
            let mut frames = r.keyframe_min_interval();
            if budget {
                mb = 128 + (f * 3968.).round() as i32;
            } else {
                frames = 8 + (f * 52.).round() as i32;
            }
            if mb != r.keyframe_budget_mb() || frames != r.keyframe_min_interval() {
                r.set_keyframe_policy(mb, frames);
            }
        }
    }
    pub(super) fn open_recording(&mut self, data: &[u8], fit: bool) {
        if let Some(player) = SimPlayer::open(data) {
            #[cfg(target_arch = "wasm32")]
            let player = {
                let mut player = player;
                player.set_workers(box2d_rust::tasks::worker_limit());
                player
            };
            if fit {
                let b = player.metadata().bounds;
                let (a, z) = (b.lower_bound, b.upper_bound);
                let extent = (z.x - a.x).max(z.y - a.y);
                if extent.is_finite() && extent > 0. {
                    self.home = [
                        (a.x as f64 + z.x as f64) * 0.5,
                        (a.y as f64 + z.y as f64) * 0.5,
                        extent as f64 * 0.58,
                    ];
                    self.camera = self.home;
                }
            }
            self.checkpoint = None;
            self.pan = false;
            self.keys = [false; 4];
            self.group = GROUPS.iter().position(|&g| g == "Replay").unwrap();
            self.scene = 0;
            self.scroll = 0;
            self.browse = false;
            self.reset_inspector();
            self.sample = samples::Sample::default();
            self.sample.replay = Some(player);
            self.seek(0);
        } else {
            self.sample.info =
                "Cannot open recording. Check the file and position precision.".into();
        }
    }
}
#[cfg(not(target_arch = "wasm32"))]
pub fn save(data: &[u8]) -> Option<String> {
    use std::io::Write;
    let home = std::env::var_os("HOME").or_else(|| std::env::var_os("USERPROFILE"))?;
    let dir = std::path::PathBuf::from(home).join("Downloads");
    let stamp = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .ok()?
        .as_millis();
    let name = format!("box2d-{stamp}.b2rec");
    let mut file = std::fs::File::create_new(dir.join(&name)).ok()?;
    file.write_all(data).ok()?;
    Some(format!("Saved Downloads/{name}"))
}

#[cfg(target_arch = "wasm32")]
pub fn save(data: &[u8]) -> Option<String> {
    use wasm_bindgen::JsCast;
    use web_sys::{Blob, HtmlAnchorElement, Url};
    let doc = web_sys::window()?.document()?;
    let link: HtmlAnchorElement = doc.create_element("a").ok()?.dyn_into().ok()?;
    let parts = js_sys::Array::new();
    parts.push(&js_sys::Uint8Array::from(data));
    let blob = Blob::new_with_u8_array_sequence(&parts).ok()?;
    let url = Url::create_object_url_with_blob(&blob).ok()?;
    link.set_href(&url);
    link.set_download("box2d.b2rec");
    link.click();
    let _ = Url::revoke_object_url(&url);
    Some("Download requested".into())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn replay_large_body_and_queries() {
        let mut s = SimWorld::new(0.);
        let ground = s.add_body(0., 0., 0., 0);
        for i in 0..65 {
            s.attach_circle(ground, i as f32 * 2., 0., 0.5, 1., 0.6, 0.);
        }
        for i in 0..19 {
            let b = s.add_body(2. * i as f32, 4., 0., 2);
            s.attach_circle(b, 0., 0., 0.3, 1., 0.6, 0.);
            s.add_filter_joint(ground, b);
        }
        assert!(s.start_recording());
        for _ in 0..41 {
            s.step(DT, 4);
            s.cast_ray_closest(-1., 0., 12., 0.);
        }
        let mut app = Studio::default();
        app.open_recording(&s.stop_recording(), true);
        app.seek(34);
        let p = app.sample.replay.as_mut().unwrap();
        p.set_workers(3);
        assert_eq!(p.pick_at(0., 0.), [2, 0, 64]);
        let (offset, rows) = p.outline_page(false, 0, 6, true);
        assert!(offset > 55 && rows.iter().any(|(_, k)| *k == [2, 0, 64, -1]));
        assert!(p.detail_text().starts_with("--- Shape ---"));
        p.set_selection(3, 0, 18, -1);
        assert!(p.detail_text().contains("filter"));
        assert_eq!(p.outline_page(true, 0, 6, false).1.len(), 1);
        p.set_keyframe_policy(128, 8);
        app.toggle_keys();
        app.toggle_keys();
        assert_eq!(app.steps, 34);
        app.toggle_keys();
        for _ in 0..50 {
            if app.indexing.is_none() {
                break;
            }
            app.build_keys();
        }
        assert!(app.indexing.is_none() && app.paused);
        assert_eq!(app.steps, 0);
        assert!(app.sample.replay.as_ref().unwrap().keyframe_kilobytes() > 0.);
        for t in [40, 8, 41, 17, 1] {
            app.seek(t);
            let p = app.sample.replay.as_ref().unwrap();
            assert_eq!(p.frame_query_count(), 1);
            assert_eq!(p.workers(), 3);
            assert!(!p.has_diverged());
        }
    }
}

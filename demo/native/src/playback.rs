//! Transport and selection shared by native and browser builds.
use super::*;
use box2d_wasm::SimPlayer;
impl Studio {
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
            self.outline = 0;
            self.sample = samples::Sample::default();
            self.sample.replay = Some(player);
            self.seek(0);
        } else {
            self.sample.info = "Unable to open recording".into();
        }
    }
}
pub fn outline(player: &SimPlayer) -> Vec<(String, [i32; 4])> {
    let mut rows = Vec::new();
    let Ok(tree) = serde_json::from_str::<serde_json::Value>(&player.outline_json()) else {
        return rows;
    };
    let label = |node: &serde_json::Value| {
        node["label"]
            .as_str()
            .unwrap_or_default()
            .chars()
            .take(28)
            .collect::<String>()
    };
    for query in tree["queries"].as_array().into_iter().flatten() {
        rows.push((
            label(query),
            [4, -1, -1, query["index"].as_i64().unwrap() as i32],
        ));
    }
    for body in tree["bodies"].as_array().into_iter().flatten() {
        let ord = body["ord"].as_i64().unwrap() as i32;
        rows.push((label(body), [1, ord, -1, -1]));
        for (kind, list) in [(2, "shapes"), (3, "joints")] {
            for item in body[list].as_array().into_iter().flatten() {
                rows.push((
                    format!("  · {}", label(item)),
                    [kind, ord, item["slot"].as_i64().unwrap() as i32, -1],
                ));
            }
        }
    }
    rows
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

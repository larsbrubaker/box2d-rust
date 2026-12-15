use super::*;
impl Studio {
    pub(super) fn replay_panel(&mut self, c: &mut dyn DrawCtx, p: &Palette) {
        macro_rules! button {($($arg:tt)*)=>{studio_button!(self,c,p,$($arg)*)};}
        let w = self.bounds.width;
        let h = self.bounds.height;
        if let Some(player) = &self.sample.replay {
            let at = player.frame();
            let mode = if cfg!(feature = "double-precision") {
                "Double precision"
            } else {
                "Single precision"
            };
            text(c, 249., h - 223., 12., p.sub, mode);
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
            let label = if self.indexing.is_some() {
                format!("Building keyframes    {at} / {end}")
            } else if player.has_diverged() {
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
            button!(
                249.,
                h - 164.,
                116.,
                &format!("Workers  {}", player.workers()),
                Action::Workers,
                false
            );

            button!(
                376.,
                h - 164.,
                130.,
                if self.indexing.is_some() {
                    "Cancel build"
                } else {
                    "Build keyframes"
                },
                Action::BuildKeys,
                self.indexing.is_some()
            );
            button!(
                249.,
                h - 202.,
                116.,
                "Save C 4.1",
                Action::ExportUpstream(false),
                false
            );
            button!(
                376.,
                h - 202.,
                130.,
                "C + validation",
                Action::ExportUpstream(true),
                false
            );
            let count = ((h - 542.) / 34.).max(1.) as usize;
            let (offset, rows) =
                player.outline_page(self.query_list, self.outline, count, self.reveal);
            self.outline = offset;
            self.reveal = false;
            let x = w - 245.;
            panel(c, Rect::new(x - 8., 125., 245., h - 263.), 8., p.panel);
            button!(
                x,
                h - 174.,
                72.,
                "Bodies",
                Action::QueryList(false),
                !self.query_list
            );
            button!(
                x + 76.,
                h - 174.,
                72.,
                "Queries",
                Action::QueryList(true),
                self.query_list
            );
            button!(
                x + 152.,
                h - 174.,
                34.,
                "‹",
                Action::Outline(-(count as isize)),
                false
            );
            button!(
                x + 190.,
                h - 174.,
                34.,
                "›",
                Action::Outline(count as isize),
                false
            );
            let selection = player.selection();
            for (i, (label, key)) in rows.iter().enumerate() {
                let label = label.chars().take(28).collect::<String>();
                button!(
                    x,
                    h - 210. - i as f64 * 34.,
                    224.,
                    &label,
                    Action::Inspect(*key),
                    key[..] == selection[..]
                );
            }
            let details = player.detail_text();
            let mut lines = Vec::new();
            for line in details.lines() {
                let mut chars = line.chars().peekable();
                while chars.peek().is_some() {
                    lines.push(chars.by_ref().take(34).collect::<String>());
                }
            }
            self.detail = self.detail.min(lines.len().saturating_sub(10));
            text(
                c,
                x + 5.,
                319.,
                12.,
                p.sub,
                &format!(
                    "Details   {} / {}",
                    (self.detail + 1).min(lines.len()),
                    lines.len()
                ),
            );
            button!(x + 152., 304., 34., "‹", Action::Details(-10), false);
            button!(x + 190., 304., 34., "›", Action::Details(10), false);
            for (i, line) in lines.iter().skip(self.detail).take(10).enumerate() {
                text(c, x + 4., 290. - i as f64 * 16., 11., p.text, line);
            }
        }
    }
}

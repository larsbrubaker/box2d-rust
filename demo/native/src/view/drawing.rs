use super::*;
pub(super) use agg_gui::Color;

pub(super) fn rgb(c: u32) -> Color {
    Color::from_rgb8((c >> 16) as u8, (c >> 8) as u8, c as u8)
}
pub(super) fn panel(c: &mut dyn DrawCtx, r: Rect, radius: f64, fill: u32) {
    c.set_fill_color(rgb(fill));
    c.begin_path();
    c.rounded_rect(r.x, r.y, r.width, r.height, radius);
    c.fill();
}
pub(super) fn text(c: &mut dyn DrawCtx, x: f64, y: f64, size: f64, color: u32, label: &str) {
    c.set_fill_color(rgb(color));
    c.set_font_size(size);
    c.fill_text(label, x, y - size * 0.36);
}
pub(super) fn line(c: &mut dyn DrawCtx, a: [f64; 2], b: [f64; 2], w: f64, col: u32) {
    c.set_stroke_color(rgb(col));
    c.set_line_width(w);
    c.begin_path();
    c.move_to(a[0], a[1]);
    c.line_to(b[0], b[1]);
    c.stroke();
}
pub(super) fn dot(c: &mut dyn DrawCtx, p: [f64; 2], r: f64, col: u32) {
    c.set_fill_color(rgb(col));
    c.begin_path();
    c.circle(p[0], p[1], r);
    c.fill();
}
pub(super) struct Palette {
    pub(super) bar: u32,
    pub(super) panel: u32,
    pub(super) raised: u32,
    pub(super) text: u32,
    pub(super) sub: u32,
    pub(super) accent: u32,
    pub(super) sky: u32,
    pub(super) grid: u32,
    pub(super) edge: u32,
}
pub(super) const LIGHT: Palette = Palette {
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
pub(super) const DARK: Palette = Palette {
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

use super::*;
use crate::collision::Diagram;
use box2d_rust::math_functions::Vec2;

pub(super) fn render(
    c: &mut dyn DrawCtx,
    p: &Palette,
    d: &Diagram,
    scale: f64,
    xy: impl Fn(f32, f32) -> [f64; 2],
) {
    let at = |q: Vec2| xy(q.x, q.y);
    for (points, r, color) in &d.shapes {
        let (r, color) = (*r, *color);
        let radius = r as f64 * scale;
        if points.len() == 1 {
            dot(c, at(points[0]), radius.max(3.), color);
            continue;
        }
        let polygon = points.len() > 2;
        let last = if polygon { points.len() } else { 1 };
        if polygon {
            let [x, y] = at(points[0]);
            c.begin_path();
            c.move_to(x, y);
            for q in &points[1..] {
                let [x, y] = at(*q);
                c.line_to(x, y);
            }
            c.close_path();
            c.set_fill_color(rgb(color));
            c.fill();
        }
        for i in 0..last {
            let a = at(points[i]);
            let b = at(points[(i + 1) % points.len()]);
            line(c, a, b, (2. * radius).max(1.6), color);
            if radius > 0. {
                dot(c, a, radius, color);
                dot(c, b, radius, color);
            }
        }
    }
    for (q, label) in &d.labels {
        let [x, y] = at(*q);
        text(c, x + 4., y + 6., 13., p.text, label);
    }
}

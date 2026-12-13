use super::*;
pub(super) fn draw_tree(
    c: &mut dyn DrawCtx,
    r: Rect,
    p: &Palette,
    t: &tree::TreePanel,
    xy: impl Fn(f32, f32) -> [f64; 2],
) {
    let boxes = t.boxes.as_chunks::<4>().0;
    let draw = |c: &mut dyn DrawCtx, [x, y, u, v]: [f32; 4]| {
        let [x, y] = xy(x, y);
        let [u, v] = xy(u, v);
        if x < r.x + r.width && u > r.x && y < r.y + r.height && v > r.y {
            c.rect(x, y, (u - x).max(1.), (v - y).max(1.));
        }
    };
    c.set_fill_color(rgb(p.edge));
    c.set_stroke_color(rgb(p.edge));
    c.set_line_width(1.);
    let tiny = xy(1., 0.)[0] - xy(0., 0.)[0] < 3.;
    // At the release scale most leaves are subpixel. Batching a quarter
    // million separate paths overwhelms the tessellator, so draw the same
    // bounds into a single viewport-sized transparent texture.
    let raster = tiny && c.has_image_blit() && r.width > 0. && r.height > 0.;
    if raster {
        let w = r.width.ceil() as usize;
        let h = r.height.ceil() as usize;
        let mut pixels = vec![0u8; w * h * 4];
        let mut mark = |[x, y, u, v]: [f32; 4], color: u32| {
            let [x, y] = xy(x, y);
            let [u, v] = xy(u, v);
            if u < r.x || v < r.y || x >= r.x + r.width || y >= r.y + r.height {
                return;
            }
            let left = (x - r.x) as usize;
            let top = (r.y + r.height - v) as usize;
            let right = ((u - r.x) as usize).max(left + 1).min(w);
            let bottom = ((r.y + r.height - y) as usize).max(top + 1).min(h);
            let rgba = [(color >> 16) as u8, (color >> 8) as u8, color as u8, 255];
            for row in top..bottom {
                for col in left..right {
                    let i = 4 * (row * w + col);
                    pixels[i..i + 4].copy_from_slice(&rgba);
                }
            }
        };
        for &b in boxes {
            mark(b, p.edge);
        }
        for &i in &t.hits {
            mark(boxes[i as usize], 0xe13964);
        }
        c.draw_image_rgba(&pixels, w as u32, h as u32, r.x, r.y, r.width, r.height);
    } else {
        for chunk in boxes.chunks(4096) {
            c.begin_path();
            for b in chunk {
                draw(c, *b);
            }
            if tiny {
                c.fill();
            } else {
                c.stroke();
            }
        }
    }
    if let Some((query, [x, y], [u, v])) = t.drag {
        if !raster {
            c.set_fill_color(rgb(0xe13964));
            c.begin_path();
            for i in &t.hits {
                draw(c, boxes[*i as usize]);
            }
            c.fill();
        }
        let a = xy(x, y);
        let b = xy(u, v);
        if query {
            c.set_stroke_color(rgb(p.accent));
            c.begin_path();
            c.rect(
                a[0].min(b[0]),
                a[1].min(b[1]),
                (a[0] - b[0]).abs(),
                (a[1] - b[1]).abs(),
            );
            c.stroke();
        } else {
            line(c, a, b, 1.5, p.accent);
            dot(c, a, 3., 0x22a866);
            dot(c, b, 3., 0xe13964);
        }
    }
}

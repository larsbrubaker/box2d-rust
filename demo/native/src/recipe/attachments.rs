use super::*;
pub fn attach(s: &mut SimWorld, a: &[Value]) {
    let num = |i: usize| a[i].as_f64().unwrap();
    let b = |i: usize| a[i].as_bool().unwrap();
    let v = |i: usize| {
        a[i].as_array()
            .unwrap()
            .iter()
            .map(|x| x.as_f64().unwrap() as f32)
            .collect::<Vec<_>>()
    };
    match a[0].as_str().unwrap() {
        "attach_box" => {
            s.attach_box(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
            );
        }
        "attach_box_category_color" => {
            s.attach_box_category_color(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as u32,
                num(5) as u32,
            );
        }
        "attach_box_custom" => {
            s.attach_box_custom(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as u32,
            );
        }
        "attach_box_ex" => {
            s.attach_box_ex(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                b(10),
                b(11),
                b(12),
                b(13),
                b(14),
                num(15) as u32,
                num(16) as u32,
            );
        }
        "attach_box_filter" => {
            s.attach_box_filter(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as u32,
                num(6) as u32,
            );
        }
        "attach_box_mat" => {
            s.attach_box_mat(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                num(10) as f32,
                num(11) as f32,
            );
        }
        "attach_capsule" => {
            s.attach_capsule(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
            );
        }
        "attach_capsule_ex" => {
            s.attach_capsule_ex(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                b(10),
                b(11),
                b(12),
                num(13) as u32,
                num(14) as u32,
            );
        }
        "attach_capsule_filtered" => {
            s.attach_capsule_filtered(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                num(10) as i32,
            );
        }
        "attach_capsule_mat" => {
            s.attach_capsule_mat(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                num(10) as f32,
                num(11) as f32,
            );
        }
        "attach_chain" => {
            s.attach_chain(num(1) as usize, &v(2), b(3));
        }
        "attach_chain_ex" => {
            s.attach_chain_ex(
                num(1) as usize,
                &v(2),
                b(3),
                num(4) as u32,
                num(5) as u32,
                b(6),
                num(7) as f32,
            );
        }
        "attach_chain_segment" => {
            s.attach_chain_segment(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
            );
        }
        "attach_circle" => {
            s.attach_circle(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
            );
        }
        "attach_circle_ex" => {
            s.attach_circle_ex(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                b(9),
                b(10),
                b(11),
                b(12),
                num(13) as u32,
                num(14) as u32,
            );
        }
        "attach_circle_hit" => {
            s.attach_circle_hit(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as u32,
            );
        }
        "attach_circle_mat" => {
            s.attach_circle_mat(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
            );
        }
        "attach_circle_rolling" => {
            s.attach_circle_rolling(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
            );
        }
        "attach_offset_rounded_box" => {
            s.attach_offset_rounded_box(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                num(10) as f32,
                b(11),
            );
        }
        "attach_offset_rounded_box_color" => {
            s.attach_offset_rounded_box_color(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
                num(10) as u32,
            );
        }
        "attach_polygon" => {
            s.attach_polygon(
                num(1) as usize,
                &v(2),
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
            );
        }
        "attach_polygon_mat" => {
            s.attach_polygon_mat(
                num(1) as usize,
                &v(2),
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
            );
        }
        "attach_rounded_box" => {
            s.attach_rounded_box(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
            );
        }
        "attach_rounded_box_ex" => {
            s.attach_rounded_box_ex(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                b(6),
                b(7),
            );
        }
        "attach_rounded_box_mat" => {
            s.attach_rounded_box_mat(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                num(8) as f32,
                num(9) as f32,
            );
        }
        "attach_segment" => {
            s.attach_segment(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
            );
        }
        "attach_segment_ex" => {
            s.attach_segment_ex(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                b(6),
                b(7),
                b(8),
                b(9),
                num(10) as u32,
                num(11) as u32,
            );
        }
        "attach_segment_filter" => {
            s.attach_segment_filter(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as u32,
                num(7) as u32,
            );
        }
        "attach_segment_invoke" => {
            s.attach_segment_invoke(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
            );
        }
        "attach_segment_mat" => {
            s.attach_segment_mat(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
            );
        }
        "attach_sensor_ud" => {
            s.attach_sensor_ud(
                num(1) as usize,
                num(2) as f32,
                num(3) as f32,
                num(4) as f32,
                num(5) as f32,
                num(6) as f32,
                num(7) as f32,
                b(8),
                b(9),
                b(10),
                num(11) as u32,
                num(12) as u32,
            );
        }
        _ => unreachable!(),
    }
}

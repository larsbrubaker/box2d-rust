mod attachments;
use box2d_wasm::SimWorld;
use serde_json::Value;
pub fn apply(s: &mut SimWorld, bytes: &[u8]) {
    if bytes.is_empty() {
        return;
    }
    let decoded = miniz_oxide::inflate::decompress_to_vec(bytes).unwrap();
    let list: Vec<Vec<Value>> = serde_json::from_slice(&decoded).unwrap();
    for a in list {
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
            "add_body" => {
                s.add_body(num(1) as f32, num(2) as f32, num(3) as f32, num(4) as i32);
            }
            "add_body_ccd" => {
                s.add_body_ccd(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as i32,
                    num(5) as f32,
                    b(6),
                    b(7),
                    b(8),
                );
            }
            "add_body_ex" => {
                s.add_body_ex(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as i32,
                    num(5) as f32,
                    b(6),
                );
            }
            "add_body_sleep_threshold" => {
                s.add_body_sleep_threshold(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as i32,
                    num(5) as f32,
                );
            }
            "add_box" => {
                s.add_box(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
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
            "add_capsule" => {
                s.add_capsule(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                );
            }
            "add_chain" => {
                s.add_chain(&v(1), b(2));
            }
            "add_chain_color" => {
                s.add_chain_color(&v(1), b(2), num(3) as f32, num(4) as u32);
            }
            "add_chain_mat" => {
                s.add_chain_mat(&v(1), b(2), &v(3));
            }
            "add_distance_joint_ex" => {
                s.add_distance_joint_ex(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    b(8),
                    num(9) as f32,
                    num(10) as f32,
                    num(11) as f32,
                    num(12) as f32,
                    b(13),
                    num(14) as f32,
                    num(15) as f32,
                    b(16),
                );
            }
            "add_distance_joint_local_motor" => {
                s.add_distance_joint_local_motor(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    b(8),
                    num(9) as f32,
                    num(10) as f32,
                    b(11),
                    num(12) as f32,
                    num(13) as f32,
                    b(14),
                    num(15) as f32,
                    num(16) as f32,
                    b(17),
                );
            }
            "add_filter_joint" => {
                s.add_filter_joint(num(1) as usize, num(2) as usize);
            }
            "add_motor_joint" => {
                s.add_motor_joint(
                    num(1) as usize,
                    num(2) as usize,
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
            "add_motor_joint_local" => {
                s.add_motor_joint_local(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    num(8) as f32,
                    num(9) as f32,
                    num(10) as f32,
                    num(11) as f32,
                    num(12) as f32,
                    num(13) as f32,
                    num(14) as f32,
                    b(15),
                );
            }
            "add_polygon" => {
                s.add_polygon(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    &v(4),
                    num(5) as f32,
                    num(6) as f32,
                );
            }
            "add_prismatic_joint" => {
                s.add_prismatic_joint(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    b(7),
                    num(8) as f32,
                    num(9) as f32,
                    b(10),
                    num(11) as f32,
                    num(12) as f32,
                    b(13),
                    num(14) as f32,
                    num(15) as f32,
                    b(16),
                );
            }
            "add_prismatic_joint_local" => {
                s.add_prismatic_joint_local(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    num(8) as f32,
                    b(9),
                    num(10) as f32,
                    num(11) as f32,
                    b(12),
                    num(13) as f32,
                    num(14) as f32,
                    b(15),
                    num(16) as f32,
                    num(17) as f32,
                    b(18),
                );
            }
            "add_revolute_joint" => {
                s.add_revolute_joint(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    b(5),
                    num(6) as f32,
                    num(7) as f32,
                    b(8),
                    num(9) as f32,
                    num(10) as f32,
                    b(11),
                    num(12) as f32,
                    num(13) as f32,
                    b(14),
                );
            }
            "add_revolute_joint_angled" => {
                s.add_revolute_joint_angled(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    b(6),
                    num(7) as f32,
                    num(8) as f32,
                    b(9),
                    num(10) as f32,
                );
            }
            "add_revolute_joint_local" => {
                s.add_revolute_joint_local(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    b(7),
                    num(8) as f32,
                    num(9) as f32,
                    b(10),
                    num(11) as f32,
                    num(12) as f32,
                    b(13),
                    num(14) as f32,
                    num(15) as f32,
                    b(16),
                );
            }
            "add_segment" => {
                s.add_segment(num(1) as f32, num(2) as f32, num(3) as f32, num(4) as f32);
            }
            "add_static_box" => {
                s.add_static_box(num(1) as f32, num(2) as f32, num(3) as f32, num(4) as f32);
            }
            "add_weld_joint" => {
                s.add_weld_joint(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    num(8) as f32,
                    b(9),
                );
            }
            "add_weld_joint_local" => {
                s.add_weld_joint_local(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    num(8) as f32,
                    num(9) as f32,
                    num(10) as f32,
                    num(11) as f32,
                    num(12) as f32,
                    b(13),
                );
            }
            "add_wheel_joint" => {
                s.add_wheel_joint(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    b(7),
                    num(8) as f32,
                    num(9) as f32,
                    b(10),
                    num(11) as f32,
                    num(12) as f32,
                    b(13),
                    num(14) as f32,
                    num(15) as f32,
                    b(16),
                );
            }
            "add_wheel_joint_local" => {
                s.add_wheel_joint_local(
                    num(1) as usize,
                    num(2) as usize,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    b(7),
                    num(8) as f32,
                    num(9) as f32,
                    b(10),
                );
            }
            "apply_linear_impulse" => {
                s.apply_linear_impulse(
                    num(1) as usize,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    b(6),
                );
            }
            k if k.starts_with("attach_") => attachments::attach(s, &a),
            "body_apply_mass_from_shapes" => {
                s.body_apply_mass_from_shapes(num(1) as usize);
            }
            "body_set_name" => {
                s.body_set_name(num(1) as usize, a[2].as_str().unwrap());
            }
            "create_human" => {
                s.create_human(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as i32,
                    b(8),
                    num(9) as u32,
                );
            }
            "enable_body_hit_events" => {
                s.enable_body_hit_events(num(1) as usize, b(2));
            }
            "enable_body_sleep" => {
                s.enable_body_sleep(num(1) as usize, b(2));
            }
            "enable_odd_even_filter" => {
                s.enable_odd_even_filter(b(1));
            }
            "enable_platformer_presolve" => {
                s.enable_platformer_presolve(num(1) as usize);
            }
            "enable_sensor_row_filter" => {
                s.enable_sensor_row_filter(b(1), num(2) as i32);
            }
            "enable_weeble_mix_callbacks" => {
                s.enable_weeble_mix_callbacks(b(1));
            }
            "human_apply_random_angular_impulse" => {
                s.human_apply_random_angular_impulse(num(1) as usize, num(2) as f32);
            }
            "human_enable_sensor_events" => {
                s.human_enable_sensor_events(num(1) as usize, b(2));
            }
            "joint_constraint_ft" => {
                s.joint_constraint_ft(num(1) as usize);
            }
            "joint_set_constraint_tuning" => {
                s.joint_set_constraint_tuning(num(1) as usize, num(2) as f32, num(3) as f32);
            }
            "joint_set_force_threshold" => {
                s.joint_set_force_threshold(num(1) as usize, num(2) as f32);
            }
            "joint_set_torque_threshold" => {
                s.joint_set_torque_threshold(num(1) as usize, num(2) as f32);
            }
            "joint_set_user_data" => {
                s.joint_set_user_data(num(1) as usize, num(2) as u32);
            }
            "mover_set_params" => {
                s.mover_set_params(
                    num(1) as f32,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    num(6) as f32,
                    num(7) as f32,
                    num(8) as f32,
                    num(9) as f32,
                    num(10) as f32,
                );
            }
            "mover_set_pogo_shape" => {
                s.mover_set_pogo_shape(num(1) as i32);
            }
            "mover_spawn" => {
                s.mover_spawn(num(1) as f32, num(2) as f32);
            }
            "prismatic_get_translation" => {
                s.prismatic_get_translation(num(1) as usize);
            }
            "prismatic_set_target_translation" => {
                s.prismatic_set_target_translation(num(1) as usize, num(2) as f32);
            }
            "revolute_enable_spring" => {
                s.revolute_enable_spring(num(1) as usize, b(2));
            }
            "revolute_set_motor_speed" => {
                s.revolute_set_motor_speed(num(1) as usize, num(2) as f32);
            }
            "revolute_set_spring_damping" => {
                s.revolute_set_spring_damping(num(1) as usize, num(2) as f32);
            }
            "revolute_set_spring_hertz" => {
                s.revolute_set_spring_hertz(num(1) as usize, num(2) as f32);
            }
            "revolute_set_target_angle" => {
                s.revolute_set_target_angle(num(1) as usize, num(2) as f32);
            }
            "set_angular_damping" => {
                s.set_angular_damping(num(1) as usize, num(2) as f32);
            }
            "set_angular_velocity" => {
                s.set_angular_velocity(num(1) as usize, num(2) as f32);
            }
            "set_awake" => {
                s.set_awake(num(1) as usize, b(2));
            }
            "set_body_type" => {
                s.set_body_type(num(1) as usize, num(2) as i32);
            }
            "set_bullet" => {
                s.set_bullet(num(1) as usize, b(2));
            }
            "set_contact_tuning" => {
                s.set_contact_tuning(num(1) as f32, num(2) as f32, num(3) as f32);
            }
            "set_continuous" => {
                s.set_continuous(b(1));
            }
            "set_grab_force_scale" => {
                s.set_grab_force_scale(num(1) as f32);
            }
            "set_gravity" => {
                s.set_gravity(num(1) as f32, num(2) as f32);
            }
            "set_gravity_scale" => {
                s.set_gravity_scale(num(1) as usize, num(2) as f32);
            }
            "set_linear_damping" => {
                s.set_linear_damping(num(1) as usize, num(2) as f32);
            }
            "set_linear_velocity" => {
                s.set_linear_velocity(num(1) as usize, num(2) as f32, num(3) as f32);
            }
            "set_mass_data" => {
                s.set_mass_data(
                    num(1) as usize,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                );
            }
            "set_mass_data_scale" => {
                s.set_mass_data_scale(num(1) as usize, num(2) as f32);
            }
            "set_motion_locks" => {
                let body = num(1) as usize;
                s.set_motion_locks(body, false, false, b(4));
                if b(2) || b(3) {
                    s.add_motion_lock(0, body, b(2), b(3), false);
                }
            }
            "set_restitution_threshold" => {
                s.set_restitution_threshold(num(1) as f32);
            }
            "set_sleeping" => {
                s.set_sleeping(b(1));
            }
            "set_speculative" => {
                s.set_speculative(b(1));
            }
            "set_target_transform" => {
                s.set_target_transform(
                    num(1) as usize,
                    num(2) as f32,
                    num(3) as f32,
                    num(4) as f32,
                    num(5) as f32,
                    b(6),
                );
            }
            "shape_set_custom_color" => {
                s.shape_set_custom_color(num(1) as usize, num(2) as u32);
            }
            "shape_set_filter" => {
                s.shape_set_filter(num(1) as usize, num(2) as u32, num(3) as u32);
            }
            "shape_set_plane_user_data" => {
                s.shape_set_plane_user_data(num(1) as usize, num(2) as f32, b(3));
            }
            "shape_set_restitution" => {
                s.shape_set_restitution(num(1) as usize, num(2) as f32);
            }
            "shape_set_user_data" => {
                s.shape_set_user_data(num(1) as usize, num(2) as u32);
            }
            _ => unreachable!(),
        }
    }
}

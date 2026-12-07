#include "Copter.h"

#if MODE_DRONELOAD_ENABLED

const AP_Param::GroupInfo ModeDroneLoad::var_info[] = {
    AP_GROUPINFO("TAKEOFF_ALT", 60, ModeDroneLoad, _takeoff_alt_m, 5.0f),
    AP_GROUPINFO("TKHLD_HDG",   200, ModeDroneLoad, takeoffhold_hdg_deg, 0.0f),
    AP_GROUPINFO("TKHLD_LEAN",  201, ModeDroneLoad, takeoffhold_lean_deg, 15.0f),
    AP_GROUPINFO("TKHLD_TIME",  202, ModeDroneLoad, takeoffhold_time_s, 2.0f),
    AP_GROUPEND
};

bool ModeDroneLoad::init(bool ignore_checks)
{
    _armed_since_ms = 0;

    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: init");

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());
    pos_control->D_set_correction_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    attitude_control->reset_yaw_target_and_rate();

    // Set horizontal (NE) max speed (m/s) and acceleration (m/s^2)
    pos_control->NE_set_max_speed_accel_m(g2.max_speed_ne_ms, g2.max_accel_ne_mss);
    pos_control->NE_set_correction_speed_accel_m(g2.max_speed_ne_ms, g2.max_accel_ne_mss);

    _state = is_disarmed_or_landed() ? State::Ground : State::Hold;

    _scan_started = false;
    _window.active = false;
    _window.phase = WindowPhase::None;
    return true;
}

// void ModeDroneLoad::exit() {}

void ModeDroneLoad::run()
{
    switch (_state) {
    case State::Ground:        ground_run();        break;
    case State::Takeoff:       takeoff_run();       break;
    case State::Hold:          hold_run();          break;
    case State::Forward:       forward_run();       break;
    case State::Move:          move_run();          break;
    case State::Scanyaw:       scanyaw_run();       break;
    case State::NavPath:       navpath_run();       break;
    case State::WindowGate:    windowgate_run();    break;
    case State::ObstacleSteer: obstacle_steer_run(); break;
    }
}

void ModeDroneLoad::ground_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        _armed_since_ms = 0;
        make_safe_ground_handling();
        return;
    }

    if (_armed_since_ms == 0) {
        _armed_since_ms = AP_HAL::millis();
    }

    if (AP_HAL::millis() - _armed_since_ms > 5000) {
        start_takeoff();
        return;
    }

    make_safe_ground_handling();      // wait on the ground
}

bool ModeDroneLoad::start_takeoff()
{
    const float alt_m = g2.takeoffhold_alt_m.get();     // metres
    _state = State::Takeoff;
    copter.set_auto_armed(true);  // allow auto takeoff to arm the motors
    auto_takeoff.start_m(alt_m, false);
    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: takeoff to %.1f m", (double)alt_m);
    return true;
}

void ModeDroneLoad::takeoff_run()
{
    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: takeoff_run");
    if (!motors->armed()) {
        _state = State::Ground;
        return;
    }

    auto_takeoff.run();

    if (auto_takeoff.complete) {
        _forward_start_ms = AP_HAL::millis();
        _state = State::Hold;
    }
}

void ModeDroneLoad::hold_run()
{
    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: hold_run");
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (aruco_run()) {
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad,
                                      attitude_control->lean_angle_max_rad(),
                                      attitude_control->get_althold_lean_angle_max_rad());
    const float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();

    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        target_roll_rad, target_pitch_rad, target_yaw_rate_rads);

    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);   // zero rate = hold altitude
    pos_control->D_update_controller();
}

bool ModeDroneLoad::aruco_run()
{
    // Simulated / mock ArUco input via DLD_ARUCO while no camera is connected:
    // 1..4 -> window frame markers (center on window and fly through it)
    // 5    -> relative move Left via start_move(5)
    // 9    -> "nothing found yet", turn around via Scanyaw to look for something
    const int8_t id = g2.DLD_ARUCO.get();
    if (id == 0) {
        return false;
    }

    // Consume the ID so it does not re-trigger on the next loop tick
    g2.DLD_ARUCO.set_and_notify(0);

    if (id >= 1 && id <= 4) {
        _scan_started = false;
        _window.active = true;
        _window.phase = WindowPhase::Centering;
        // Mock center offsets in SITL (replace with vision window center computation later)
        _window.offset_right_m = (id == 1 || id == 4) ? 0.25f : -0.25f;
        _window.offset_up_m = (id == 1 || id == 2) ? 0.15f : -0.15f;
        _window.dist_to_window_m = 1.5f;
        _window.pass_through_m = 1.5f;
        _window.moved_through_m = 0.0f;
        _window.locked_yaw_rad = ahrs.get_yaw_rad();
        _window.last_update_ms = AP_HAL::millis();
        _state = State::WindowGate;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: window marker %d -> centering", (int)id);
        return true;
    }

    if (id == 9) {
        _scan_started = false;
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Scanyaw;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: no marker found, scanning yaw");
        return true;
    }

    if (start_move(id)) {
        _scan_started = false;
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Move;
        return true;
    }

    return false;
}

void ModeDroneLoad::windowgate_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: RC override -> Hold");
        return;
    }

    // Allow marker 9 (scan) if not already mid-crossing
    if (_window.phase != WindowPhase::Crossing && aruco_run()) {
        return;
    }

    // Fallback if window data goes stale while centering
    if (_window.phase == WindowPhase::Centering &&
        (AP_HAL::millis() - _window.last_update_ms > 500)) {
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: window lost -> Hold");
        return;
    }

    const bool obs_fresh = _obs_dist.valid && ((AP_HAL::millis() - _obs_dist.last_update_ms) <= 500);
    constexpr float emergency_stop_m = 0.65f;
    constexpr float side_guard_m = 0.80f;

    // Emergency stop if a fresh obstacle reading is dangerously close
    if (obs_fresh && _obs_dist.closest_m > 0.0f && _obs_dist.closest_m < emergency_stop_m) {
        _window.active = false;
        _window.phase = WindowPhase::None;
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: obstacle %.2f m -> Hold", (double)_obs_dist.closest_m);
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const float dt = constrain_float(G_Dt, 0.001f, 0.1f);
    const float max_speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 2.0f);
    const float yaw_rad = ahrs.get_yaw_rad();
    const Vector2f fwd_ne(cosf(yaw_rad), sinf(yaw_rad));
    const Vector2f right_ne(-sinf(yaw_rad), cosf(yaw_rad));

    float vel_fwd_ms = 0.0f;
    float vel_right_ms = 0.0f;
    float climb_rate_up_ms = 0.0f;
    float target_yaw_rad = yaw_rad;

    if (_window.phase == WindowPhase::Centering) {
        // Simulates convergence toward window center in SITL until camera feeds live offsets
        const float step_trim_m = max_speed_ms * dt * 0.5f;
        if (fabsf(_window.offset_right_m) > step_trim_m) {
            _window.offset_right_m -= copysignf(step_trim_m, _window.offset_right_m);
        } else {
            _window.offset_right_m = 0.0f;
        }
        if (fabsf(_window.offset_up_m) > step_trim_m) {
            _window.offset_up_m -= copysignf(step_trim_m, _window.offset_up_m);
        } else {
            _window.offset_up_m = 0.0f;
        }
        _window.last_update_ms = AP_HAL::millis();

        vel_right_ms = constrain_float(0.8f * _window.offset_right_m, -max_speed_ms, max_speed_ms);
        climb_rate_up_ms = constrain_float(0.8f * _window.offset_up_m, -0.6f, 0.6f);

        // Guard lateral centering against close obstacles on left or right
        if (obs_fresh) {
            if (_obs_dist.left_m < side_guard_m && _obs_dist.left_m < _obs_dist.right_m && vel_right_ms < 0.0f) {
                vel_right_ms = 0.0f;
            } else if (_obs_dist.right_m < side_guard_m && _obs_dist.right_m < _obs_dist.left_m && vel_right_ms > 0.0f) {
                vel_right_ms = 0.0f;
            }
        }

        const bool front_clear_for_entry = !obs_fresh || (_obs_dist.front_m >= 0.80f);
        if (front_clear_for_entry &&
            fabsf(_window.offset_right_m) < 0.10f &&
            fabsf(_window.offset_up_m) < 0.10f) {
            _window.locked_yaw_rad = yaw_rad;
            _window.moved_through_m = 0.0f;
            _window.phase = WindowPhase::Crossing;
            gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: centered, crossing window");
        }
    } else if (_window.phase == WindowPhase::Crossing) {
        target_yaw_rad = _window.locked_yaw_rad;
        vel_fwd_ms = max_speed_ms;
        _window.moved_through_m += vel_fwd_ms * dt;

        const float total_dist_m = MAX(0.5f, _window.dist_to_window_m + _window.pass_through_m);
        if (_window.moved_through_m >= total_dist_m) {
            _window.active = false;
            _window.phase = WindowPhase::None;
            _state = State::Hold;
            gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: window cleared -> Hold");
            return;
        }
    }

    const Vector2f vel_ne_ms = fwd_ne * vel_fwd_ms + right_ne * vel_right_ms;
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }
    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    pos_control->D_set_pos_target_from_climb_rate_ms(climb_rate_up_ms);
    pos_control->D_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_heading_rad(thrust_vec, target_yaw_rad, 0.0f);
}

void ModeDroneLoad::obstacle_steer_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _scan_started = false;
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: RC override -> Hold");
        return;
    }

    if (aruco_run()) {
        return;
    }

    const bool fresh = _obs_dist.valid && ((AP_HAL::millis() - _obs_dist.last_update_ms) <= 500);
    if (!fresh) {
        _scan_started = false;
        _state = State::Scanyaw;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: stale range data -> Scanyaw");
        return;
    }

    const float front_m = MAX(0.0f, _obs_dist.front_m);
    const float left_m  = MAX(0.0f, _obs_dist.left_m);
    const float right_m = MAX(0.0f, _obs_dist.right_m);
    constexpr float min_clear_m = 0.7f;

    // Boxed in on all sides -> rotate in place to find a clearer opening
    if (front_m < min_clear_m && left_m < min_clear_m && right_m < min_clear_m) {
        _scan_started = false;
        _state = State::Scanyaw;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: tight clearance -> Scanyaw");
        return;
    }

    constexpr float stop_dist_m = 0.8f;
    constexpr float slow_dist_m = 2.2f;
    constexpr float side_deadband_m = 0.15f;

    const float max_speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 2.5f);

    // Forward speed scales down as front_m drops below slow_dist_m, and stops at stop_dist_m
    float fwd_speed_ms = 0.0f;
    if (front_m > stop_dist_m) {
        const float ratio = constrain_float((front_m - stop_dist_m) / (slow_dist_m - stop_dist_m), 0.0f, 1.0f);
        fwd_speed_ms = max_speed_ms * ratio;
    }

    // Steer toward whichever side has more open distance
    float yaw_rate_rads = 0.0f;
    float lat_speed_ms = 0.0f; // + right, - left in body frame
    const float side_diff_m = left_m - right_m;

    if (side_diff_m > side_deadband_m) {
        yaw_rate_rads = constrain_float(0.6f * side_diff_m, 0.0f, 0.6f);
        if (front_m < slow_dist_m) {
            lat_speed_ms = -constrain_float(0.3f * side_diff_m, 0.0f, 0.4f);
        }
    } else if (-side_diff_m > side_deadband_m) {
        yaw_rate_rads = -constrain_float(0.6f * (-side_diff_m), 0.0f, 0.6f);
        if (front_m < slow_dist_m) {
            lat_speed_ms = constrain_float(0.3f * (-side_diff_m), 0.0f, 0.4f);
        }
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Hold altitude (D)
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();

    // Command horizontal NE velocity from body forward + lateral components
    const float yaw_rad = ahrs.get_yaw_rad();
    const Vector2f fwd_ne(cosf(yaw_rad), sinf(yaw_rad));
    const Vector2f right_ne(-sinf(yaw_rad), cosf(yaw_rad));
    const Vector2f vel_ne_ms = fwd_ne * fwd_speed_ms + right_ne * lat_speed_ms;

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }
    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_rate_heading_rads(thrust_vec, yaw_rate_rads);
}

void ModeDroneLoad::forward_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    // Forward phase finished: stop and hold position
    const uint32_t duration_ms = (uint32_t)(g2.takeoffhold_time_s.get() * 1000.0f);
    if (AP_HAL::millis() - _forward_start_ms > duration_ms) {
        _state = State::Hold;
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    // Roll 0, pitch negative = nose down = forward
    const float roll_rad  = 0.0f;
    const float pitch_rad = -radians(g2.takeoffhold_lean_deg.get());

    // Yaw: steer toward the commanded heading with a P controller on the yaw rate
    const float heading_rad = radians(g2.takeoffhold_hdg_deg.get());
    const float yaw_error_rad = wrap_PI(heading_rad - ahrs.get_yaw_rad());
    const float yaw_rate_rads = constrain_float(1.0f * yaw_error_rad, -0.5f, 0.5f);

    // Command attitude directly
    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        roll_rad, pitch_rad, yaw_rate_rads);

    // Keep altitude fixed using your custom D_ position controller
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();
}

bool ModeDroneLoad::start_move(int8_t id)
{
    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    float dist_m = 0;
    switch (id) {
    case 1: _move_dir = MoveDir::Up;      dist_m = g2.DLD_UP_M.get();    break;
    case 2: _move_dir = MoveDir::Down;    dist_m = g2.DLD_DOWN_M.get();  break;
    case 3: _move_dir = MoveDir::Forward; dist_m = g2.DLD_FWD_M.get();   break;
    case 4: _move_dir = MoveDir::Right;   dist_m = g2.DLD_RIGHT_M.get(); break;
    case 5: _move_dir = MoveDir::Left;    dist_m = g2.DLD_LEFT_M.get();  break;
    default:
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: unknown ArUco id %d", (int)id);
        return false;
    }
    if (dist_m <= 0.0f) {
        return false;
    }

    _move_target_m = constrain_float(dist_m, 0.0f, 10.0f);   // hard safety limit
    _move_done_m = 0.0f;
    _move_yaw_rad = ahrs.get_yaw_rad();

    // horizontal directions, relative to the heading at the start
    const float c = cosf(_move_yaw_rad), s = sinf(_move_yaw_rad);
    switch (_move_dir) {
    case MoveDir::Forward: _move_dir_ne = Vector2f( c,  s); break;
    case MoveDir::Right:   _move_dir_ne = Vector2f(-s,  c); break;
    case MoveDir::Left:    _move_dir_ne = Vector2f( s, -c); break;
    default:               _move_dir_ne = Vector2f(0, 0);   break;
    }

    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: move %d, %.1f m", (int)id, (double)_move_target_m);
    return true;
}

void ModeDroneLoad::move_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _scan_started = false;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: Manual override detected -> switching to Hold");
        _state = State::Hold;
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // distance step this loop, shortened on the last step so we don't overshoot
    const float speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 3.0f);
    const float remaining_m = _move_target_m - _move_done_m;
    const float step_m = MIN(speed_ms * G_Dt, remaining_m);
    const float rate_ms = (G_Dt > 0.0f) ? step_m / G_Dt : 0.0f;
    _move_done_m += step_m;

    if (_move_dir == MoveDir::Up || _move_dir == MoveDir::Down) {
        // vertical: move the altitude target at a climb rate (assumed positive up; verify in the log)
        const float climb_ms = (_move_dir == MoveDir::Up) ? rate_ms : -rate_ms;
        attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(0.0f, 0.0f, 0.0f);
        pos_control->D_set_pos_target_from_climb_rate_ms(climb_ms);
        pos_control->D_update_controller();
    } else {
        horizontal_move_step(rate_ms);
    }

    if (_move_done_m >= _move_target_m) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: move done");
    }
}

void ModeDroneLoad::horizontal_move_step(float rate_ms)
{
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    const Vector2f vel_ne_ms = _move_dir_ne * rate_ms;

    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_rate_heading_rads(thrust_vec, 0.0f);

    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();
}

void ModeDroneLoad::scanyaw_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        _scan_started = false;
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (AP_HAL::millis() - _scan_start_ms > 30000) {
        _scan_started = false;
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: scan timeout");
        return;
    }

    // If a new Aruco arrives while turning it will stop scanning and execute the order
    if (aruco_run()) {
        return;
    }

    if (!_scan_started) {
        _scan_started = true;
        _scan_start_ms = AP_HAL::millis();
        _scan_last_yaw_rad = ahrs.get_yaw_rad();
        _scan_accum_rad = 0.0f;
        _scan_target_rad = radians(fabsf(g2.DLD_SCAN_DEG.get()));
        _scan_yaw_rate_rads = 0.4f;
    }

    const float curr_yaw_rad = ahrs.get_yaw_rad();
    const float delta_yaw_rad = wrap_PI(curr_yaw_rad - _scan_last_yaw_rad);
    _scan_accum_rad += fabsf(delta_yaw_rad);
    _scan_last_yaw_rad = curr_yaw_rad;

    if (_scan_accum_rad >= _scan_target_rad) {
        _scan_started = false;
        _state = State::Hold;
        return;
    }

    // Maintains XY position and height
    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    pos_control->set_vel_desired_NE_ms(Vector2f(0.0f, 0.0f));
    pos_control->NE_update_controller();

    // Commands thrust vector and yaw rotation rate
    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_rate_heading_rads(thrust_vec, _scan_yaw_rate_rads);
}

bool ModeDroneLoad::rc_manual_override_active() const
{
    // Ignore if no RC receiver / stick input is present
    if (!rc().has_valid_input()) {
        return false;
    }

    // Read normalized stick inputs (-1.0 to +1.0) via mode helpers
    float roll_in = 0.0f;
    float pitch_in = 0.0f;
    get_pilot_desired_lean_angles_rad(roll_in, pitch_in, 1.0f, 1.0f);
    const float yaw_in = get_pilot_desired_yaw_rate_rads();

    // Threshold prevents accidental triggers from tiny stick noise
    constexpr float stick_threshold = 0.15f;
    return (fabsf(roll_in) > stick_threshold) ||
           (fabsf(pitch_in) > stick_threshold) ||
           (fabsf(yaw_in) > stick_threshold);
}

// Helper: returns true if camera path-of-least-resistance data is usable
bool ModeDroneLoad::cam_path_clear() const
{
    if (!_cam_nav.valid) {
        return false;
    }
    const uint32_t age_ms = AP_HAL::millis() - _cam_nav.last_update_ms;
    if (age_ms > 500) { // stale vision data fallback
        return false;
    }
    return _cam_nav.clearance >= 0.3f; // minimum openness threshold
}

void ModeDroneLoad::navpath_run()
{
    if (!motors->armed() || !motors->get_interlock()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: RC manual override -> Hold");
        return;
    }

    if (aruco_run()) {
        return;
    }

    // No clear path or vision stale -> turn in place to search for a better opening
    if (!cam_path_clear()) {
        _scan_started = false;
        _state = State::Scanyaw;
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    // Hold altitude (D)
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();

    // Steer toward clearest direction (rate proportional to yaw_offset_rad, clamped)
    const float yaw_rate_rads = constrain_float(1.0f * _cam_nav.yaw_offset_rad, -0.5f, 0.5f);

    // Move forward along current heading scaled by speed_scale / clearance
    const float base_speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 3.0f);
    const float scale = constrain_float(_cam_nav.speed_scale, 0.1f, 1.0f);
    const float fwd_speed_ms = base_speed_ms * scale;

    const float yaw_rad = ahrs.get_yaw_rad();
    const Vector2f vel_ne_ms(cosf(yaw_rad) * fwd_speed_ms, sinf(yaw_rad) * fwd_speed_ms);

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }
    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_rate_heading_rads(thrust_vec, yaw_rate_rads);
}

#endif // MODE_DRONELOAD_ENABLED
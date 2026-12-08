#include "Copter.h"

#if MODE_DRONELOAD_ENABLED

const AP_Param::GroupInfo ModeDroneLoad::var_info[] = {
    AP_GROUPINFO("TAKEOFF_ALT", 1, ModeDroneLoad, _takeoff_alt_m, 5.0f),
    AP_GROUPINFO("TKHLD_HDG",   2, ModeDroneLoad, takeoffhold_hdg_deg, 0.0f),
    AP_GROUPINFO("TKHLD_LEAN",  3, ModeDroneLoad, takeoffhold_lean_deg, 15.0f),
    AP_GROUPINFO("TKHLD_TIME",  4, ModeDroneLoad, takeoffhold_time_s, 2.0f),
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
    return true;
}

void ModeDroneLoad::run()
{
    switch (_state) {
    case State::Ground:
        ground_run();
        break;
    case State::Takeoff:
        takeoff_run();
        break;
    case State::Hold:
        hold_run();
        break;
    case State::Forward:
        forward_run();
        break;
    case State::Move:
        move_run();
        break;
    case State::Waypoint:
        waypoint_run();
        break;
    default:
        hold_run();
        break;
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

    make_safe_ground_handling();
}

bool ModeDroneLoad::start_takeoff()
{
    const float alt_m = g2.takeoffhold_alt_m.get();
    _state = State::Takeoff;
    copter.set_auto_armed(true);
    auto_takeoff.start_m(alt_m, false);
    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: takeoff to %.1f m", (double)alt_m);
    return true;
}

void ModeDroneLoad::takeoff_run()
{
    if (!motors->armed()) {
        _state = State::Ground;
        return;
    }

    auto_takeoff.run();

    if (auto_takeoff.complete) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: takeoff complete -> Hold");
    }
}

void ModeDroneLoad::hold_run()
{
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (aruco_run()) {
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    float target_roll_rad, target_pitch_rad;
    get_pilot_desired_lean_angles_rad(target_roll_rad, target_pitch_rad,
                                      attitude_control->lean_angle_max_rad(),
                                      attitude_control->get_althold_lean_angle_max_rad());
    const float target_yaw_rate_rads = get_pilot_desired_yaw_rate_rads();

    attitude_control->input_euler_angle_roll_pitch_euler_rate_yaw_rad(
        target_roll_rad, target_pitch_rad, target_yaw_rate_rads);

    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();
}

bool ModeDroneLoad::aruco_run()
{
    // Simulated / mock ArUco input via DLD_ARUCO:
    // 11..15 -> relative move (11=Up, 12=Down, 13=Forward, 14=Right, 15=Left) via start_move(id - 10)
    // 16     -> non-stop forward flight via State::Forward
    // 17     -> stop forward flight and return to State::Hold
    // 5      -> legacy relative move Left via start_move(5)
    // 18     -> move to waypoint
    const int8_t id = g2.DLD_ARUCO.get();
    if (id == 0) {
        return false;
    }

    // Consume the ID so it does not re-trigger on the next loop tick
    g2.DLD_ARUCO.set_and_notify(0);

    // Do not start movement states while disarmed, landed, or still taking off
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed() || _state == State::Takeoff) {
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: ignoring DLD_ARUCO %d until airborne", (int)id);
        return false;
    }

    if (id >= 11 && id <= 15) {
        const int8_t move_id = id - 10;
        if (start_move(move_id)) {
            _state = State::Move;
            return true;
        }
        return false;
    }

    if (id == 16) {
        if (!pos_control->D_is_active()) {
            pos_control->D_init_controller();
        }
        if (!pos_control->NE_is_active()) {
            pos_control->NE_init_controller();
        }
        _state = State::Forward;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: marker 16 -> continuous forward");
        return true;
    }

    if (id == 17) {
        if (!pos_control->D_is_active()) {
            pos_control->D_init_controller();
        }
        if (!pos_control->NE_is_active()) {
            pos_control->NE_init_controller();
        }
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: marker 17 -> Hold");
        return true;
    }

    if (id == 18) {
        if (start_waypoint(1.0f, 1.0f, 1.0f)) { 
            _state = State::Waypoint;
            gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: marker 18 -> Waypoint");
            return true;
            
        }
        return false;
    }

    if (start_move(id)) {
        _state = State::Move;
        return true;
    }

    return false;
}

void ModeDroneLoad::forward_run()
{
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: RC override -> Hold");
        return;
    }

    // Allow DLD_ARUCO=17 (stop) or relative move IDs to interrupt non-stop forward flight
    if (aruco_run()) {
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);
    pos_control->D_set_max_speed_accel_m(get_pilot_speed_dn_ms(), get_pilot_speed_up_ms(), get_pilot_accel_D_mss());

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();

    const float fwd_speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 3.0f);
    const float yaw_rad = ahrs.get_yaw_rad();
    const Vector2f vel_ne_ms(cosf(yaw_rad) * fwd_speed_ms, sinf(yaw_rad) * fwd_speed_ms);

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }
    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_heading_rad(thrust_vec, yaw_rad, 0.0f);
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

    // Horizontal directions, relative to the heading at the start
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
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: Manual override detected -> switching to Hold");
        _state = State::Hold;
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }

    // Distance step this loop, shortened on the last step so we don't overshoot
    const float speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 3.0f);
    const float remaining_m = _move_target_m - _move_done_m;
    const float step_m = MIN(speed_ms * G_Dt, remaining_m);
    const float rate_ms = (G_Dt > 0.0f) ? step_m / G_Dt : 0.0f;
    _move_done_m += step_m;

    if (_move_dir == MoveDir::Up || _move_dir == MoveDir::Down) {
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

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    pos_control->D_set_pos_target_from_climb_rate_ms(0.0f);
    pos_control->D_update_controller();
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

bool ModeDroneLoad::start_waypoint(float fwd_m, float right_m, float up_m)
{
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed() || _state == State::Takeoff) {
        return false;
    }

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }

    fwd_m   = constrain_float(fwd_m, -5.0f, 5.0f);
    right_m = constrain_float(right_m, -5.0f, 5.0f);
    up_m    = constrain_float(up_m, -3.0f, 3.0f);

    _wp_yaw_rad = ahrs.get_yaw_rad();
    const float c = cosf(_wp_yaw_rad);
    const float s = sinf(_wp_yaw_rad);

    _wp_total_ne_m = Vector2f(c * fwd_m - s * right_m, s * fwd_m + c * right_m);
    _wp_moved_ne_m = Vector2f(0.0f, 0.0f);

    _wp_target_up_m = up_m;
    _wp_moved_up_m = 0.0f;

    gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: test wp (%.2f, %.2f, %.2f) -> hover",
                    (double)fwd_m, (double)right_m, (double)up_m);
    return true;
}

void ModeDroneLoad::waypoint_run()
{
    if (!motors->armed() || !motors->get_interlock() || is_disarmed_or_landed()) {
        make_safe_ground_handling();
        _state = State::Ground;
        return;
    }

    if (rc_manual_override_active()) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_WARNING, "DRONELOAD: RC override -> Hold");
        return;
    }

    if (aruco_run()) {
        return;
    }

    motors->set_desired_spool_state(AP_Motors::DesiredSpoolState::THROTTLE_UNLIMITED);

    const float dt = constrain_float(G_Dt, 0.001f, 0.1f);
    const float speed_ms = constrain_float(g2.DLD_SPEED_MS.get(), 0.1f, 3.0f);

    const Vector2f rem_ne = _wp_total_ne_m - _wp_moved_ne_m;
    const float dist_rem_ne = rem_ne.length();
    Vector2f vel_ne_ms(0.0f, 0.0f);

    if (dist_rem_ne > 0.05f) {
        const float step_ne = MIN(speed_ms * dt, dist_rem_ne);
        vel_ne_ms = (rem_ne / dist_rem_ne) * (step_ne / dt);
        _wp_moved_ne_m += (rem_ne / dist_rem_ne) * step_ne;
    }

    const float rem_up = _wp_target_up_m - _wp_moved_up_m;
    float climb_up_ms = 0.0f;

    if (fabsf(rem_up) > 0.05f) {
        const float step_up = constrain_float(rem_up, -speed_ms * dt, speed_ms * dt);
        climb_up_ms = step_up / dt;
        _wp_moved_up_m += step_up;
    }

    if (!pos_control->NE_is_active()) {
        pos_control->NE_init_controller();
    }
    pos_control->set_vel_desired_NE_ms(vel_ne_ms);
    pos_control->NE_update_controller();

    if (!pos_control->D_is_active()) {
        pos_control->D_init_controller();
    }
    pos_control->D_set_pos_target_from_climb_rate_ms(climb_up_ms);
    pos_control->D_update_controller();

    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_heading_rad(thrust_vec, _wp_yaw_rad, 0.0f);

    if (dist_rem_ne <= 0.05f && fabsf(rem_up) <= 0.05f) {
        _state = State::Hold;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: waypoint reached -> Hold");
    }
}
  
#endif // MODE_DRONELOAD_ENABLED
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
    return true;
}

// void ModeDroneLoad::exit() {}     

void ModeDroneLoad::run()
{
    switch (_state) {
    case State::Ground:  ground_run();  break;
    case State::Takeoff: takeoff_run(); break;
    case State::Hold:    hold_run();    break;
    case State::Forward: forward_run(); break;
    case State::Move: move_run(); break;
    case State::Scanyaw: scanyaw_run(); break;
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

    // // Trigger: throttle stick raised 
    // if (channel_throttle->get_control_in() > 700) {
    //     start_takeoff();
    //     return;
    // }

    if (AP_HAL::millis() - _armed_since_ms > 5000) {
        start_takeoff();
        return;
    }

    make_safe_ground_handling();      // wait on the ground
}

bool ModeDroneLoad::start_takeoff()
{
    const float alt_m = g2.takeoffhold_alt_m.get();     // metres
    auto_takeoff.start_m(alt_m, false);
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

    // if (auto_takeoff.complete) {
    //     _forward_start_ms = AP_HAL::millis();
    //     _state = State::Forward;         // the target is already the takeoff altitude
    // }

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
    
    const int8_t id = g2.DLD_ARUCO.get();
    if (id != 0) {
        g2.DLD_ARUCO.set_and_notify(0);          // consume the command
        if (start_move(id)) {
            _state = State::Move;
            move_run();
            return;
        }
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
    // 1..5 -> relative move directions (Up, Down, Forward, Right, Left)
    // 9    -> "nothing found yet", turn around via Scanyaw to look for something
    const int8_t id = g2.DLD_ARUCO.get();
    if (id == 0) {
        return false;
    }

    // Consume the ID so it does not re-trigger on the next loop tick
    g2.DLD_ARUCO.set_and_notify(0);

    if (id == 9) {
        _scan_started = false;
        _state = State::Scanyaw;
        gcs().send_text(MAV_SEVERITY_INFO, "DRONELOAD: no marker found, scanning yaw");
        return true;
    }

    if (start_move(id)) {
        _scan_started = false;
        _state = State::Move;
        move_run();
        return true;
    }

    return false;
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
        horizontal_move_step(rate_ms);     // see section 4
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

    // 1. Send vel_ne_ms to the NE position controller:
    // Check AC_PosControl.h in your checkout for the exact NE velocity setter name/units
    // (e.g., NE_set_target_vel_accel_NE / NE_set_vel_desired_NE_ms or similar).
    pos_control->set_vel_desired_NE_ms(vel_ne_ms); // <-- verify exact name in AC_PosControl.h

    // 2. Run the NE controller update:
    pos_control->NE_update_controller();

    // 3. Feed thrust vector to the attitude controller, holding _move_yaw_rad:
    const Vector3f thrust_vec = pos_control->get_thrust_vector();
    attitude_control->input_thrust_vector_rate_heading_rads(thrust_vec, 0.0f); 

    // Keep vertical position/altitude loop running:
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

#endif // MODE_DRONELOAD_ENABLED
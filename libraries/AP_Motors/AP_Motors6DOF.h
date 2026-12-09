/// @file	AP_Motors6DOF.h
/// @brief	Motor control class for ROVs with direct control over 6DOF (or fewer) in movement

#pragma once

#include <AP_Common/AP_Common.h>
#include <AP_Math/AP_Math.h>        // ArduPilot Mega Vector/Matrix math Library
#include <RC_Channel/RC_Channel.h>     // RC Channel Library
#include "AP_MotorsMatrix.h"
#include "AP_MotorsTiltAlloc.h"

/// @class      AP_MotorsMatrix
class AP_Motors6DOF : public AP_MotorsMatrix {
public:

    AP_Motors6DOF(uint16_t speed_hz = AP_MOTORS_SPEED_DEFAULT) :
        AP_MotorsMatrix(speed_hz) {
        AP_Param::setup_object_defaults(this, var_info);
    };

    // Supported frame types
    typedef enum {
        SUB_FRAME_BLUEROV1,
        SUB_FRAME_VECTORED,
        SUB_FRAME_VECTORED_6DOF,
        SUB_FRAME_VECTORED_6DOF_90DEG,
        SUB_FRAME_SIMPLEROV_3,
        SUB_FRAME_SIMPLEROV_4,
        SUB_FRAME_SIMPLEROV_5,
        SUB_FRAME_CUSTOM,
        SUB_FRAME_JALPARI_TILT          // 4 tilting corner pods + bow/stern verticals, allocated each loop
    } sub_frame_t;

    // Override parent
    void setup_motors(motor_frame_class frame_class, motor_frame_type frame_type) override;

    // Override parent
    void output_min() override;

    // Map thrust input -1~1 to pwm output 1100~1900
    int16_t calc_thrust_to_pwm(float thrust_in) const;

    // output_to_motors - sends minimum values out to the motors
    void output_to_motors() override;

    void set_max_throttle(float max_throttle) { _max_throttle = max_throttle; }

    // returns a vector with roll, pitch, and yaw contributions
    Vector3f get_motor_angular_factors(int motor_number);

    // returns true if motor is enabled
    bool motor_is_enabled(int motor_number);

    bool set_reversed(int motor_number, bool reversed);

    // Jalpari tilt frame (FRAME_CONFIG 8): state for telemetry and logs, and the pilot's pod hold
    bool is_jalpari_tilt_frame() const { return (sub_frame_t)_active_frame_class == SUB_FRAME_JALPARI_TILT; }
    float get_tilt_deg(uint8_t pod) const;          // where the servo model says pod RF, RA, LF, LA is
    float get_tilt_cmd_deg(uint8_t pod) const;      // angle sent to that pod's servo
    const AP_MotorsTiltAlloc::Result &get_tilt_result() const { return _tilt_out; }
    void set_tilt_hold(bool hold);                  // true: pods go to the home pose and stay there
    bool get_tilt_hold() const { return _tilt_hold; }

    // var_info for holding Parameter information
    static const struct AP_Param::GroupInfo        var_info[];

protected:
    // return current_limit as a number from 0 ~ 1 in the range throttle_min to throttle_max
    float               get_current_limit_max_throttle() override;

    //Override MotorsMatrix method
    void add_motor_raw_6dof(int8_t motor_num, float roll_fac, float pitch_fac, float yaw_fac, float climb_fac, float forward_fac, float lat_fac, uint8_t testing_order);

    void output_armed_stabilizing() override;
    void output_armed_stabilizing_vectored();
    void output_armed_stabilizing_vectored_6dof();
    void output_armed_stabilizing_jalpari_tilt();
    void jalpari_tilt_configure();
    void jalpari_tilt_output_servos();

    // Parameters
    AP_Int8             _motor_reverse[AP_MOTORS_MAX_NUM_MOTORS];
    AP_Float            _forwardVerticalCouplingFactor;

    // Jalpari tilt frame (FRAME_CONFIG 8)
    AP_Float            _tlt_max_force[3];      // N at full forward / lateral / throttle command
    AP_Float            _tlt_max_torque[3];     // N.m at full roll / pitch / yaw command
    AP_Float            _tlt_home_deg;
    AP_Float            _tlt_limit_deg;
    AP_Float            _tlt_rate_dps;
    AP_Float            _tlt_srv_deg;
    AP_Float            _tlt_current_max;
    AP_Float            _tlt_cg[3];
    AP_Int16            _tlt_pwm_cap;
    AP_Int8             _tlt_move;
    AP_MotorsTiltAlloc  _tilt_alloc;
    AP_MotorsTiltAlloc::Result _tilt_out {};
    uint32_t            _tilt_cfg_ms = 0;
    bool                _tilt_hold = false;     // pilot button: pods held at home, whatever MOT_TLT_MOVE says

    float               _forward_factor[AP_MOTORS_MAX_NUM_MOTORS]; // each motors contribution to forward/backward
    float               _lateral_factor[AP_MOTORS_MAX_NUM_MOTORS];  // each motors contribution to lateral (left/right)

    float _max_throttle = 1.0f;
    // current limiting
    float _output_limited = 1.0f;
    float _batt_current_last = 0.0f;
};

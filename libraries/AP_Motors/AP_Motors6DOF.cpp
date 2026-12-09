/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

/*
 *       AP_Motors6DOF.cpp - ArduSub motors library
 */

#include <AP_BattMonitor/AP_BattMonitor.h>
#include <AP_HAL/AP_HAL.h>
#include <SRV_Channel/SRV_Channel.h>
#include "AP_Motors6DOF.h"

extern const AP_HAL::HAL& hal;

// parameters for the motor class
const AP_Param::GroupInfo AP_Motors6DOF::var_info[] = {
    AP_NESTEDGROUPINFO(AP_MotorsMulticopter, 0),
    // @Param: 1_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("1_DIRECTION", 1, AP_Motors6DOF, _motor_reverse[0], 1),

    // @Param: 2_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("2_DIRECTION", 2, AP_Motors6DOF, _motor_reverse[1], 1),

    // @Param: 3_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("3_DIRECTION", 3, AP_Motors6DOF, _motor_reverse[2], 1),

    // @Param: 4_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("4_DIRECTION", 4, AP_Motors6DOF, _motor_reverse[3], 1),

    // @Param: 5_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("5_DIRECTION", 5, AP_Motors6DOF, _motor_reverse[4], 1),

    // @Param: 6_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("6_DIRECTION", 6, AP_Motors6DOF, _motor_reverse[5], 1),

    // @Param: 7_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("7_DIRECTION", 7, AP_Motors6DOF, _motor_reverse[6], 1),

    // @Param: 8_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("8_DIRECTION", 8, AP_Motors6DOF, _motor_reverse[7], 1),

    // @Param: FV_CPLNG_K
    // @DisplayName: Forward/vertical to pitch decoupling factor
    // @Description: (Vectored frame only) Used to decouple pitch from forward/vertical motion. 0 to disable, 1.2 normal
    // @Range: 0.0 1.5
    // @Increment: 0.1
    // @User: Standard
    AP_GROUPINFO("FV_CPLNG_K", 9, AP_Motors6DOF, _forwardVerticalCouplingFactor, 1.0),

    // @Param: 9_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("9_DIRECTION", 10, AP_Motors6DOF, _motor_reverse[8], 1),

    // @Param: 10_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("10_DIRECTION", 11, AP_Motors6DOF, _motor_reverse[9], 1),

    // @Param: 11_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("11_DIRECTION", 12, AP_Motors6DOF, _motor_reverse[10], 1),

    // @Param: 12_DIRECTION
    // @DisplayName: Motor normal or reverse
    // @Description: Used to change motor rotation directions without changing wires
    // @Values: 1:normal,-1:reverse
    // @User: Standard
    AP_GROUPINFO("12_DIRECTION", 13, AP_Motors6DOF, _motor_reverse[11], 1),

    // @Param: TLT_FX_MAX
    // @DisplayName: Jalpari tilt frame: forward force at full command
    // @Description: (FRAME_CONFIG 8 only) Force asked of the thrust allocator at full forward command
    // @Units: N
    // @Range: 1 150
    // @User: Advanced
    AP_GROUPINFO("TLT_FX_MAX", 14, AP_Motors6DOF, _tlt_max_force[0], 66.0f),

    // @Param: TLT_FY_MAX
    // @DisplayName: Jalpari tilt frame: lateral force at full command
    // @Description: (FRAME_CONFIG 8 only) Force asked of the thrust allocator at full lateral command
    // @Units: N
    // @Range: 1 150
    // @User: Advanced
    AP_GROUPINFO("TLT_FY_MAX", 15, AP_Motors6DOF, _tlt_max_force[1], 35.0f),

    // @Param: TLT_FZ_MAX
    // @DisplayName: Jalpari tilt frame: vertical force at full command
    // @Description: (FRAME_CONFIG 8 only) Force asked of the bow and stern thrusters at full throttle command
    // @Units: N
    // @Range: 1 150
    // @User: Advanced
    AP_GROUPINFO("TLT_FZ_MAX", 16, AP_Motors6DOF, _tlt_max_force[2], 42.0f),

    // @Param: TLT_MX_MAX
    // @DisplayName: Jalpari tilt frame: roll torque at full command
    // @Description: (FRAME_CONFIG 8 only) Torque in newton-metres asked of the thrust allocator at full roll command
    // @Range: 0.1 50
    // @User: Advanced
    AP_GROUPINFO("TLT_MX_MAX", 17, AP_Motors6DOF, _tlt_max_torque[0], 9.6f),

    // @Param: TLT_MY_MAX
    // @DisplayName: Jalpari tilt frame: pitch torque at full command
    // @Description: (FRAME_CONFIG 8 only) Torque in newton-metres asked of the thrust allocator at full pitch command
    // @Range: 0.1 50
    // @User: Advanced
    AP_GROUPINFO("TLT_MY_MAX", 18, AP_Motors6DOF, _tlt_max_torque[1], 9.5f),

    // @Param: TLT_MZ_MAX
    // @DisplayName: Jalpari tilt frame: yaw torque at full command
    // @Description: (FRAME_CONFIG 8 only) Torque in newton-metres asked of the thrust allocator at full yaw command
    // @Range: 0.1 50
    // @User: Advanced
    AP_GROUPINFO("TLT_MZ_MAX", 19, AP_Motors6DOF, _tlt_max_torque[2], 19.0f),

    // @Param: TLT_HOME
    // @DisplayName: Jalpari tilt frame: pod home angle
    // @Description: (FRAME_CONFIG 8 only) Pod angle of the home pose, applied as + - + - to RF RA LF LA
    // @Units: deg
    // @Range: 0 80
    // @User: Advanced
    AP_GROUPINFO("TLT_HOME", 20, AP_Motors6DOF, _tlt_home_deg, 35.0f),

    // @Param: TLT_LIMIT
    // @DisplayName: Jalpari tilt frame: pod angle limit
    // @Description: (FRAME_CONFIG 8 only) Largest pod angle either way from flat
    // @Units: deg
    // @Range: 10 89
    // @User: Advanced
    AP_GROUPINFO("TLT_LIMIT", 21, AP_Motors6DOF, _tlt_limit_deg, 83.0f),

    // @Param: TLT_RATE
    // @DisplayName: Jalpari tilt frame: pod servo speed
    // @Description: (FRAME_CONFIG 8 only) How fast the pod servos turn. The allocator assumes the pods follow at this speed (there is no angle feedback), so do not set it faster than the servos really are
    // @Units: deg/s
    // @Range: 10 600
    // @User: Advanced
    AP_GROUPINFO("TLT_RATE", 22, AP_Motors6DOF, _tlt_rate_dps, 229.0f),

    // @Param: TLT_SRV_DEG
    // @DisplayName: Jalpari tilt frame: pod angle at servo end points
    // @Description: (FRAME_CONFIG 8 only) Pod angle at each tilt servo's SERVOn_MAX (+) and SERVOn_MIN (-). SERVOn_TRIM is the pulse for a flat pod and SERVOn_REVERSED flips a servo, so each pod is calibrated on its own output. The pod limit is never larger than this
    // @Units: deg
    // @Range: 10 135
    // @User: Advanced
    AP_GROUPINFO("TLT_SRV_DEG", 23, AP_Motors6DOF, _tlt_srv_deg, 90.0f),

    // @Param: TLT_CURR
    // @DisplayName: Jalpari tilt frame: thruster current limit
    // @Description: (FRAME_CONFIG 8 only) Estimated thruster current from the 48 V tether the allocator stays under, cutting the pilot's translation first. 0 disables
    // @Units: A
    // @Range: 0 30
    // @User: Advanced
    AP_GROUPINFO("TLT_CURR", 24, AP_Motors6DOF, _tlt_current_max, 25.0f),

    // @Param: TLT_CG_X
    // @DisplayName: Jalpari tilt frame: CG x
    // @Description: (FRAME_CONFIG 8 only) Centre of gravity, forward of the base_link origin (CAD frame)
    // @Units: m
    // @Range: -0.3 0.3
    // @User: Advanced
    AP_GROUPINFO("TLT_CG_X", 25, AP_Motors6DOF, _tlt_cg[0], 0.0589f),

    // @Param: TLT_CG_Y
    // @DisplayName: Jalpari tilt frame: CG y
    // @Description: (FRAME_CONFIG 8 only) Centre of gravity, left of the base_link origin (CAD frame)
    // @Units: m
    // @Range: -0.3 0.3
    // @User: Advanced
    AP_GROUPINFO("TLT_CG_Y", 26, AP_Motors6DOF, _tlt_cg[1], 0.0001f),

    // @Param: TLT_CG_Z
    // @DisplayName: Jalpari tilt frame: CG z
    // @Description: (FRAME_CONFIG 8 only) Centre of gravity, above the base_link origin (bottom of the skids)
    // @Units: m
    // @Range: 0 0.4
    // @User: Advanced
    AP_GROUPINFO("TLT_CG_Z", 27, AP_Motors6DOF, _tlt_cg[2], 0.1252f),

    // @Param: TLT_PWM_CAP
    // @DisplayName: Jalpari tilt frame: ESC pulse cap
    // @Description: (FRAME_CONFIG 8 only) ESC pulses stay within this of 1500 us
    // @Units: PWM
    // @Range: 25 400
    // @User: Advanced
    AP_GROUPINFO("TLT_PWM_CAP", 28, AP_Motors6DOF, _tlt_pwm_cap, 400),

    // @Param: TLT_MOVE
    // @DisplayName: Jalpari tilt frame: move pods
    // @Description: (FRAME_CONFIG 8 only) 1: pods re-aim for big lasting demands and return home. 0: pods stay at the home pose
    // @Values: 0:Pods fixed at home,1:Pods move
    // @User: Advanced
    AP_GROUPINFO("TLT_MOVE", 29, AP_Motors6DOF, _tlt_move, 1),

    AP_GROUPEND
};

void AP_Motors6DOF::setup_motors(motor_frame_class frame_class, motor_frame_type frame_type)
{
    // remove existing motors
    for (int8_t i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        remove_motor(i);
    }

    // hard coded config for supported frames
    switch ((sub_frame_t)frame_class) {
        //                 Motor #              Roll Factor     Pitch Factor    Yaw Factor      Throttle Factor     Forward Factor      Lateral Factor  Testing Order
    case SUB_FRAME_BLUEROV1:
        _frame_class_string = "BLUEROV1";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     0,              0,              -1.0f,          0,                  1.0f,               0,              1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              1.0f,           0,                  1.0f,               0,              2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     -0.5f,          0.5f,           0,              0.45f,              0,                  0,              3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     0.5f,           0.5f,           0,              0.45f,              0,                  0,              4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     0,              -1.0f,          0,              1.0f,               0,                  0,              5);
        add_motor_raw_6dof(AP_MOTORS_MOT_6,     -0.25f,         0,              0,              0,                  0,                  1.0f,           6);
        break;

    case SUB_FRAME_VECTORED_6DOF_90DEG:
        _frame_class_string = "VECTORED_6DOF_90DEG";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     1.0f,           1.0f,           0,              1.0f,               0,                  0,              1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              1.0f,           0,                  1.0f,               0,              2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     1.0f,           -1.0f,          0,              1.0f,               0,                  0,              3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     0,              0,              0,              0,                  0,                  1.0f,           4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     0,              0,              0,              0,                  0,                  1.0f,           5);
        add_motor_raw_6dof(AP_MOTORS_MOT_6,     -1.0f,          1.0f,           0,              1.0f,               0,                  0,              6);
        add_motor_raw_6dof(AP_MOTORS_MOT_7,     0,              0,              -1.0f,          0,                  1.0f,               0,              7);
        add_motor_raw_6dof(AP_MOTORS_MOT_8,     -1.0f,          -1.0f,          0,              1.0f,               0,                  0,              8);
        break;

    case SUB_FRAME_VECTORED_6DOF:
        _frame_class_string = "VECTORED_6DOF";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     0,              0,              1.0f,           0,                  -1.0f,              1.0f,           1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              -1.0f,          0,                  -1.0f,              -1.0f,          2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     0,              0,              -1.0f,          0,                  1.0f,               1.0f,           3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     0,              0,              1.0f,           0,                  1.0f,               -1.0f,          4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     1.0f,           -1.0f,          0,              -1.0f,              0,                  0,              5);
        add_motor_raw_6dof(AP_MOTORS_MOT_6,     -1.0f,          -1.0f,          0,              -1.0f,              0,                  0,              6);
        add_motor_raw_6dof(AP_MOTORS_MOT_7,     1.0f,           1.0f,           0,              -1.0f,              0,                  0,              7);
        add_motor_raw_6dof(AP_MOTORS_MOT_8,     -1.0f,          1.0f,           0,              -1.0f,              0,                  0,              8);
        break;

    case SUB_FRAME_VECTORED:
        _frame_class_string = "VECTORED";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     0,              0,              1.0f,           0,                  -1.0f,              1.0f,           1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              -1.0f,          0,                  -1.0f,              -1.0f,          2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     0,              0,              -1.0f,          0,                  1.0f,               1.0f,           3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     0,              0,              1.0f,           0,                  1.0f,               -1.0f,          4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     1.0f,           0,              0,              -1.0f,              0,                  0,              5);
        add_motor_raw_6dof(AP_MOTORS_MOT_6,     -1.0f,          0,              0,              -1.0f,              0,                  0,              6);
        break;

    case SUB_FRAME_JALPARI_TILT:
        // Thrusts and pod angles come from AP_MotorsTiltAlloc every loop (output_armed_stabilizing_jalpari_tilt).
        // This table is the home pose (+-35 deg, CG arms forward), used only by motor detection and reporting.
        // Motor order M1..M6 = RF, RA, LF, LA, bow, stern (the sim's thruster order).
        _frame_class_string = "JALPARI_TILT";
        //                 Motor #              Roll Factor     Pitch Factor    Yaw Factor      Throttle Factor     Forward Factor      Lateral Factor  Testing Order
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     -1.0f,          0,              -0.985f,        0,                  0.999f,             -0.398f,        1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     1.0f,           0,              -0.985f,        0,                  0.999f,             0.163f,         2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     1.0f,           0,              -0.985f,        0,                  -1.0f,              -1.0f,          3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     -1.0f,          0,              -0.985f,        0,                  -1.0f,              0.765f,         4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     0,              1.0f,           1.0f,           1.0f,               0.525f,             0.786f,         5);
        add_motor_raw_6dof(AP_MOTORS_MOT_6,     0,              -1.0f,          -1.0f,          0.474f,             -0.525f,            0.548f,         6);
        jalpari_tilt_configure();
        break;

    case SUB_FRAME_CUSTOM:
        // Put your custom motor setup here
        //break;

    case SUB_FRAME_SIMPLEROV_3:
        _frame_class_string = "SIMPLEROV_3";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     0,              0,              -1.0f,          0,                  1.0f,               0,              1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              1.0f,           0,                  1.0f,               0,              2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     0,              0,              0,              -1.0f,              0,                  0,              3);
        break;
    case SUB_FRAME_SIMPLEROV_4:
    case SUB_FRAME_SIMPLEROV_5:
    default:
        _frame_class_string = "DEFAULT";
        add_motor_raw_6dof(AP_MOTORS_MOT_1,     0,              0,              -1.0f,          0,                  1.0f,               0,              1);
        add_motor_raw_6dof(AP_MOTORS_MOT_2,     0,              0,              1.0f,           0,                  1.0f,               0,              2);
        add_motor_raw_6dof(AP_MOTORS_MOT_3,     1.0f,           0,              0,              -1.0f,              0,                  0,              3);
        add_motor_raw_6dof(AP_MOTORS_MOT_4,     -1.0f,          0,              0,              -1.0f,              0,                  0,              4);
        add_motor_raw_6dof(AP_MOTORS_MOT_5,     0,              0,              0,              0,                  0,                  1.0f,           5);
        break;
    }
}

void AP_Motors6DOF::add_motor_raw_6dof(int8_t motor_num, float roll_fac, float pitch_fac, float yaw_fac, float throttle_fac, float forward_fac, float lat_fac, uint8_t testing_order)
{
    //Parent takes care of enabling output and setting up masks
    add_motor_raw(motor_num, roll_fac, pitch_fac, yaw_fac, testing_order);

    //These are additional parameters for an ROV
    _throttle_factor[motor_num] = throttle_fac;
    _forward_factor[motor_num] = forward_fac;
    _lateral_factor[motor_num] = lat_fac;
}

// output_min - sends minimum values out to the motors
void AP_Motors6DOF::output_min()
{
    int8_t i;

    // set limits flags
    limit.set_rpy(true);
    limit.set_throttle(false);

    // fill the motor_out[] array for HIL use and send minimum value to each motor
    // ToDo find a field to store the minimum pwm instead of hard coding 1500
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            rc_write(i, 1500);
        }
    }
}

int16_t AP_Motors6DOF::calc_thrust_to_pwm(float thrust_in) const
{
    int16_t range_up = get_pwm_output_max() - 1500;
    int16_t range_down = 1500 - get_pwm_output_min();
    return 1500 + thrust_in * (thrust_in > 0 ? range_up : range_down);
}

void AP_Motors6DOF::output_to_motors()
{
    int8_t i;
    int16_t motor_out[AP_MOTORS_MAX_NUM_MOTORS];    // final pwm values sent to the motor

    switch (_spool_state) {
    case SpoolState::SHUT_DOWN:
        // sends minimum values out to the motors
        // set motor output based on thrust requests
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                motor_out[i] = 1500;
            }
        }
        break;
    case SpoolState::GROUND_IDLE:
        // sends output to motors when armed but not flying
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                motor_out[i] = 1500;
            }
        }
        break;
    case SpoolState::SPOOLING_UP:
    case SpoolState::THROTTLE_UNLIMITED:
    case SpoolState::SPOOLING_DOWN:
        // set motor output based on thrust requests
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                motor_out[i] = calc_thrust_to_pwm(_thrust_rpyt_out[i]);
            }
        }
        break;
    }

    // send output to each motor
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            rc_write(i, motor_out[i]);
        }
    }

    if ((sub_frame_t)_active_frame_class == SUB_FRAME_JALPARI_TILT) {
        jalpari_tilt_output_servos();
    }
}

float AP_Motors6DOF::get_current_limit_max_throttle()
{
    return 1.0f;
}

// output_armed - sends commands to the motors
// includes new scaling stability patch
// TODO pull code that is common to output_armed_not_stabilizing into helper functions
// ToDo calculate headroom for rpy to be added for stabilization during full throttle/forward/lateral commands
void AP_Motors6DOF::output_armed_stabilizing()
{
    if ((sub_frame_t)_active_frame_class == SUB_FRAME_JALPARI_TILT) {
        output_armed_stabilizing_jalpari_tilt();
    } else if ((sub_frame_t)_active_frame_class == SUB_FRAME_VECTORED) {
        output_armed_stabilizing_vectored();
    } else if ((sub_frame_t)_active_frame_class == SUB_FRAME_VECTORED_6DOF) {
        output_armed_stabilizing_vectored_6dof();
    } else {
        uint8_t i;                          // general purpose counter
        float   roll_thrust;                // roll thrust input value, +/- 1.0
        float   pitch_thrust;               // pitch thrust input value, +/- 1.0
        float   yaw_thrust;                 // yaw thrust input value, +/- 1.0
        float   throttle_thrust;            // throttle thrust input value, +/- 1.0
        float   forward_thrust;             // forward thrust input value, +/- 1.0
        float   lateral_thrust;             // lateral thrust input value, +/- 1.0

        roll_thrust = (_roll_in + _roll_in_ff);
        pitch_thrust = (_pitch_in + _pitch_in_ff);
        yaw_thrust = (_yaw_in + _yaw_in_ff);
        throttle_thrust = get_throttle_bidirectional();
        forward_thrust = _forward_in;
        lateral_thrust = _lateral_in;

        float rpy_out[AP_MOTORS_MAX_NUM_MOTORS]; // buffer so we don't have to multiply coefficients multiple times.
        float linear_out[AP_MOTORS_MAX_NUM_MOTORS]; // 3 linear DOF mix for each motor

        // initialize limits flags
        limit.set_all(false);

        // sanity check throttle is above zero and below current limited throttle
        if (throttle_thrust <= -_throttle_thrust_max) {
            throttle_thrust = -_throttle_thrust_max;
            limit.throttle_lower = true;
        }
        if (throttle_thrust >= _throttle_thrust_max) {
            throttle_thrust = _throttle_thrust_max;
            limit.throttle_upper = true;
        }

        // calculate roll, pitch and yaw for each motor
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                rpy_out[i] = roll_thrust * _roll_factor[i] +
                             pitch_thrust * _pitch_factor[i] +
                             yaw_thrust * _yaw_factor[i];

            }
        }

        // calculate linear command for each motor
        // linear factors should be 0.0 or 1.0 for now
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                linear_out[i] = throttle_thrust * _throttle_factor[i] +
                                forward_thrust * _forward_factor[i] +
                                lateral_thrust * _lateral_factor[i];
            }
        }

        // Calculate final output for each motor
        for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
            if (motor_enabled[i]) {
                _thrust_rpyt_out[i] = constrain_float(_motor_reverse[i]*(rpy_out[i] + linear_out[i]),-1.0f,1.0f);
            }
        }
    }

#if AP_BATTERY_ENABLED
    const AP_BattMonitor &battery = AP::battery();

	// Current limiting
    float _batt_current;
    if (_batt_current_max <= 0.0f || !battery.current_amps(_batt_current)) {
        return;
    }

    float _batt_current_delta = _batt_current - _batt_current_last;

    float _current_change_rate = _batt_current_delta / _dt_s;

    float predicted_current = _batt_current + (_current_change_rate * _dt_s * 5);

    float batt_current_ratio = _batt_current / _batt_current_max;

    float predicted_current_ratio = predicted_current / _batt_current_max;
    _batt_current_last = _batt_current;

    if (predicted_current > _batt_current_max * 1.5f) {
        batt_current_ratio = 2.5f;
    } else if (_batt_current < _batt_current_max && predicted_current > _batt_current_max) {
        batt_current_ratio = predicted_current_ratio;
    }
    _output_limited += (_dt_s / (_dt_s + _batt_current_time_constant)) * (1 - batt_current_ratio);
#endif

    _output_limited = constrain_float(_output_limited, 0.0f, 1.0f);

    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            _thrust_rpyt_out[i] *= _output_limited;
        }
    }
}

// output_armed - sends commands to the motors
// includes new scaling stability patch
// TODO pull code that is common to output_armed_not_stabilizing into helper functions
// ToDo calculate headroom for rpy to be added for stabilization during full throttle/forward/lateral commands
void AP_Motors6DOF::output_armed_stabilizing_vectored()
{
    uint8_t i;                          // general purpose counter
    float   roll_thrust;                // roll thrust input value, +/- 1.0
    float   pitch_thrust;               // pitch thrust input value, +/- 1.0
    float   yaw_thrust;                 // yaw thrust input value, +/- 1.0
    float   throttle_thrust;            // throttle thrust input value, +/- 1.0
    float   forward_thrust;             // forward thrust input value, +/- 1.0
    float   lateral_thrust;             // lateral thrust input value, +/- 1.0

    roll_thrust = (_roll_in + _roll_in_ff);
    pitch_thrust = (_pitch_in + _pitch_in_ff);
    yaw_thrust = (_yaw_in + _yaw_in_ff);
    throttle_thrust = get_throttle_bidirectional();
    forward_thrust = _forward_in;
    lateral_thrust = _lateral_in;

    float rpy_out[AP_MOTORS_MAX_NUM_MOTORS]; // buffer so we don't have to multiply coefficients multiple times.
    float linear_out[AP_MOTORS_MAX_NUM_MOTORS]; // 3 linear DOF mix for each motor

    // initialize limits flags
    limit.set_all(false);

    // sanity check throttle is above zero and below current limited throttle
    if (throttle_thrust <= -_throttle_thrust_max) {
        throttle_thrust = -_throttle_thrust_max;
        limit.throttle_lower = true;
    }

    if (throttle_thrust >= _throttle_thrust_max) {
        throttle_thrust = _throttle_thrust_max;
        limit.throttle_upper = true;
    }

    // calculate roll, pitch and yaw for each motor
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            rpy_out[i] = roll_thrust * _roll_factor[i] +
                         pitch_thrust * _pitch_factor[i] +
                         yaw_thrust * _yaw_factor[i];
        }
    }

    float forward_coupling_limit = 1-_forwardVerticalCouplingFactor*float(fabsf(throttle_thrust));
    if (forward_coupling_limit < 0) {
        forward_coupling_limit = 0;
    }
    int8_t forward_coupling_direction[] = {-1,-1,1,1,0,0,0,0,0,0,0,0};

    // calculate linear command for each motor
    // linear factors should be 0.0 or 1.0 for now
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {

            float forward_thrust_limited = forward_thrust;

            // The following statements decouple forward/vertical hydrodynamic coupling on
            // vectored ROVs. This is done by limiting the maximum output of the "rear" vectored
            // thruster (where "rear" depends on direction of travel).
            if (!is_zero(forward_thrust_limited)) {
                if ((forward_thrust < 0) == (forward_coupling_direction[i] < 0) && forward_coupling_direction[i] != 0) {
                    forward_thrust_limited = constrain_float(forward_thrust, -forward_coupling_limit, forward_coupling_limit);
                }
            }

            linear_out[i] = throttle_thrust * _throttle_factor[i] +
                            forward_thrust_limited * _forward_factor[i] +
                            lateral_thrust * _lateral_factor[i];
        }
    }

    // Calculate final output for each motor
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            _thrust_rpyt_out[i] = constrain_float(_motor_reverse[i]*(rpy_out[i] + linear_out[i]), -1.0f, 1.0f);
        }
    }
}

// Band Aid fix for motor normalization issues.
// TODO: find a global solution for managing saturation that works for all vehicles
void AP_Motors6DOF::output_armed_stabilizing_vectored_6dof()
{
    uint8_t i;                          // general purpose counter
    float   roll_thrust;                // roll thrust input value, +/- 1.0
    float   pitch_thrust;               // pitch thrust input value, +/- 1.0
    float   yaw_thrust;                 // yaw thrust input value, +/- 1.0
    float   throttle_thrust;            // throttle thrust input value, +/- 1.0
    float   forward_thrust;             // forward thrust input value, +/- 1.0
    float   lateral_thrust;             // lateral thrust input value, +/- 1.0

    roll_thrust = (_roll_in + _roll_in_ff);
    pitch_thrust = (_pitch_in + _pitch_in_ff);
    yaw_thrust = (_yaw_in + _yaw_in_ff);
    throttle_thrust = get_throttle_bidirectional();
    forward_thrust = _forward_in;
    lateral_thrust = _lateral_in;

    float rpt_out[AP_MOTORS_MAX_NUM_MOTORS]; // buffer so we don't have to multiply coefficients multiple times.
    float yfl_out[AP_MOTORS_MAX_NUM_MOTORS]; // 3 linear DOF mix for each motor
    float rpt_max;
    float yfl_max;

    // initialize limits flags
    limit.set_all(false);

    // sanity check throttle is above zero and below current limited throttle
    if (throttle_thrust <= -_throttle_thrust_max) {
        throttle_thrust = -_throttle_thrust_max;
        limit.throttle_lower = true;
    }

    if (throttle_thrust >= _throttle_thrust_max) {
        throttle_thrust = _throttle_thrust_max;
        limit.throttle_upper = true;
    }

    throttle_thrust = constrain_float(throttle_thrust, -1.0f, _max_throttle);

    // calculate roll, pitch and Throttle for each motor (only used by vertical thrusters)
    rpt_max = 1; //Initialized to 1 so that normalization will only occur if value is saturated
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            rpt_out[i] = roll_thrust * _roll_factor[i] +
                         pitch_thrust * _pitch_factor[i] +
                         throttle_thrust * _throttle_factor[i];
            if (fabsf(rpt_out[i]) > rpt_max) {
                rpt_max = fabsf(rpt_out[i]);
            }
        }
    }

    // calculate linear/yaw command for each motor (only used for translational thrusters)
    // linear factors should be 0.0 or 1.0 for now
    yfl_max = 1; //Initialized to 1 so that normalization will only occur if value is saturated
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            yfl_out[i] = yaw_thrust * _yaw_factor[i] +
                         forward_thrust * _forward_factor[i] +
                         lateral_thrust * _lateral_factor[i];
            if (fabsf(yfl_out[i]) > yfl_max) {
                yfl_max = fabsf(yfl_out[i]);
            }
        }
    }

    // Calculate final output for each motor and normalize if necessary
    for (i=0; i<AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (motor_enabled[i]) {
            _thrust_rpyt_out[i] = constrain_float(_motor_reverse[i]*(rpt_out[i]/rpt_max + yfl_out[i]/yfl_max),-1.0f,1.0f);
        }
    }
}

Vector3f AP_Motors6DOF::get_motor_angular_factors(int motor_number) {
     if (motor_number < 0 || motor_number >= AP_MOTORS_MAX_NUM_MOTORS) {
        return Vector3f(0,0,0);
    }
    return Vector3f(_roll_factor[motor_number], _pitch_factor[motor_number], _yaw_factor[motor_number]);
}

bool AP_Motors6DOF::motor_is_enabled(int motor_number) {
    if (motor_number < 0 || motor_number >= AP_MOTORS_MAX_NUM_MOTORS) {
        return false;
    }
    return motor_enabled[motor_number];
}

bool AP_Motors6DOF::set_reversed(int motor_number, bool reversed) {
    if (motor_number < 0 || motor_number >= AP_MOTORS_MAX_NUM_MOTORS) {
        return false;
    }
    if (reversed) {
        _motor_reverse[motor_number].set_and_save(-1);
    } else {
        _motor_reverse[motor_number].set_and_save(1);
    }
    return true;
}

// pods: RF -> tiltMotorRight, RA -> tiltMotorRearRight, LF -> tiltMotorLeft, LA -> tiltMotorRearLeft
static const SRV_Channel::Function jalpari_tilt_fn[AP_MotorsTiltAlloc::NUM_PODS] = {
    SRV_Channel::k_tiltMotorRight,
    SRV_Channel::k_tiltMotorRearRight,
    SRV_Channel::k_tiltMotorLeft,
    SRV_Channel::k_tiltMotorRearLeft,
};

void AP_Motors6DOF::jalpari_tilt_configure()
{
    AP_MotorsTiltAlloc::Config c;
    for (uint8_t i = 0; i < 3; i++) {
        c.cg[i] = _tlt_cg[i];
    }
    // the pods can't be asked past the angle their servos are calibrated to
    const float srv_deg = constrain_float(_tlt_srv_deg, 10.0f, 135.0f);
    for (uint8_t k = 0; k < AP_MotorsTiltAlloc::NUM_PODS; k++) {
        SRV_Channels::set_angle(jalpari_tilt_fn[k], uint16_t(srv_deg * 100.0f));
    }
    c.tilt_max = radians(MIN(constrain_float(_tlt_limit_deg, 10.0f, 89.0f), srv_deg));
    c.tilt_rate = radians(MAX(_tlt_rate_dps.get(), 1.0f));
    c.home_rad = radians(constrain_float(_tlt_home_deg, 0.0f, degrees(c.tilt_max)));
    c.current_limit_48v = MAX(_tlt_current_max.get(), 0.0f);
    c.cap_us = constrain_float(_tlt_pwm_cap.get(), 25, 400);
    c.move_pods = (_tlt_move != 0) && !_tilt_hold;
    _tilt_alloc.configure(c);
    _tilt_cfg_ms = AP_HAL::millis();
}

void AP_Motors6DOF::set_tilt_hold(bool hold)
{
    if (hold == _tilt_hold) {
        return;
    }
    _tilt_hold = hold;
    if (is_jalpari_tilt_frame()) {
        // takes effect now rather than at the next once-a-second parameter check
        jalpari_tilt_configure();
    }
}

float AP_Motors6DOF::get_tilt_deg(uint8_t pod) const
{
    if (pod >= AP_MotorsTiltAlloc::NUM_PODS) {
        return 0.0f;
    }
    return degrees(_tilt_alloc.pod_model()[pod]);
}

float AP_Motors6DOF::get_tilt_cmd_deg(uint8_t pod) const
{
    if (pod >= AP_MotorsTiltAlloc::NUM_PODS) {
        return 0.0f;
    }
    return degrees(_tilt_out.tilt_cmd[pod]);
}

// Jalpari tilt frame: ArduSub's commands (normalised, body NED) become a wanted force / torque in newtons
// (body REP-103: x forward, y left, z up), which AP_MotorsTiltAlloc turns into 6 thrusts and 4 pod angles.
// Priority: roll / pitch first, then yaw, then the pilot's translation; up / down on bow + stern only.
void AP_Motors6DOF::output_armed_stabilizing_jalpari_tilt()
{
    // pick up parameter changes (cheap, once a second)
    if (AP_HAL::millis() - _tilt_cfg_ms > 1000) {
        jalpari_tilt_configure();
    }
    const float dt = constrain_float(_dt_s, 0.0005f, 0.05f);

    limit.set_all(false);

    if (_spool_state == SpoolState::SHUT_DOWN || _spool_state == SpoolState::GROUND_IDLE) {
        _tilt_alloc.park(dt, _tilt_out);
        for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
            _thrust_rpyt_out[i] = 0.0f;
        }
        return;
    }

    float throttle_thrust = get_throttle_bidirectional();
    if (throttle_thrust <= -_throttle_thrust_max) {
        throttle_thrust = -_throttle_thrust_max;
        limit.throttle_lower = true;
    }
    if (throttle_thrust >= _throttle_thrust_max) {
        throttle_thrust = _throttle_thrust_max;
        limit.throttle_upper = true;
    }
    const float roll_thrust = _roll_in + _roll_in_ff;
    const float pitch_thrust = _pitch_in + _pitch_in_ff;
    const float yaw_thrust = _yaw_in + _yaw_in_ff;

    // NED -> REP-103: y and z flip, so lateral, pitch and yaw change sign; throttle (+ = up) does not
    const float level[6] = {0, 0, 0, roll_thrust * _tlt_max_torque[0], -pitch_thrust * _tlt_max_torque[1], 0};
    const float hold[6] = {0, 0, throttle_thrust * _tlt_max_force[2], 0, 0, -yaw_thrust * _tlt_max_torque[2]};
    const float drive[6] = {_forward_in * _tlt_max_force[0], -_lateral_in * _tlt_max_force[1], 0, 0, 0, 0};

    _tilt_alloc.allocate(level, hold, drive, dt, _tilt_out);

    if (_tilt_out.level_scale < 0.999f) {
        limit.roll = true;
        limit.pitch = true;
    }
    if (_tilt_out.hold_scale < 0.999f) {
        limit.yaw = true;
    }
    if (_tilt_out.heave_scale < 0.999f) {
        if (throttle_thrust > 0) {
            limit.throttle_upper = true;
        } else {
            limit.throttle_lower = true;
        }
    }

    // T200 model pulse offset -> the -1..1 thrust that calc_thrust_to_pwm() maps back to that pulse
    const float range_up = MAX(get_pwm_output_max() - 1500, 1);
    const float range_down = MAX(1500 - get_pwm_output_min(), 1);
    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
        if (!motor_enabled[i]) {
            continue;
        }
        if (i >= AP_MotorsTiltAlloc::NUM_THRUSTERS) {
            _thrust_rpyt_out[i] = 0.0f;
            continue;
        }
        const float d = _motor_reverse[i] * _tilt_out.pwm_offset_us[i];
        _thrust_rpyt_out[i] = constrain_float(d / (d > 0 ? range_up : range_down), -1.0f, 1.0f);
    }
}

// pod angle -> each tilt servo's own SERVOn_TRIM (flat) / MIN / MAX / REVERSED
void AP_Motors6DOF::jalpari_tilt_output_servos()
{
    for (uint8_t k = 0; k < AP_MotorsTiltAlloc::NUM_PODS; k++) {
        SRV_Channels::set_output_scaled(jalpari_tilt_fn[k], degrees(_tilt_out.tilt_cmd[k]) * 100.0f);
    }
}

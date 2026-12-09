#include "Sub.h"

/*
  Jalpari tilt frame (FRAME_CONFIG 8) telemetry and logging.

  To QGC, 5 Hz, as MAVLink NAMED_VALUE_FLOAT (QGC: Analyze Tools > MAVLink Inspector, plot them there):
    TLT1..TLT4   pod angle now (servo model), deg, pods RF RA LF LA. 0 = flat, + = thrust tipped up
    TLTC1..TLTC4 pod angle sent to the servo, deg (differs from TLTn while the servo is turning)
    THR1..THR6   thrust asked of RF RA LF LA bow stern, N
    TLTLOAD      worst thruster load, 0..1 (1 = a thruster at its limit)
    TLTCURR      estimated thruster current from the 48 V tether, A
    TLTHOLD      1 = pilot is holding the pods at home (joystick custom_1)
  Raw PWMs are in SERVO_OUTPUT_RAW (SERVO1-6 ESCs, SERVO9-12 tilt servos).

  To the onboard log, 10 Hz: JTLA (pod angles) and JTLT (thrusts and limits).
 */

void Sub::jalpari_tilt_telemetry()
{
    if (!motors.is_jalpari_tilt_frame()) {
        return;
    }
    static const char *const tilt_names[] = {"TLT1", "TLT2", "TLT3", "TLT4"};
    static const char *const cmd_names[] = {"TLTC1", "TLTC2", "TLTC3", "TLTC4"};
    static const char *const thrust_names[] = {"THR1", "THR2", "THR3", "THR4", "THR5", "THR6"};
    const AP_MotorsTiltAlloc::Result &r = motors.get_tilt_result();

    for (uint8_t k = 0; k < AP_MotorsTiltAlloc::NUM_PODS; k++) {
        gcs().send_named_float(tilt_names[k], motors.get_tilt_deg(k));
        gcs().send_named_float(cmd_names[k], motors.get_tilt_cmd_deg(k));
    }
    for (uint8_t i = 0; i < AP_MotorsTiltAlloc::NUM_THRUSTERS; i++) {
        gcs().send_named_float(thrust_names[i], r.thrust[i]);
    }
    gcs().send_named_float("TLTLOAD", r.load);
    gcs().send_named_float("TLTCURR", r.current_48v);
    gcs().send_named_float("TLTHOLD", motors.get_tilt_hold() ? 1.0f : 0.0f);
}

void Sub::jalpari_tilt_log()
{
#if HAL_LOGGING_ENABLED
    if (!motors.is_jalpari_tilt_frame() || !should_log(MASK_LOG_MOTBATT)) {
        return;
    }
    const AP_MotorsTiltAlloc::Result &r = motors.get_tilt_result();

    // @LoggerMessage: JTLA
    // @Description: Jalpari tilt frame: pod angles
    // @Field: TimeUS: Time since system startup
    // @Field: A1: pod RF angle (servo model)
    // @Field: A2: pod RA angle (servo model)
    // @Field: A3: pod LF angle (servo model)
    // @Field: A4: pod LA angle (servo model)
    // @Field: C1: pod RF angle sent to the servo
    // @Field: C2: pod RA angle sent to the servo
    // @Field: C3: pod LF angle sent to the servo
    // @Field: C4: pod LA angle sent to the servo
    // @Field: H: 1 = pilot holding the pods at home
    AP::logger().WriteStreaming("JTLA", "TimeUS,A1,A2,A3,A4,C1,C2,C3,C4,H",
                                "sdddddddd-", "F00000000-", "QffffffffB",
                                AP_HAL::micros64(),
                                motors.get_tilt_deg(0), motors.get_tilt_deg(1),
                                motors.get_tilt_deg(2), motors.get_tilt_deg(3),
                                motors.get_tilt_cmd_deg(0), motors.get_tilt_cmd_deg(1),
                                motors.get_tilt_cmd_deg(2), motors.get_tilt_cmd_deg(3),
                                (uint8_t)motors.get_tilt_hold());

    // @LoggerMessage: JTLT
    // @Description: Jalpari tilt frame: thrusts and limits
    // @Field: TimeUS: Time since system startup
    // @Field: T1: thrust asked of RF, N
    // @Field: T2: thrust asked of RA, N
    // @Field: T3: thrust asked of LF, N
    // @Field: T4: thrust asked of LA, N
    // @Field: T5: thrust asked of bow, N
    // @Field: T6: thrust asked of stern, N
    // @Field: Load: worst thruster load, 1 = at its limit
    // @Field: Curr: estimated thruster current from the 48 V tether
    // @Field: LS: share of the roll / pitch demand that fitted
    // @Field: HS: share of the depth / heading demand that fitted
    // @Field: DS: share of the pilot's translation that fitted
    AP::logger().WriteStreaming("JTLT", "TimeUS,T1,T2,T3,T4,T5,T6,Load,Curr,LS,HS,DS",
                                "s------A----", "F------0----", "Qfffffffffff",
                                AP_HAL::micros64(),
                                r.thrust[0], r.thrust[1], r.thrust[2],
                                r.thrust[3], r.thrust[4], r.thrust[5],
                                r.load, r.current_48v,
                                r.level_scale, r.hold_scale, r.drive_scale);
#endif
}

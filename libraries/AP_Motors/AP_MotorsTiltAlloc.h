/// @file   AP_MotorsTiltAlloc.h
/// @brief  Thrust allocation for the Jalpari ROV (4 tilting corner T200 pods + bow and stern verticals).
///
/// C++ port of the vectored allocator in the team's Stonefish sim (MATE27 repo, branch whydidkatttapakillbahubali,
/// jalpari_sim/jalpari_sim/vectored/allocator.py, geometry.py, t200.py). ArduSub's own holds produce the wanted
/// force/torque; this class turns it into 6 thrusts and 4 pod angles:
///   * thrusts t = B(theta)^-1 w for the pods where they are, in priority order level > hold > drive, each part
///     scaled to fit the T200 limits, then the 48 V current limit (lowest priority cut first)
///   * up/down force made by bow + stern only, split so it does not pitch the ROV
///   * pod angles follow the lasting demand: still while the thrusters are not busy, gradient steps on a
///     "worst thruster load" cost while busy, the least-effort extended solution when the steps get stuck,
///     and back to the home pose (+-35 deg, + - + -) after a quiet spell
/// No ArduPilot dependencies, so it can be unit tested on a laptop against the Python original.
///
/// Body frame REP-103 (x forward, y left, z up) about the CG, metres, newtons.
/// Thruster order: RF, RA, LF, LA, bow, stern. Pod order: RF, RA, LF, LA.

#pragma once

#include <stdint.h>

class AP_MotorsTiltAlloc {
public:
    static constexpr uint8_t NUM_THRUSTERS = 6;
    static constexpr uint8_t NUM_PODS = 4;

    struct Config {
        float cg[3] {0.0589f, 0.0001f, 0.1252f};   // m, base_link frame (ICD V-5, rev G.14, arms forward)
        float tilt_max = 1.45f;                     // rad, pod limit
        float tilt_rate = 4.0f;                     // rad/s, servo speed
        float home_rad = 0.6108652f;                // 35 deg
        float home_weight = 0.02f;
        float filter_s = 0.5f;                      // pilot part of the pod demand
        float level_filter_s = 1.5f;                // holds' part of the pod demand
        float min_gain_per_s = 0.1f;
        float move_above = 0.55f;                   // pods re-aim only while a thruster is this busy
        float home_below = 0.15f;
        float home_after_s = 3.0f;
        float current_limit_48v = 25.0f;            // A, 0 = off
        float rail_v = 12.0f;
        float dcdc_eff = 0.9f;
        float cond_max = 1.0e4f;
        float fwd_n = 3.71f * 9.81f;                // T200 at 12 V
        float rev_n = 2.92f * 9.81f;
        float i_fwd_a = 17.0f;
        float i_rev_a = 13.5f;
        float cap_us = 400.0f;                      // PWM cap, us from 1500
        float rotor_tau = 0.08f;                    // T200 spin-up, s
        float lead_gain = 0.0f;                     // spin-up lead, 0 = off
        float lead_filter_s = 0.04f;
        bool move_pods = true;                      // false: pods stay at the home pose
    };

    struct Result {
        float thrust[NUM_THRUSTERS];        // N wanted from each thruster (after the spin-up lead)
        float pwm_offset_us[NUM_THRUSTERS]; // ESC pulse minus 1500, us (T200 model, inside the cap)
        float tilt_cmd[NUM_PODS];           // rad, pod angles to send the servos
        float level_scale;                  // share of each priority level that fitted (1 = all)
        float hold_scale;
        float drive_scale;
        float heave_scale;
        float load;                         // worst |thrust| / limit
        float current_48v;                  // A, estimate
        bool limited_thrust;
        bool limited_power;
    };

    AP_MotorsTiltAlloc() { configure(Config()); }

    // (re)load settings; keeps the pod state
    void configure(const Config &cfg);

    // level, hold, drive: [Fx Fy Fz Mx My Mz] (N, N.m, body REP-103 about the CG), in priority order
    void allocate(const float level[6], const float hold[6], const float drive[6], float dt, Result &out);

    // disarmed: no thrust, pods eased home
    void park(float dt, Result &out);

    // ---- building blocks (public for tests) ----
    void B(const float theta[NUM_PODS], float out[6][NUM_THRUSTERS]) const;
    float cost(const float theta[NUM_PODS], const float w[6]) const;
    float sigma_min_weighted(const float theta[NUM_PODS]) const;
    void ideal_angles(const float w[6], const float current[NUM_PODS], float out[NUM_PODS]) const;
    float pwm_offset_us(float thrust_n) const;
    float current_for_thrust(float thrust_n) const;
    const float *pod_model() const { return _tilt_model; }
    const float *pod_cmd() const { return _tilt_cmd; }
    float max_fwd_n() const { return _max_fwd_n; }
    float max_rev_n() const { return _max_rev_n; }

private:
    Config _cfg;
    float _p_corner[NUM_PODS][3];       // pod pivot - CG
    float _a[NUM_PODS][3];              // thrust axis at theta = 0
    float _b[NUM_PODS][3];              // r x a (straight up)
    float _p_fixed[2][3];               // bow, stern - CG
    float _home[NUM_PODS];
    float _P_ext[2 * NUM_PODS + 2][6];  // least-effort pseudo-inverse of the extended matrix
    float _max_fwd_n, _max_rev_n;

    float _tilt_cmd[NUM_PODS];
    float _tilt_model[NUM_PODS];
    float _demand[6], _demand_hold[6], _demand_drive[6];
    float _heading_for[NUM_PODS];
    bool _heading_active = false;
    float _quiet_s = 0.0f;
    float _x_prev[NUM_THRUSTERS];
    float _dx[NUM_THRUSTERS];
    bool _have_x_prev = false;
    bool _initialised = false;

    void solve_op(const float theta[NUM_PODS], float S[NUM_THRUSTERS][6]) const;
    float load_of(const float t[NUM_THRUSTERS]) const;
    float max_scale(const float t[NUM_THRUSTERS], const float base[NUM_THRUSTERS]) const;
    float current_48v(const float t[NUM_THRUSTERS]) const;
    void heave_thrusts(float fz, const float theta[NUM_PODS], float t[NUM_THRUSTERS]) const;
    bool path_is_safe(const float a[NUM_PODS], const float b[NUM_PODS]) const;

    // pod angles are updated at POD_PERIOD_S (the sim's 50 Hz), with each update's work spread over the
    // main-loop calls inside that period so no single loop pays for all of it
    static constexpr float POD_PERIOD_S = 0.02f;
    static constexpr uint8_t POD_PHASES = 8;
    void pods_tick(const float tau_total[6], const float tau_drive[6], float dt);
    bool pod_phase();                   // runs the next phase; true when this update is finished
    void pods_apply(const float target[NUM_PODS], float step);
    float _pod_acc_dt = 0.0f;
    bool _pod_active = false;
    uint8_t _pod_phase = 0;
    float _pod_dt = 0.0f;               // dt of the update in progress
    float _pod_tau_total[6], _pod_tau_drive[6];
    float _pod_th[NUM_PODS], _pod_grad[NUM_PODS], _pod_ideal[NUM_PODS];
    float _pod_J0 = 0.0f;
    void lead(float t[NUM_THRUSTERS], float dt);
    void advance_model(float dt);
};

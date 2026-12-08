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

#include "AP_MotorsTiltAlloc.h"

#include <math.h>
#include <string.h>

namespace {

constexpr float PI_F = 3.14159265f;
constexpr int N = AP_MotorsTiltAlloc::NUM_THRUSTERS;
constexpr int NP = AP_MotorsTiltAlloc::NUM_PODS;
constexpr int NE = 2 * NP + 2;              // extended matrix columns

// rev G.14 geometry (jalpari-2027-context models/sim-revG14/jalpari_params.json), base_link frame, REP-103
constexpr float POD_PIVOT[NP][3] = {        // tilt joint origins: RF RA LF LA
    { 0.146f, -0.146f, 0.200f},
    {-0.146f, -0.146f, 0.200f},
    { 0.146f,  0.146f, 0.200f},
    {-0.146f,  0.146f, 0.200f},
};
constexpr float POD_AXIS[NP][3] = {         // thrust axis at pod angle 0 (flat, 45 deg to the hull)
    { 0.70710678f,  0.70710678f, 0.0f},
    { 0.70710678f, -0.70710678f, 0.0f},
    {-0.70710678f,  0.70710678f, 0.0f},
    {-0.70710678f, -0.70710678f, 0.0f},
};
constexpr float POD_JOINT[NP][3] = {        // tilt joint axis (out of the corner)
    { 0.70710678f, -0.70710678f, 0.0f},
    {-0.70710678f, -0.70710678f, 0.0f},
    { 0.70710678f,  0.70710678f, 0.0f},
    {-0.70710678f,  0.70710678f, 0.0f},
};
constexpr float FIXED_POS[2][3] = {         // bow, stern (push +z)
    { 0.165f, 0.0f, 0.2245f},
    {-0.165f, 0.0f, 0.2245f},
};
constexpr int HOME_PATTERN[NP] = {1, -1, 1, -1};

constexpr float NEUTRAL_DEADBAND_US = 25.0f;
constexpr float FULL_US = 400.0f;

// forces and torques on one scale for the pose checks (1/30 N, 1/3 N.m)
constexpr float W_DIAG[6] = {1.0f / 30.0f, 1.0f / 30.0f, 1.0f / 30.0f, 1.0f / 3.0f, 1.0f / 3.0f, 1.0f / 3.0f};
constexpr float SIGMA_SAFE = 0.008f;

void cross(const float a[3], const float b[3], float out[3])
{
    out[0] = a[1] * b[2] - a[2] * b[1];
    out[1] = a[2] * b[0] - a[0] * b[2];
    out[2] = a[0] * b[1] - a[1] * b[0];
}

// column of the wrench matrix for a unit thrust along d at p
void wrench_col(const float p[3], const float d[3], float col[6])
{
    col[0] = d[0];
    col[1] = d[1];
    col[2] = d[2];
    cross(p, d, &col[3]);
}

float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

// Gauss-Jordan inverse with partial pivoting; false if singular
bool inv6(const float A[6][6], float out[6][6])
{
    float m[6][12];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            m[i][j] = A[i][j];
            m[i][j + 6] = (i == j) ? 1.0f : 0.0f;
        }
    }
    for (int c = 0; c < 6; c++) {
        int piv = c;
        for (int r = c + 1; r < 6; r++) {
            if (fabsf(m[r][c]) > fabsf(m[piv][c])) {
                piv = r;
            }
        }
        if (fabsf(m[piv][c]) < 1.0e-12f) {
            return false;
        }
        if (piv != c) {
            for (int j = 0; j < 12; j++) {
                const float tmp = m[c][j];
                m[c][j] = m[piv][j];
                m[piv][j] = tmp;
            }
        }
        const float inv_p = 1.0f / m[c][c];
        for (int j = 0; j < 12; j++) {
            m[c][j] *= inv_p;
        }
        for (int r = 0; r < 6; r++) {
            if (r == c) {
                continue;
            }
            const float f = m[r][c];
            if (fabsf(f) > 0.0f) {
                for (int j = 0; j < 12; j++) {
                    m[r][j] -= f * m[c][j];
                }
            }
        }
    }
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            out[i][j] = m[i][j + 6];
        }
    }
    return true;
}

// eigenvalues of a symmetric 6x6 (cyclic Jacobi)
void sym_eig6(const float S[6][6], float eig[6])
{
    float a[6][6];
    memcpy(a, S, sizeof(a));
    float diag2 = 0.0f;
    for (int p = 0; p < 6; p++) {
        diag2 += a[p][p] * a[p][p];
    }
    for (int sweep = 0; sweep < 10; sweep++) {
        float off = 0.0f;
        for (int p = 0; p < 6; p++) {
            for (int q = p + 1; q < 6; q++) {
                off += a[p][q] * a[p][q];
            }
        }
        // relative test: an absolute one never passes in single precision and runs every sweep
        if (off <= 1.0e-12f * diag2) {
            break;
        }
        for (int p = 0; p < 6; p++) {
            for (int q = p + 1; q < 6; q++) {
                if (fabsf(a[p][q]) < 1.0e-12f) {
                    continue;
                }
                const float theta = 0.5f * (a[q][q] - a[p][p]) / a[p][q];
                const float t = (theta >= 0.0f ? 1.0f : -1.0f) / (fabsf(theta) + sqrtf(theta * theta + 1.0f));
                const float c = 1.0f / sqrtf(t * t + 1.0f);
                const float s = t * c;
                for (int k = 0; k < 6; k++) {
                    const float akp = a[k][p];
                    const float akq = a[k][q];
                    a[k][p] = c * akp - s * akq;
                    a[k][q] = s * akp + c * akq;
                }
                for (int k = 0; k < 6; k++) {
                    const float apk = a[p][k];
                    const float aqk = a[q][k];
                    a[p][k] = c * apk - s * aqk;
                    a[q][k] = s * apk + c * aqk;
                }
            }
        }
    }
    for (int i = 0; i < 6; i++) {
        eig[i] = a[i][i];
    }
}

// smallest and largest singular values of a 6x6
void sv_range(const float M[6][6], float &smin, float &smax)
{
    float MtM[6][6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.0f;
            for (int k = 0; k < 6; k++) {
                s += M[k][i] * M[k][j];
            }
            MtM[i][j] = s;
        }
    }
    float e[6];
    sym_eig6(MtM, e);
    float lo = e[0], hi = e[0];
    for (int i = 1; i < 6; i++) {
        lo = e[i] < lo ? e[i] : lo;
        hi = e[i] > hi ? e[i] : hi;
    }
    smin = sqrtf(lo > 0.0f ? lo : 0.0f);
    smax = sqrtf(hi > 0.0f ? hi : 0.0f);
}

void matvec(const float M[N][6], const float v[6], float out[N])
{
    for (int i = 0; i < N; i++) {
        float s = 0.0f;
        for (int j = 0; j < 6; j++) {
            s += M[i][j] * v[j];
        }
        out[i] = s;
    }
}

} // namespace

void AP_MotorsTiltAlloc::configure(const Config &cfg)
{
    _cfg = cfg;

    // T200 limits inside the PWM cap
    const float cap = clampf(_cfg.cap_us, NEUTRAL_DEADBAND_US, FULL_US);
    _cfg.cap_us = cap;
    const float x = clampf((cap - NEUTRAL_DEADBAND_US) / (FULL_US - NEUTRAL_DEADBAND_US), 0.0f, 1.0f);
    _max_fwd_n = _cfg.fwd_n * x * x;
    _max_rev_n = _cfg.rev_n * x * x;

    for (int k = 0; k < NP; k++) {
        for (int i = 0; i < 3; i++) {
            _p_corner[k][i] = POD_PIVOT[k][i] - _cfg.cg[i];
            _a[k][i] = POD_AXIS[k][i];
        }
        cross(POD_JOINT[k], POD_AXIS[k], _b[k]);
        _home[k] = _cfg.home_rad * float(HOME_PATTERN[k]);
    }
    for (int f = 0; f < 2; f++) {
        for (int i = 0; i < 3; i++) {
            _p_fixed[f][i] = FIXED_POS[f][i] - _cfg.cg[i];
        }
    }

    // extended matrix A (6 x 10): two virtual thrusters per pod (a and b), then bow and stern.
    // least-effort pseudo-inverse P = A^T (A A^T)^-1
    float A[6][NE];
    const float up[3] = {0.0f, 0.0f, 1.0f};
    for (int k = 0; k < NP; k++) {
        float ca[6], cb[6];
        wrench_col(_p_corner[k], _a[k], ca);
        wrench_col(_p_corner[k], _b[k], cb);
        for (int r = 0; r < 6; r++) {
            A[r][2 * k] = ca[r];
            A[r][2 * k + 1] = cb[r];
        }
    }
    for (int f = 0; f < 2; f++) {
        float c[6];
        wrench_col(_p_fixed[f], up, c);
        for (int r = 0; r < 6; r++) {
            A[r][2 * NP + f] = c[r];
        }
    }
    float AAt[6][6], AAt_inv[6][6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.0f;
            for (int k = 0; k < NE; k++) {
                s += A[i][k] * A[j][k];
            }
            AAt[i][j] = s;
        }
    }
    if (!inv6(AAt, AAt_inv)) {
        memset(AAt_inv, 0, sizeof(AAt_inv));
    }
    for (int k = 0; k < NE; k++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.0f;
            for (int i = 0; i < 6; i++) {
                s += A[i][k] * AAt_inv[i][j];
            }
            _P_ext[k][j] = s;
        }
    }

    if (!_initialised) {
        for (int k = 0; k < NP; k++) {
            _tilt_cmd[k] = _home[k];
            _tilt_model[k] = _home[k];
        }
        memset(_demand, 0, sizeof(_demand));
        memset(_demand_hold, 0, sizeof(_demand_hold));
        memset(_demand_drive, 0, sizeof(_demand_drive));
        memset(_dx, 0, sizeof(_dx));
        _initialised = true;
    }
}

void AP_MotorsTiltAlloc::B(const float theta[NP], float out[6][N]) const
{
    const float up[3] = {0.0f, 0.0f, 1.0f};
    for (int k = 0; k < NP; k++) {
        const float c = cosf(theta[k]);
        const float s = sinf(theta[k]);
        float d[3], col[6];
        for (int i = 0; i < 3; i++) {
            d[i] = _a[k][i] * c + _b[k][i] * s;
        }
        wrench_col(_p_corner[k], d, col);
        for (int r = 0; r < 6; r++) {
            out[r][k] = col[r];
        }
    }
    for (int f = 0; f < 2; f++) {
        float col[6];
        wrench_col(_p_fixed[f], up, col);
        for (int r = 0; r < 6; r++) {
            out[r][NP + f] = col[r];
        }
    }
}

// S with t = S w: the exact inverse, or near a singular pose a damped least-squares one
void AP_MotorsTiltAlloc::solve_op(const float theta[NP], float S[N][6]) const
{
    float Bm[6][N];
    B(theta, Bm);
    float smin, smax;
    sv_range(Bm, smin, smax);
    if (smin > 0.0f && smax / smin < _cfg.cond_max && inv6(Bm, S)) {
        return;
    }
    const float mu = 1.0e-2f * smax;
    float M[6][6], Minv[6][6];
    for (int i = 0; i < 6; i++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.0f;
            for (int k = 0; k < N; k++) {
                s += Bm[i][k] * Bm[j][k];
            }
            M[i][j] = s + ((i == j) ? mu * mu : 0.0f);
        }
    }
    if (!inv6(M, Minv)) {
        memset(S, 0, sizeof(float) * N * 6);
        return;
    }
    for (int k = 0; k < N; k++) {
        for (int j = 0; j < 6; j++) {
            float s = 0.0f;
            for (int i = 0; i < 6; i++) {
                s += Bm[i][k] * Minv[i][j];
            }
            S[k][j] = s;
        }
    }
}

float AP_MotorsTiltAlloc::load_of(const float t[N]) const
{
    float m = 0.0f;
    for (int i = 0; i < N; i++) {
        const float u = t[i] > 0.0f ? t[i] / _max_fwd_n : t[i] / -_max_rev_n;
        m = u > m ? u : m;
    }
    return m;
}

float AP_MotorsTiltAlloc::max_scale(const float t[N], const float base[N]) const
{
    float s = 1.0f;
    for (int i = 0; i < N; i++) {
        const float b = base ? base[i] : 0.0f;
        if (t[i] > 1.0e-12f) {
            const float v = (_max_fwd_n - b) / t[i];
            s = v < s ? v : s;
        } else if (t[i] < -1.0e-12f) {
            const float v = (-_max_rev_n - b) / t[i];
            s = v < s ? v : s;
        }
    }
    return s > 0.0f ? s : 0.0f;
}

float AP_MotorsTiltAlloc::current_for_thrust(float thrust_n) const
{
    if (thrust_n >= 0.0f) {
        const float x = sqrtf(fminf(thrust_n / _cfg.fwd_n, 1.0f));
        return _cfg.i_fwd_a * x * x * x;
    }
    const float x = sqrtf(fminf(-thrust_n / _cfg.rev_n, 1.0f));
    return _cfg.i_rev_a * x * x * x;
}

float AP_MotorsTiltAlloc::current_48v(const float t[N]) const
{
    float i12 = 0.0f;
    for (int i = 0; i < N; i++) {
        i12 += current_for_thrust(t[i]);
    }
    return i12 * _cfg.rail_v / (48.0f * _cfg.dcdc_eff);
}

float AP_MotorsTiltAlloc::pwm_offset_us(float thrust_n) const
{
    if (fabsf(thrust_n) < 1.0e-9f) {
        return 0.0f;
    }
    const float f = thrust_n > 0.0f ? _cfg.fwd_n : _cfg.rev_n;
    const float x = sqrtf(fminf(fabsf(thrust_n) / f, 1.0f));
    if (x < 1.0e-4f) {
        return 0.0f;
    }
    const float d = fminf(NEUTRAL_DEADBAND_US + (FULL_US - NEUTRAL_DEADBAND_US) * x, _cfg.cap_us);
    return thrust_n > 0.0f ? d : -d;
}

// bow + stern thrusts giving body force fz with no pitch torque about the CG
void AP_MotorsTiltAlloc::heave_thrusts(float fz, const float theta[NP], float t[N]) const
{
    for (int i = 0; i < N; i++) {
        t[i] = 0.0f;
    }
    if (fabsf(fz) < 1.0e-9f) {
        return;
    }
    float Bm[6][N];
    B(theta, Bm);
    // rows Fz, My; columns bow, stern
    const float a = Bm[2][4], b = Bm[2][5], c = Bm[4][4], d = Bm[4][5];
    const float det = a * d - b * c;
    if (fabsf(det) < 1.0e-9f) {
        return;
    }
    t[4] = (d * fz) / det;
    t[5] = (-c * fz) / det;
}

float AP_MotorsTiltAlloc::sigma_min_weighted(const float theta[NP]) const
{
    float Bm[6][N], WB[6][N];
    B(theta, Bm);
    for (int r = 0; r < 6; r++) {
        for (int k = 0; k < N; k++) {
            WB[r][k] = W_DIAG[r] * Bm[r][k];
        }
    }
    float smin, smax;
    sv_range(WB, smin, smax);
    return smin;
}

float AP_MotorsTiltAlloc::cost(const float theta[NP], const float w[6]) const
{
    float S[N][6], t[N];
    solve_op(theta, S);
    matvec(S, w, t);
    float sum = 0.0f;
    for (int i = 0; i < N; i++) {
        const float u = t[i] > 0.0f ? t[i] / _max_fwd_n : t[i] / -_max_rev_n;
        const float u2 = u * u;
        const float u4 = u2 * u2;
        sum += u4 * u4;
    }
    float J = powf(sum, 1.0f / 8.0f);
    for (int k = 0; k < NP; k++) {
        const float e = theta[k] - _home[k];
        J += _cfg.home_weight * e * e;
    }
    // part of the wrench this pose can't make at all
    float Bm[6][N];
    B(theta, Bm);
    float miss2 = 0.0f, ww2 = 0.0f;
    for (int r = 0; r < 6; r++) {
        float s = 0.0f;
        for (int k = 0; k < N; k++) {
            s += Bm[r][k] * t[k];
        }
        const float e = W_DIAG[r] * (s - w[r]);
        miss2 += e * e;
        ww2 += W_DIAG[r] * w[r] * W_DIAG[r] * w[r];
    }
    J += 5.0f * sqrtf(miss2) / (sqrtf(ww2) + 1.0e-9f);
    // keep away from poses that lose a direction
    const float sm = sigma_min_weighted(theta);
    if (sm < SIGMA_SAFE) {
        J += fminf(10.0f, 0.5f * (SIGMA_SAFE / fmaxf(sm, 1.0e-6f) - 1.0f));
    }
    return J;
}

bool AP_MotorsTiltAlloc::path_is_safe(const float a[NP], const float b[NP]) const
{
    constexpr int n = 12;
    for (int s = 0; s <= n; s++) {
        float th[NP];
        for (int k = 0; k < NP; k++) {
            th[k] = a[k] + (b[k] - a[k]) * float(s) / float(n);
        }
        if (sigma_min_weighted(th) < SIGMA_SAFE) {
            return false;
        }
    }
    return true;
}

// pod angles of the least-effort extended solution, folded into the servo range nearest the current angle
void AP_MotorsTiltAlloc::ideal_angles(const float w[6], const float current[NP], float out[NP]) const
{
    float u[NE];
    for (int k = 0; k < NE; k++) {
        float s = 0.0f;
        for (int j = 0; j < 6; j++) {
            s += _P_ext[k][j] * w[j];
        }
        u[k] = s;
    }
    const float tmax = _cfg.tilt_max;
    for (int k = 0; k < NP; k++) {
        out[k] = current[k];
        const float ua = u[2 * k], ub = u[2 * k + 1];
        if (sqrtf(ua * ua + ub * ub) < 1.0e-6f) {
            continue;
        }
        const float a = atan2f(ub, ua);
        const float cands[3] = {a, a - PI_F, a + PI_F};
        bool found = false;
        float best = 0.0f;
        for (int i = 0; i < 3; i++) {
            if (fabsf(cands[i]) <= tmax + 1.0e-6f) {
                if (!found || fabsf(cands[i] - current[k]) < fabsf(best - current[k])) {
                    best = cands[i];
                    found = true;
                }
            }
        }
        if (!found) {
            float m = cands[0];
            for (int i = 1; i < 3; i++) {
                m = fabsf(cands[i]) < fabsf(m) ? cands[i] : m;
            }
            best = clampf(m, -tmax, tmax);
        }
        out[k] = best;
    }
}

void AP_MotorsTiltAlloc::pods_apply(const float target[NP], float step)
{
    for (int k = 0; k < NP; k++) {
        _tilt_cmd[k] += clampf(target[k] - _tilt_cmd[k], -step, step);
    }
}

// one update of the pod angles (the sim's update_pods), split into phases:
//   0: demand filters, busy check, home / heading moves, J0     1-4: one gradient component each
//   5: gradient step if it pays off                              6: extended solution's pose + its cost
//   7: is the path there safe
bool AP_MotorsTiltAlloc::pod_phase()
{
    const float tmax = _cfg.tilt_max;
    const float dt = _pod_dt;
    const float step = _cfg.tilt_rate * dt;

    switch (_pod_phase) {
    case 0: {
        if (!_cfg.move_pods) {
            pods_apply(_home, step);
            return true;
        }
        const float kd = fminf(1.0f, dt / _cfg.filter_s);
        const float kh = fminf(1.0f, dt / fmaxf(_cfg.level_filter_s, _cfg.filter_s));
        for (int i = 0; i < 6; i++) {
            _demand_drive[i] += kd * (_pod_tau_drive[i] - _demand_drive[i]);
            _demand_hold[i] += kh * ((_pod_tau_total[i] - _pod_tau_drive[i]) - _demand_hold[i]);
            _demand[i] = _demand_drive[i] + _demand_hold[i];
        }
        memcpy(_pod_th, _tilt_cmd, sizeof(_pod_th));
        float S[N][6], t[N];
        solve_op(_pod_th, S);
        matvec(S, _demand, t);
        const float load = load_of(t);
        _quiet_s = (load < _cfg.home_below) ? _quiet_s + dt : 0.0f;
        if (load < _cfg.move_above) {
            // not busy: keep the pods still, unless it has been quiet a while (then glide home)
            pods_apply(_quiet_s > _cfg.home_after_s ? _home : _pod_th, 0.25f * step);
            return true;
        }
        if (_heading_active) {
            float dmax = 0.0f;
            for (int k = 0; k < NP; k++) {
                dmax = fmaxf(dmax, fabsf(_heading_for[k] - _pod_th[k]));
            }
            if (dmax < 1.0e-3f) {
                _heading_active = false;    // arrived
            }
        }
        if (_heading_active) {
            pods_apply(_heading_for, step);
            return true;
        }
        _pod_J0 = cost(_pod_th, _demand);
        _pod_phase = 1;
        return false;
    }
    case 1:
    case 2:
    case 3:
    case 4: {
        const int i = _pod_phase - 1;
        constexpr float h = 0.02f;
        float a[NP], b[NP];
        memcpy(a, _pod_th, sizeof(a));
        memcpy(b, _pod_th, sizeof(b));
        a[i] = clampf(_pod_th[i] + h, -tmax, tmax);
        b[i] = clampf(_pod_th[i] - h, -tmax, tmax);
        _pod_grad[i] = (cost(a, _demand) - cost(b, _demand)) / fmaxf(a[i] - b[i], 1.0e-9f);
        _pod_phase++;
        return false;
    }
    case 5: {
        float g = 0.0f;
        for (int k = 0; k < NP; k++) {
            g = fmaxf(g, fabsf(_pod_grad[k]));
        }
        if (g > 1.0e-9f) {
            float cand[NP];
            for (int k = 0; k < NP; k++) {
                cand[k] = clampf(_pod_th[k] - _pod_grad[k] / g * step, -tmax, tmax);
            }
            // move only if it really helps (dead band against hunting)
            if (_pod_J0 - cost(cand, _demand) > _cfg.min_gain_per_s * dt) {
                pods_apply(cand, step);
                return true;
            }
        }
        _pod_phase = 6;
        return false;
    }
    case 6:
        // stuck: is the extended solution's pose clearly better?
        ideal_angles(_demand, _pod_th, _pod_ideal);
        if (cost(_pod_ideal, _demand) < _pod_J0 - 0.1f) {
            _pod_phase = 7;
            return false;
        }
        return true;
    case 7:
    default:
        // ...and reachable without passing through a pose that loses a direction?
        if (path_is_safe(_pod_th, _pod_ideal)) {
            memcpy(_heading_for, _pod_ideal, sizeof(_heading_for));
            _heading_active = true;
        }
        return true;
    }
}

void AP_MotorsTiltAlloc::pods_tick(const float tau_total[6], const float tau_drive[6], float dt)
{
    _pod_acc_dt += dt;
    if (!_pod_active) {
        if (_pod_acc_dt < POD_PERIOD_S - 1.0e-6f) {
            return;
        }
        _pod_dt = _pod_acc_dt;
        _pod_acc_dt = 0.0f;
        memcpy(_pod_tau_total, tau_total, sizeof(_pod_tau_total));
        memcpy(_pod_tau_drive, tau_drive, sizeof(_pod_tau_drive));
        _pod_phase = 0;
        _pod_active = true;
    }
    // enough phases per call to finish within one period
    const float calls = fmaxf(1.0f, POD_PERIOD_S / fmaxf(dt, 1.0e-4f));
    int budget = int(ceilf(float(POD_PHASES) / calls));
    budget = budget < 1 ? 1 : budget;
    while (budget-- > 0) {
        if (pod_phase()) {
            _pod_active = false;
            break;
        }
    }
}

// spin-up lead: thrusts to command so the lagging rotors reach t about rotor_tau sooner
void AP_MotorsTiltAlloc::lead(float t[N], float dt)
{
    float x[N];
    for (int i = 0; i < N; i++) {
        const float f = t[i] >= 0.0f ? _cfg.fwd_n : _cfg.rev_n;
        x[i] = (t[i] >= 0.0f ? 1.0f : -1.0f) * sqrtf(fabsf(t[i]) / f);
        if (fabsf(t[i]) < 1.0e-12f) {
            x[i] = 0.0f;
        }
    }
    if (!_have_x_prev || _cfg.lead_gain <= 0.0f || _cfg.rotor_tau <= 0.0f || dt <= 0.0f) {
        memcpy(_x_prev, x, sizeof(_x_prev));
        _have_x_prev = true;
        return;
    }
    const float k = fminf(1.0f, dt / fmaxf(_cfg.lead_filter_s, dt));
    const float xlo = -sqrtf(_max_rev_n / _cfg.rev_n);
    const float xhi = sqrtf(_max_fwd_n / _cfg.fwd_n);
    for (int i = 0; i < N; i++) {
        _dx[i] += k * ((x[i] - _x_prev[i]) / dt - _dx[i]);
        _x_prev[i] = x[i];
        const float xc = clampf(x[i] + _cfg.lead_gain * _cfg.rotor_tau * _dx[i], xlo, xhi);
        const float f = xc >= 0.0f ? _cfg.fwd_n : _cfg.rev_n;
        t[i] = (xc >= 0.0f ? 1.0f : -1.0f) * f * xc * xc;
    }
}

void AP_MotorsTiltAlloc::advance_model(float dt)
{
    const float step = _cfg.tilt_rate * dt;
    for (int k = 0; k < NP; k++) {
        _tilt_model[k] += clampf(_tilt_cmd[k] - _tilt_model[k], -step, step);
    }
}

void AP_MotorsTiltAlloc::allocate(const float level_in[6], const float hold_in[6], const float drive_in[6], float dt, Result &out)
{
    // no servo feedback: the pods are where the servo model says they are
    float theta[NP];
    memcpy(theta, _tilt_model, sizeof(theta));

    float level[6], hold[6], drive[6];
    memcpy(level, level_in, sizeof(level));
    memcpy(hold, hold_in, sizeof(hold));
    memcpy(drive, drive_in, sizeof(drive));

    // up / down is made by bow and stern only (shared over all six, a climb or dive toppled the ROV in the sim)
    const float heave = level[2] + hold[2] + drive[2];
    level[2] = hold[2] = drive[2] = 0.0f;

    float S[N][6];
    solve_op(theta, S);
    float parts[3][N];
    matvec(S, level, parts[0]);
    matvec(S, hold, parts[1]);
    matvec(S, drive, parts[2]);

    float t[N] = {};
    float scales[3];
    bool lim_thrust = false, lim_power = false;
    for (int l = 0; l < 3; l++) {
        const float a = max_scale(parts[l], t);
        if (a < 1.0f - 1.0e-6f) {
            lim_thrust = true;
        }
        for (int i = 0; i < N; i++) {
            t[i] += a * parts[l][i];
        }
        scales[l] = a;
    }
    if (_cfg.current_limit_48v > 0.0f && current_48v(t) > _cfg.current_limit_48v) {
        lim_power = true;
        // cut the lowest level first, then the next one up (bisect: power grows with each scale)
        for (int l = 2; l >= 0; l--) {
            float base[N];
            for (int i = 0; i < N; i++) {
                base[i] = t[i] - scales[l] * parts[l][i];
            }
            if (current_48v(base) <= _cfg.current_limit_48v) {
                float a0 = 0.0f, a1 = scales[l];
                for (int it = 0; it < 25; it++) {
                    const float m = 0.5f * (a0 + a1);
                    float tm[N];
                    for (int i = 0; i < N; i++) {
                        tm[i] = base[i] + m * parts[l][i];
                    }
                    if (current_48v(tm) <= _cfg.current_limit_48v) {
                        a0 = m;
                    } else {
                        a1 = m;
                    }
                }
                scales[l] = a0;
                for (int i = 0; i < N; i++) {
                    t[i] = base[i] + a0 * parts[l][i];
                }
                break;
            }
            scales[l] = 0.0f;
            memcpy(t, base, sizeof(t));
        }
    }

    float th_[N];
    heave_thrusts(heave, theta, th_);
    const float heave_scale = max_scale(th_, t);
    if (heave_scale < 1.0f - 1.0e-6f) {
        lim_thrust = true;
    }
    for (int i = 0; i < N; i++) {
        t[i] += heave_scale * th_[i];
    }

    lead(t, dt);

    float tau_total[6];
    for (int i = 0; i < 6; i++) {
        tau_total[i] = level[i] + hold[i] + drive[i];
    }
    pods_tick(tau_total, drive, dt);
    advance_model(dt);

    for (int i = 0; i < N; i++) {
        out.thrust[i] = t[i];
        out.pwm_offset_us[i] = pwm_offset_us(t[i]);
    }
    memcpy(out.tilt_cmd, _tilt_cmd, sizeof(out.tilt_cmd));
    out.level_scale = scales[0];
    out.hold_scale = scales[1];
    out.drive_scale = scales[2];
    out.heave_scale = heave_scale;
    out.load = load_of(t);
    out.current_48v = current_48v(t);
    out.limited_thrust = lim_thrust;
    out.limited_power = lim_power;
}

void AP_MotorsTiltAlloc::park(float dt, Result &out)
{
    const float step = _cfg.tilt_rate * dt;
    for (int k = 0; k < NP; k++) {
        _tilt_cmd[k] += clampf(_home[k] - _tilt_cmd[k], -step, step);
    }
    memset(_demand, 0, sizeof(_demand));
    memset(_demand_hold, 0, sizeof(_demand_hold));
    memset(_demand_drive, 0, sizeof(_demand_drive));
    _heading_active = false;
    _pod_active = false;
    _pod_acc_dt = 0.0f;
    _quiet_s = 0.0f;
    _have_x_prev = false;
    memset(_dx, 0, sizeof(_dx));
    advance_model(dt);

    for (int i = 0; i < N; i++) {
        out.thrust[i] = 0.0f;
        out.pwm_offset_us[i] = 0.0f;
    }
    memcpy(out.tilt_cmd, _tilt_cmd, sizeof(out.tilt_cmd));
    out.level_scale = out.hold_scale = out.drive_scale = out.heave_scale = 1.0f;
    out.load = 0.0f;
    out.current_48v = 0.0f;
    out.limited_thrust = false;
    out.limited_power = false;
}

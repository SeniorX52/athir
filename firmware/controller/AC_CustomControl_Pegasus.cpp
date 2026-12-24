#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_PEGASUS_ENABLED

#include "AC_CustomControl_Pegasus.h"

#include <AP_Logger/AP_Logger.h>
#include <AP_Scheduler/AP_Scheduler.h>
#include <GCS_MAVLink/GCS.h>

// table of user settable parameters (shown as CC3_* in the ground station).
// Indices 1-10 were the old feedback-linearization parameters: do not reuse them.
const AP_Param::GroupInfo AC_CustomControl_Pegasus::var_info[] = {
    // @Param: RP_WN
    // @DisplayName: Pegasus roll/pitch bandwidth
    // @Description: Natural frequency of the roll and pitch attitude loop: kR = J wn^2, kW = 2 zeta J wn. 0 = the same stiffness as the stock controller (fair A/B test)
    // @Units: rad/s
    // @Range: 0 25
    // @User: Advanced
    AP_GROUPINFO("RP_WN", 11, AC_CustomControl_Pegasus, _rp_wn, 0.0f),

    // @Param: Y_WN
    // @DisplayName: Pegasus yaw bandwidth
    // @Units: rad/s
    // @Range: 0 10
    // @User: Advanced
    AP_GROUPINFO("Y_WN", 12, AC_CustomControl_Pegasus, _y_wn, 0.0f),

    // @Param: ZETA
    // @DisplayName: Pegasus attitude damping ratio
    // @Range: 0.5 1.5
    // @User: Advanced
    AP_GROUPINFO("ZETA", 13, AC_CustomControl_Pegasus, _zeta, 0.9f),

    // @Param: KI
    // @DisplayName: Pegasus integral gain
    // @Description: Geometric PID integral gain as a fraction of kR. 0 = off (L1 does this job)
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("KI", 14, AC_CustomControl_Pegasus, _ki, 0.0f),

    // @Param: L1_EN
    // @DisplayName: Pegasus L1 adaptive moment
    // @Values: 0:Off, 1:On
    // @User: Advanced
    AP_GROUPINFO("L1_EN", 15, AC_CustomControl_Pegasus, _l1_en, 1),

    // @Param: L1_AS
    // @DisplayName: Pegasus L1 predictor pole
    // @Units: 1/s
    // @Range: -40 -2
    // @User: Advanced
    AP_GROUPINFO("L1_AS", 16, AC_CustomControl_Pegasus, _l1_as, -10.0f),

    // @Param: L1_W1
    // @DisplayName: Pegasus L1 filter, first stage
    // @Description: How fast L1 may act on what it estimates. Faster rejects kicks better but leaves less margin for motor lag and sensor delay: 30 keeps 12 ms of extra delay margin with 50 ms motors (control/test bench)
    // @Units: rad/s
    // @Range: 1 60
    // @User: Advanced
    AP_GROUPINFO("L1_W1", 17, AC_CustomControl_Pegasus, _l1_w1, 30.0f),

    // @Param: L1_W2
    // @DisplayName: Pegasus L1 filter, second stage
    // @Units: rad/s
    // @Range: 1 60
    // @User: Advanced
    AP_GROUPINFO("L1_W2", 18, AC_CustomControl_Pegasus, _l1_w2, 30.0f),

    // @Param: IXX
    // @DisplayName: Pegasus roll inertia
    // @Units: kg.m.m
    // @User: Advanced
    AP_GROUPINFO("IXX", 19, AC_CustomControl_Pegasus, _ixx, 0.009f),

    // @Param: IYY
    // @DisplayName: Pegasus pitch inertia
    // @Units: kg.m.m
    // @User: Advanced
    AP_GROUPINFO("IYY", 20, AC_CustomControl_Pegasus, _iyy, 0.009f),

    // @Param: IZZ
    // @DisplayName: Pegasus yaw inertia
    // @Units: kg.m.m
    // @User: Advanced
    AP_GROUPINFO("IZZ", 21, AC_CustomControl_Pegasus, _izz, 0.017f),

    // @Param: ARM
    // @DisplayName: Pegasus motor distance from each body axis
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("ARM", 22, AC_CustomControl_Pegasus, _arm, 0.159f),

    // @Param: YAW_C
    // @DisplayName: Pegasus yaw torque per newton of thrust
    // @Units: m
    // @User: Advanced
    AP_GROUPINFO("YAW_C", 23, AC_CustomControl_Pegasus, _yaw_c, 0.016f),

    // @Param: TMAX
    // @DisplayName: Pegasus maximum thrust of one motor
    // @Units: N
    // @User: Advanced
    AP_GROUPINFO("TMAX", 24, AC_CustomControl_Pegasus, _tmax, 8.0f),

    // @Param: TAU
    // @DisplayName: Pegasus motor time constant
    // @Units: s
    // @Range: 0.005 0.2
    // @User: Advanced
    AP_GROUPINFO("TAU", 25, AC_CustomControl_Pegasus, _tau, 0.05f),

    // @Param: MAXERR
    // @DisplayName: Pegasus hand-back angle
    // @Description: Beyond this attitude error the stock controller flies (our memory is cleared)
    // @Units: deg
    // @Range: 20 120
    // @User: Advanced
    AP_GROUPINFO("MAXERR", 26, AC_CustomControl_Pegasus, _max_err, 60.0f),

    // @Param: VIZ_HZ
    // @DisplayName: Pegasus live view rate
    // @Description: How often the controller sends every term of its moment (DEBUG_FLOAT_ARRAY "PGC") for the ATHIR app's Controller tab, while it is switched on. 0 = off
    // @Units: Hz
    // @Range: 0 50
    // @User: Advanced
    AP_GROUPINFO("VIZ_HZ", 27, AC_CustomControl_Pegasus, _viz_hz, 10),

    // @Param: BRAKE
    // @DisplayName: Pegasus braking curve
    // @Description: 1 = for large attitude errors, ask only for the return rate the motors can still brake from (the stock ATC_ACCEL limits), so a big kick does not swing past. Small errors are not affected. 0 = Lee's linear law
    // @Values: 0:Off,1:On
    // @User: Advanced
    AP_GROUPINFO("BRAKE", 28, AC_CustomControl_Pegasus, _brake, 1),

    // @Param: LAW
    // @DisplayName: Pegasus attitude law
    // @Description: 0 = ours (geometric on SO(3) + L1, adaptive). 1 = the team's Milestone 2 Simulink law (Youssef, init_for_our_drone.m): Euler-angle feedback (I/O) linearization with the angle rates taken equal to the body rates, tau_i = J_i (Kp e_i - Kd w_i - a_i w_j w_k), Kp/Kd 100/16 roll and pitch, 25/8 yaw. 2 = LAW 1 plus the target's rate and acceleration (course tracking form). 3 = the team's sliding mode control (quad_sim_smc.slx, revised): s = lambda e + e_dot, tau_i = J_i (dwd + lambda e_dot - a_i w_j w_k + k s + eta sat(s/Phi)), lambda = k = 10 roll/pitch, 5 yaw, eta/Phi from CC3_SMC_*. For SITL comparisons; the safety hand-back (MAXERR) works the same for all
    // @Values: 0:Ours (geometric + L1),1:Team M2 Euler FL,2:Team M2 Euler FL + target rate feed-forward,3:Team sliding mode control
    // @User: Advanced
    AP_GROUPINFO("LAW", 29, AC_CustomControl_Pegasus, _law, 0),

    // @Param: SMC_ETA
    // @DisplayName: Sliding mode switching gain, roll and pitch
    // @Description: CC3_LAW 3 only. eta in u = u_eq + k s + eta sat(s/Phi): the largest unknown angular acceleration it is sure to reject (0.05 N m on 0.0131 kg m^2 is 3.8 rad/s^2)
    // @Units: rad/s/s
    // @Range: 0 30
    // @User: Advanced
    AP_GROUPINFO("SMC_ETA", 30, AC_CustomControl_Pegasus, _smc_eta, 6.0f),

    // @Param: SMC_PHI
    // @DisplayName: Sliding mode boundary layer, roll and pitch
    // @Description: CC3_LAW 3 only. Width of the band around s = 0 where sign(s) is replaced by s/Phi: wider = no chattering, less exact
    // @Units: rad/s
    // @Range: 0.05 5
    // @User: Advanced
    AP_GROUPINFO("SMC_PHI", 31, AC_CustomControl_Pegasus, _smc_phi, 0.5f),

    // @Param: SMC_YETA
    // @DisplayName: Sliding mode switching gain, yaw
    // @Units: rad/s/s
    // @Range: 0 20
    // @User: Advanced
    AP_GROUPINFO("SMC_YETA", 32, AC_CustomControl_Pegasus, _smc_yeta, 2.0f),

    // @Param: SMC_YPHI
    // @DisplayName: Sliding mode boundary layer, yaw
    // @Units: rad/s
    // @Range: 0.05 5
    // @User: Advanced
    AP_GROUPINFO("SMC_YPHI", 33, AC_CustomControl_Pegasus, _smc_yphi, 0.5f),

    AP_GROUPEND
};

AC_CustomControl_Pegasus::AC_CustomControl_Pegasus(AC_CustomControl& frontend, AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control, AP_MotorsMulticopter*& motors, float dt) :
    AC_CustomControl_Backend(frontend, ahrs, att_control, motors, dt),
    _dt(dt),
    _have_last(false),
    _handbacks(0),
    _yaw_agree(0),
    _viz_last_ms(0)
{
    AP_Param::setup_object_defaults(this, var_info);
    pg_att_reset(&_mem);
}

// Quaternion -> row-major body-to-NED rotation matrix for the C core
static void quat_to_R(const Quaternion &q, float R[9])
{
    const float qa[4] = {q.q1, q.q2, q.q3, q.q4};
    pg_quat_to_R(qa, R);
}

// an acceleration limit of 0 means "off" in the firmware; use 20 rad/s^2 then
static float accel_limit(float radss)
{
    return radss > 0.1f ? radss : 20.0f;
}

// moment (N m) per unit of mixer input, roll/pitch and yaw
float AC_CustomControl_Pegasus::mix_rp() const
{
    return 2.0f * MAX(_arm.get(), 0.01f) * MAX(_tmax.get(), 0.1f);
}

float AC_CustomControl_Pegasus::mix_y() const
{
    return 2.0f * MAX(_yaw_c.get(), 0.001f) * MAX(_tmax.get(), 0.1f);
}

// What the mixer really sent to the motors last loop, in mixer units (roll, pitch, yaw):
// each motor's thrust, after the mixer's limits, projected on its roll/pitch/yaw factors.
// Only for a plain X quad (4 motors, factors +-0.5); false otherwise.
bool AC_CustomControl_Pegasus::applied_mix(Vector3f &mix)
{
    float r = 0, p = 0, y = 0, rr = 0, pp = 0, yy = 0;
    uint8_t n = 0;
    for (uint8_t i = 0; i < AP_MOTORS_MAX_NUM_MOTORS; i++) {
        float t;
        if (!_motors->get_thrust(i, t)) {
            continue;
        }
        const float rf = _motors->get_roll_factor(i);
        const float pf = _motors->get_pitch_factor(i);
        if (fabsf(fabsf(rf) - 0.5f) > 0.05f || fabsf(fabsf(pf) - 0.5f) > 0.05f) {
            return false;
        }
        // X quad: the yaw factor is -2 x roll x pitch when the front-right motor turns CCW
        // (the firmware's X and Betaflight X); the sign is checked below in flight
        const float yf = -2.0f * rf * pf;
        r += rf * t;
        p += pf * t;
        y += yf * t;
        rr += rf * rf;
        pp += pf * pf;
        yy += yf * yf;
        n++;
    }
    if (n != 4) {
        return false;
    }
    y /= yy;
    // confirm the yaw sign against the yaw input the mixer used, while it was not limiting yaw
    const float yaw_in = _motors->get_yaw();
    if (!_motors->limit.yaw && fabsf(yaw_in) > 0.02f) {
        _yaw_agree = constrain_int16(_yaw_agree + ((y * yaw_in > 0) ? 1 : -1), -200, 200);
    }
    mix = Vector3f{r / rr, p / pp, _yaw_agree >= 0 ? y : -y};
    return true;
}

Vector3f AC_CustomControl_Pegasus::update(void)
{
    // on the ground: keep the controller memory clear
    switch (_motors->get_spool_state()) {
        case AP_Motors::SpoolState::SHUT_DOWN:
        case AP_Motors::SpoolState::GROUND_IDLE:
            reset();
            break;
        case AP_Motors::SpoolState::THROTTLE_UNLIMITED:
        case AP_Motors::SpoolState::SPOOLING_UP:
        case AP_Motors::SpoolState::SPOOLING_DOWN:
            break;
    }

    // measured loop time (the nominal one is wrong when the loop runs late)
    float dt = AP::scheduler().get_last_loop_time_s();
    if (!(dt > 0.0005f && dt < 0.02f)) {
        dt = _dt;
    }

    // model and gains from the CC3_ parameters
    pg_model_t model;
    pg_default_model(&model);
    model.J[0] = MAX(_ixx.get(), 1e-4f);
    model.J[1] = MAX(_iyy.get(), 1e-4f);
    model.J[2] = MAX(_izz.get(), 1e-4f);
    model.arm = MAX(_arm.get(), 0.01f);
    model.yaw_coeff = MAX(_yaw_c.get(), 0.001f);
    model.thrust_max = MAX(_tmax.get(), 0.1f);
    model.motor_tau = MAX(_tau.get(), 0.005f);

    pg_att_gains_t gains;
    pg_att_default_gains(&gains, &model);
    pg_att_gains_from_bandwidth(&gains, &model, MAX(_rp_wn.get(), 0.1f), MAX(_y_wn.get(), 0.1f), _zeta);

    // WN = 0: the same stiffness as the stock controller's (AutoTuned) gains,
    // so an A/B test compares structure, not gain. Stock: rate target =
    // ANG_P x angle error, output = RAT_P x rate error (mixer units); in N m
    // that is kW = RAT_P x (moment per unit of mixer input), kR = ANG_P x kW.
    const float m_rp = 2.0f * model.arm * model.thrust_max;
    const float m_y = 2.0f * model.yaw_coeff * model.thrust_max;
    if (_rp_wn <= 0) {
        gains.kW[0] = _att_control->get_rate_roll_pid().kP() * m_rp;
        gains.kW[1] = _att_control->get_rate_pitch_pid().kP() * m_rp;
        gains.kR[0] = _att_control->get_angle_roll_p().kP() * gains.kW[0];
        gains.kR[1] = _att_control->get_angle_pitch_p().kP() * gains.kW[1];
    }
    if (_y_wn <= 0) {
        gains.kW[2] = _att_control->get_rate_yaw_pid().kP() * m_y;
        gains.kR[2] = _att_control->get_angle_yaw_p().kP() * gains.kW[2];
    }
    // and the stock rate loop's D term (N m per rad/s^2) with its own filter, so ours damps a
    // sudden spin-up exactly as hard as stock does
    gains.kD[0] = _att_control->get_rate_roll_pid().kD() * m_rp;
    gains.kD[1] = _att_control->get_rate_pitch_pid().kD() * m_rp;
    gains.kD[2] = _att_control->get_rate_yaw_pid().kD() * m_y;
    gains.d_hz = _att_control->get_rate_roll_pid().filt_D_hz();
    for (uint8_t i = 0; i < 3; i++) {
        gains.kI[i] = MAX(_ki.get(), 0.0f) * gains.kR[i];
    }
    gains.l1_on = _l1_en != 0;
    gains.l1_as = MIN(_l1_as.get(), -0.5f);
    gains.l1_w1 = MAX(_l1_w1.get(), 0.5f);
    gains.l1_w2 = MAX(_l1_w2.get(), 0.5f);
    gains.max_err_deg = _max_err;
    // braking curve: the same acceleration limits the stock angle controller uses
    // (0 = that limit is off there, so it is off here too)
    gains.acc_max[0] = _brake ? _att_control->get_accel_roll_max_radss() : 0.0f;
    gains.acc_max[1] = _brake ? _att_control->get_accel_pitch_max_radss() : 0.0f;
    gains.acc_max[2] = _brake ? _att_control->get_accel_yaw_max_radss() : 0.0f;

    // measured state: EKF attitude and the latest (filtered) gyro
    Quaternion q_body;
    _ahrs->get_quat_body_to_ned(q_body);
    pg_att_state_t x {};
    quat_to_R(q_body, x.R);
    const Vector3f gyro = _ahrs->get_gyro_latest();
    x.w[0] = gyro.x;
    x.w[1] = gyro.y;
    x.w[2] = gyro.z;
    // the moment the motors really got last loop (after the mixer's limits), for L1
    Vector3f applied;
    if (applied_mix(applied)) {
        x.M_applied[0] = applied.x * m_rp;
        x.M_applied[1] = applied.y * m_rp;
        x.M_applied[2] = applied.z * m_y;
        x.has_applied = 1;
    }

    // reference: the firmware's shaped attitude target. Its angular velocity is
    // in the target frame, which is the frame Lee's controller expects.
    const Quaternion q_target = _att_control->get_attitude_target_quat();
    const Vector3f wd = _att_control->get_attitude_target_ang_vel();
    pg_att_ref_t ref;
    quat_to_R(q_target, ref.Rd);
    if (_have_last) {
        // target angular acceleration: difference of the smooth shaped rate, ~20 Hz low-pass.
        // A jump in the target (mode change, target reset) must not become a moment
        // spike, so the difference is limited to the attitude controller's own
        // acceleration limits (20 rad/s^2 where a limit is off).
        Vector3f raw = (wd - _wd_last) / dt;
        const float lim_r = accel_limit(_att_control->get_accel_roll_max_radss());
        const float lim_p = accel_limit(_att_control->get_accel_pitch_max_radss());
        const float lim_y = accel_limit(_att_control->get_accel_yaw_max_radss());
        raw.x = constrain_float(raw.x, -lim_r, lim_r);
        raw.y = constrain_float(raw.y, -lim_p, lim_p);
        raw.z = constrain_float(raw.z, -lim_y, lim_y);
        const float alpha = dt / (dt + 1.0f / (2.0f * float(M_PI) * 20.0f));
        _dwd_filt += (raw - _dwd_filt) * alpha;
    }
    _wd_last = wd;
    _have_last = true;
    for (uint8_t i = 0; i < 3; i++) {
        ref.wd[i] = wd[i];
        ref.dwd[i] = _dwd_filt[i];
    }

    // freeze an axis's integral and adaptation while the mixer limits that axis
    const int sat[3] = {_motors->limit.roll ? 1 : 0, _motors->limit.pitch ? 1 : 0, _motors->limit.yaw ? 1 : 0};
    const bool saturated = sat[0] || sat[1] || sat[2];

    pg_att_out_t out;
    const uint32_t t0 = AP_HAL::micros();
    pg_att_step(&model, &gains, &x, &ref, sat, dt, &_mem, &out);
    if (_law == 1 || _law == 2) {
        // the team's Milestone 2 law (Simulink, Youssef): Euler-angle feedback linearization on the near-hover
        // model (angle rates = body rates), tau_i = J_i (Kp e_i - Kd w_i - a_i w_j w_k), a1 = (Iy-Iz)/Ix,
        // a2 = (Iz-Ix)/Iy, a3 = (Ix-Iy)/Iz; no rate feed-forward, no adaptation. Our step above still runs
        // for the attitude error and the MAXERR hand-back, but its moment is replaced.
        // LAW 2 = the same law in the course's full tracking form, v = yd'' - Kd (w - wd) + Kp e: it adds the
        // target's angular velocity wd and acceleration dwd (the firmware's shaped target, near hover = angle rates).
        float roll, pitch, yaw, rd, pd, yd;
        q_body.to_euler(roll, pitch, yaw);
        q_target.to_euler(rd, pd, yd);
        const float Ix = model.J[0], Iy = model.J[1], Iz = model.J[2];
        const float p = gyro.x, q = gyro.y, r = gyro.z;
        const float KP_ATT = 100.0f, KD_ATT = 16.0f, KP_PSI = 25.0f, KD_PSI = 8.0f;
        const Vector3f ff_w = (_law == 2) ? wd : Vector3f();
        const Vector3f ff_a = (_law == 2) ? _dwd_filt : Vector3f();
        out.M[0] = Ix * (ff_a.x + KP_ATT * (rd - roll) - KD_ATT * (p - ff_w.x) - (Iy - Iz) / Ix * q * r);
        out.M[1] = Iy * (ff_a.y + KP_ATT * (pd - pitch) - KD_ATT * (q - ff_w.y) - (Iz - Ix) / Iy * p * r);
        out.M[2] = Iz * (ff_a.z + KP_PSI * wrap_PI(yd - yaw) - KD_PSI * (r - ff_w.z) - (Ix - Iy) / Iz * p * q);
        for (uint8_t i = 0; i < 3; i++) {
            out.u_ad[i] = 0.0f;
        }
    } else if (_law == 3) {
        // the team's sliding mode control (Simulink quad_sim_smc.slx, revised 14 Dec 2026), per axis on the same
        // near-hover model as LAW 1/2 (angle rates = body rates): e = target angle - angle, e_dot = wd - w
        // (the firmware's shaped target), surface s = lambda e + e_dot. The equivalent control
        // J (dwd + lambda e_dot - a_i w_j w_k) makes s_dot = 0; the reaching part J (k s + eta sat(s/Phi)) then gives
        // s_dot = -k s - eta sat(s/Phi), so s goes to the boundary layer against any unknown angular acceleration
        // smaller than eta. lambda = k = the FL's natural frequency (10 roll/pitch, 5 yaw); yaw torque limited to
        // 0.18 N m as in the team's model.
        float roll, pitch, yaw, rd, pd, yd;
        q_body.to_euler(roll, pitch, yaw);
        q_target.to_euler(rd, pd, yd);
        const float J[3] = {model.J[0], model.J[1], model.J[2]};
        const float p = gyro.x, q = gyro.y, r = gyro.z;
        const float LAM[3] = {10.0f, 10.0f, 5.0f};
        const float K[3] = {10.0f, 10.0f, 5.0f};
        const float eta[3] = {MAX(_smc_eta.get(), 0.0f), MAX(_smc_eta.get(), 0.0f), MAX(_smc_yeta.get(), 0.0f)};
        const float phi[3] = {MAX(_smc_phi.get(), 0.01f), MAX(_smc_phi.get(), 0.01f), MAX(_smc_yphi.get(), 0.01f)};
        const float e[3] = {rd - roll, pd - pitch, wrap_PI(yd - yaw)};
        const float ed[3] = {wd.x - p, wd.y - q, wd.z - r};
        const float gyro_acc[3] = {(J[1] - J[2]) / J[0] * q * r, (J[2] - J[0]) / J[1] * p * r, (J[0] - J[1]) / J[2] * p * q};
        for (uint8_t i = 0; i < 3; i++) {
            const float s = LAM[i] * e[i] + ed[i];
            const float sat_s = constrain_float(s / phi[i], -1.0f, 1.0f);
            out.M[i] = J[i] * (_dwd_filt[i] + LAM[i] * ed[i] - gyro_acc[i] + K[i] * s + eta[i] * sat_s);
            out.u_ad[i] = 0.0f;
        }
        out.M[2] = constrain_float(out.M[2], -0.18f, 0.18f);
    }
    const uint32_t t_us = AP_HAL::micros() - t0;

    // N m -> mixer input. On this X quad each motor's roll, pitch
    // and yaw factor is +-0.5, so an input of 1 shifts every motor by half
    // of its thrust: L = 2 d Tmax in, N = 2 c Tmax in.
    Vector3f cmd;
    cmd.x = out.M[0] / (2.0f * model.arm * model.thrust_max);
    cmd.y = out.M[1] / (2.0f * model.arm * model.thrust_max);
    cmd.z = out.M[2] / (2.0f * model.yaw_coeff * model.thrust_max);

    // safety: too far from the target, or bad numbers -> switch ourselves off.
    // This latches: the stock controller (which already ran this loop) flies
    // until the pilot or the Pi switches us on again. No flickering between the
    // two controllers near the threshold.
    const bool bad = cmd.is_nan() || cmd.is_inf() || out.too_far;
    if (bad) {
        _handbacks++;
        cmd = Vector3f{_motors->get_roll(), _motors->get_pitch(), _motors->get_yaw()};
    } else {
        cmd.x = constrain_float(cmd.x, -1.0f, 1.0f);
        cmd.y = constrain_float(cmd.y, -1.0f, 1.0f);
        cmd.z = constrain_float(cmd.z, -1.0f, 1.0f);
        // what our controller is holding against unknown moments, in mixer
        // units: handed to the stock integrators if control goes back to stock
        _trim_mix.x = (out.u_ad[0] + gains.kI[0] * _mem.eI[0]) / m_rp;
        _trim_mix.y = (out.u_ad[1] + gains.kI[1] * _mem.eI[1]) / m_rp;
        _trim_mix.z = (out.u_ad[2] + gains.kI[2] * _mem.eI[2]) / m_y;
    }

#if HAL_LOGGING_ENABLED
    // @LoggerMessage: PGC
    // @Description: Pegasus geometric + L1 controller
    // @Field: TimeUS: Time since system startup
    // @Field: Err: attitude error angle (deg)
    // @Field: eRx: attitude error vector x
    // @Field: eRy: attitude error vector y
    // @Field: eRz: attitude error vector z
    // @Field: Mx: total roll moment (N m)
    // @Field: My: total pitch moment (N m)
    // @Field: Mz: total yaw moment (N m)
    // @Field: Ax: adaptive roll moment (N m)
    // @Field: Ay: adaptive pitch moment (N m)
    // @Field: Az: adaptive yaw moment (N m)
    // @Field: Sat: mixer saturated
    // @Field: Back: handed back to stock this loop
    // @Field: Us: controller run time (us)
    AP::logger().WriteStreaming("PGC", "TimeUS,Err,eRx,eRy,eRz,Mx,My,Mz,Ax,Ay,Az,Sat,Back,Us", "QffffffffffBBH",
                                AP_HAL::micros64(),
                                out.err_deg,
                                out.eR[0], out.eR[1], out.eR[2],
                                out.M[0], out.M[1], out.M[2],
                                out.u_ad[0], out.u_ad[1], out.u_ad[2],
                                uint8_t(saturated), uint8_t(bad),
                                uint16_t(MIN(t_us, 65535U)));
#endif

    const uint32_t now_ms = AP_HAL::millis();
    if (_viz_hz > 0 && now_ms - _viz_last_ms >= 1000U / uint32_t(MIN(int(_viz_hz.get()), 50))) {
        _viz_last_ms = now_ms;
        send_viz(out, gains, x, q_body, q_target, wd, cmd, sat, bad, dt, t_us, m_rp, m_y);
    }

    if (bad) {
        // MAVLink status texts hold 50 characters: keep it short
        if (out.too_far) {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pegasus: %.0f deg error, back to stock", double(out.err_deg));
        } else {
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING, "Pegasus: bad output, back to stock");
        }
        _frontend.set_custom_controller(false);
    }

    return cmd;
}

// The ATHIR app's Controller tab: one DEBUG_FLOAT_ARRAY "PGC" (array_id 1) with every
// term of the moment, so the app can draw each one as an arrow. Moments in N m.
//   0-2 eR       3-5 eW (rad/s)
//   6-8 stiffness -kR eR    9-11 damping -kW eW    12-14 integral -kI eI
//   15-17 feedforward (w x Jw + J dwd)    18-20 L1 adaptive    21-23 total M
//   24-26 mixer command sent (-1..1)    27 error angle (deg)
//   28 flags: 1/2/4 roll/pitch/yaw saturated, 8 handed back, 16 L1 on, 32 motors spinning
//   29 hand-backs so far    30 run time (us)    31 dt (s)
//   32-35 attitude q (w x y z)    36-39 target q    40-42 gyro (rad/s)    43-45 target rate (rad/s)
//   46-48 kR    49-51 kW    52-54 kI    55 N m per mixer unit roll/pitch    56 yaw    57 layout = 1
void AC_CustomControl_Pegasus::send_viz(const pg_att_out_t &out, const pg_att_gains_t &gains, const pg_att_state_t &x,
                                        const Quaternion &q_body, const Quaternion &q_target, const Vector3f &wd,
                                        const Vector3f &cmd, const int sat[3], bool bad, float dt, uint32_t t_us,
                                        float m_rp, float m_y)
{
    mavlink_debug_float_array_t pkt {};
    pkt.time_usec = AP_HAL::micros64();
    pkt.array_id = 1;
    memcpy(pkt.name, "PGC", 3);
    float *d = pkt.data;
    for (uint8_t i = 0; i < 3; i++) {
        const float P = out.M_stiff[i];
        const float D = out.M_damp[i];
        const float I = -gains.kI[i] * _mem.eI[i];
        d[0 + i] = out.eR[i];
        d[3 + i] = out.eW[i];
        d[6 + i] = P;
        d[9 + i] = D;
        d[12 + i] = I;
        d[15 + i] = out.M_geo[i] - P - D - I;
        d[18 + i] = out.u_ad[i];
        d[21 + i] = out.M[i];
        d[24 + i] = cmd[i];
        d[40 + i] = x.w[i];
        d[43 + i] = wd[i];
        d[46 + i] = gains.kR[i];
        d[49 + i] = gains.kW[i];
        d[52 + i] = gains.kI[i];
    }
    d[27] = out.err_deg;
    const AP_Motors::SpoolState spool = _motors->get_spool_state();
    const bool spinning = spool != AP_Motors::SpoolState::SHUT_DOWN && spool != AP_Motors::SpoolState::GROUND_IDLE;
    d[28] = float((sat[0] ? 1 : 0) | (sat[1] ? 2 : 0) | (sat[2] ? 4 : 0) | (bad ? 8 : 0) | (gains.l1_on ? 16 : 0) |
                  (spinning ? 32 : 0));
    d[29] = float(_handbacks);
    d[30] = float(t_us);
    d[31] = dt;
    d[32] = q_body.q1; d[33] = q_body.q2; d[34] = q_body.q3; d[35] = q_body.q4;
    d[36] = q_target.q1; d[37] = q_target.q2; d[38] = q_target.q3; d[39] = q_target.q4;
    d[55] = m_rp;
    d[56] = m_y;
    d[57] = 1.0f;
    gcs().send_to_active_channels(MAVLINK_MSG_ID_DEBUG_FLOAT_ARRAY, (const char *)&pkt);
}

// Called by the frontend when we are switched on (and by us on the ground).
// Bumpless switch-on: the adaptive moment starts at what the stock rate
// integrators are holding (the trim against a CG offset, a weak motor ...),
// instead of at zero.
void AC_CustomControl_Pegasus::reset(void)
{
    pg_att_reset(&_mem);
    _dwd_filt.zero();
    _have_last = false;

    _trim_mix = Vector3f{_att_control->get_rate_roll_pid().get_i(),
                         _att_control->get_rate_pitch_pid().get_i(),
                         _att_control->get_rate_yaw_pid().get_i()};
    const float trim[3] = {_trim_mix.x * mix_rp(), _trim_mix.y * mix_rp(), _trim_mix.z * mix_y()};
    for (uint8_t i = 0; i < 3; i++) {
        _mem.u_ad[i] = trim[i];
        _mem.lp1[i] = trim[i];
        _mem.sigma[i] = -trim[i];
        _mem.M_act[i] = trim[i];
    }
}

// Called by the frontend after it reset the stock controller (switch-off, or our
// own hand-back). Bumpless switch-off: the stock rate integrators start at the
// moment we were holding against unknown moments, instead of at zero.
void AC_CustomControl_Pegasus::handover_to_main(void)
{
    _att_control->get_rate_roll_pid().set_integrator(_trim_mix.x);
    _att_control->get_rate_pitch_pid().set_integrator(_trim_mix.y);
    _att_control->get_rate_yaw_pid().set_integrator(_trim_mix.z);
}

#endif  // AP_CUSTOMCONTROL_PEGASUS_ENABLED

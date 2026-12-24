/*
 * Pegasus quad controller core: geometric control on SO(3)/SE(3) + L1 adaptive.
 * See pegasus_control.h for the conventions.
 *
 * References
 *   Lee, Leok, McClamroch, "Geometric tracking control of a quadrotor UAV on SE(3)", CDC 2010
 *   Goodarzi, Lee, Lee, "Geometric nonlinear PID control of a quadrotor UAV on SE(3)", ECC 2013
 *   Wu, Cheng, ..., Hovakimyan, "L1Quad: L1 adaptive augmentation of geometric control for
 *     agile quadrotors with performance guarantees", IEEE TCST 33(2), 2025 (arXiv 2302.07208)
 */
#include "pegasus_control.h"
#include <math.h>

#define PG_PI 3.14159265f

/* ------------------------------------------------------------ small maths */

static float clampf(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void cross3(const float a[3], const float b[3], float c[3])
{
    c[0] = a[1] * b[2] - a[2] * b[1];
    c[1] = a[2] * b[0] - a[0] * b[2];
    c[2] = a[0] * b[1] - a[1] * b[0];
}

static float dot3(const float a[3], const float b[3])
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

/* C = A^T B (3x3, row-major) */
static void mul_AtB(const float A[9], const float B[9], float C[9])
{
    int i, j;
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            C[3 * i + j] = A[i] * B[j] + A[3 + i] * B[3 + j] + A[6 + i] * B[6 + j];
        }
    }
}

/* y = A^T x */
static void mul_Atx(const float A[9], const float x[3], float y[3])
{
    y[0] = A[0] * x[0] + A[3] * x[1] + A[6] * x[2];
    y[1] = A[1] * x[0] + A[4] * x[1] + A[7] * x[2];
    y[2] = A[2] * x[0] + A[5] * x[1] + A[8] * x[2];
}

void pg_quat_to_R(const float q[4], float R[9])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    const float n = sqrtf(w * w + x * x + y * y + z * z);
    if (n > 1e-6f) {
        w /= n; x /= n; y /= n; z /= n;
    }
    R[0] = 1.0f - 2.0f * (y * y + z * z);
    R[1] = 2.0f * (x * y - w * z);
    R[2] = 2.0f * (x * z + w * y);
    R[3] = 2.0f * (x * y + w * z);
    R[4] = 1.0f - 2.0f * (x * x + z * z);
    R[5] = 2.0f * (y * z - w * x);
    R[6] = 2.0f * (x * z - w * y);
    R[7] = 2.0f * (y * z + w * x);
    R[8] = 1.0f - 2.0f * (x * x + y * y);
}

void pg_R_from_euler(float roll, float pitch, float yaw, float R[9])
{
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);
    R[0] = cp * cy;  R[1] = sr * sp * cy - cr * sy;  R[2] = cr * sp * cy + sr * sy;
    R[3] = cp * sy;  R[4] = sr * sp * sy + cr * cy;  R[5] = cr * sp * sy - sr * cy;
    R[6] = -sp;      R[7] = sr * cp;                 R[8] = cr * cp;
}

/* rotation angle of Rd^T R, degrees */
float pg_att_error_deg(const float R[9], const float Rd[9])
{
    float E[9];
    mul_AtB(Rd, R, E);
    const float c = clampf(0.5f * (E[0] + E[4] + E[8] - 1.0f), -1.0f, 1.0f);
    return acosf(c) * (180.0f / PG_PI);
}

/* ------------------------------------------------------------------ model */

void pg_default_model(pg_model_t *m)
{
    /* sim/model/pegasus_quad.json, 3 Nov 2026 estimates */
    m->mass = 1.35f;
    m->J[0] = 0.009f;
    m->J[1] = 0.009f;
    m->J[2] = 0.017f;
    m->arm = 0.159f;
    m->yaw_coeff = 0.016f;
    m->thrust_max = 8.0f;
    m->motor_tau = 0.05f;
    m->g = 9.80665f;
}

/* --------------------------------------------------------------- attitude */

void pg_att_gains_from_bandwidth(pg_att_gains_t *k, const pg_model_t *m,
                                 float wn_rp, float wn_yaw, float zeta)
{
    const float wn[3] = {wn_rp, wn_rp, wn_yaw};
    int i;
    for (i = 0; i < 3; i++) {
        k->kR[i] = m->J[i] * wn[i] * wn[i];
        k->kW[i] = 2.0f * zeta * m->J[i] * wn[i];
    }
}

void pg_att_default_gains(pg_att_gains_t *k, const pg_model_t *m)
{
    int i;
    /* the same stiffness as the stock default tune (ATC_ANG_*_P 4.5,
     * ATC_RAT_RLL/PIT_P 0.135) on this model: roll/pitch wn 13 rad/s, damping 1.4;
     * yaw 4.5 rad/s. On the vehicle the wrapper takes them from the AutoTuned
     * stock gains instead (CC3_RP_WN = 0), so both arms push equally hard. */
    pg_att_gains_from_bandwidth(k, m, 13.0f, 4.5f, 1.4f);
    for (i = 0; i < 3; i++) {
        k->kI[i] = 0.0f;      /* L1 does the integral's job (as in L1Quad) */
    }
    k->c2 = 2.0f;
    k->i_max = 0.6f;

    /* the stock rate loop's D term too (ATC_RAT_RLL/PIT_D 0.0036, yaw 0, filtered at
     * ATC_RAT_*_FLTD 21 Hz), turned into N m per rad/s^2 on this model */
    k->kD[0] = 0.0036f * 2.0f * m->arm * m->thrust_max;
    k->kD[1] = k->kD[0];
    k->kD[2] = 0.0f;
    k->d_hz = 21.0f;

    /* a_s = -10 1/s as in L1Quad; filter 30 and 30 rad/s (L1Quad used 15 and 5): with 50 ms motors
     * it cuts a kick's peak by ~13 % and its RMS by ~20 % and keeps 12 ms of extra delay margin */
    k->l1_on = 1;
    k->l1_as = -10.0f;
    k->l1_w1 = 30.0f;
    k->l1_w2 = 30.0f;
    k->l1_max = 0.6f;

    /* braking curve: the stock default acceleration limits (ATC_ACCEL_R/P_MAX 110000,
     * ATC_ACCEL_Y_MAX 27000 cdeg/s^2); the wrapper uses the vehicle's own values */
    k->acc_max[0] = 19.2f;
    k->acc_max[1] = 19.2f;
    k->acc_max[2] = 4.71f;

    k->max_err_deg = 60.0f;
}

void pg_att_reset(pg_att_mem_t *mem)
{
    int i;
    for (i = 0; i < 3; i++) {
        mem->eI[i] = 0.0f;
        mem->w_hat[i] = 0.0f;
        mem->sigma[i] = 0.0f;
        mem->lp1[i] = 0.0f;
        mem->u_ad[i] = 0.0f;
        mem->M_act[i] = 0.0f;
        mem->eW_last[i] = 0.0f;
        mem->deW[i] = 0.0f;
    }
    mem->started = 0;
}

void pg_att_step(const pg_model_t *m, const pg_att_gains_t *k,
                 const pg_att_state_t *x, const pg_att_ref_t *r,
                 const int sat_in[3], float dt,
                 pg_att_mem_t *mem, pg_att_out_t *out)
{
    float E[9], wb[3], dwb[3], Jwb[3], gyro_ff[3], Jw[3], wxJw[3];
    int i;
    int sat[3] = {0, 0, 0};
    const int first = !mem->started;

    if (sat_in) {
        for (i = 0; i < 3; i++) {
            sat[i] = sat_in[i];
        }
    }

    if (dt <= 0.0f) {
        dt = 0.0025f;
    }
    if (!mem->started) {
        for (i = 0; i < 3; i++) {
            mem->w_hat[i] = x->w[i];
        }
        mem->started = 1;
    }

    /* 1. errors on SO(3):  E = Rd^T R
     *    e_R = 1/2 (E - E^T)^vee,   e_W = W - R^T Rd Wd = W - E^T Wd */
    mul_AtB(r->Rd, x->R, E);
    out->eR[0] = 0.5f * (E[7] - E[5]);
    out->eR[1] = 0.5f * (E[2] - E[6]);
    out->eR[2] = 0.5f * (E[3] - E[1]);
    mul_Atx(E, r->wd, wb);          /* desired rate, seen in the current body frame */
    mul_Atx(E, r->dwd, dwb);
    for (i = 0; i < 3; i++) {
        out->eW[i] = x->w[i] - wb[i];
    }
    /* how fast the rate error changes (for the D term), low-passed like the stock D term */
    {
        const float a = k->d_hz > 0.0f ? dt / (dt + 1.0f / (2.0f * PG_PI * k->d_hz)) : 1.0f;
        for (i = 0; i < 3; i++) {
            const float raw = first ? 0.0f : (out->eW[i] - mem->eW_last[i]) / dt;
            mem->deW[i] += a * (raw - mem->deW[i]);
            mem->eW_last[i] = out->eW[i];
        }
    }
    out->err_deg = acosf(clampf(0.5f * (E[0] + E[4] + E[8] - 1.0f), -1.0f, 1.0f)) * (180.0f / PG_PI);
    out->too_far = out->err_deg > k->max_err_deg;

    /* 2. integral term (frozen on an axis while the mixer limits it) */
    for (i = 0; i < 3; i++) {
        if (!sat[i]) {
            /* i_max limits the moment the integral can add, N m */
            const float lim = k->kI[i] > 1e-9f ? k->i_max / k->kI[i] : 0.0f;
            mem->eI[i] = clampf(mem->eI[i] + (out->eW[i] + k->c2 * out->eR[i]) * dt, -lim, lim);
        }
    }

    /* 3. geometric moment (Goodarzi form, plus the stock rate loop's D term):
     *    M = -kR eR - kW eW - kD eW' - kI eI + wb x J wb + J (R^T Rd dWd)
     *    The feedforward uses only the DESIRED motion; nothing cancels the
     *    measured dynamics, so this is not feedback linearization. */
    for (i = 0; i < 3; i++) {
        Jwb[i] = m->J[i] * wb[i];
    }
    cross3(wb, Jwb, gyro_ff);
    for (i = 0; i < 3; i++) {
        /* stiffness: -kR eR = -kW (kR/kW) eR, i.e. the error asks for a return rate of
         * (kR/kW) eR. For large errors that rate is capped at sqrt(2 a |e|), the fastest the
         * motors can still brake from (a = acc_max), so a big kick does not swing past. */
        float stiff = -k->kR[i] * out->eR[i];
        if (k->acc_max[i] > 0.0f && k->kW[i] > 1e-9f && k->kR[i] > 1e-9f) {
            const float kp = k->kR[i] / k->kW[i];
            const float lin = k->acc_max[i] / (kp * kp);
            const float e = fabsf(out->eR[i]);
            if (e > lin) {
                const float v = sqrtf(2.0f * k->acc_max[i] * (e - 0.5f * lin));
                stiff = -k->kW[i] * (out->eR[i] > 0.0f ? v : -v);
            }
        }
        out->M_stiff[i] = stiff;
        out->M_damp[i] = -k->kW[i] * out->eW[i] - k->kD[i] * mem->deW[i];
        out->M_geo[i] = stiff + out->M_damp[i] - k->kI[i] * mem->eI[i]
                        + gyro_ff[i] + m->J[i] * dwb[i];
    }

    /* 4. L1 adaptive moment
     *    predictor:   J w_hat' = M_act + sigma - w x J w + J a_s (w_hat - w)
     *    adaptation:  sigma = -J mu (w_hat - w),  mu = a_s e^(a_s T) / (e^(a_s T) - 1)
     *    control:     u_ad = -C(s) sigma, C = two first-order low-pass stages */
    {
        const float eaT = expf(k->l1_as * dt);
        const float mu = k->l1_as * eaT / (eaT - 1.0f);
        const float a1 = expf(-k->l1_w1 * dt);
        const float a2 = expf(-k->l1_w2 * dt);
        const float b = 1.0f - expf(-dt / (m->motor_tau > 1e-3f ? m->motor_tau : 1e-3f));

        for (i = 0; i < 3; i++) {
            const float z = mem->w_hat[i] - x->w[i];
            if (x->has_applied || !sat[i]) {
                /* with the moment the motors really got, the prediction stays right
                 * while they saturate, so the estimate keeps following the disturbance
                 * and lets go as soon as it ends */
                mem->sigma[i] = -m->J[i] * mu * z;
            } else {
                /* saturated and blind to what the motors did: we cannot tell a disturbance
                 * from our own clipped command. Let the estimate fade (about 0.1 s): holding
                 * it can keep the axis saturated after the disturbance is gone. */
                mem->sigma[i] *= 1.0f - dt / (dt + 0.1f);
                mem->w_hat[i] = x->w[i];
            }
            mem->lp1[i] = a1 * mem->lp1[i] + (1.0f - a1) * (-mem->sigma[i]);
            mem->u_ad[i] = clampf(a2 * mem->u_ad[i] + (1.0f - a2) * mem->lp1[i], -k->l1_max, k->l1_max);
            out->u_ad[i] = k->l1_on ? mem->u_ad[i] : 0.0f;
            out->M[i] = out->M_geo[i] + out->u_ad[i];

            /* the motors lag the command: feed the predictor the moment they
             * are actually producing, otherwise the lag looks like a disturbance */
            mem->M_act[i] += b * ((x->has_applied ? x->M_applied[i] : out->M[i]) - mem->M_act[i]);
        }

        for (i = 0; i < 3; i++) {
            Jw[i] = m->J[i] * x->w[i];
        }
        cross3(x->w, Jw, wxJw);
        for (i = 0; i < 3; i++) {
            const float wdot = (mem->M_act[i] + mem->sigma[i] - wxJw[i]) / m->J[i]
                               + k->l1_as * (mem->w_hat[i] - x->w[i]);
            mem->w_hat[i] += wdot * dt;
        }
    }
}

/* --------------------------------------------------------------- position */

void pg_pos_default_gains(pg_pos_gains_t *k, const pg_model_t *m)
{
    /* horizontal wn 2 rad/s, vertical 2.5 rad/s, damping 1 */
    const float wn[3] = {2.0f, 2.0f, 2.5f};
    int i;
    for (i = 0; i < 3; i++) {
        k->kx[i] = m->mass * wn[i] * wn[i];
        k->kv[i] = 2.0f * m->mass * wn[i];
    }
    k->max_tilt_deg = 35.0f;
}

void pg_pos_step(const pg_model_t *m, const pg_pos_gains_t *k,
                 const pg_pos_state_t *x, const pg_pos_ref_t *r, pg_pos_out_t *out)
{
    float A[3], b1d[3], b2d[3], b1[3], b3d[3], n;
    int i;

    /* A = -kx ex - kv ev - m g e3 + m a_d   (NED, e3 down) */
    for (i = 0; i < 3; i++) {
        A[i] = -k->kx[i] * (x->x[i] - r->x[i]) - k->kv[i] * (x->v[i] - r->v[i]) + m->mass * r->a[i];
    }
    A[2] -= m->mass * m->g;

    /* keep the thrust pointing up and the tilt within limits */
    if (A[2] > -0.2f * m->mass * m->g) {
        A[2] = -0.2f * m->mass * m->g;
    }
    {
        const float h = sqrtf(A[0] * A[0] + A[1] * A[1]);
        const float h_max = -A[2] * tanf(k->max_tilt_deg * (PG_PI / 180.0f));
        if (h > h_max && h > 1e-6f) {
            A[0] *= h_max / h;
            A[1] *= h_max / h;
        }
    }

    /* desired thrust axis b3d = -A/|A|, and thrust f = -A . (R e3) */
    n = sqrtf(dot3(A, A));
    for (i = 0; i < 3; i++) {
        b3d[i] = -A[i] / n;
        out->b3d[i] = b3d[i];
    }
    {
        const float Re3[3] = {x->R[2], x->R[5], x->R[8]};
        out->f = -dot3(A, Re3);
        if (out->f < 0.0f) {
            out->f = 0.0f;
        }
    }

    /* desired attitude from b3d and the heading: b2d = b3d x b1d / |.|, b1 = b2d x b3d */
    b1d[0] = cosf(r->yaw);
    b1d[1] = sinf(r->yaw);
    b1d[2] = 0.0f;
    cross3(b3d, b1d, b2d);
    n = sqrtf(dot3(b2d, b2d));
    for (i = 0; i < 3; i++) {
        b2d[i] /= n;
    }
    cross3(b2d, b3d, b1);
    for (i = 0; i < 3; i++) {
        out->Rd[3 * i + 0] = b1[i];
        out->Rd[3 * i + 1] = b2d[i];
        out->Rd[3 * i + 2] = b3d[i];
    }
}

/* ------------------------------------------------------------------ mixer */

int pg_mix(const pg_model_t *m, float f, const float M[3], float T[4])
{
    /* motors 1-4 at (x, y) = (-d, d), (d, d), (-d, -d), (d, -d); 1 and 4 spin CW.
     * The rows of the mixer are orthogonal, so its inverse is its transpose
     * scaled by 1/4, 1/(4d^2), 1/(4d^2), 1/(4c^2). */
    const float a = 0.25f * f;
    const float l = M[0] / (4.0f * m->arm);
    const float p = M[1] / (4.0f * m->arm);
    const float y = M[2] / (4.0f * m->yaw_coeff);
    int i, clipped = 0;

    T[0] = a - l - p - y;
    T[1] = a - l + p + y;
    T[2] = a + l - p + y;
    T[3] = a + l + p - y;
    for (i = 0; i < 4; i++) {
        if (T[i] < 0.0f) {
            T[i] = 0.0f;
            clipped = 1;
        } else if (T[i] > m->thrust_max) {
            T[i] = m->thrust_max;
            clipped = 1;
        }
    }
    return clipped;
}

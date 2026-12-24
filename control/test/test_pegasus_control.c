/*
 * Tests for the geometric + L1 controller core against a full rigid-body quad
 * (rotation matrix, gyroscopic term, motor lag, thrust limits). No flight firmware,
 * no MATLAB.
 *
 *   gcc -std=c99 -Wall -Wextra -O2 -I.. test_pegasus_control.c ../pegasus_control.c -lm -o t && ./t
 *
 * Exits 0 when every test passes.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pegasus_control.h"

#define DEG (3.14159265f / 180.0f)

static int failures = 0;

static void check(const char *name, int ok, double value)
{
    printf("%-58s %-4s (%.4g)\n", name, ok ? "ok" : "FAIL", value);
    if (!ok) {
        failures++;
    }
}

/* ------------------------------------------------------------ the "real" quad */

typedef struct {
    float x[3], v[3];   /* NED */
    float R[9];         /* body to world */
    float w[3];         /* body rates */
    float T[4];         /* motor thrusts */
} plant_t;

typedef struct {
    pg_model_t m;       /* true parameters (may differ from the controller's) */
    float d[3];         /* unknown disturbance moment, N m */
} truth_t;

static void rodrigues(const float phi[3], float D[9])
{
    const float th = sqrtf(phi[0] * phi[0] + phi[1] * phi[1] + phi[2] * phi[2]);
    float k[3], s, c;
    int i, j;
    if (th < 1e-9f) {
        for (i = 0; i < 9; i++) {
            D[i] = (i % 4 == 0) ? 1.0f : 0.0f;
        }
        return;
    }
    for (i = 0; i < 3; i++) {
        k[i] = phi[i] / th;
    }
    s = sinf(th);
    c = 1.0f - cosf(th);
    {
        const float K[9] = {0, -k[2], k[1], k[2], 0, -k[0], -k[1], k[0], 0};
        float K2[9];
        for (i = 0; i < 3; i++) {
            for (j = 0; j < 3; j++) {
                K2[3 * i + j] = K[3 * i] * K[j] + K[3 * i + 1] * K[3 + j] + K[3 * i + 2] * K[6 + j];
            }
        }
        for (i = 0; i < 9; i++) {
            D[i] = ((i % 4 == 0) ? 1.0f : 0.0f) + s * K[i] + c * K2[i];
        }
    }
}

static void plant_step(const truth_t *t, const float Tcmd[4], plant_t *p, float dt, int translate)
{
    const pg_model_t *m = &t->m;
    float M[3], f, Jw[3], wxJw[3], D[9], Rn[9], phi[3];
    int i, j;
    for (i = 0; i < 4; i++) {
        float c = Tcmd[i] < 0 ? 0 : (Tcmd[i] > m->thrust_max ? m->thrust_max : Tcmd[i]);
        p->T[i] += (c - p->T[i]) * (1.0f - expf(-dt / m->motor_tau));
    }
    f = p->T[0] + p->T[1] + p->T[2] + p->T[3];
    M[0] = m->arm * (-p->T[0] - p->T[1] + p->T[2] + p->T[3]) + t->d[0];
    M[1] = m->arm * (-p->T[0] + p->T[1] - p->T[2] + p->T[3]) + t->d[1];
    M[2] = m->yaw_coeff * (-p->T[0] + p->T[1] + p->T[2] - p->T[3]) + t->d[2];
    for (i = 0; i < 3; i++) {
        Jw[i] = m->J[i] * p->w[i];
    }
    wxJw[0] = p->w[1] * Jw[2] - p->w[2] * Jw[1];
    wxJw[1] = p->w[2] * Jw[0] - p->w[0] * Jw[2];
    wxJw[2] = p->w[0] * Jw[1] - p->w[1] * Jw[0];
    for (i = 0; i < 3; i++) {
        p->w[i] += (M[i] - wxJw[i]) / m->J[i] * dt;
        phi[i] = p->w[i] * dt;
    }
    rodrigues(phi, D);
    for (i = 0; i < 3; i++) {
        for (j = 0; j < 3; j++) {
            Rn[3 * i + j] = p->R[3 * i] * D[j] + p->R[3 * i + 1] * D[3 + j] + p->R[3 * i + 2] * D[6 + j];
        }
    }
    memcpy(p->R, Rn, sizeof(Rn));
    if (translate) {
        for (i = 0; i < 3; i++) {
            const float a = -f * p->R[3 * i + 2] / m->mass + (i == 2 ? m->g : 0.0f);
            p->v[i] += a * dt;
            p->x[i] += p->v[i] * dt;
        }
    }
}

/* ------------------------------------------------------- flying an attitude test */

typedef struct {
    float peak_err_deg;      /* largest error after the first 0.2 s */
    float final_err_deg;
    float max_after_1s;      /* largest error after 1 s */
    int finite;
} result_t;

/* Hold a constant attitude target. Thrust is set to hover so only attitude matters. */
static result_t fly_attitude(const pg_model_t *ctrl, const truth_t *truth, const pg_att_gains_t *k,
                             const float R0[9], const float Rd[9], float seconds)
{
    plant_t p;
    pg_att_mem_t mem;
    pg_att_state_t xs = {0};
    pg_att_ref_t ref;
    pg_att_out_t out;
    result_t res = {0, 0, 0, 1};
    float Tcmd[4];
    const float dt_plant = 0.0005f, dt_ctrl = 0.0025f;
    const int ratio = 5;
    int i, n;

    memset(&p, 0, sizeof(p));
    memcpy(p.R, R0, sizeof(p.R));
    for (i = 0; i < 4; i++) {
        p.T[i] = truth->m.mass * truth->m.g / 4.0f;
        Tcmd[i] = p.T[i];
    }
    memset(&ref, 0, sizeof(ref));
    memcpy(ref.Rd, Rd, sizeof(ref.Rd));
    pg_att_reset(&mem);

    n = (int)(seconds / dt_plant);
    for (i = 0; i < n; i++) {
        const float t = i * dt_plant;
        if (i % ratio == 0) {
            memcpy(xs.R, p.R, sizeof(xs.R));
            memcpy(xs.w, p.w, sizeof(xs.w));
            pg_att_step(ctrl, k, &xs, &ref, NULL, dt_ctrl, &mem, &out);
            pg_mix(ctrl, ctrl->mass * ctrl->g, out.M, Tcmd);
        }
        plant_step(truth, Tcmd, &p, dt_plant, 0);
        {
            const float e = pg_att_error_deg(p.R, Rd);
            if (!isfinite(e)) {
                res.finite = 0;
                return res;
            }
            if (t > 0.2f && e > res.peak_err_deg) {
                res.peak_err_deg = e;
            }
            if (t > 1.0f && e > res.max_after_1s) {
                res.max_after_1s = e;
            }
            res.final_err_deg = e;
        }
    }
    return res;
}

int main(void)
{
    pg_model_t m;
    pg_att_gains_t k, k_pd, k_pid;
    truth_t truth;
    float I3[9], R0[9], Rd[9];
    result_t r;
    int i;

    pg_default_model(&m);
    pg_att_default_gains(&k, &m);
    k_pd = k;
    k_pd.l1_on = 0;                      /* plain geometric PD */
    k_pid = k_pd;
    for (i = 0; i < 3; i++) {
        k_pid.kI[i] = 0.3f * k_pid.kR[i];  /* geometric PID (Goodarzi) */
    }
    truth.m = m;
    memset(truth.d, 0, sizeof(truth.d));
    pg_R_from_euler(0, 0, 0, I3);

    /* 1. the attitude error vector */
    {
        pg_att_mem_t mem;
        pg_att_out_t out;
        pg_att_state_t xs;
        pg_att_ref_t ref;
        memset(&xs, 0, sizeof(xs));
        memset(&ref, 0, sizeof(ref));
        pg_R_from_euler(0.1f, 0, 0, xs.R);
        memcpy(ref.Rd, I3, sizeof(I3));
        pg_att_reset(&mem);
        pg_att_step(&m, &k_pd, &xs, &ref, NULL, 0.0025f, &mem, &out);
        check("e_R of a 0.1 rad roll is (sin 0.1, 0, 0)",
              fabsf(out.eR[0] - sinf(0.1f)) < 1e-5f && fabsf(out.eR[1]) < 1e-6f && fabsf(out.eR[2]) < 1e-6f,
              out.eR[0]);
        check("...and the moment pushes back (M_x < 0)", out.M[0] < 0, out.M[0]);
    }

    /* 2. 20 degree roll step */
    pg_R_from_euler(20 * DEG, 0, 0, Rd);
    r = fly_attitude(&m, &truth, &k, I3, Rd, 3.0f);
    check("20 deg roll step settles (< 0.5 deg after 3 s)", r.final_err_deg < 0.5f, r.final_err_deg);

    /* 3. combined roll, pitch and yaw step */
    pg_R_from_euler(15 * DEG, -10 * DEG, 45 * DEG, Rd);
    r = fly_attitude(&m, &truth, &k, I3, Rd, 4.0f);
    check("roll 15, pitch -10, yaw 45 step settles (< 1 deg)", r.final_err_deg < 1.0f, r.final_err_deg);

    /* 4. large angle: start rolled 150 degrees (almost upside down) */
    pg_R_from_euler(150 * DEG, 0, 0, R0);
    r = fly_attitude(&m, &truth, &k_pd, R0, I3, 4.0f);
    check("recovers from 150 deg roll (no Euler angles, no small-angle shortcut)",
          r.finite && r.final_err_deg < 1.0f, r.final_err_deg);

    /* 5. constant unknown moment (an off-centre payload: 0.15 N m on roll) */
    truth.d[0] = 0.15f;
    r = fly_attitude(&m, &truth, &k_pd, I3, I3, 10.0f);
    {
        const float pd_err = r.final_err_deg;
        result_t r_pid = fly_attitude(&m, &truth, &k_pid, I3, I3, 10.0f);
        result_t r_l1 = fly_attitude(&m, &truth, &k, I3, I3, 10.0f);
        check("off-centre load: plain geometric PD keeps an offset (> 5 deg)", pd_err > 5.0f, pd_err);
        check("off-centre load: geometric PID removes it (< 1 deg)", r_pid.final_err_deg < 1.0f, r_pid.final_err_deg);
        check("off-centre load: L1 removes it (< 0.5 deg)", r_l1.final_err_deg < 0.5f, r_l1.final_err_deg);
        printf("    worst error after 1 s: PD %.2f, PID %.2f, L1 %.2f deg\n",
               (double)r.max_after_1s, (double)r_pid.max_after_1s, (double)r_l1.max_after_1s);
    }
    truth.d[0] = 0.0f;

    /* 6. the controller's inertia is wrong by +-40 % */
    pg_R_from_euler(20 * DEG, 10 * DEG, 0, Rd);
    for (i = 0; i < 2; i++) {
        const float s = i == 0 ? 1.4f : 0.6f;
        truth_t t2 = truth;
        char name[80];
        t2.m.J[0] *= s; t2.m.J[1] *= s; t2.m.J[2] *= s;
        r = fly_attitude(&m, &t2, &k, I3, Rd, 4.0f);
        snprintf(name, sizeof(name), "real inertia x%.1f of the model: still settles (< 1 deg)", (double)s);
        check(name, r.finite && r.final_err_deg < 1.0f, r.final_err_deg);
    }

    /* 7. motors slower than the model (80 ms instead of 50 ms) */
    {
        truth_t t2 = truth;
        t2.m.motor_tau = 0.08f;
        r = fly_attitude(&m, &t2, &k, I3, Rd, 4.0f);
        check("motors 60 % slower than modelled: still settles (< 1 deg)", r.finite && r.final_err_deg < 1.0f,
              r.final_err_deg);
    }

    /* 8. SE(3): position control with the attitude controller inside */
    {
        pg_pos_gains_t kp;
        pg_pos_state_t ps;
        pg_pos_ref_t pr;
        pg_pos_out_t po;
        pg_att_mem_t mem;
        pg_att_state_t xs = {0};
        pg_att_ref_t ref;
        pg_att_out_t out;
        plant_t p;
        float Tcmd[4], max_tilt = 0.0f;
        const float dt_plant = 0.0005f;
        int n;

        pg_pos_default_gains(&kp, &m);
        memset(&p, 0, sizeof(p));
        memcpy(p.R, I3, sizeof(I3));
        p.x[2] = -2.0f;
        for (i = 0; i < 4; i++) {
            p.T[i] = m.mass * m.g / 4.0f;
            Tcmd[i] = p.T[i];
        }
        memset(&pr, 0, sizeof(pr));
        pr.x[0] = 3.0f;     /* 3 m north */
        pr.x[2] = -3.0f;    /* and 1 m up */
        pr.yaw = 30 * DEG;
        memset(&ref, 0, sizeof(ref));
        pg_att_reset(&mem);

        for (n = 0; n < (int)(8.0f / dt_plant); n++) {
            if (n % 5 == 0) {
                memcpy(ps.x, p.x, sizeof(ps.x));
                memcpy(ps.v, p.v, sizeof(ps.v));
                memcpy(ps.R, p.R, sizeof(ps.R));
                pg_pos_step(&m, &kp, &ps, &pr, &po);
                memcpy(ref.Rd, po.Rd, sizeof(po.Rd));
                memcpy(xs.R, p.R, sizeof(xs.R));
                memcpy(xs.w, p.w, sizeof(xs.w));
                pg_att_step(&m, &k, &xs, &ref, NULL, 0.0025f, &mem, &out);
                pg_mix(&m, po.f, out.M, Tcmd);
            }
            plant_step(&truth, Tcmd, &p, dt_plant, 1);
            {
                const float tilt = acosf(p.R[8] > 1.0f ? 1.0f : p.R[8]) / DEG;
                if (tilt > max_tilt) {
                    max_tilt = tilt;
                }
            }
        }
        {
            const float ex = sqrtf((p.x[0] - 3) * (p.x[0] - 3) + p.x[1] * p.x[1] + (p.x[2] + 3) * (p.x[2] + 3));
            const float yaw = atan2f(p.R[3], p.R[0]) / DEG;
            check("SE(3): 3 m north + 1 m up reached (< 5 cm after 8 s)", ex < 0.05f, ex);
            check("SE(3): heading 30 deg reached (< 1 deg)", fabsf(yaw - 30.0f) < 1.0f, yaw);
            check("SE(3): tilt stayed within the 35 deg limit", max_tilt < 36.0f, max_tilt);
        }
    }

    /* 9. mixer round trip */
    {
        const float M[3] = {0.2f, -0.1f, 0.03f};
        float T[4];
        const int clipped = pg_mix(&m, 12.0f, M, T);
        const float d = m.arm, c = m.yaw_coeff;
        const float err = fabsf(T[0] + T[1] + T[2] + T[3] - 12.0f)
                        + fabsf(d * (-T[0] - T[1] + T[2] + T[3]) - M[0])
                        + fabsf(d * (-T[0] + T[1] - T[2] + T[3]) - M[1])
                        + fabsf(c * (-T[0] + T[1] + T[2] - T[3]) - M[2]);
        check("mixer round trip", !clipped && err < 1e-4f, err);
    }

    printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}

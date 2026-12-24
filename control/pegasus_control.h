/*
 * Pegasus quad controller core, plain C (C99, also valid C++).
 *
 * Geometric nonlinear control with L1 adaptive augmentation:
 *   - attitude: geometric tracking on SO(3) (Lee, Leok & McClamroch 2010), in the
 *     "geometric PID" form of Goodarzi, Lee & Lee 2013, plus the L1 adaptive moment
 *     term of L1Quad (Wu et al. 2023/2025)
 *   - position: geometric tracking on SE(3) (Lee 2010): total thrust and desired
 *     attitude from the position error (used in Simulink now, firmware later)
 *
 * Nothing is linearized and no Euler angles are used: errors are defined on the
 * rotation group itself, and stability follows from Lee's Lyapunov function.
 *
 * The one copy of our controller, used by:
 *   - SITL and the real board  (firmware/controller/AC_CustomControl_Pegasus.cpp)
 *   - MATLAB / Simulink                  (C Caller block or MEX)
 *   - the C tests                        (control/test/)
 *
 * Frames: world NED (e3 points down), body FRD. Rotation matrices R map body to
 * world and are stored row-major: R[3*i + j] = R_ij. Units SI, radians.
 */
#ifndef PEGASUS_CONTROL_H
#define PEGASUS_CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------- model */

/* Physical model. Values come from sim/model/pegasus_quad.json. */
typedef struct {
    float mass;        /* kg */
    float J[3];        /* principal inertia Jxx, Jyy, Jzz, kg m^2 */
    float arm;         /* motor distance from each body axis, m (X quad: radius * sin 45) */
    float yaw_coeff;   /* reaction torque per newton of thrust, m */
    float thrust_max;  /* per motor, N */
    float motor_tau;   /* motor thrust time constant, s */
    float g;           /* m/s^2 */
} pg_model_t;

void pg_default_model(pg_model_t *m);

/* ------------------------------------------------------------- attitude */

/* Gains, set from natural frequency and damping per axis:
 *   kR = J wn^2,  kW = 2 zeta J wn   (small errors then obey J e'' + kW e' + kR e = 0) */
typedef struct {
    float kR[3];       /* N m per rad of attitude error */
    float kW[3];       /* N m per rad/s of rate error */
    float kD[3];       /* N m per rad/s^2: damping on how fast the rate error changes (the stock
                        * rate loop's D term; it pushes against a sudden spin-up, e.g. a kick) */
    float d_hz;        /* low-pass on that derivative, Hz (stock ATC_RAT_*_FLTD) */
    float kI[3];       /* N m per (rad s) of integral error (0 = off) */
    float c2;          /* weight of e_R in the integral e_I = int(e_W + c2 e_R) */
    float i_max;       /* largest moment the integral may add, N m per axis */

    int   l1_on;       /* 1 = add the L1 adaptive moment */
    float l1_as;       /* predictor pole a_s < 0, 1/s */
    float l1_w1;       /* first low-pass stage, rad/s */
    float l1_w2;       /* second low-pass stage, rad/s */
    float l1_max;      /* limit on the adaptive moment, N m per axis */

    /* Braking curve for large errors: the attitude error asks for at most the return rate the
     * motors can still stop from, sqrt(2 acc_max |e|), as the stock angle controller does.
     * Small errors are untouched (kR, kW exactly as set). 0 = off (Lee's linear law). */
    float acc_max[3];  /* rad/s^2 per axis */

    float max_err_deg; /* beyond this attitude error the caller should hand back to stock */
} pg_att_gains_t;

/* Fill kR, kW from wn (rad/s) and zeta for roll/pitch and yaw, using J. */
void pg_att_gains_from_bandwidth(pg_att_gains_t *k, const pg_model_t *m,
                                 float wn_rp, float wn_yaw, float zeta);
void pg_att_default_gains(pg_att_gains_t *k, const pg_model_t *m);

/* Measured state. */
typedef struct {
    float R[9];        /* body to world */
    float w[3];        /* body angular velocity, rad/s */
    /* The moment the mixer really sent to the motors on the previous step, after its own
     * limits (N m; read back from the motor outputs). With it, L1 keeps estimating while the
     * motors saturate instead of holding an old estimate. has_applied = 0 when unknown. */
    float M_applied[3];
    int   has_applied;
} pg_att_state_t;

/* Reference. wd and dwd are in the DESIRED body frame (as Lee defines them). */
typedef struct {
    float Rd[9];       /* desired body to world */
    float wd[3];       /* desired angular velocity */
    float dwd[3];      /* desired angular acceleration */
} pg_att_ref_t;

/* Controller memory. Zero it with pg_att_reset(). */
typedef struct {
    float eI[3];       /* integral of e_W + c2 e_R */
    float w_hat[3];    /* L1 state predictor */
    float sigma[3];    /* L1 disturbance estimate, N m */
    float lp1[3];      /* first filter stage */
    float u_ad[3];     /* adaptive moment, N m */
    float M_act[3];    /* model of the moment the motors are actually producing */
    float eW_last[3];  /* last rate error, for the D term */
    float deW[3];      /* filtered rate of change of the rate error, rad/s^2 */
    int   started;
} pg_att_mem_t;

/* Everything one step produces (also what we log). */
typedef struct {
    float eR[3];       /* attitude error vector (about sin of the error angle) */
    float eW[3];       /* rate error, rad/s */
    float err_deg;     /* attitude error angle, deg */
    float M_stiff[3];  /* its attitude-error (stiffness) part, after the braking curve, N m */
    float M_damp[3];   /* its rate-error (damping) part: -kW eW - kD d(eW)/dt, N m */
    float M_geo[3];    /* geometric part of the moment, N m */
    float u_ad[3];     /* adaptive part, N m */
    float M[3];        /* total moment command, N m */
    int   too_far;     /* 1 = error beyond max_err_deg: hand back to the stock controller */
} pg_att_out_t;

void pg_att_reset(pg_att_mem_t *mem);

/* One control step. sat[i] = 1 while the mixer is limiting axis i (roll,
 * pitch, yaw): it freezes that axis's integral. L1 keeps adapting when the caller
 * gives x->M_applied; without it, a saturated axis's L1 estimate fades out (a held
 * estimate could keep the axis saturated). Pass NULL when nothing saturates. dt in s. */
void pg_att_step(const pg_model_t *m, const pg_att_gains_t *k,
                 const pg_att_state_t *x, const pg_att_ref_t *r,
                 const int sat[3], float dt,
                 pg_att_mem_t *mem, pg_att_out_t *out);

/* ------------------------------------------------------------- position */

typedef struct {
    float kx[3];       /* N per m */
    float kv[3];       /* N per m/s */
    float max_tilt_deg;
} pg_pos_gains_t;

void pg_pos_default_gains(pg_pos_gains_t *k, const pg_model_t *m);

typedef struct {
    float x[3], v[3];  /* position and velocity, NED */
    float R[9];        /* current attitude */
} pg_pos_state_t;

typedef struct {
    float x[3], v[3], a[3];  /* desired position, velocity, acceleration (NED) */
    float yaw;               /* desired heading, rad */
} pg_pos_ref_t;

typedef struct {
    float f;           /* total thrust, N */
    float Rd[9];       /* desired attitude for the attitude controller */
    float b3d[3];      /* desired thrust axis (body z, pointing down) */
} pg_pos_out_t;

/* Lee's SE(3) position law: f = -A . R e3, b3d = -A/|A|, with
 * A = -kx ex - kv ev - m g e3 + m a_d. */
void pg_pos_step(const pg_model_t *m, const pg_pos_gains_t *k,
                 const pg_pos_state_t *x, const pg_pos_ref_t *r, pg_pos_out_t *out);

/* ---------------------------------------------------------------- mixer */

/* Inverse of the X-quad mixer: motor thrusts T[0..3] for motors 1-4 (Betaflight
 * order: rear right, front right, rear left, front left) from total thrust f and
 * moment M. Clipped to 0..thrust_max; returns 1 if any motor was clipped. */
int pg_mix(const pg_model_t *m, float f, const float M[3], float T[4]);

/* ---------------------------------------------------------------- maths */

void pg_quat_to_R(const float q[4], float R[9]);     /* q = w, x, y, z (body to world) */
void pg_R_from_euler(float roll, float pitch, float yaw, float R[9]);
float pg_att_error_deg(const float R[9], const float Rd[9]);

#ifdef __cplusplus
}
#endif

#endif /* PEGASUS_CONTROL_H */

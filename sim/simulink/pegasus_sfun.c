/*
 * pegasus_sfun.c: our controller (quad/control/pegasus_control.c) as Simulink blocks (22 Nov 2026).
 *
 * The same C code that runs in the firmware on the flight controller, compiled into a C MEX S-function, so the Simulink model
 * flies exactly what the drone flies. One file, three blocks (parameter 1 picks which):
 *   1  Position controller   pg_pos_step  in: x(3) v(3) euler(3) ref(10)          out: f(1) Rd(9, row-major)
 *   2  Attitude controller   pg_att_step  in: euler(3) w(3) Rd(9) M_applied(3)    out: M(3) log(25)
 *   3  Mixer                 pg_mix       in: f(1) M(3)                           out: T(4) M_applied(3) clipped(1)
 * Parameters: 1 block number, 2 model [m Jx Jy Jz d c Tmax tau g], 3 sample time Ts,
 *             4 options: block 2 [l1_on brake_on dterm_on wn_rp wn_yaw zeta kR_all] (wn <= 0: the firmware
 *                        defaults; kR_all > 0: one kR on all three axes, kW = 2 zeta sqrt(kR J), Lee's scalar form),
 *                        block 1 [wn_xy wn_z zeta max_tilt_deg] (<= 0: defaults)
 * Frames as the C core: world NED, body FRD, R body to world. ref = [x_d(3) v_d(3) a_d(3) yaw_d].
 * The attitude log is [M(3) M_stiff(3) M_damp(3) M_geo(3) u_ad(3) sigma(3) e_R(3) e_W(3) err_deg].
 *
 * Build (MATLAB, this folder):  mex pegasus_sfun.c ../../control/pegasus_control.c -I../../control
 * (build_pegasus_closedloop.m does it).
 */
#define S_FUNCTION_NAME  pegasus_sfun
#define S_FUNCTION_LEVEL 2

#include <math.h>
#include <string.h>
#include "simstruc.h"
#include "pegasus_control.h"

#define P_BLOCK(S) ((int)mxGetScalar(ssGetSFcnParam(S, 0)))
#define P_MODEL(S) mxGetPr(ssGetSFcnParam(S, 1))
#define P_TS(S)    mxGetScalar(ssGetSFcnParam(S, 2))
#define P_OPT(S)   mxGetPr(ssGetSFcnParam(S, 3))
#define P_NOPT(S)  ((int)mxGetNumberOfElements(ssGetSFcnParam(S, 3)))
#define LOG_N 25

static void model_from_param(SimStruct *S, pg_model_t *m)
{
    const real_T *p = P_MODEL(S);
    m->mass = (float)p[0];
    m->J[0] = (float)p[1];
    m->J[1] = (float)p[2];
    m->J[2] = (float)p[3];
    m->arm = (float)p[4];
    m->yaw_coeff = (float)p[5];
    m->thrust_max = (float)p[6];
    m->motor_tau = (float)p[7];
    m->g = (float)p[8];
}

static double opt(SimStruct *S, int i, double dflt)
{
    return i < P_NOPT(S) ? P_OPT(S)[i] : dflt;
}

static void in_port(SimStruct *S, int port, int width)
{
    ssSetInputPortWidth(S, port, width);
    ssSetInputPortDirectFeedThrough(S, port, 1);
    ssSetInputPortRequiredContiguous(S, port, 1);
}

static void mdlInitializeSizes(SimStruct *S)
{
    int block;
    ssSetNumSFcnParams(S, 4);
    if (ssGetNumSFcnParams(S) != ssGetSFcnParamsCount(S)) {
        return;
    }
    for (block = 0; block < 4; block++) {
        ssSetSFcnParamTunable(S, block, 0);
    }
    block = P_BLOCK(S);
    ssSetNumContStates(S, 0);
    ssSetNumDiscStates(S, 0);
    if (block == 1) {
        if (!ssSetNumInputPorts(S, 4)) return;
        in_port(S, 0, 3);
        in_port(S, 1, 3);
        in_port(S, 2, 3);
        in_port(S, 3, 10);
        if (!ssSetNumOutputPorts(S, 2)) return;
        ssSetOutputPortWidth(S, 0, 1);
        ssSetOutputPortWidth(S, 1, 9);
        ssSetNumDWork(S, 0);
    } else if (block == 2) {
        if (!ssSetNumInputPorts(S, 4)) return;
        in_port(S, 0, 3);
        in_port(S, 1, 3);
        in_port(S, 2, 9);
        in_port(S, 3, 3);
        if (!ssSetNumOutputPorts(S, 2)) return;
        ssSetOutputPortWidth(S, 0, 3);
        ssSetOutputPortWidth(S, 1, LOG_N);
        ssSetNumDWork(S, 1);
        ssSetDWorkWidth(S, 0, (int_T)sizeof(pg_att_mem_t));
        ssSetDWorkDataType(S, 0, SS_UINT8);
    } else if (block == 3) {
        if (!ssSetNumInputPorts(S, 2)) return;
        in_port(S, 0, 1);
        in_port(S, 1, 3);
        if (!ssSetNumOutputPorts(S, 3)) return;
        ssSetOutputPortWidth(S, 0, 4);
        ssSetOutputPortWidth(S, 1, 3);
        ssSetOutputPortWidth(S, 2, 1);
        ssSetNumDWork(S, 0);
    } else {
        ssSetErrorStatus(S, "pegasus_sfun: parameter 1 must be 1 (position), 2 (attitude) or 3 (mixer)");
        return;
    }
    ssSetNumSampleTimes(S, 1);
    ssSetNumRWork(S, 0);
    ssSetNumIWork(S, 0);
    ssSetNumPWork(S, 0);
    ssSetNumModes(S, 0);
    ssSetNumNonsampledZCs(S, 0);
    ssSetOptions(S, SS_OPTION_EXCEPTION_FREE_CODE);
}

static void mdlInitializeSampleTimes(SimStruct *S)
{
    ssSetSampleTime(S, 0, P_TS(S));
    ssSetOffsetTime(S, 0, 0.0);
}

#define MDL_START
static void mdlStart(SimStruct *S)
{
    if (P_BLOCK(S) == 2) {
        pg_att_reset((pg_att_mem_t *)ssGetDWork(S, 0));
    }
}

static void att_gains(SimStruct *S, const pg_model_t *m, pg_att_gains_t *k)
{
    int i;
    pg_att_default_gains(k, m);
    k->l1_on = opt(S, 0, 1.0) > 0.5;
    if (opt(S, 1, 1.0) < 0.5) {
        for (i = 0; i < 3; i++) k->acc_max[i] = 0.0f;
    }
    if (opt(S, 2, 1.0) < 0.5) {
        for (i = 0; i < 3; i++) k->kD[i] = 0.0f;
    }
    if (opt(S, 3, 0.0) > 0.0) {
        pg_att_gains_from_bandwidth(k, m, (float)opt(S, 3, 13.0), (float)opt(S, 4, 4.5), (float)opt(S, 5, 1.4));
    }
    if (opt(S, 6, 0.0) > 0.0) {            /* one kR for all three axes (Lee's scalar form, for the Lyapunov plot) */
        const double kr = opt(S, 6, 0.0), z = opt(S, 5, 1.4);
        for (i = 0; i < 3; i++) {
            k->kR[i] = (float)kr;
            k->kW[i] = (float)(2.0 * z * sqrt(kr * m->J[i]));
        }
    }
}

static void mdlOutputs(SimStruct *S, int_T tid)
{
    const int block = P_BLOCK(S);
    const float dt = (float)P_TS(S);
    pg_model_t m;
    int i;
    (void)tid;
    model_from_param(S, &m);

    if (block == 1) {
        const real_T *x = ssGetInputPortRealSignal(S, 0);
        const real_T *v = ssGetInputPortRealSignal(S, 1);
        const real_T *e = ssGetInputPortRealSignal(S, 2);
        const real_T *ref = ssGetInputPortRealSignal(S, 3);
        real_T *f = ssGetOutputPortRealSignal(S, 0);
        real_T *Rd = ssGetOutputPortRealSignal(S, 1);
        pg_pos_gains_t k;
        pg_pos_state_t st;
        pg_pos_ref_t r;
        pg_pos_out_t o;
        pg_pos_default_gains(&k, &m);
        if (opt(S, 0, 0.0) > 0.0) {
            const double wn[3] = {opt(S, 0, 2.0), opt(S, 0, 2.0), opt(S, 1, 2.5)};
            const double z = opt(S, 2, 1.0);
            for (i = 0; i < 3; i++) {
                k.kx[i] = (float)(m.mass * wn[i] * wn[i]);
                k.kv[i] = (float)(2.0 * z * m.mass * wn[i]);
            }
        }
        if (opt(S, 3, 0.0) > 0.0) k.max_tilt_deg = (float)opt(S, 3, 35.0);
        for (i = 0; i < 3; i++) {
            st.x[i] = (float)x[i];
            st.v[i] = (float)v[i];
            r.x[i] = (float)ref[i];
            r.v[i] = (float)ref[3 + i];
            r.a[i] = (float)ref[6 + i];
        }
        r.yaw = (float)ref[9];
        pg_R_from_euler((float)e[0], (float)e[1], (float)e[2], st.R);
        pg_pos_step(&m, &k, &st, &r, &o);
        f[0] = o.f;
        for (i = 0; i < 9; i++) Rd[i] = o.Rd[i];
    } else if (block == 2) {
        const real_T *e = ssGetInputPortRealSignal(S, 0);
        const real_T *w = ssGetInputPortRealSignal(S, 1);
        const real_T *Rd = ssGetInputPortRealSignal(S, 2);
        const real_T *Ma = ssGetInputPortRealSignal(S, 3);
        real_T *M = ssGetOutputPortRealSignal(S, 0);
        real_T *lg = ssGetOutputPortRealSignal(S, 1);
        pg_att_mem_t *mem = (pg_att_mem_t *)ssGetDWork(S, 0);
        pg_att_gains_t k;
        pg_att_state_t st;
        pg_att_ref_t r;
        pg_att_out_t o;
        memset(&r, 0, sizeof(r));          /* desired rate and acceleration 0: the position law gives Rd only */
        att_gains(S, &m, &k);
        pg_R_from_euler((float)e[0], (float)e[1], (float)e[2], st.R);
        for (i = 0; i < 3; i++) {
            st.w[i] = (float)w[i];
            st.M_applied[i] = (float)Ma[i];
        }
        st.has_applied = 1;                /* the mixer block gives the moment the motors really got */
        for (i = 0; i < 9; i++) r.Rd[i] = (float)Rd[i];
        pg_att_step(&m, &k, &st, &r, NULL, dt, mem, &o);
        for (i = 0; i < 3; i++) {
            M[i] = o.M[i];
            lg[i] = o.M[i];
            lg[3 + i] = o.M_stiff[i];
            lg[6 + i] = o.M_damp[i];
            lg[9 + i] = o.M_geo[i];
            lg[12 + i] = o.u_ad[i];
            lg[15 + i] = mem->sigma[i];
            lg[18 + i] = o.eR[i];
            lg[21 + i] = o.eW[i];
        }
        lg[24] = o.err_deg;
    } else {
        const real_T *f = ssGetInputPortRealSignal(S, 0);
        const real_T *Min = ssGetInputPortRealSignal(S, 1);
        real_T *T = ssGetOutputPortRealSignal(S, 0);
        real_T *Ma = ssGetOutputPortRealSignal(S, 1);
        real_T *clip = ssGetOutputPortRealSignal(S, 2);
        float Mf[3], Tf[4];
        int c;
        for (i = 0; i < 3; i++) Mf[i] = (float)Min[i];
        c = pg_mix(&m, (float)f[0], Mf, Tf);
        for (i = 0; i < 4; i++) T[i] = Tf[i];
        /* the moment the clipped thrusts really make (the mixer's forward map), for L1 */
        Ma[0] = m.arm * (-Tf[0] - Tf[1] + Tf[2] + Tf[3]);
        Ma[1] = m.arm * (-Tf[0] + Tf[1] - Tf[2] + Tf[3]);
        Ma[2] = m.yaw_coeff * (-Tf[0] + Tf[1] + Tf[2] - Tf[3]);
        clip[0] = c;
    }
}

static void mdlTerminate(SimStruct *S)
{
    (void)S;
}

#ifdef MATLAB_MEX_FILE
#include "simulink.c"
#else
#include "cg_sfun.h"
#endif

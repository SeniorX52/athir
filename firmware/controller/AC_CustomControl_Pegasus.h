#pragma once

/*
  Pegasus custom attitude controller (CC_TYPE = 3).

  Replaces the stock angle P + rate PID cascade with geometric nonlinear
  control on SO(3) plus L1 adaptive augmentation (quad/control/pegasus_control.c).
  This wrapper reads the firmware's attitude, gyro and attitude target, calls the
  plain-C controller and turns its moments (N m) into mixer inputs.

  Source of truth: quad/firmware/controller/ in the Pegasus repo.
  apply_pegasus.sh copies it into libraries/AC_CustomControl/.

  Licence: GNU General Public License, version 3 or later, like the flight
  firmware this file is built into.
*/

#include "AC_CustomControl_config.h"

#if AP_CUSTOMCONTROL_PEGASUS_ENABLED

#include <AP_Common/AP_Common.h>
#include <AP_Param/AP_Param.h>

#include "AC_CustomControl_Backend.h"
#include "pegasus_control.h"

class AC_CustomControl_Pegasus : public AC_CustomControl_Backend {
public:
    AC_CustomControl_Pegasus(AC_CustomControl& frontend, AP_AHRS_View*& ahrs, AC_AttitudeControl*& att_control, AP_MotorsMulticopter*& motors, float dt);

    // run our controller, return roll, pitch, yaw mixer inputs (-1..1)
    Vector3f update(void) override;

    // clear the controller memory (on the ground, and when it is switched on);
    // seeds the adaptive moment from the stock integrators for a bumpless start
    void reset(void) override;

    // control goes back to stock: seed its integrators with our trim
    void handover_to_main(void) override;

    // user settable parameters (CC3_*)
    static const struct AP_Param::GroupInfo var_info[];

protected:
    float _dt;
    pg_att_mem_t _mem;
    Vector3f _wd_last;      // last target angular velocity, for its derivative
    Vector3f _dwd_filt;     // filtered target angular acceleration
    bool _have_last;
    uint32_t _handbacks;    // times we handed back to stock (error too large)
    Vector3f _trim_mix;     // moment we hold against unknown moments, mixer units

    float mix_rp() const;   // N m per unit of mixer input, roll/pitch
    float mix_y() const;    // N m per unit of mixer input, yaw

    // bandwidth-style gains: kR = J wn^2, kW = 2 zeta J wn
    AP_Float _rp_wn;
    AP_Float _y_wn;
    AP_Float _zeta;
    AP_Float _ki;           // integral gain as a fraction of kR (0 = off)

    // L1 adaptive moment
    AP_Int8  _l1_en;
    AP_Float _l1_as;
    AP_Float _l1_w1;
    AP_Float _l1_w2;

    // model (measure these and set them from the ground station)
    AP_Float _ixx;
    AP_Float _iyy;
    AP_Float _izz;
    AP_Float _arm;
    AP_Float _yaw_c;
    AP_Float _tmax;
    AP_Float _tau;

    // safety
    AP_Float _max_err;

    // braking curve for large errors (the firmware's acceleration limits), 1 = on
    AP_Int8  _brake;

    // which attitude law flies: 0 = ours, 1/2 = the team's Milestone 2 Euler-angle FL (I/O linearization),
    // 3 = the team's sliding mode control (for comparisons)
    AP_Int8  _law;

    // sliding mode control (LAW 3): switching gain (rad/s^2) and boundary layer (rad/s), roll/pitch and yaw
    AP_Float _smc_eta;
    AP_Float _smc_phi;
    AP_Float _smc_yeta;
    AP_Float _smc_yphi;

    // what the mixer really sent last loop (mixer units), read back from the motors, for L1
    bool applied_mix(Vector3f &mix);
    int16_t _yaw_agree;     // >= 0: yaw factor = -2 x roll x pitch factor (front-right motor CCW)

    // live view for the ATHIR app's Controller tab: every term of the moment, sent as
    // DEBUG_FLOAT_ARRAY "PGC" (layout in send_viz) this many times a second (0 = off)
    AP_Int8  _viz_hz;
    uint32_t _viz_last_ms;
    void send_viz(const pg_att_out_t &out, const pg_att_gains_t &gains, const pg_att_state_t &x,
                  const Quaternion &q_body, const Quaternion &q_target, const Vector3f &wd,
                  const Vector3f &cmd, const int sat[3], bool bad, float dt, uint32_t t_us,
                  float m_rp, float m_y);
};

#endif  // AP_CUSTOMCONTROL_PEGASUS_ENABLED

function [P, Pc] = pegasus_closedloop_params()
%PEGASUS_CLOSEDLOOP_PARAMS  Parameters of the closed-loop model: the plant P and our controller Pc.
%   P  = the quad (pegasus_openloop_params.m, the 11 Nov data sheet) plus P.eff, each motor's thrust
%        efficiency (1 = as rated; a weak motor < 1), for the "model error" tests.
%   Pc = what the controller believes and how it runs:
%        Pc.model = [m Jx Jy Jz d c Tmax tau g], the controller's own model (by default the same numbers
%                   as the plant; run_closedloop.m changes the PLANT to test model errors)
%        Pc.Ts    = 1/400 s, the flight controller's loop rate (SCHED_LOOP_RATE 400)
%        Pc.att   = [l1_on brake_on dterm_on wn_rp wn_yaw zeta]; wn <= 0 keeps the firmware's defaults
%                   (roll/pitch 13 rad/s, yaw 4.5 rad/s, damping 1.4, the stiffness of the stock tune)
%        Pc.pos   = [wn_xy wn_z zeta max_tilt_deg]; <= 0 keeps the defaults (2, 2.5 rad/s, 1, 35 deg)

P = pegasus_openloop_params();
P.eff = [1 1 1 1];

Pc.model = [P.m, P.Ix, P.Iy, P.Iz, P.d, P.c, P.Tmax, P.tau, P.g];
Pc.Ts = 1 / 400;
Pc.att = [1 1 1 0 0 0];
Pc.pos = [0 0 0 0];
end

function xdot = quad_eom_dist(x, u, d, P)
%QUAD_EOM_DIST  quad_eom.m plus a kick: the closed-loop model's rigid body.
%   d = [a_b(3); alpha_b(3)]: a push as an acceleration in the drone's own axes (m/s^2) and a spin as an
%   angular acceleration (rad/s^2), the same two things SITL's SIM_SHOVE_* and SIM_TWIST_* apply, so
%   the Simulink kicks match the SITL kick test (sim/tests/kick_test.py).
%#codegen

xdot = quad_eom(x, u, P);
phi = x(4); th = x(5); psi = x(6);
cph = cos(phi); sph = sin(phi); cth = cos(th); sth = sin(th); cps = cos(psi); sps = sin(psi);
R = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;     % body to world (ZYX)
     cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
     -sth,    sph*cth,               cph*cth];
xdot(7:9) = xdot(7:9) + R * d(1:3);
xdot(10:12) = xdot(10:12) + d(4:6);
end

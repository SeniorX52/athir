function xdot = quad_eom(x, u, P)
%QUAD_EOM  Equations of motion of the Pegasus quad (the report's system model, eqs. 1-3).
%   xdot = QUAD_EOM(x, u, P)
%     x = [x y z  phi theta psi  vN vE vD  p q r]'
%         position in a world frame with z pointing DOWN (north, east, down), m;
%         roll, pitch, yaw (ZYX Euler angles), rad; velocity in the world frame, m/s;
%         body rates p, q, r about x_b (forward), y_b (right), z_b (down), rad/s
%     u = [f L M N]'  total thrust (N) and roll, pitch, yaw moments (N m)
%     P = pegasus_openloop_params()
%   The standard 6-DOF rigid-body model: Newton's law in the world frame, Euler's equations in the body
%   frame, and the Euler angles from the body rates. Checked against MathWorks' Aerospace Blockset
%   "6DOF (Euler Angles)" block by verify_models.m. (quad_eom_simple.m is the near-hover shortcut with the
%   angle rates taken equal to the body rates, kept for that comparison.)
%#codegen

phi = x(4); th = x(5); psi = x(6);
p = x(10); q = x(11); r = x(12);
cph = cos(phi); sph = sin(phi); cth = cos(th); sth = sin(th); cps = cos(psi); sps = sin(psi);

xdot = zeros(12, 1);
xdot(1:3) = x(7:9);

% translation: thrust f along the body's -z axis, turned into the world frame, plus gravity
xdot(7) = -u(1) / P.m * (cph * sth * cps + sph * sps);
xdot(8) = -u(1) / P.m * (cph * sth * sps - sph * cps);
xdot(9) = P.g - u(1) / P.m * cph * cth;

% Euler angle rates from the body rates
xdot(4) = p + (q * sph + r * cph) * sth / cth;
xdot(5) = q * cph - r * sph;
xdot(6) = (q * sph + r * cph) / cth;

% rotation: Euler's equations with the products of inertia neglected
xdot(10) = ((P.Iy - P.Iz) * q * r + u(2)) / P.Ix;
xdot(11) = ((P.Iz - P.Ix) * p * r + u(3)) / P.Iy;
xdot(12) = ((P.Ix - P.Iy) * p * q + u(4)) / P.Iz;
end

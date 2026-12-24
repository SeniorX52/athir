function xdot = quad_eom_simple(x, u, P)
%QUAD_EOM_SIMPLE  The near-hover shortcut of quad_eom.m (the proposal's form, as in Bouabdallah 2005):
%   the Euler angle rates are taken equal to the body rates, so
%     Ix*phi'' = (Iy - Iz)*theta'*psi' + L   (and likewise for pitch and yaw).
%   Exact for one axis at a time; wrong by tens of degrees once the drone tilts a lot while it turns.
%   Kept only so verify_models.m can show the difference.
%   x = [x y z  phi theta psi  vN vE vD  phidot thetadot psidot]', u = [f L M N]'
%#codegen

phi = x(4); th = x(5); psi = x(6);
dphi = x(10); dth = x(11); dpsi = x(12);
f = u(1);

xdot = zeros(12, 1);
xdot(1:6) = x(7:12);
xdot(7) = -f / P.m * (cos(phi) * sin(th) * cos(psi) + sin(phi) * sin(psi));
xdot(8) = -f / P.m * (cos(phi) * sin(th) * sin(psi) - sin(phi) * cos(psi));
xdot(9) = P.g - f / P.m * cos(phi) * cos(th);
xdot(10) = ((P.Iy - P.Iz) * dth  * dpsi + u(2)) / P.Ix;
xdot(11) = ((P.Iz - P.Ix) * dphi * dpsi + u(3)) / P.Iy;
xdot(12) = ((P.Ix - P.Iy) * dphi * dth  + u(4)) / P.Iz;
end

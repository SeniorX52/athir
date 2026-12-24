function [alpha, beta, W] = fl_terms(x, P)
%FL_TERMS  alpha(x) and beta(x) of the outputs y = [z phi theta psi]:  y_ddot = alpha(x) + beta(x) * u.
%   x = [x y z phi theta psi vN vE vD p q r]' (quad_eom.m), u = [f L M N]'.
%   With eta = [phi theta psi]' and eta_dot = W(eta) omega (omega = [p q r]'):
%     z_ddot   = g - (f/m) cos(phi) cos(theta)
%     eta_ddot = W_dot omega + W J^-1 (tau - omega x J omega)
%   so alpha = [g; W_dot omega - W J^-1 (omega x J omega)] and beta = blkdiag(-cos(phi)cos(theta)/m, W J^-1).
%   fl_derivation.m gets the same alpha and beta from Lie derivatives (L_f^2 h and L_g L_f h).
%#codegen

phi = x(4); th = x(5);
om = x(10:12);
cph = cos(phi); sph = sin(phi); cth = cos(th); sth = sin(th); tth = sth / cth;

W = [1, sph * tth, cph * tth;
     0, cph,       -sph;
     0, sph / cth, cph / cth];
etad = W * om;
phid = etad(1); thd = etad(2);
Wd = [0, cph * phid * tth + sph * thd / cth^2,          -sph * phid * tth + cph * thd / cth^2;
      0, -sph * phid,                                   -cph * phid;
      0, (cph * phid * cth + sph * sth * thd) / cth^2,  (-sph * phid * cth + cph * sth * thd) / cth^2];
J = diag([P.Ix, P.Iy, P.Iz]);

alpha = [P.g; Wd * om - W * (J \ cross(om, J * om))];
beta = zeros(4, 4);
beta(1, 1) = -cph * cth / P.m;
beta(2:4, 2:4) = W / J;
end

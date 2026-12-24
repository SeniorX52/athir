function D = fl_derivation()
%FL_DERIVATION  Lie derivatives of the outputs y = [z phi theta psi] along the height-and-attitude model.
%   The subsystem of quad_eom.m that holds the outputs has 8 states  X = [z w phi theta psi p q r]
%   (w = z_dot, the down velocity) and is written  X_dot = f(X) + g(X) u,  u = [f_T L M N]  (f_T = thrust).
%   For each output h_i the script computes L_g h_i, L_f h_i, L_g L_f h_i and L_f^2 h_i (MATLAB Symbolic),
%   shows the relative degree is 2 for all four (total 8 = order of the subsystem: no internal dynamics in it),
%   and that [L_f^2 h_i] and [L_g L_f h_i] are alpha(x) and beta(x) of fl_terms.m. It also checks alpha and
%   beta numerically against quad_eom.m (finite differences of y_dot along the model).
%   Writes fl_derivation.txt.

here = fileparts(mfilename('fullpath'));
fid = fopen(fullfile(here, 'fl_derivation.txt'), 'w');
cleanup = onCleanup(@() fclose(fid));
out = @(varargin) fprintf_both(fid, varargin{:});

z = sym('z', 'real'); w = sym('w', 'real'); phi = sym('phi', 'real'); th = sym('theta', 'real');
ps = sym('psi', 'real'); p = sym('p', 'real'); q = sym('q', 'real'); r = sym('r', 'real');
syms m g Ix Iy Iz positive
X = [z; w; phi; th; ps; p; q; r];
om = [p; q; r];
J = diag([Ix, Iy, Iz]);
W = [1, sin(phi) * tan(th), cos(phi) * tan(th);
     0, cos(phi),           -sin(phi);
     0, sin(phi) / cos(th), cos(phi) / cos(th)];
f = [w; g; W * om; -J \ cross(om, J * om)];                 % drift (u = 0)
gm = [zeros(1, 4);
      -cos(phi) * cos(th) / m, 0, 0, 0;
      zeros(3, 4);
      zeros(3, 1), inv(J)];                                 % input matrix, 8 x 4
h = [z; phi; th; ps];
names = {'z', 'phi', 'theta', 'psi'};

out('Lie derivatives along X_dot = f(X) + g(X) u, X = [z w phi theta psi p q r], u = [f L M N]\n\n');
Lf2 = sym(zeros(4, 1));
LgLf = sym(zeros(4, 4));
for i = 1:4
    dh = jacobian(h(i), X);
    Lgh = simplify(dh * gm);
    Lfh = simplify(dh * f);
    dLfh = jacobian(Lfh, X);
    LgLf(i, :) = simplify(dLfh * gm);
    Lf2(i) = simplify(dLfh * f);
    out('h%d = %s\n', i, names{i});
    out('  L_g h      = %s\n', char(Lgh));
    out('  L_f h      = %s\n', char(Lfh));
    out('  L_g L_f h  = %s\n', char(LgLf(i, :)));
    out('  relative degree r = 2: L_g h = 0 and L_g L_f h ~= 0 (%s)\n\n', ...
        string(all(Lgh == 0) && any(LgLf(i, :) ~= 0)));
end
detb = simplify(det(LgLf));
out('beta = [L_g L_f h_i] (4 x 4), det(beta) = %s\n', char(detb));
out('  zero only at cos(phi) = 0 (and W needs cos(theta) ~= 0): beta is invertible for |phi|, |theta| < 90 deg\n');
out('total relative degree 2+2+2+2 = 8 = order of the subsystem -> no internal dynamics in it\n\n');

% alpha and beta of fl_terms.m are the same expressions
P = pegasus_openloop_params();
rng(3);
err_sym = 0; err_fd = 0;
for k = 1:20
    x = zeros(12, 1);
    x(3) = -2 * rand;  x(4:6) = deg2rad([60 60 180] .* (2 * rand(1, 3) - 1));
    x(7:9) = randn(3, 1); x(10:12) = 2 * randn(3, 1);
    u = [P.m * P.g * (0.5 + rand); 0.2 * randn(3, 1)];
    [al, be] = fl_terms(x, P);
    vals = {z, w, phi, th, ps, p, q, r, m, g, Ix, Iy, Iz};
    nums = {x(3), x(9), x(4), x(5), x(6), x(10), x(11), x(12), P.m, P.g, P.Ix, P.Iy, P.Iz};
    als = double(subs(Lf2, vals, nums));
    bes = double(subs(LgLf, vals, nums));
    err_sym = max(err_sym, max(abs([al - als; be(:) - bes(:)])));
    % y_ddot from the model by finite differences: y_dot = [vD; W(eta) omega] along xdot = quad_eom
    yddot_fd = fd_yddot(x, u, P);
    err_fd = max(err_fd, max(abs(al + be * u - yddot_fd) ./ max(1, abs(yddot_fd))));
end
out('check, 20 random states (tilts up to 60 deg, fast rates):\n');
out('  fl_terms.m alpha, beta vs symbolic L_f^2 h, L_g L_f h: max difference %.1e\n', err_sym);
out('  alpha + beta*u vs y_ddot of quad_eom.m (finite differences): max relative difference %.1e\n', err_fd);
D = struct('Lf2', Lf2, 'LgLf', LgLf, 'detb', detb, 'err_sym', err_sym, 'err_fd', err_fd);
end


function a = fd_yddot(x, u, P)
xd = quad_eom(x, u, P);
hstep = 1e-6;
a = (ydot(x + hstep * xd) - ydot(x - hstep * xd)) / (2 * hstep);
end


function v = ydot(x)
phi = x(4); th = x(5);
W = [1, sin(phi) * tan(th), cos(phi) * tan(th);
     0, cos(phi),           -sin(phi);
     0, sin(phi) / cos(th), cos(phi) / cos(th)];
v = [x(9); W * x(10:12)];
end


function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

function [u, xi_next, e] = fl_controller(x, yd, yd1, yd2, xi, P, C)
%FL_CONTROLLER  Feedback linearization of the height and the three angles (report Section IV).
%   [u, xi_next] = FL_CONTROLLER(x, yd, yd1, yd2, xi, P, C)
%     x            state of quad_eom.m (12x1), measured at the sample time
%     yd, yd1, yd2 wanted outputs [z phi theta psi]' and their first and second derivatives
%     xi           integral of the output errors (only the height uses it, C.ki = [ki 0 0 0])
%     u            [f L M N]' total thrust and moments
%   The law:  e = y - yd,   v = yd2 - kd .* e_dot - kp .* e - ki .* xi,   u = beta(x) \ (v - alpha(x)),
%   which leaves e_ddot + kd e_dot + kp e + ki int(e) = 0 for every output (fl_terms.m gives alpha, beta).
%#codegen

[alpha, beta, W] = fl_terms(x, P);
y = [x(3); x(4); x(5); x(6)];
yd_dot = [x(9); W * x(10:12)];          % z_dot and eta_dot = W omega
e = y - yd;
e(4) = atan2(sin(e(4)), cos(e(4)));     % yaw error on the short way round
ed = yd_dot - yd1;

v = yd2 - C.kd .* ed - C.kp .* e - C.ki .* xi;

% keep the thrust division away from a 90 deg tilt (never reached in the tests)
cc = cos(x(4)) * cos(x(5));
if cc < C.ccmin
    beta(1, 1) = -C.ccmin / P.m;
end
u = beta \ (v - alpha);

xi_next = min(max(xi + C.Ts * e, -C.ximax), C.ximax);
end

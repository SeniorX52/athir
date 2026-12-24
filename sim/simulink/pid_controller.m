function [u, xi_next, e] = pid_controller(x, yd, yd1, yd2, xi, P, C)
%PID_CONTROLLER  A PID per output, tuned at hover: the comparison for the feedback-linearization law.
%   Same gains, same references and the same integral on the height as fl_controller.m, but alpha and beta
%   are frozen at their hover values (alpha = [g 0 0 0]', beta = diag(-1/m, 1/Ix, 1/Iy, 1/Iz)) and the
%   derivative of the angles is taken from the gyro rates p, q, r, as hobby autopilots do:
%     f = m (g - v_z),   L = Ix v_phi,   M = Iy v_theta,   N = Iz v_psi.
%   It does not raise the thrust when the drone tilts and does not cancel the coupling between the axes.
%#codegen

y = [x(3); x(4); x(5); x(6)];
e = y - yd;
e(4) = atan2(sin(e(4)), cos(e(4)));
ed = [x(9); x(10); x(11); x(12)] - yd1;

v = yd2 - C.kd .* ed - C.kp .* e - C.ki .* xi;
u = [P.m * (P.g - v(1)); P.Ix * v(2); P.Iy * v(3); P.Iz * v(4)];

xi_next = min(max(xi + C.Ts * e, -C.ximax), C.ximax);
end

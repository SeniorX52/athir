function [u, xi_next, e] = smc_controller(x, yd, yd1, yd2, xi, P, C)
%SMC_CONTROLLER  Sliding mode control of the height and the three angles (final report, Section IV-B).
%   [u, xi_next] = SMC_CONTROLLER(x, yd, yd1, yd2, xi, P, C)   same inputs and outputs as fl_controller.m
%   Course notation (Lecture 9a, Tutorial 9), per output y_i with the error e = y - y_d (x tilde):
%     sliding variable   s = e_dot + lambda e
%     law                v = yd2 - lambda e_dot - k s - eta sat(s / Phi)        (u_hat - K sat)
%     input              u = beta(x) \ (v - alpha(x))                            (same cancellation as FL)
%   With the model exact, e_ddot = v - yd2, so s_dot = -k s - eta sat(s/Phi): outside the boundary layer
%   s s_dot <= -eta |s| (the sliding condition) as long as the model error stays below eta. Inside the layer
%   the error is bounded by Phi / lambda. With eta = 0 the law is the FL's PD with kp = k lambda,
%   kd = k + lambda, so lambda = k = wn gives exactly the FL gains: the only change is the switching term.
%   No integral term (xi is passed through unchanged).
%#codegen

[alpha, beta, W] = fl_terms(x, P);
y = [x(3); x(4); x(5); x(6)];
y_dot = [x(9); W * x(10:12)];           % z_dot and eta_dot = W omega
e = y - yd;
e(4) = atan2(sin(e(4)), cos(e(4)));     % yaw error on the short way round
ed = y_dot - yd1;

s = ed + C.lam .* e;
v = yd2 - C.lam .* ed - C.ksmc .* s - C.eta .* min(max(s ./ C.phi, -1), 1);

cc = cos(x(4)) * cos(x(5));
if cc < C.ccmin
    beta(1, 1) = -C.ccmin / P.m;
end
u = beta \ (v - alpha);

xi_next = xi;
end

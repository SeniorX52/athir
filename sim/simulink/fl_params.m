function C = fl_params(P)
%FL_PARAMS  Gains of the feedback-linearization controller (and of the PID used for comparison).
%   C = FL_PARAMS(P)   P = pegasus_openloop_params()
%   Outputs y = [z phi theta psi]. Each error follows e_ddot + kd e_dot + kp e (+ ki int e) = 0, so the gains
%   come from the wanted poles:
%     roll, pitch   double pole at -6 rad/s  (zeta 1, wn 6): kp 36, kd 12
%     yaw           double pole at -2 rad/s  (zeta 1, wn 2): kp 4,  kd 4   (slow: the yaw moment is small)
%     height        (s + 2)^2 (s + 1) with the integral term: kd 5, kp 8, ki 4
%   All poles are well below the motor lag 1/tau = 20 rad/s (the lag is not in the design model).

if nargin < 1
    P = pegasus_openloop_params();
end
C.Ts = 0.005;                       % s, the controller runs every 5 ms (zero-order hold)
C.type = 1;                         % 1 = feedback linearization, 2 = PID tuned at hover, 3 = sliding mode

C.wn = [2; 6; 6; 2];                % rad/s, natural frequency per output [z phi theta psi]
C.zeta = [1; 1; 1; 1];
C.kp = C.wn.^2;
C.kd = 2 * C.zeta .* C.wn;
C.ki = zeros(4, 1);
a = 1;                              % rad/s, the extra pole that the height integral adds
C.kd(1) = 2 * C.zeta(1) * C.wn(1) + a;
C.kp(1) = C.wn(1)^2 + 2 * C.zeta(1) * C.wn(1) * a;
C.ki(1) = C.wn(1)^2 * a;
C.ximax = 1.0;                      % limit of the integral state (anti-windup), m s

% sliding mode controller (C.type = 3, smc_controller.m), outputs [z phi theta psi]:
%   s = e_dot + lam e,  v = yd2 - lam e_dot - ksmc s - eta sat(s / phi)
%   lam = ksmc = wn reproduces the FL's PD (kp = wn^2, kd = 2 wn); the height uses 3 (kp 9, kd 6), close to
%   the FL's height PD without its integral (kp 8, kd 5).
%   eta = the course's switching gain K = F + eta_margin (m/s^2, rad/s^2): it must exceed the model error F;
%   a 20 % heavier drone gives F = 1.6 m/s^2 on the height,
%   a 0.05 N m roll moment 3.8 rad/s^2. lam = 6 stays below the course limit 1/(3 tau_m) = 6.7 rad/s.
%   phi = boundary-layer thickness: the error stays within phi / lam (0.1 m, 4.8 deg, 14 deg).
C.lam = [3; 6; 6; 2];
C.ksmc = [3; 6; 6; 2];
C.eta = [2; 5; 5; 1];
C.phi = [0.3; 0.5; 0.5; 0.5];

% outer loop on x, y (simulation only): double pole at -1 rad/s, tilt limited to 20 deg
C.kpx = 1.0;
C.kdx = 2.0;
C.tiltmax = deg2rad(20);

% flight phases (Stateflow chart "Flight phases"): off in the controller tests
C.fsa = 0;                          % 1 = the chart sets the wanted height and switches the motors
C.hset = 1.0;                       % m, take-off height
C.climb = 0.5;                      % m/s, take-off climb rate
C.sink = 0.3;                       % m/s, landing descent rate

C.ccmin = 0.5;                      % floor for cos(phi)cos(theta) in the thrust division (60 deg tilt)
C.mixinv = inv(P.mix);              % [T1..T4] = mixinv * [f L M N]
end

function s = quad_plant_step(s, pwm, P, dt)
%QUAD_PLANT_STEP  One time step of the Pegasus quad, for the SITL JSON plant.
%   s = QUAD_PLANT_STEP(s, pwm, P, dt) moves the state s forward by dt seconds
%   for the motor PWM values pwm(1:4) (microseconds, Betaflight X order).
%
%   Model: the proposal's quad as a full rigid body (no small-angle shortcut),
%   each motor a first-order lag P.tau towards its commanded thrust, thrust
%   limited to 0..P.Tmax, yaw torque c*T, quadratic air drag, flat ground.
%
%   State s: pos, vel (NED, m, m/s), R (body to NED), w (body rates, rad/s),
%            T (motor thrusts, N), accel_body (what the accelerometer reads).

% ESC: PWM -> command 0..1 between MOT_SPIN_MIN and MOT_SPIN_MAX, then the
% propeller curve that the firmware's MOT_THST_EXPO linearises
lo = P.pwm_min + P.spin_min * (P.pwm_max - P.pwm_min);
hi = P.pwm_min + P.spin_max * (P.pwm_max - P.pwm_min);
u = min(max((pwm(1:4) - lo) / (hi - lo), 0), 1);
u = u(:);
Tcmd = P.Tmax * ((1 - P.expo) * u + P.expo * u.^2);

% motor lag (exact for a constant command over the step)
s.T = s.T + (Tcmd - s.T) * (1 - exp(-dt / P.tau));

% forces and moments in the body frame
wrench = P.mix * s.T;                 % [f L M N]
F_body = [0; 0; -wrench(1)];
M_body = wrench(2:4);

% translational: gravity, thrust, drag (NED)
v = s.vel;
F_drag = -P.drag * norm(v) * v;
a = (s.R * F_body + F_drag) / P.m + [0; 0; P.g];

% rotational: Euler's equations with the full gyroscopic term
w = s.w;
dw = P.I \ (M_body - cross(w, P.I * w));

on_ground = s.pos(3) >= 0 && a(3) >= 0;
if on_ground
    % the ground holds it: no motion until the thrust lifts it
    a = [0; 0; 0];
    s.vel = [0; 0; 0];
    s.w = [0; 0; 0];
    s.pos(3) = 0;
else
    s.vel = s.vel + a * dt;
    s.pos = s.pos + s.vel * dt;
    s.w = s.w + dw * dt;
    s.R = s.R * rodrigues(s.w * dt);
    if s.pos(3) > 0
        % touched down this step
        s.pos(3) = 0;
        s.vel = [0; 0; 0];
        s.w = [0; 0; 0];
    end
end

% accelerometer: specific force in the body frame
s.accel_body = s.R' * (a - [0; 0; P.g]);
end

function R = rodrigues(phi)
% rotation matrix for a small rotation vector phi (body frame)
th = norm(phi);
if th < 1e-12
    R = eye(3);
    return
end
k = phi / th;
K = [0 -k(3) k(2); k(3) 0 -k(1); -k(2) k(1) 0];
R = eye(3) + sin(th) * K + (1 - cos(th)) * (K * K);
end

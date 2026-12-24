function P = pegasus_params()
%PEGASUS_PARAMS  Physical model of the Pegasus quad.
%   P = PEGASUS_PARAMS() reads sim/model/pegasus_quad.json, the one file that
%   holds the numbers for MATLAB/Simulink and SITL, and returns:
%
%     P.m, P.g        mass (kg), gravity (m/s^2)
%     P.I             inertia matrix (kg m^2)
%     P.d, P.c        arm (m) and yaw torque per newton (m) of the proposal
%     P.Tmax, P.tau   max thrust per motor (N), motor lag (s)
%     P.mix           proposal mixer: [f L M N]' = P.mix * [T1 T2 T3 T4]'
%     P.motor_xy      motor positions (body x forward, y right), Betaflight X order
%     P.motor_dir     +1 = clockwise seen from above
%     P.spin_min, P.spin_max, P.expo   Firmware motor mapping (MOT_SPIN_*, MOT_THST_EXPO)
%
%   Change numbers in the JSON file, not here.

here = fileparts(mfilename('fullpath'));
J = jsondecode(fileread(fullfile(here, '..', 'model', 'pegasus_quad.json')));

P.m = J.mass_kg;
P.g = 9.80665;
P.I = diag(J.inertia_kgm2(:));
P.d = J.arm_m;
P.c = J.yaw_coeff_m;
P.Tmax = J.thrust_max_N;
P.tau = J.motor_tau_s;
P.motor_radius = J.motor_radius_m;

% motors 1-4: rear right, front right, rear left, front left
P.motor_xy = P.d * [-1  1;
                     1  1;
                    -1 -1;
                     1 -1];
P.motor_dir = [1 -1 -1 1];

% proposal eq. 3
P.mix = [  1     1     1     1;
         -P.d  -P.d   P.d   P.d;
         -P.d   P.d  -P.d   P.d;
         -P.c   P.c   P.c  -P.c];

% Firmware motor output mapping (same values as sim/sitl/pegasus.parm)
P.pwm_min = 1000;
P.pwm_max = 2000;
P.spin_min = 0.15;
P.spin_max = 0.95;
P.expo = 0.65;

% quadratic air drag, about 15 m/s at 35 degrees of lean
P.drag = P.m * P.g * tand(35) / 15^2;

P.home = J.home;
end

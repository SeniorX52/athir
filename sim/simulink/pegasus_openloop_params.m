function P = pegasus_openloop_params()
%PEGASUS_OPENLOOP_PARAMS  Physical parameters of the Pegasus quad for the open-loop Simulink model.
%   The same numbers as ../model/pegasus-model-data.pdf (11 Nov 2026):
%     mass and inertia   ../model/mass_props.py (CAD meshes + each part's weight)
%     kT, kQ             APC 10x4.5MR static data (Ct 0.108, Cp 0.039)
%     Tmax               thrust at the A2212/13T's 13 A limit (datasheet)
%     tau                first-order motor lag (estimate)
%   All of them are estimates until the quad is weighed, swung and put on a thrust stand.
%   (SITL still reads the older 3 Nov numbers from ../model/pegasus_quad.json.)

P.m   = 1.51;                 % kg, ready to fly with the 3S 5000 mAh battery
P.g   = 9.81;                 % m/s^2
P.Ix  = 0.0131;               % kg m^2, roll
P.Iy  = 0.0145;               % kg m^2, pitch
P.Iz  = 0.0209;               % kg m^2, yaw
P.d   = 0.159;                % m, motor offset along x and along y (F450, 225 mm from the centre)
P.kT  = 1.39e-5;              % N/(rad/s)^2, thrust T = kT*w^2
P.kQ  = 2.0e-7;               % N m/(rad/s)^2, rotor torque Q = kQ*w^2
P.c   = P.kQ / P.kT;          % m, yaw torque per newton of thrust (0.0145)
P.Tmax = 8.0;                 % N per motor
P.tau = 0.05;                 % s, motor thrust lag

% motors 1-4: rear right (CW), front right (CCW), rear left (CCW), front left (CW)
% [f; L; M; N] = mix * [T1; T2; T3; T4]   (body axes x forward, y right, z down)
P.mix = [  1      1      1      1;
         -P.d   -P.d    P.d    P.d;
         -P.d    P.d   -P.d    P.d;
         -P.c    P.c    P.c   -P.c];

P.Th = P.m * P.g / 4;         % N, hover thrust per motor
P.wh = sqrt(P.Th / P.kT);     % rad/s, hover rotor speed
end

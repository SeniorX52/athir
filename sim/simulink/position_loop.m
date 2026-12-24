function [phid, thetad] = position_loop(x, pd, P, C)
%POSITION_LOOP  Outer PD loop on x (north) and y (east), simulation only: sets the wanted roll and pitch.
%   pd = [x_d; y_d]. Wanted accelerations a = -kpx (p - pd) - kdx v, turned into angles with the
%   near-hover form of the translation equations at the current yaw psi:
%     x_ddot = -g (theta cos psi + phi sin psi),  y_ddot = -g (theta sin psi - phi cos psi).
%#codegen

aN = -C.kpx * (x(1) - pd(1)) - C.kdx * x(7);
aE = -C.kpx * (x(2) - pd(2)) - C.kdx * x(8);
cps = cos(x(6)); sps = sin(x(6));
thetad = -(aN * cps + aE * sps) / P.g;
phid = (aE * cps - aN * sps) / P.g;
thetad = min(max(thetad, -C.tiltmax), C.tiltmax);
phid = min(max(phid, -C.tiltmax), C.tiltmax);
end

function S = openloop_scenarios(P)
%OPENLOOP_SCENARIOS  The open-loop tests: motor thrust commands, rows [t T1 T2 T3 T4], each held until the next.
%   All start in hover with the motors at P.Th. Used by run_openloop.m and verify_models.m.
Th = P.Th;
yaw = 0.03; roll = 0.01;
S = struct('name', {}, 'tend', {}, 'Tcmd', {});
S(end + 1) = struct('name', 'hover', 'tend', 6, 'Tcmd', [0, Th * [1 1 1 1]]);
S(end + 1) = struct('name', 'equal', 'tend', 6, 'Tcmd', [0, Th * [1 1 1 1]; 1, 1.02 * Th * [1 1 1 1]]);
S(end + 1) = struct('name', 'motor2', 'tend', 3, 'Tcmd', [0, Th * [1 1 1 1]; 1, Th * [1 1.01 1 1]]);
yawT = Th * [1 - yaw, 1 + yaw, 1 + yaw, 1 - yaw];      % CCW motors 2, 3 up, CW motors 1, 4 down
rollT = Th * [-roll, -roll, roll, roll];               % left motors 3, 4 up: roll to the right
S(end + 1) = struct('name', 'yawroll', 'tend', 4, 'Tcmd', ...
    [0, Th * [1 1 1 1]; 0.5, yawT; 2.0, yawT + rollT; 2.2, yawT]);
S(end + 1) = struct('name', 'rollonly', 'tend', 4, 'Tcmd', ...
    [0, Th * [1 1 1 1]; 2.0, Th * [1 1 1 1] + rollT; 2.2, Th * [1 1 1 1]]);
end

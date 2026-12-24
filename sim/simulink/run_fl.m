function R = run_fl()
%RUN_FL  Closed-loop tests of the feedback-linearization controller (and the PID comparison) in Simulink.
%   Builds pegasus_fl.slx (build_pegasus_fl.m), runs the tests from hover and writes
%     ../../report/figures/fl_*.pdf and .png   inputs (motor thrusts) and outputs of every test
%     fl_results.txt                            rise time, overshoot, settling time, steady error, thrusts
%   Tests: height step 0 -> 1 m; roll step 10 deg; yaw step 90 deg; roll step during a yaw turn;
%   20 % heavier drone with and without the height integral; moment pulse; hold a point (x-y loop).
%   FL and PID run the same tests with the same gains (pid_controller.m).

here = fileparts(mfilename('fullpath'));
addpath(here);
mdl = 'pegasus_fl';
build_pegasus_fl();
load_system(fullfile(here, [mdl '.slx']));
figdir = fullfile(here, '..', '..', 'report', 'figures');

P = pegasus_openloop_params();
P.ground = 0;                       % no ground in the controller tests (they start in hover at z = 0)
C = fl_params(P);
C.yawrate = 1.5;                    % rad/s, yaw turn of the coupling test (about 86 deg/s)
C.wf = 2;                           % rad/s, height reference filter (critically damped, second order)
d2r = pi / 180;

% ---------------------------------------------------------------- references
% ref rows: [t, yd(4), yd_dot(4), yd_ddot(4), x_d, y_d, xy loop on]
row = @(t, yd) [t, yd(:)', zeros(1, 8), 0, 0, 0];
S = struct('name', {}, 'ref', {}, 'tend', {}, 'Dist', {}, 'Pp', {}, 'C', {}, 'pid', {});
href = height_ref(C, 1, 1, 10);                                    % 1 m up at 1 s, through the filter
S(end + 1) = tcase('height', href, 8, [], P, C, true);
S(end + 1) = tcase('roll', [row(0, [0 0 0 0]); row(1, [0 10 * d2r 0 0])], 4, [], P, C, true);
S(end + 1) = tcase('roll30', [row(0, [0 0 0 0]); row(1, [0 30 * d2r 0 0])], 4, [], P, C, true);
S(end + 1) = tcase('yaw', [row(0, [0 0 0 0]); row(1, [0 0 0 90 * d2r])], 8, [], P, C, true);
S(end + 1) = tcase('yawroll', yawroll_ref(C), 5, [], P, C, true);
Ph = P; Ph.m = 1.2 * P.m; Ph.Ix = 1.2 * P.Ix; Ph.Iy = 1.2 * P.Iy; Ph.Iz = 1.2 * P.Iz;
Ph.Th = Ph.m * Ph.g / 4;
C0 = C; C0.ki(:) = 0;
S(end + 1) = tcase('heavy', height_ref(C, 1, 1, 10), 10, [], Ph, C, false);
S(end + 1) = tcase('heavy_noint', height_ref(C, 1, 1, 10), 10, [], Ph, C0, false);
dist = [0, 0 0 0 0; 1, 0 0.1 0 0; 1.2, 0 0 0 0];             % 0.1 N m roll moment for 0.2 s
S(end + 1) = tcase('pulse', row(0, [0 0 0 0]), 4, dist, P, C, true);
hold_ref = height_ref(C, 1, 1, 20);                                % go to x 2 m, y 1 m, height 1 m
hold_ref(:, 16) = 1;
hold_ref(hold_ref(:, 1) >= 1, 14) = 2;
hold_ref(hold_ref(:, 1) >= 1, 15) = 1;
dist2 = [0, 0 0 0 0; 12, 0 0.1 0 0; 12.2, 0 0 0 0];
S(end + 1) = tcase('hold', hold_ref, 20, dist2, P, C, false);

R = struct();
for k = 1:numel(S)
    s = S(k);
    R.(s.name) = simulate(mdl, P, s.Pp, s.C, s.ref, s.Dist, s.tend);
    if s.pid
        Cp = s.C; Cp.type = 2;
        R.([s.name '_pid']) = simulate(mdl, P, s.Pp, Cp, s.ref, s.Dist, s.tend);
    end
end

% flight phases (Stateflow chart): on the ground, motors off; cmd = [arm takeoff land kill link_lost reset]
Cf = C; Cf.fsa = 1;
Pg = P; Pg.ground = 1;
pulse = @(t, k) [t, double(1:6 == k); t + 0.1, zeros(1, 6)];
cmds1 = [0, zeros(1, 6); pulse(0.5, 1); pulse(1.0, 2); pulse(8.0, 3)];
R.fsa = simulate(mdl, P, Pg, Cf, row(0, [0 0 0 0]), [0, 0 0 0 0], 14, cmds1, zeros(4, 1));
cmds2 = [0, zeros(1, 6); pulse(0.5, 1); pulse(1.0, 2)];
push = [0, 0 0 0 0; 6, 0 2 0 0; 6.3, 0 0 0 0];                       % 2 N m roll push for 0.3 s at 6 s
R.fsa_fail = simulate(mdl, P, Pg, Cf, row(0, [0 0 0 0]), push, 10, cmds2, zeros(4, 1));

% ---------------------------------------------------------------- numbers
fid = fopen(fullfile(here, 'fl_results.txt'), 'w');
cleanup = onCleanup(@() fclose(fid));
out = @(varargin) fprintf_both(fid, varargin{:});
out('Pegasus closed loop, feedback linearization vs PID (%s)\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
out('Ts %.3f s; gains kp %s, kd %s, ki %s (outputs z phi theta psi)\n', C.Ts, mat2str(C.kp'), mat2str(C.kd'), ...
    mat2str(C.ki'));
out('rise 10-90 %%, overshoot, settling to 2 %% of the step, steady error = mean of the last 0.5 s\n\n');
for nm = {'height', 'roll', 'roll30', 'yaw'}
    for ty = {'', '_pid'}
        r = R.([nm{1} ty{1}]);
        [ch, y1, sc] = step_target(nm{1});
        m = step_metrics(r.t, sc * r.x(:, ch), 0, y1, 1);
        if ch == 3
            zd = interp1(r.ty, r.yd(:, 1), r.t, 'previous', 'extrap');
            out('height   %-4s max |z - z_d| %.4f m (filtered step, wf %.1f rad/s)\n', upper_or(ty{1}), ...
                max(abs(r.x(:, 3) - zd)), 2);
        end
        out('%-8s %-4s rise %.2f s, overshoot %.1f %%, settling %.2f s, steady error %.2g %s; ', nm{1}, ...
            upper_or(ty{1}), m.rise, m.os, m.ts, m.ess, unit_of(nm{1}));
        out('thrust %.2f..%.2f N; max |height change| %.3f m, max |other angles| %.2f deg\n', min(r.Tcmd(:)), ...
            max(r.Tcmd(:)), max(abs(r.x(:, 3))) * (ch ~= 3), others(r.x, ch));
    end
end
for ty = {'', '_pid'}
    r = R.(['yawroll' ty{1}]);
    k = r.t >= 2.5;
    out('yawroll  %-4s max |pitch| after the roll step %.2f deg (during the turn: yaw rate %.2f rad/s); roll %.1f deg at 5 s; max |height change| %.3f m; thrust %.2f..%.2f N\n', ...
        upper_or(ty{1}), max(abs(rad2deg(r.x(k, 5)))), C.yawrate, rad2deg(r.x(end, 4)), max(abs(r.x(:, 3))), ...
        min(r.Tcmd(:)), max(r.Tcmd(:)));
end
for nm = {'heavy', 'heavy_noint'}
    r = R.(nm{1});
    m = step_metrics(r.t, -r.x(:, 3), 0, 1, 1);
    out('%-11s  height: overshoot %.1f %%, settling %.2f s, steady error %.3f m (predicted without integral: 0.2 g / kp = %.3f m); thrust %.2f..%.2f N\n', ...
        nm{1}, m.os, m.ts, m.ess, 0.2 * P.g / C.kp(1), min(r.Tcmd(:)), max(r.Tcmd(:)));
end
for ty = {'', '_pid'}
    r = R.(['pulse' ty{1}]);
    rl = rad2deg(r.x(:, 4));
    [pk, ipk] = max(abs(rl));
    back = r.t(find(abs(rl) > 1, 1, 'last'));
    out('pulse    %-4s peak roll %.2f deg at %.2f s, back within 1 deg at %.2f s; max |pitch| %.2f, |yaw| %.2f deg; max |height change| %.3f m; thrust %.2f..%.2f N\n', ...
        upper_or(ty{1}), pk, r.t(ipk), back, max(abs(rad2deg(r.x(:, 5)))), max(abs(rad2deg(r.x(:, 6)))), ...
        max(abs(r.x(:, 3))), min(r.Tcmd(:)), max(r.Tcmd(:)));
end
r = R.hold;
pe = hypot(r.x(:, 1) - 2, r.x(:, 2) - 1);
i5 = find(pe > 0.05 & r.t < 12, 1, 'last');
k = r.t > 12;
out('hold     FL   position within 5 cm of (2, 1) m at %.2f s; max tilt %.1f deg; height %.3f m at 12 s; after the pulse at 12 s max position error %.3f m, at 20 s %.3f m; thrust %.2f..%.2f N\n', ...
    r.t(i5 + 1), max(rad2deg(acos(cos(r.x(:, 4)) .* cos(r.x(:, 5))))), -interp1(r.t, r.x(:, 3), 12), ...
    max(pe(k)), pe(end), min(r.Tcmd(:)), max(r.Tcmd(:)));

names6 = {'DISARMED', 'ARMED', 'TAKEOFF', 'HOVER', 'LAND', 'FAILSAFE'};
for nm = {'fsa', 'fsa_fail'}
    r = R.(nm{1});
    md = max(1, round(r.mode(:, 1)));
    k = [1; find(diff(md) ~= 0) + 1];
    s = strjoin(arrayfun(@(i) sprintf('%.2f s %s', r.tm(i), names6{md(i)}), k, 'UniformOutput', false), ' -> ');
    out('%-9s %s; max height %.3f m, height at the end %.3f m, max tilt %.1f deg, thrust %.2f..%.2f N\n', ...
        nm{1}, s, max(-r.x(:, 3)), -r.x(end, 3), max(rad2deg(acos(cos(r.x(:, 4)) .* cos(r.x(:, 5))))), ...
        min(r.Tcmd(:)), max(r.Tcmd(:)));
end

% discrete-time check: each output with the motor lag, the zero-order hold and the one-sample delay
out('\nsampled loop (Ts %.0f ms, motor lag %.2f s, one-sample delay), largest pole magnitude:\n', ...
    1000 * C.Ts, P.tau);
onames = {'z', 'phi', 'theta', 'psi'};
for i = 1:4
    out('  %-5s %.4f\n', onames{i}, sampled_pole(C.kp(i), C.kd(i), C.ki(i), P.tau, C.Ts));
end

% ---------------------------------------------------------------- figures
plot_case(R.height, R.height_pid, 'height', fullfile(figdir, 'fl_height'), P);
plot_case(R.roll, R.roll_pid, 'roll', fullfile(figdir, 'fl_roll'), P);
plot_case(R.yaw, R.yaw_pid, 'yaw', fullfile(figdir, 'fl_yaw'), P);
plot_case(R.yawroll, R.yawroll_pid, 'yawroll', fullfile(figdir, 'fl_yawroll'), P);
plot_case(R.heavy, R.heavy_noint, 'heavy', fullfile(figdir, 'fl_heavy'), P);
plot_case(R.pulse, R.pulse_pid, 'pulse', fullfile(figdir, 'fl_pulse'), P);
plot_case(R.hold, [], 'hold', fullfile(figdir, 'fl_hold'), P);
plot_fsa(R.fsa, R.fsa_fail, fullfile(figdir, 'fl_fsa'), names6);

open_system(mdl);
print(['-s' mdl], '-dpng', '-r300', fullfile(figdir, 'simulink_fl.png'));
try
    sfprint([mdl '/Flight phases'], 'png', fullfile(figdir, 'stateflow_fsa.png'));
catch e
    warning('stateflow picture: %s', e.message);
end
close_system(mdl, 0);
save(fullfile(here, 'fl_results.mat'), 'R', 'P', 'C', 'S');
end


% ==================================================================================================
function s = tcase(name, ref, tend, Dist, Pp, C, pid)
if isempty(Dist)
    Dist = [0, 0 0 0 0];
end
s = struct('name', name, 'ref', ref, 'tend', tend, 'Dist', Dist, 'Pp', Pp, 'C', C, 'pid', pid);
end


function ref = height_ref(C, H, t0, tend)
% a height step H at t0 through a critically damped second-order filter (C.wf): gives z_d and its first
% and second derivatives, so the tracking law gets y_d, y_d_dot and y_d_ddot (z is down: z_d = -height)
t = (0:C.Ts:tend)';
s = max(t - t0, 0);
w = C.wf;
E = exp(-w * s);
h = H * (1 - (1 + w * s) .* E);
h1 = H * w^2 * s .* E;
h2 = H * w^2 * (1 - w * s) .* E .* (t >= t0);
n = numel(t);
ref = [t, -h, zeros(n, 3), -h1, zeros(n, 3), -h2, zeros(n, 3), zeros(n, 3)];
end


function ref = yawroll_ref(C)
% yaw rate ramps from 0 to C.yawrate between 0.5 and 1.5 s, then stays; a 10 deg roll step at 2.5 s
t = (0:C.Ts:5)';
w = C.yawrate;
psid = zeros(size(t)); psid1 = psid; psid2 = psid;
k1 = t >= 0.5 & t < 1.5;
psid2(k1) = w;
psid1(k1) = w * (t(k1) - 0.5);
psid(k1) = w * (t(k1) - 0.5).^2 / 2;
k2 = t >= 1.5;
psid1(k2) = w;
psid(k2) = w / 2 + w * (t(k2) - 1.5);
phid = 10 * pi / 180 * (t >= 2.5);
n = numel(t);
ref = [t, zeros(n, 1), phid, zeros(n, 1), psid, zeros(n, 3), psid1, zeros(n, 3), psid2, zeros(n, 3)];
end


function r = simulate(mdl, P, Pp, C, ref, Dist, tend, cmds, T0)
if nargin < 8
    cmds = [0, zeros(1, 6)];
end
if nargin < 9
    T0 = Pp.m * Pp.g / 4 * ones(4, 1);      % motors at the hover thrust of the plant
end
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P);
in = in.setVariable('Pp', Pp);
in = in.setVariable('C', C);
in = in.setVariable('x0', zeros(12, 1));
in = in.setVariable('T0', T0);
in = in.setVariable('ref', ref);
in = in.setVariable('Dist', Dist);
in = in.setVariable('cmds', cmds);
in = in.setModelParameter('StopTime', num2str(tend));
o = sim(in);
r.t = o.x_log.Time;
r.x = squeeze_ts(o.x_log);
r.tc = o.Tcmd_log.Time;
r.Tcmd = squeeze_ts(o.Tcmd_log);
r.T = squeeze_ts(o.T_log);
r.tu = o.u_log.Time;
r.u = squeeze_ts(o.u_log);
r.ty = o.yd_log.Time;
r.yd = squeeze_ts(o.yd_log);
r.tm = o.mode_log.Time;
r.mode = squeeze_ts(o.mode_log);
end


function d = squeeze_ts(ts)
d = ts.Data;
if ndims(d) == 3
    d = permute(d, [3 1 2]);
    d = reshape(d, size(d, 1), []);
elseif size(d, 1) ~= numel(ts.Time)
    d = d.';
end
end


function [ch, y1, sc] = step_target(nm)
switch nm
    case 'height', ch = 3; y1 = 1; sc = -1;
    case 'roll', ch = 4; y1 = 10; sc = 180 / pi;
    case 'roll30', ch = 4; y1 = 30; sc = 180 / pi;
    case 'yaw', ch = 6; y1 = 90; sc = 180 / pi;
end
end


function u = unit_of(nm)
if strcmp(nm, 'height')
    u = 'm';
else
    u = 'deg';
end
end


function s = upper_or(ty)
if isempty(ty)
    s = 'FL';
else
    s = 'PID';
end
end


function v = others(x, ch)
a = rad2deg(x(:, 4:6));
if ch >= 4
    a(:, ch - 3) = 0;                       % leave out the commanded angle
end
v = max(abs(a), [], 'all');
end


function m = step_metrics(t, y, y0, y1, tstep)
k = t >= tstep;
tt = t(k) - tstep;
s = (y(k) - y0) / (y1 - y0);
i10 = find(s >= 0.1, 1); i90 = find(s >= 0.9, 1);
m.rise = tt(i90) - tt(i10);
m.os = max(0, (max(s) - 1) * 100);
j = find(abs(s - 1) > 0.02, 1, 'last');
if isempty(j)
    m.ts = 0;
elseif j == numel(s)
    m.ts = NaN;
else
    m.ts = tt(j + 1);
end
m.ess = abs(mean(y(t > t(end) - 0.5)) - y1);
end


function rho = sampled_pole(kp, kd, ki, tau, Ts)
% e_ddot = a (the linearized output), a follows the command with the motor lag: tau a_dot = v - a.
% Continuous plant states [e e_dot a], discretized with a zero-order hold; v = -kp e - kd e_dot - ki xi
% is computed from the sample one step earlier (the link delay); xi[k+1] = xi[k] + Ts e[k].
A = [0 1 0; 0 0 1; 0 0 -1 / tau];
B = [0; 0; 1 / tau];
Ad = expm(A * Ts);
Bd = integral(@(s) expm(A * s) * B, 0, Ts, 'ArrayValued', true);
% augmented state [e e_dot a xi vprev] (no xi when there is no integral term)
F = zeros(5);
F(1:3, 1:3) = Ad; F(1:3, 5) = Bd;
F(4, 1) = Ts; F(4, 4) = 1;
F(5, :) = [-kp, -kd, 0, -ki, 0];
if ki == 0
    F(4, :) = []; F(:, 4) = [];
end
rho = max(abs(eig(F)));
end


function plot_case(r, q, kind, base, P)
% r: FL run; q: PID run (or the no-integral run for 'heavy'); three tiles: motor thrusts, output, more
fig = figure('Units', 'inches', 'Position', [1 1 3.45 3.25], 'Color', 'w', 'Visible', 'off');
try
    theme(fig, 'light');
catch
end
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
c4 = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56];
st = {'-', '--', '-.', ':'};
grey = [0.45 0.45 0.45];
qname = 'PID';
if strcmp(kind, 'heavy')
    qname = 'FL, no integral';
end

ax = nexttile(tl); hold(ax, 'on');
for i = 1:4
    plot(ax, r.tc, r.Tcmd(:, i), st{i}, 'Color', c4(i, :), 'LineWidth', 1.0);
end
ylabel(ax, 'Thrust cmd (N)');
lg = {'T_1', 'T_2', 'T_3', 'T_4'};
if ~isempty(q) && ~strcmp(kind, 'heavy')
    plot(ax, q.tc, q.Tcmd(:, 1), ':', 'Color', grey, 'LineWidth', 0.9);
    lg{end + 1} = 'T_1 PID';
end
legend(ax, lg, 'NumColumns', numel(lg), 'Location', 'north', 'Box', 'off', 'FontSize', 6);
yy = r.Tcmd(:);
if ~isempty(q)
    yy = [yy; q.Tcmd(:)];
end
padlim(ax, yy);
title(ax, 'Inputs: motor thrust commands (FL)', 'FontSize', 7, 'FontWeight', 'normal');

ax = nexttile(tl); hold(ax, 'on');
switch kind
    case {'height', 'heavy'}
        plot(ax, r.ty, -r.yd(:, 1), ':', 'Color', 'k', 'LineWidth', 0.9);
        plot(ax, r.t, -r.x(:, 3), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, -q.x(:, 3), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        ylabel(ax, 'Height -z (m)');
        legend(ax, {'wanted', 'FL', qname}, 'NumColumns', 3, 'Location', 'south', 'Box', 'off', 'FontSize', 6);
        padlim(ax, [-r.x(:, 3); -q.x(:, 3)]);
    case {'roll', 'pulse'}
        plot(ax, r.ty, rad2deg(r.yd(:, 2)), ':', 'Color', 'k', 'LineWidth', 0.9);
        plot(ax, r.t, rad2deg(r.x(:, 4)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, rad2deg(q.x(:, 4)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        ylabel(ax, 'Roll \phi (deg)');
        legend(ax, {'wanted', 'FL', 'PID'}, 'NumColumns', 3, 'Location', 'south', 'Box', 'off', 'FontSize', 6);
        padlim(ax, rad2deg([r.x(:, 4); q.x(:, 4)]));
    case 'yaw'
        plot(ax, r.ty, rad2deg(r.yd(:, 4)), ':', 'Color', 'k', 'LineWidth', 0.9);
        plot(ax, r.t, rad2deg(r.x(:, 6)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, rad2deg(q.x(:, 6)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        ylabel(ax, 'Yaw \psi (deg)');
        legend(ax, {'wanted', 'FL', 'PID'}, 'NumColumns', 3, 'Location', 'south', 'Box', 'off', 'FontSize', 6);
        padlim(ax, rad2deg([r.x(:, 6); q.x(:, 6)]));
    case 'yawroll'
        plot(ax, r.ty, rad2deg(r.yd(:, 2)), ':', 'Color', 'k', 'LineWidth', 0.9);
        plot(ax, r.t, rad2deg(r.x(:, 4)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, rad2deg(q.x(:, 4)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        plot(ax, r.t, rad2deg(r.x(:, 5)), '-', 'Color', c4(3, :), 'LineWidth', 1.1);
        plot(ax, q.t, rad2deg(q.x(:, 5)), '--', 'Color', c4(4, :), 'LineWidth', 1.1);
        ylabel(ax, 'Angle (deg)');
        legend(ax, {'\phi wanted', '\phi FL', '\phi PID', '\theta FL', '\theta PID'}, 'NumColumns', 3, ...
            'Location', 'north', 'Box', 'off', 'FontSize', 6);
        padlim(ax, rad2deg([r.x(:, 4); q.x(:, 4); r.x(:, 5); q.x(:, 5)]));
    case 'hold'
        plot(ax, r.t, r.x(:, 1), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, r.t, r.x(:, 2), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        plot(ax, r.t, -r.x(:, 3), '-.', 'Color', c4(3, :), 'LineWidth', 1.1);
        plot(ax, r.ty([1 end]), [2 2], ':', 'Color', 'k', 'LineWidth', 0.8);
        plot(ax, r.ty([1 end]), [1 1], ':', 'Color', 'k', 'LineWidth', 0.8);
        ylabel(ax, 'Position (m)');
        legend(ax, {'x north', 'y east', 'height -z', 'wanted'}, 'NumColumns', 4, 'Location', 'south', ...
            'Box', 'off', 'FontSize', 6);
        padlim(ax, [r.x(:, 1); r.x(:, 2); -r.x(:, 3)]);
end
title(ax, 'Outputs', 'FontSize', 7, 'FontWeight', 'normal');

ax = nexttile(tl); hold(ax, 'on');
switch kind
    case {'height', 'heavy'}
        plot(ax, r.tu, r.u(:, 1), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.tu, q.u(:, 1), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        wgt = P.m * P.g;
        if strcmp(kind, 'heavy')
            wgt = 1.2 * wgt;
        end
        plot(ax, r.tu([1 end]), [wgt wgt], ':', 'Color', 'k', 'LineWidth', 0.8);
        ylabel(ax, 'Total thrust f (N)');
        legend(ax, {'FL', qname, 'weight'}, 'NumColumns', 3, 'Location', 'north', 'Box', 'off', 'FontSize', 6);
        padlim(ax, [r.u(:, 1); q.u(:, 1)]);
    case {'roll', 'pulse', 'yaw'}
        plot(ax, r.t, -r.x(:, 3) * 100, '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, -q.x(:, 3) * 100, '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        ylabel(ax, 'Height -z (cm)');
        legend(ax, {'FL', 'PID'}, 'NumColumns', 2, 'Location', 'south', 'Box', 'off', 'FontSize', 6);
        padlim(ax, 100 * [-r.x(:, 3); -q.x(:, 3)]);
    case 'yawroll'
        plot(ax, r.ty, rad2deg(r.yd(:, 4)), ':', 'Color', 'k', 'LineWidth', 0.9);
        plot(ax, r.t, rad2deg(r.x(:, 6)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, q.t, rad2deg(q.x(:, 6)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        ylabel(ax, 'Yaw \psi (deg)');
        legend(ax, {'wanted', 'FL', 'PID'}, 'NumColumns', 3, 'Location', 'north', 'Box', 'off', 'FontSize', 6);
        padlim(ax, rad2deg([r.x(:, 6); q.x(:, 6)]));
    case 'hold'
        plot(ax, r.t, rad2deg(r.x(:, 4)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
        plot(ax, r.t, rad2deg(r.x(:, 5)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
        plot(ax, r.ty, rad2deg(r.yd(:, 2)), ':', 'Color', c4(1, :), 'LineWidth', 0.8);
        plot(ax, r.ty, rad2deg(r.yd(:, 3)), ':', 'Color', c4(2, :), 'LineWidth', 0.8);
        ylabel(ax, 'Angle (deg)');
        legend(ax, {'\phi', '\theta', '\phi_d', '\theta_d'}, 'NumColumns', 4, 'Location', 'north', ...
            'Box', 'off', 'FontSize', 6);
        padlim(ax, rad2deg([r.x(:, 4); r.x(:, 5)]));
end
xlabel(ax, 'Time (s)');

for a = findall(fig, 'Type', 'axes')'
    set(a, 'FontSize', 6.5, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.15, ...
        'XLim', [0 r.t(end)], 'TickLabelInterpreter', 'tex');
end
set(findall(fig, 'Type', 'legend'), 'ItemTokenSize', [14 18]);   % short line samples: narrow legends
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
close(fig);
end


function plot_fsa(r, q, base, names6)
% flight phases: motor thrust commands (normal flight), the phase of both runs, the height of both runs
fig = figure('Units', 'inches', 'Position', [1 1 3.45 3.25], 'Color', 'w', 'Visible', 'off');
try
    theme(fig, 'light');
catch
end
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
c4 = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56];
st = {'-', '--', '-.', ':'};
ax = nexttile(tl); hold(ax, 'on');
for i = 1:4
    plot(ax, r.tc, r.Tcmd(:, i), st{i}, 'Color', c4(i, :), 'LineWidth', 1.0);
end
ylabel(ax, 'Thrust cmd (N)');
legend(ax, {'T_1', 'T_2', 'T_3', 'T_4'}, 'NumColumns', 4, 'Location', 'north', 'Box', 'off', 'FontSize', 6);
padlim(ax, r.Tcmd(:));
title(ax, 'Inputs: motor thrust commands (normal flight)', 'FontSize', 7, 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on');
stairs(ax, r.tm, max(1, r.mode(:, 1)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
stairs(ax, q.tm, max(1, q.mode(:, 1)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
set(ax, 'YTick', 1:6, 'YTickLabel', names6, 'YLim', [0.5 6.5]);
legend(ax, {'normal flight', 'push at 6 s'}, 'NumColumns', 2, 'Location', 'northwest', 'Box', 'off', 'FontSize', 6);
title(ax, 'Outputs', 'FontSize', 7, 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on');
plot(ax, r.t, -r.x(:, 3), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
plot(ax, q.t, -q.x(:, 3), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
ylabel(ax, 'Height -z (m)');
xlabel(ax, 'Time (s)');
legend(ax, {'normal flight', 'push at 6 s'}, 'NumColumns', 2, 'Location', 'north', 'Box', 'off', 'FontSize', 6);
padlim(ax, [-r.x(:, 3); -q.x(:, 3)]);
for a = findall(fig, 'Type', 'axes')'
    set(a, 'FontSize', 6.5, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.15, 'XLim', [0 r.t(end)]);
end
set(findall(fig, 'Type', 'legend'), 'ItemTokenSize', [14 18]);   % short line samples: narrow legends
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
close(fig);
end


function padlim(ax, v)
% y limits with free room where the legend sits (above or below the lines)
lo = min(v(:)); hi = max(v(:));
span = hi - lo;
if span < 1e-6
    span = max(1, abs(hi) * 0.05);
    lo = lo - span / 2; hi = hi + span / 2;
end
loc = 'north';
if ~isempty(ax.Legend)
    loc = char(ax.Legend.Location);
end
if contains(loc, 'south')
    ylim(ax, [lo - 0.95 * span, hi + 0.12 * span]);
else
    ylim(ax, [lo - 0.12 * span, hi + 0.95 * span]);
end
end


function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

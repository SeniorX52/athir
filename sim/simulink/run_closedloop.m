function run_closedloop()
%RUN_CLOSEDLOOP  Flies pegasus_closedloop.slx (our C controller on the quad model) through the tests of the
%   controller guide (quad/control/guide) and writes its figures and closedloop_results.txt (22 Nov 2026).
%     1 path      a smooth move 2 m north, 1 m up and a 90 deg turn
%     2 kicks     three spin kicks (as SITL's SIM_TWIST: flick, hard spin, yaw spin), with and without L1
%     3 model     the controller's model is wrong: inertia 40 % larger and motor 2 at 85 % (L1 on / off)
%     4 recovery  let go upside down (150 deg roll, 20 deg pitch); the Lyapunov function along the way
%   Run build_pegasus_closedloop first (it compiles the S-function). About 1 min.

here = fileparts(mfilename('fullpath'));
addpath(here);
figdir = fullfile(here, '..', '..', 'control', 'guide', 'figures');
if ~isfolder(figdir), mkdir(figdir); end
mdl = 'pegasus_closedloop';
load_system(fullfile(here, [mdl '.slx']));
fid = fopen(fullfile(here, 'closedloop_results.txt'), 'w');
say = @(varargin) fprintf_both(fid, varargin{:});
say('Pegasus closed loop (our C controller at 400 Hz on the quad model), %s\n\n', char(datetime('now')));

ORANGE = [235 104 52] / 255;  GREY = [0.35 0.35 0.37];  BLUE = [42 120 214] / 255;  REF = [0.1 0.1 0.1];

% ---------------------------------------------------------------- block diagrams
print(['-s' mdl], '-dpng', '-r300', fullfile(figdir, 'sl_top.png'));
for s = {'Attitude controller', 'Quadcopter dynamics', 'Motors', 'Mixer', 'Position controller'}
    print(['-s' mdl '/' s{1}], '-dpng', '-r300', fullfile(figdir, ['sl_' strrep(lower(s{1}), ' ', '_') '.png']));
end

% ---------------------------------------------------------------- 1. path
[P, Pc] = pegasus_closedloop_params();
ref = min_jerk([0 0 0 0], [2 0 -1 pi/2], 1.0, 3.0, 9.0);
r1 = fly(mdl, P, Pc, zeros(12, 1), ref, no_kick(), 9.0);
fig = figure('Units', 'centimeters', 'Position', [2 2 17 13], 'Color', 'w');
tl = tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile; hold on; grid on;
plot(r1.t, r1.x(:, 1), 'Color', ORANGE, 'LineWidth', 1.6);
plot(r1.t, -r1.x(:, 3), 'Color', BLUE, 'LineWidth', 1.6);
plot(r1.tr, r1.ref(:, 1), '--', 'Color', REF); plot(r1.tr, -r1.ref(:, 3), '--', 'Color', REF);
ylabel('m'); legend({'north x', 'height -z', 'reference'}, 'Location', 'east'); title('Position');
nexttile; hold on; grid on;
plot(r1.t, rad2deg(r1.x(:, 4)), 'Color', ORANGE, 'LineWidth', 1.4);
plot(r1.t, rad2deg(r1.x(:, 5)), 'Color', BLUE, 'LineWidth', 1.4);
plot(r1.t, rad2deg(r1.x(:, 6)), 'Color', GREY, 'LineWidth', 1.4);
plot(r1.ta, rad2deg(r1.eul_d(:, 2)), ':', 'Color', BLUE, 'LineWidth', 1.0);
ylabel('deg'); legend({'roll \phi', 'pitch \theta', 'yaw \psi', 'pitch asked by the position loop'}, 'Location', 'east');
title('Attitude');
nexttile; hold on; grid on;
plot(r1.t, r1.T, 'LineWidth', 1.1); yline(P.Tmax, ':'); yline(P.Th, '--', 'hover');
ylabel('N'); xlabel('time (s)'); legend({'T_1', 'T_2', 'T_3', 'T_4'}, 'Location', 'east', 'NumColumns', 2);
title('Motor thrusts');
save_fig(fig, fullfile(figdir, 'cl_path'));
say('1 path: final position error %.3f m, worst tilt %.1f deg, yaw at end %.1f deg (asked 90)\n', ...
    norm(r1.x(end, 1:3) - [2 0 -1]), max(rad2deg(acos(cos(r1.x(:, 4)) .* cos(r1.x(:, 5))))), rad2deg(r1.x(end, 6)));

% ---------------------------------------------------------------- 2. the four SITL kicks, L1 on / off
kicks = struct('key', {'flick', 'spin', 'yaw'}, ...
    'title', {'Flick: rolls at 230 deg/s', 'Hard spin: rolls at 860 deg/s', 'Yaw spin: turns at 260 deg/s'}, ...
    'shove', {[0 0 0], [0 0 0], [0 0 0]}, 'ts', {0, 0, 0}, ...
    'twist', {[40 0 0], [150 0 0], [0 0 30]}, 'tt', {0.10, 0.10, 0.15});
tk = 0.5;
fig = figure('Units', 'centimeters', 'Position', [2 2 17 12], 'Color', 'w');
tl = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
say('\n2 spin kicks (at %.1f s, as SITL''s SIM_TWIST), our controller with L1 / without L1:\n', tk);
say('   %-7s %18s %18s %22s\n', 'kick', 'worst error (deg)', 'pushed (m)', 'back within 0.5 m (s)');
res = struct();
for i = 1:numel(kicks)
    k = kicks(i);
    kick = kick_rows(tk, k.shove, k.ts, k.twist, k.tt);
    on = fly(mdl, P, Pc, zeros(12, 1), [0, zeros(1, 10)], kick, 6.0);
    Pc0 = Pc; Pc0.att(1) = 0;
    off = fly(mdl, P, Pc0, zeros(12, 1), [0, zeros(1, 10)], kick, 6.0);
    res.(k.key) = struct('on', metrics(on, tk), 'off', metrics(off, tk));
    say('   %-7s %8.2f / %-8.2f %8.2f / %-8.2f %10s / %-10s\n', k.key, res.(k.key).on.err, res.(k.key).off.err, ...
        res.(k.key).on.dist, res.(k.key).off.dist, back_str(res.(k.key).on.back), back_str(res.(k.key).off.back));
    nexttile; hold on; grid on;
    plot(off.ta - tk, off.att(:, 25), 'Color', GREY, 'LineWidth', 1.3);
    plot(on.ta - tk, on.att(:, 25), 'Color', ORANGE, 'LineWidth', 1.5);
    ylabel('error (deg)');
    xlim([-0.2 2.5]); title(k.title, 'FontWeight', 'normal');
    if i == 1, legend({'without L1', 'with L1'}, 'Location', 'northeast'); end
    if i == numel(kicks), xlabel('time after the kick (s)'); end
    nexttile; hold on; grid on;
    if strcmp(k.key, 'yaw')                 % a yaw spin does not move the drone: show the heading instead
        plot(off.t - tk, rad2deg(off.x(:, 6)), 'Color', GREY, 'LineWidth', 1.3);
        plot(on.t - tk, rad2deg(on.x(:, 6)), 'Color', ORANGE, 'LineWidth', 1.5);
        ylabel('heading (deg)'); xlim([-0.2 4]);
    else
        plot(off.t - tk, vecnorm(off.x(:, 1:2), 2, 2), 'Color', GREY, 'LineWidth', 1.3);
        plot(on.t - tk, vecnorm(on.x(:, 1:2), 2, 2), 'Color', ORANGE, 'LineWidth', 1.5);
        ylabel('distance (m)'); xlim([-0.2 4]);
    end
    if i == numel(kicks), xlabel('time after the kick (s)'); end
    if i == 1, title('Distance from the hover spot', 'FontWeight', 'normal'); end
    if strcmp(k.key, 'flick'), flick_on = on; end
end
save_fig(fig, fullfile(figdir, 'cl_kicks'));

% the flick: what L1 estimated, against the moment the kick really applied
fig = figure('Units', 'centimeters', 'Position', [2 2 17 6.5], 'Color', 'w');
hold on; grid on;
d_true = P.Ix * 40 * (flick_on.ta >= tk & flick_on.ta < tk + 0.10);
plot(flick_on.ta - tk, d_true, 'Color', REF, 'LineWidth', 1.2);
plot(flick_on.ta - tk, flick_on.att(:, 16), 'Color', BLUE, 'LineWidth', 1.2);
plot(flick_on.ta - tk, -flick_on.att(:, 13), 'Color', ORANGE, 'LineWidth', 1.6);
xlim([-0.05 0.5]); xlabel('time after the kick (s)'); ylabel('roll moment (N m)');
legend({'the kick''s moment J_x \alpha (unknown to the controller)', 'L1 estimate \sigma', ...
    'L1 moment -u_{ad} (after the low-pass filter)'}, 'Location', 'northeast');
save_fig(fig, fullfile(figdir, 'cl_l1_estimate'));

% ---------------------------------------------------------------- 3. wrong model: L1 on / off
Pw = P; Pw.Ix = 1.4 * P.Ix; Pw.Iy = 1.4 * P.Iy; Pw.Iz = 1.4 * P.Iz; Pw.eff = [1 0.85 1 1];
kick = kick_rows(3.0, [0 0 0], 0, [40 0 0], 0.10);
on = fly(mdl, Pw, Pc, zeros(12, 1), [0, zeros(1, 10)], kick, 6.0);
Pc0 = Pc; Pc0.att(1) = 0;
off = fly(mdl, Pw, Pc0, zeros(12, 1), [0, zeros(1, 10)], kick, 6.0);
fig = figure('Units', 'centimeters', 'Position', [2 2 17 9], 'Color', 'w');
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile; hold on; grid on;
h1 = plot(off.ta, off.att(:, 25), 'Color', GREY, 'LineWidth', 1.3); h2 = plot(on.ta, on.att(:, 25), 'Color', ORANGE, 'LineWidth', 1.5);
ylabel('attitude error (deg)'); xline(3.0, ':', 'flick'); legend([h1 h2], {'without L1', 'with L1'});
title('Inertia 40 % more than the controller thinks, motor 2 at 85 % thrust', 'FontWeight', 'normal');
nexttile; hold on; grid on;
plot(off.t, vecnorm(off.x(:, 1:2), 2, 2), 'Color', GREY, 'LineWidth', 1.3);
plot(on.t, vecnorm(on.x(:, 1:2), 2, 2), 'Color', ORANGE, 'LineWidth', 1.5);
ylabel('distance (m)'); xlabel('time (s)'); xline(3.0, ':');
save_fig(fig, fullfile(figdir, 'cl_model_error'));
m_on = metrics(on, 3.0); m_off = metrics(off, 3.0);
st = @(r) mean(r.att(r.ta > 2.0 & r.ta < 3.0, 25));
say('\n3 wrong model (J x1.4, motor 2 at 85 %%): steady error before the kick %.2f / %.2f deg, flick worst %.2f / %.2f deg\n', ...
    st(on), st(off), m_on.err, m_off.err);
say('   (with L1 / without), worst drift %.3f / %.3f m\n', max(vecnorm(on.x(:, 1:2), 2, 2)), max(vecnorm(off.x(:, 1:2), 2, 2)));

% ---------------------------------------------------------------- 4. recovery from upside down + Lyapunov
% the full controller (L1, braking curve, D term, real 50 ms motors), holding a level attitude: the position
% loop is turned almost off, because full-thrust climbing would leave our simple test mixer no room for moments
x0 = zeros(12, 1); x0(4) = deg2rad(150); x0(5) = deg2rad(20);
Pcr = Pc; Pcr.pos = [0.01 0.01 1 0];
rec = fly(mdl, P, Pcr, x0, [0, zeros(1, 10)], no_kick(), 4.0);
% the plain law for the Lyapunov plot (Lee's form): no L1, no braking curve, no D term, one kR on all axes,
% motors 1 ms, the attitude held level (position loop almost off), let go at 150 deg of roll
KR = P.Ix * 13 ^ 2;
Pi = P; Pi.tau = 0.001; Pci = Pc; Pci.att = [0 0 0 0 0 1.4 KR]; Pci.pos = [0.01 0.01 1 0];
x0p = zeros(12, 1); x0p(4) = deg2rad(150);
pure = fly(mdl, Pi, Pci, x0p, [0, zeros(1, 10)], no_kick(), 4.0);
fig = figure('Units', 'centimeters', 'Position', [2 2 17 11], 'Color', 'w');
tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
nexttile; hold on; grid on;
plot(rec.ta, rec.att(:, 25), 'Color', ORANGE, 'LineWidth', 1.6);
ylabel('attitude error (deg)'); xlabel('time (s)'); title('Error angle', 'FontWeight', 'normal'); xlim([0 2.5]);
nexttile; hold on; grid on;
plot(rec.t, rad2deg(rec.x(:, 4)), 'Color', ORANGE, 'LineWidth', 1.5);
plot(rec.t, rad2deg(rec.x(:, 5)), 'Color', BLUE, 'LineWidth', 1.5);
ylabel('angle (deg)'); xlabel('time (s)'); title('Roll and pitch', 'FontWeight', 'normal');
legend({'roll \phi', 'pitch \theta'}); xlim([0 2.5]);
nexttile; hold on; grid on;
plot(rec.t, rec.T, 'LineWidth', 1.0); yline(P.Tmax, ':', 'T_{max}');
ylabel('thrust (N)'); xlabel('time (s)'); title('Motor thrusts', 'FontWeight', 'normal');
xlim([0 2.5]);
nexttile; hold on; grid on;
V = lyap(pure, Pc.model(2:4), KR);
plot(pure.ta, V, 'Color', REF, 'LineWidth', 1.6);
ylabel('V (J)'); xlabel('time (s)'); title('Lyapunov function V = (1/2) \omega^T J \omega + k_R \Psi', 'FontWeight', 'normal');
xlim([0 2.5]);
save_fig(fig, fullfile(figdir, 'cl_recovery'));
dV = diff(V);
t_up = rec.ta(find(rec.att(:, 25) > 5, 1, 'last'));
say('\n4 recovery from 150 deg roll, 20 deg pitch: below 90 deg after %.2f s, below 5 deg after %.2f s, height lost by then %.2f m\n', ...
    rec.ta(find(rec.att(:, 25) > 90, 1, 'last')), t_up, max(rec.x(rec.t <= t_up, 3)));
say('   plain law: V from %.3f to %.2e J; largest one-step rise %.2e J (%d of %d steps rose)\n', ...
    V(1), V(end), max(dV), sum(dV > 1e-9), numel(dV));
fclose(fid);
close all;
end

% ================================================================= helpers
function r = fly(mdl, P, Pc, x0, ref, kick, Tstop)
assignin('base', 'P', P); assignin('base', 'Pc', Pc); assignin('base', 'x0', x0);
assignin('base', 'T0', P.Th * ones(4, 1) ./ P.eff(:));
assignin('base', 'ref', ref); assignin('base', 'kick', kick);
out = sim(mdl, 'StopTime', num2str(Tstop));
    function [t, d] = get_sig(name)
        v = out.logsout.getElement(name).Values;
        t = v.Time; d = squeeze(v.Data);
        if size(d, 1) ~= numel(t), d = d'; end
    end
[r.t, r.x] = get_sig('x');
[~, r.T] = get_sig('T');
[r.ta, r.att] = get_sig('terms');
[~, Rd] = get_sig('Rd');
r.eul_d = zeros(numel(r.ta), 3);
for i = 1:numel(r.ta)
    R = reshape(Rd(i, :), 3, 3)';                % row-major -> matrix
    r.eul_d(i, :) = [atan2(R(3, 2), R(3, 3)), -asin(max(-1, min(1, R(3, 1)))), atan2(R(2, 1), R(1, 1))];
end
[r.tr, r.ref] = get_sig('ref');
end

function m = metrics(r, tk)
post = r.ta >= tk;
m.err = max(r.att(post, 25));
d = vecnorm(r.x(:, 1:2), 2, 2);
m.dist = max(d(r.t >= tk));
far = find(d > 0.5 & r.t >= tk, 1, 'last');
if isempty(far), m.back = 0; elseif far == numel(d), m.back = inf; else, m.back = r.t(far) - tk; end
end

function s = back_str(b)
if b == 0, s = 'never left'; elseif isinf(b), s = 'not back'; else, s = sprintf('%.2f', b); end
end

function V = lyap(r, J, k)
% Lee's Lyapunov function for the plain law M = -kR eR - kW w with one kR (= k) and Rd = I held:
% V = 1/2 w' J w + kR Psi,  Psi = 1/2 tr(I - Rd' R),  and  dV/dt = -w' kW w <= 0.
V = zeros(numel(r.ta), 1);
t = r.t; x = r.x;
for i = 1:numel(r.ta)
    j = find(t <= r.ta(i), 1, 'last');
    w = x(j, 10:12);
    R = eul2R(x(j, 4:6));
    V(i) = 0.5 * sum(J .* w .^ 2) + k * 0.5 * trace(eye(3) - R);   % Rd = I (level, yaw 0)
end
end

function R = eul2R(e)
cph = cos(e(1)); sph = sin(e(1)); cth = cos(e(2)); sth = sin(e(2)); cps = cos(e(3)); sps = sin(e(3));
R = [cth*cps, sph*sth*cps - cph*sps, cph*sth*cps + sph*sps;
     cth*sps, sph*sth*sps + cph*cps, cph*sth*sps - sph*cps;
     -sth,    sph*cth,               cph*cth];
end

function ref = min_jerk(p0, p1, t0, dur, tend)
% rows [t x y z vx vy vz ax ay az yaw]: a minimum-jerk move from p0 to p1 ([x y z yaw]) starting at t0
t = (0:0.01:tend)';
tau = min(max((t - t0) / dur, 0), 1);
s = 10 * tau .^ 3 - 15 * tau .^ 4 + 6 * tau .^ 5;
ds = (30 * tau .^ 2 - 60 * tau .^ 3 + 30 * tau .^ 4) / dur .* (t >= t0 & t <= t0 + dur);
dds = (60 * tau - 180 * tau .^ 2 + 120 * tau .^ 3) / dur ^ 2 .* (t >= t0 & t <= t0 + dur);
d = p1 - p0;
ref = [t, p0(1:3) + s * d(1:3), ds * d(1:3), dds * d(1:3), p0(4) + s * d(4)];
end

function k = kick_rows(tk, shove, ts, twist, tt)
% [t a_b(3) alpha_b(3)], held: the push for ts s and the spin for tt s from tk
ev = unique([0, tk, tk + ts, tk + tt]);
k = zeros(numel(ev), 7);
for i = 1:numel(ev)
    t = ev(i);
    k(i, :) = [t, shove * (t >= tk && t < tk + ts), twist * (t >= tk && t < tk + tt)];
end
end

function k = no_kick()
k = [0, zeros(1, 6)];
end

function save_fig(fig, base)
try, theme(fig, 'light'); catch, end
set(findall(fig, '-property', 'FontName'), 'FontName', 'Helvetica');
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
end

function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

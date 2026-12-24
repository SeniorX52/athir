function R = run_smc()
%RUN_SMC  Sliding mode control (C.type = 3) against feedback linearization in pegasus_fl.slx (final report).
%   Same plant, 5 ms sampling, one-sample link delay and 50 ms motor lag as run_fl.m. Writes
%     ../../report/figures/smc_*.pdf and .png
%     smc_results.txt
%   Tests (all from hover):
%     roll      10 deg roll step, nominal model                  FL vs SMC
%     yawroll   roll step during a 1.5 rad/s yaw turn            FL vs SMC (coupling)
%     droll     constant 0.05 N m roll moment from 1 s           FL vs SMC vs SMC with sgn (Phi -> 0)
%     heavy     20 % heavier drone (mass and inertia), 1 m climb FL with / without integral vs SMC
%   Run build_pegasus_fl first if the model is missing (run_fl.m does it).

here = fileparts(mfilename('fullpath'));
addpath(here);
mdl = 'pegasus_fl';
if ~isfile(fullfile(here, [mdl '.slx']))
    build_pegasus_fl();
end
load_system(fullfile(here, [mdl '.slx']));
figdir = fullfile(here, '..', '..', 'report', 'figures');

P = pegasus_openloop_params();
P.ground = 0;
C = fl_params(P);
C.yawrate = 1.5;
C.wf = 2;
d2r = pi / 180;
row = @(t, yd) [t, yd(:)', zeros(1, 8), 0, 0, 0];

Cs = C; Cs.type = 3;                    % sliding mode
Cg = Cs; Cg.phi = 1e-4 * ones(4, 1);    % "sgn": a boundary layer of almost zero
C0 = C; C0.ki(:) = 0;                   % FL without the height integral
Ph = P; Ph.m = 1.2 * P.m; Ph.Ix = 1.2 * P.Ix; Ph.Iy = 1.2 * P.Iy; Ph.Iz = 1.2 * P.Iz;
Ph.Th = Ph.m * Ph.g / 4;

roll_ref = [row(0, [0 0 0 0]); row(1, [0 10 * d2r 0 0])];
yr = yawroll_ref(C);
dmom = [0, 0 0 0 0; 1, 0 0.05 0 0];    % 0.05 N m roll moment from 1 s on (a steady push, e.g. an off-centre load)
href = height_ref(C, 1, 1, 10);

R.roll_fl = simulate(mdl, P, P, C, roll_ref, [], 4);
R.roll_smc = simulate(mdl, P, P, Cs, roll_ref, [], 4);
R.yr_fl = simulate(mdl, P, P, C, yr, [], 5);
R.yr_smc = simulate(mdl, P, P, Cs, yr, [], 5);
R.d_fl = simulate(mdl, P, P, C, row(0, [0 0 0 0]), dmom, 5);
R.d_smc = simulate(mdl, P, P, Cs, row(0, [0 0 0 0]), dmom, 5);
R.d_sgn = simulate(mdl, P, P, Cg, row(0, [0 0 0 0]), dmom, 5);
R.h_fl = simulate(mdl, P, Ph, C, href, [], 10);
R.h_fl0 = simulate(mdl, P, Ph, C0, href, [], 10);
R.h_smc = simulate(mdl, P, Ph, Cs, href, [], 10);

% ---------------------------------------------------------------- numbers
fid = fopen(fullfile(here, 'smc_results.txt'), 'w');
cleanup = onCleanup(@() fclose(fid));
out = @(varargin) fprintf_both(fid, varargin{:});
out('Sliding mode (SMC) vs feedback linearization (FL) in pegasus_fl.slx, %s\n', char(datetime('now')));
out('SMC gains [z phi theta psi]: lam %s, k %s, eta %s, phi %s\n', mat2str(Cs.lam'), mat2str(Cs.ksmc'), ...
    mat2str(Cs.eta'), mat2str(Cs.phi'));
out('FL gains: kp %s, kd %s, ki %s\n\n', mat2str(C.kp'), mat2str(C.kd'), mat2str(C.ki'));

for nm = {'roll_fl', 'roll_smc'}
    r = R.(nm{1});
    m = step_metrics(r.t, rad2deg(r.x(:, 4)), 0, 10, 1);
    out('%-9s roll 10 deg: rise %.2f s, settle %.2f s, overshoot %.1f %%, height change %.1f mm\n', nm{1}, ...
        m.rise, m.settle, m.os, 1000 * max(abs(r.x(:, 3))));
end
for nm = {'yr_fl', 'yr_smc'}
    r = R.(nm{1});
    k = r.t >= 2.5;
    out('%-9s yaw turn + roll: max |pitch| %.3f deg, roll at end %.2f deg\n', nm{1}, ...
        max(abs(rad2deg(r.x(:, 5)))), rad2deg(r.x(end, 4)));
    assert(any(k));
end
for nm = {'d_fl', 'd_smc', 'd_sgn'}
    r = R.(nm{1});
    k = r.t >= 4;
    kc = r.tc >= 3 & r.tc <= 5;
    jit = std(r.Tcmd(kc, 1) - movmean(r.Tcmd(kc, 1), round(0.1 / C.Ts)));
    pk = max(abs(rad2deg(r.x(:, 4))));
    out('%-9s 0.05 N m roll moment: steady roll %.2f deg (peak %.2f), motor-1 command jitter %.3f N RMS\n', ...
        nm{1}, mean(rad2deg(r.x(k, 4))), pk, jit);
end
for nm = {'h_fl', 'h_fl0', 'h_smc'}
    r = R.(nm{1});
    k = r.t >= 9;
    h = -r.x(:, 3);
    out('%-9s 20 %% heavier: steady height error %.1f cm, lowest dip %.1f cm, max overshoot %.1f cm\n', ...
        nm{1}, 100 * mean(1 - h(k)), 100 * min(h(r.t < 1.2)), 100 * max(h - 1, [], 'omitnan'));
end
lam = Cs.lam; phi = Cs.phi;
out('\nboundary-layer bound phi/lam: height %.2f m, roll %.1f deg, yaw %.1f deg\n', phi(1) / lam(1), ...
    rad2deg(phi(2) / lam(2)), rad2deg(phi(4) / lam(4)));
out('expected steady roll under 0.05 N m: FL d/kp = %.2f deg; SMC d/((k+eta/phi) lam) = %.2f deg\n', ...
    rad2deg(0.05 / P.Ix / C.kp(2)), rad2deg(0.05 / P.Ix / ((Cs.ksmc(2) + Cs.eta(2) / Cs.phi(2)) * Cs.lam(2))));

% ---------------------------------------------------------------- figure
plot_smc(R, fullfile(figdir, 'smc_compare'));
fprintf('wrote %s\n', fullfile(figdir, 'smc_compare.pdf'));
end


% ==================================================================================================
function plot_smc(R, base)
fig = figure('Units', 'inches', 'Position', [1 1 3.45 3.6], 'Color', 'w', 'Visible', 'off');
try
    theme(fig, 'light');
catch
end
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
cFL = [0.00 0.45 0.74];
cS = [0.18 0.55 0.34];                  % report colours: FL blue, SMC green, PID orange
grey = [0.55 0.55 0.55];

ax = nexttile(tl); hold(ax, 'on');
plot(ax, R.d_sgn.t, rad2deg(R.d_sgn.x(:, 4)), '-', 'Color', grey, 'LineWidth', 0.8);
plot(ax, R.d_fl.t, rad2deg(R.d_fl.x(:, 4)), '-', 'Color', cFL, 'LineWidth', 1.1);
plot(ax, R.d_smc.t, rad2deg(R.d_smc.x(:, 4)), '-', 'Color', cS, 'LineWidth', 1.1);
plot(ax, [0 5], [0 0], ':', 'Color', 'k', 'LineWidth', 0.8);
ylabel(ax, 'Roll \phi (deg)');
legend(ax, {'SMC, sgn', 'FL', 'SMC, sat', 'wanted'}, 'NumColumns', 4, 'Location', 'north', 'Box', 'off', ...
    'FontSize', 6);
padlim(ax, rad2deg([R.d_fl.x(:, 4); R.d_smc.x(:, 4); R.d_sgn.x(:, 4)]));
xlim(ax, [0 5]);
title(ax, '(a) Constant roll moment of 0.05 N m from t = 1 s', 'FontSize', 7, 'FontWeight', 'normal');

ax = nexttile(tl); hold(ax, 'on');
plot(ax, R.d_sgn.tc, R.d_sgn.Tcmd(:, 1), '-', 'Color', grey, 'LineWidth', 0.6);
plot(ax, R.d_smc.tc, R.d_smc.Tcmd(:, 1), '-', 'Color', cS, 'LineWidth', 1.1);
ylabel(ax, 'T_1 cmd (N)');
legend(ax, {'SMC, sgn', 'SMC, sat'}, 'NumColumns', 2, 'Location', 'north', 'Box', 'off', 'FontSize', 6);
padlim(ax, [R.d_sgn.Tcmd(:, 1); R.d_smc.Tcmd(:, 1)]);
xlim(ax, [0 5]);
title(ax, '(b) Input of motor 1 in the same test', 'FontSize', 7, 'FontWeight', 'normal');

ax = nexttile(tl); hold(ax, 'on');
plot(ax, R.h_fl.ty, -R.h_fl.yd(:, 1), ':', 'Color', 'k', 'LineWidth', 0.9);
plot(ax, R.h_fl0.t, -R.h_fl0.x(:, 3), '--', 'Color', cFL, 'LineWidth', 1.1);
plot(ax, R.h_fl.t, -R.h_fl.x(:, 3), '-', 'Color', cFL, 'LineWidth', 1.1);
plot(ax, R.h_smc.t, -R.h_smc.x(:, 3), '-', 'Color', cS, 'LineWidth', 1.1);
ylabel(ax, 'Height -z (m)');
legend(ax, {'wanted', 'FL, no integral', 'FL', 'SMC'}, 'NumColumns', 4, 'Location', 'south', 'Box', 'off', ...
    'FontSize', 6);
padlim(ax, [-R.h_fl.x(:, 3); -R.h_fl0.x(:, 3); -R.h_smc.x(:, 3)]);
xlim(ax, [0 10]);
title(ax, '(c) Drone 20 % heavier than the model: 1 m climb at t = 1 s', 'FontSize', 7, 'FontWeight', 'normal');
xlabel(ax, 'Time (s)');

for a = findall(fig, 'Type', 'axes')'
    set(a, 'FontSize', 6.5, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.15, ...
        'TickLabelInterpreter', 'tex');
end
set(findall(fig, 'Type', 'legend'), 'ItemTokenSize', [14 18]);
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
close(fig);
end


function ref = height_ref(C, H, t0, tend)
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


function r = simulate(mdl, P, Pp, C, ref, Dist, tend)
if isempty(Dist)
    Dist = [0, 0 0 0 0];
end
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P);
in = in.setVariable('Pp', Pp);
in = in.setVariable('C', C);
in = in.setVariable('x0', zeros(12, 1));
in = in.setVariable('T0', Pp.m * Pp.g / 4 * ones(4, 1));
in = in.setVariable('ref', ref);
in = in.setVariable('Dist', Dist);
in = in.setVariable('cmds', [0, zeros(1, 6)]);
in = in.setModelParameter('StopTime', num2str(tend));
o = sim(in);
r.t = o.x_log.Time;
r.x = squeeze_ts(o.x_log);
r.tc = o.Tcmd_log.Time;
r.Tcmd = squeeze_ts(o.Tcmd_log);
r.tu = o.u_log.Time;
r.u = squeeze_ts(o.u_log);
r.ty = o.yd_log.Time;
r.yd = squeeze_ts(o.yd_log);
end


function d = squeeze_ts(ts)
d = ts.Data;
if ndims(d) == 3
    d = permute(d, [3 1 2]);
end
d = squeeze(d);
end


function m = step_metrics(t, y, y0, y1, tstep)
k = t >= tstep;
t = t(k) - tstep; y = y(k);
dy = y1 - y0;
n = (y - y0) / dy;
i10 = find(n >= 0.1, 1); i90 = find(n >= 0.9, 1);
m.rise = t(i90) - t(i10);
m.os = max(0, 100 * (max(n) - 1));
out = find(abs(n - 1) > 0.02, 1, 'last');
if isempty(out)
    m.settle = 0;
else
    m.settle = t(min(out + 1, numel(t)));
end
end


function padlim(ax, v)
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

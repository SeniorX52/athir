function R = run_openloop()
%RUN_OPENLOOP  Open-loop simulations of the Pegasus quad in Simulink (no controller).
%   Runs pegasus_openloop.slx (built by build_pegasus_openloop.m if missing) for the
%   proposal's open-loop tests and saves the plots of the inputs and outputs:
%     hover  all four motors at the hover thrust: the drone stays where it is
%     equal  all four motors 2 % above hover: it climbs faster and faster
%     motor2 1 % more thrust on motor 2 (front right): it tips over
%     yawroll a yaw turn, then a short roll pulse: pitch appears with no pitch input
%   Figures: ../../report/figures/openloop_*.pdf (and .png); numbers: openloop_results.txt.

here = fileparts(mfilename('fullpath'));
addpath(here);
mdl = 'pegasus_openloop';
if ~isfile(fullfile(here, [mdl '.slx']))
    build_pegasus_openloop();
end
load_system(fullfile(here, [mdl '.slx']));
figdir = fullfile(here, '..', '..', 'report', 'figures');
if ~isfolder(figdir)
    mkdir(figdir);
end

P = pegasus_openloop_params();
Th = P.Th;
x0 = zeros(12, 1);                  % at rest, level, heading north, at the origin
T0 = Th * ones(4, 1);               % motors already at the hover thrust

% motor thrust commands: rows [t T1 T2 T3 T4], each held until the next row
S = openloop_scenarios(P);

R = struct();
for k = 1:numel(S)
    R.(S(k).name) = simulate(mdl, P, x0, T0, S(k).Tcmd, S(k).tend);
end

% ---------------------------------------------------------------- numbers for the report
fid = fopen(fullfile(here, 'openloop_results.txt'), 'w');
cleanup = onCleanup(@() fclose(fid));
out = @(varargin) fprintf_both(fid, varargin{:});
out('Pegasus open loop (%s)\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
out('m %.2f kg, hover thrust %.3f N per motor, hover speed %.0f rad/s (%.0f rpm)\n', ...
    P.m, Th, P.wh, P.wh * 60 / (2 * pi));
r = R.hover;
out('hover: max |position| %.2e m, max |angle| %.2e deg after %.0f s\n', ...
    max(abs(r.x(:, 1:3)), [], 'all'), max(abs(rad2deg(r.x(:, 4:6))), [], 'all'), r.t(end));
r = R.equal;
out('equal (+2%% from 1 s): height %.2f m and climb rate %.2f m/s at %.0f s; max |angle| %.1e deg\n', ...
    -r.x(end, 3), -r.x(end, 9), r.t(end), max(abs(rad2deg(r.x(:, 4:6))), [], 'all'));
r = R.motor2;
tilt = rad2deg(acos(cos(r.x(:, 4)) .* cos(r.x(:, 5))));
i30 = find(tilt > 30, 1);
out(['motor2 (+1%% on motor 2 from 1 s): tilt passes 30 deg at %.2f s; at %.0f s roll %.1f, pitch %.1f, ' ...
    'yaw %.1f deg, height %.2f m, x %.2f m, y %.2f m\n'], r.t(i30), r.t(end), rad2deg(r.x(end, 4)), ...
    rad2deg(r.x(end, 5)), rad2deg(r.x(end, 6)), -r.x(end, 3), r.x(end, 1), r.x(end, 2));
r = R.yawroll; q = R.rollonly;
out(['yawroll: body yaw rate r %.2f rad/s at 2 s; at %.0f s yaw %.1f, roll %.1f, pitch %.1f deg ' ...
    '(pitch with the same roll pulse and no yaw turn: %.2g deg)\n'], interp1(r.t, r.x(:, 12), 2.0), ...
    r.t(end), rad2deg(r.x(end, 6)), rad2deg(r.x(end, 4)), rad2deg(r.x(end, 5)), rad2deg(q.x(end, 5)));

% ---------------------------------------------------------------- plots
% no titles inside the figures: the report's captions say what each one is
plot_case(R.equal, P, '', fullfile(figdir, 'openloop_equal'), []);
plot_case(R.motor2, P, '', fullfile(figdir, 'openloop_motor2'), []);
plot_case(R.yawroll, P, '', fullfile(figdir, 'openloop_yawroll'), R.rollonly);
plot_case(R.hover, P, '', fullfile(figdir, 'openloop_hover'), []);

% ---------------------------------------------------------------- the block diagram
open_system(mdl);
print(['-s' mdl], '-dpng', '-r300', fullfile(figdir, 'simulink_model.png'));
print(['-s' mdl '/Quadcopter dynamics'], '-dpng', '-r300', fullfile(figdir, 'simulink_dynamics.png'));
print(['-s' mdl '/Motors'], '-dpng', '-r300', fullfile(figdir, 'simulink_motors.png'));
close_system(mdl, 0);
save(fullfile(here, 'openloop_results.mat'), 'R', 'P', 'S');
end


function r = simulate(mdl, P, x0, T0, Tcmd, tend)
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P);
in = in.setVariable('x0', x0);
in = in.setVariable('T0', T0);
in = in.setVariable('Tcmd', Tcmd);
in = in.setModelParameter('StopTime', num2str(tend));
o = sim(in);
r.t = o.x_log.Time;
r.x = squeeze_ts(o.x_log);
r.Tcmd = squeeze_ts(o.Tcmd_log);
r.tT = o.T_log.Time;
r.T = squeeze_ts(o.T_log);
r.tc = o.Tcmd_log.Time;
r.u = squeeze_ts(o.u_log);
end


function d = squeeze_ts(ts)
% timeseries data as [samples x channels]
d = ts.Data;
if ndims(d) == 3
    d = permute(d, [3 1 2]);
    d = reshape(d, size(d, 1), []);
elseif size(d, 1) ~= numel(ts.Time)
    d = d.';
end
end


function plot_case(r, P, ttl, base, ref)
fig = figure('Units', 'inches', 'Position', [1 1 3.45 4.1], 'Color', 'w', 'Visible', 'off');
try
    theme(fig, 'light');            % R2025a+ figures follow the desktop's dark theme otherwise
catch
end
tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
if ~isempty(ttl)
    title(tl, ttl, 'FontSize', 8.5, 'FontWeight', 'bold', 'Interpreter', 'latex');
end
c4 = [0.00 0.45 0.74; 0.85 0.33 0.10; 0.47 0.67 0.19; 0.49 0.18 0.56];
st = {'-', '--', '-.', ':'};

ax = nexttile(tl);
hold(ax, 'on');
for i = 1:4
    stairs(ax, r.tc, r.Tcmd(:, i), st{i}, 'Color', c4(i, :), 'LineWidth', 1.1);
end
ylabel(ax, 'Thrust command (N)');
legend(ax, {'T_1 rear right', 'T_2 front right', 'T_3 rear left', 'T_4 front left'}, ...
    'NumColumns', 2, 'Location', 'south', 'Box', 'off', 'FontSize', 6.5);
pad(ax, [r.Tcmd(:); P.Th], 'below');
title(ax, 'Inputs', 'FontSize', 7.5, 'FontWeight', 'normal');

ax = nexttile(tl);
hold(ax, 'on');
plot(ax, r.t, rad2deg(r.x(:, 4)), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
plot(ax, r.t, rad2deg(r.x(:, 5)), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
plot(ax, r.t, rad2deg(r.x(:, 6)), '-.', 'Color', c4(3, :), 'LineWidth', 1.1);
names = {'\phi roll', '\theta pitch', '\psi yaw'};
if ~isempty(ref)
    plot(ax, ref.t, rad2deg(ref.x(:, 5)), ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 1.1);
    names{end + 1} = '\theta, roll pulse only';
end
ylabel(ax, 'Angle (deg)');
legend(ax, names, 'NumColumns', 2, 'Location', 'best', 'Box', 'off', 'FontSize', 6.5);
pad(ax, rad2deg(r.x(:, 4:6)));
title(ax, 'Outputs', 'FontSize', 7.5, 'FontWeight', 'normal');

ax = nexttile(tl);
hold(ax, 'on');
plot(ax, r.t, -r.x(:, 3), '-', 'Color', c4(1, :), 'LineWidth', 1.1);
plot(ax, r.t, r.x(:, 1), '--', 'Color', c4(2, :), 'LineWidth', 1.1);
plot(ax, r.t, r.x(:, 2), '-.', 'Color', c4(3, :), 'LineWidth', 1.1);
ylabel(ax, 'Position (m)');
xlabel(ax, 'Time (s)');
legend(ax, {'height -z', 'x (north)', 'y (east)'}, 'NumColumns', 3, 'Location', 'best', 'Box', 'off', ...
    'FontSize', 6.5);
pad(ax, [-r.x(:, 3); r.x(:, 1); r.x(:, 2)]);

for a = findall(fig, 'Type', 'axes')'
    set(a, 'FontSize', 7, 'Box', 'on', 'XGrid', 'on', 'YGrid', 'on', 'GridAlpha', 0.15, ...
        'XLim', [0 r.t(end)], 'TickLabelInterpreter', 'tex');
end
exportgraphics(fig, [base '.pdf'], 'ContentType', 'vector');
exportgraphics(fig, [base '.png'], 'Resolution', 200);
close(fig);
end


function pad(ax, v, where)
% y limits with room for the legend above (default) or below the lines; a flat signal gets a band
if nargin < 3
    where = 'above';
end
lo = min(v(:)); hi = max(v(:));
span = hi - lo;
if span < 1e-6
    span = max(1, abs(hi) * 0.02);
    lo = lo - span / 2; hi = hi + span / 2;
end
if strcmp(where, 'below')
    ylim(ax, [lo - 1.4 * span, hi + 0.15 * span]);
else
    ylim(ax, [lo - 0.1 * span, hi + 0.6 * span]);
end
end


function fprintf_both(fid, varargin)
fprintf(varargin{:});
fprintf(fid, varargin{:});
end

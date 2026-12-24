function V = verify_models()
%VERIFY_MODELS  Checks the open-loop model against well-known references, test by test.
%   A  our Simulink model, pegasus_openloop.slx (quad_eom.m: the full 6-DOF model)
%   B  the same equations solved by ode45 in plain MATLAB (checks the Simulink wiring)
%   C  the near-hover shortcut, quad_eom_simple.m (Euler angle rates taken = body rates), ode45
%   D  MathWorks' Aerospace Blockset "6DOF (Euler Angles)" block with the same motors and mixer
%      (an independent, standard implementation of the full model)
%   Expected: A = B = D to solver accuracy; C agrees only while one axis moves at a time.
%   Prints the angles and position at the end of each test, the largest differences, and saves
%   comparison plots verify_<test>.png in this folder.

here = fileparts(mfilename('fullpath'));
addpath(here);
P = pegasus_openloop_params();
S = openloop_scenarios(P);
x0 = zeros(12, 1);
T0 = P.Th * ones(4, 1);
load_system(fullfile(here, 'pegasus_openloop.slx'));
build_6dof();

V = struct();
fprintf('%-9s %-22s %8s %8s %8s %8s %8s %8s\n', 'test', 'model', 'roll', 'pitch', 'yaw', 'height', 'x', 'y');
for k = 1:numel(S)
    s = S(k);
    tg = linspace(0, s.tend, 601)';
    M.A = on_grid(sim_slx('pegasus_openloop', s, P, x0, T0), tg);
    M.B = on_grid(sim_ode(@quad_eom, s, P), tg);
    M.C = on_grid(sim_ode(@quad_eom_simple, s, P), tg);
    M.D = on_grid(sim_6dof(s, P, T0), tg);
    names = {'A Simulink (ours)', 'B ode45 (ours)', 'C near-hover shortcut', 'D Aerospace 6DOF'};
    keys = {'A', 'B', 'C', 'D'};
    for j = 1:4
        m = M.(keys{j});
        fprintf('%-9s %-22s %8.2f %8.2f %8.2f %8.3f %8.3f %8.3f\n', s.name, names{j}, m.eul(end, :), ...
            -m.pos(end, 3), m.pos(end, 1:2));
    end
    d = @(a, b) [max(abs(a.eul - b.eul), [], 'all'), max(abs(a.pos - b.pos), [], 'all')];
    V.(s.name).AB = d(M.A, M.B);
    V.(s.name).AD = d(M.A, M.D);
    V.(s.name).AC = d(M.A, M.C);
    fprintf(['%-9s max differences (deg, m): Simulink vs ode45 %.2g / %.2g;  ours vs Aerospace 6DOF %.2g / %.2g;  ' ...
        'ours vs near-hover shortcut %.3g / %.3g\n\n'], s.name, V.(s.name).AB, V.(s.name).AD, V.(s.name).AC);
    V.(s.name).M = M;
    V.(s.name).t = tg;
    plot_compare(tg, M, s.name, fullfile(here, ['verify_' s.name '.png']));
end
close_system('verify_6dof', 0);
close_system('pegasus_openloop', 0);
save(fullfile(here, 'verify_results.mat'), 'V');
end


% ---------------------------------------------------------------- A: our Simulink model
function r = sim_slx(mdl, s, P, x0, T0)
in = Simulink.SimulationInput(mdl);
in = in.setVariable('P', P); in = in.setVariable('x0', x0); in = in.setVariable('T0', T0);
in = in.setVariable('Tcmd', s.Tcmd);
in = in.setModelParameter('StopTime', num2str(s.tend), 'RelTol', '1e-9', 'AbsTol', '1e-10');
o = sim(in);
x = ts_data(o.x_log);
r.t = o.x_log.Time; r.eul = rad2deg(x(:, 4:6)); r.pos = x(:, 1:3);
end


% ---------------------------------------------------------------- B, C: ode45, piecewise between the steps
function r = sim_ode(eom, s, P)
y = [zeros(12, 1); P.Th * ones(4, 1)];                % 12 states + 4 motor thrusts
edges = unique([s.Tcmd(:, 1); s.tend]);
edges = edges(edges <= s.tend);
T = []; Y = [];
opt = odeset('RelTol', 1e-10, 'AbsTol', 1e-11);
for i = 1:numel(edges) - 1
    row = find(s.Tcmd(:, 1) <= edges(i), 1, 'last');
    Tc = min(max(s.Tcmd(row, 2:5)', 0), P.Tmax);
    f = @(t, y) [eom(y(1:12), P.mix * y(13:16), P); (Tc - y(13:16)) / P.tau];
    [t, yy] = ode45(f, [edges(i), edges(i + 1)], y, opt);
    T = [T; t]; Y = [Y; yy];  %#ok<AGROW>
    y = yy(end, :)';
end
[T, iu] = unique(T, 'last');
Y = Y(iu, :);
r.t = T; r.eul = rad2deg(Y(:, 4:6)); r.pos = Y(:, 1:3);
end


% ---------------------------------------------------------------- D: Aerospace Blockset 6DOF
function build_6dof()
mdl = 'verify_6dof';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'MaxStep', '0.002', 'RelTol', '1e-9', 'AbsTol', '1e-10', ...
    'ReturnWorkspaceOutputs', 'on');
src = 'pegasus_openloop';
for b = {'Motor thrust commands', 'Thrust limits', 'Motors', 'Mixer'}
    add_block([src '/' b{1}], [mdl '/' b{1}]);
end
six = [mdl '/6DOF (Euler Angles)'];
add_block('aerolib6dof2/6DOF (Euler Angles)', six, 'units', 'Metric (MKS)', 'mtype', 'Fixed', ...
    'xme_0', '[0 0 0]', 'Vm_0', '[0 0 0]', 'eul_0', '[0 0 0]', 'pm_0', '[0 0 0]', ...
    'mass_0', 'P.m', 'inertia', 'diag([P.Ix P.Iy P.Iz])');
fm = [mdl '/Forces and moments'];
add_block('simulink/User-Defined Functions/MATLAB Function', fm);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fm);
chart.Script = sprintf(['function [Fb, Mb] = forces_and_moments(u, DCMbe, P)\n' ...
    '%% thrust along -z_b, plus gravity turned into the body axes\n' ...
    'Fb = [0; 0; -u(1)] + DCMbe * [0; 0; P.m * P.g];\n' ...
    'Mb = u(2:4);\n']);
pdata = chart.find('-isa', 'Stateflow.Data', 'Name', 'P');
pdata.Scope = 'Parameter';
add_block('simulink/Sinks/To Workspace', [mdl '/Xe_log'], 'VariableName', 'Xe_log', 'SaveFormat', 'Timeseries');
add_block('simulink/Sinks/To Workspace', [mdl '/eul_log'], 'VariableName', 'eul_log', 'SaveFormat', 'Timeseries');
c = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
c('Motor thrust commands/1', 'Thrust limits/1');
c('Thrust limits/1', 'Motors/1');
c('Motors/1', 'Mixer/1');
c('Mixer/1', 'Forces and moments/1');
c('6DOF (Euler Angles)/4', 'Forces and moments/2');       % DCMbe
c('Forces and moments/1', '6DOF (Euler Angles)/1');
c('Forces and moments/2', '6DOF (Euler Angles)/2');
c('6DOF (Euler Angles)/2', 'Xe_log/1');                   % Xe, NED position
c('6DOF (Euler Angles)/3', 'eul_log/1');                  % phi theta psi
Simulink.BlockDiagram.arrangeSystem(mdl);
end


function r = sim_6dof(s, P, T0)
in = Simulink.SimulationInput('verify_6dof');
in = in.setVariable('P', P); in = in.setVariable('T0', T0); in = in.setVariable('Tcmd', s.Tcmd);
in = in.setModelParameter('StopTime', num2str(s.tend));
o = sim(in);
r.t = o.eul_log.Time;
r.eul = rad2deg(ts_data(o.eul_log));
r.pos = ts_data(o.Xe_log);
end


% ---------------------------------------------------------------- helpers
function d = ts_data(ts)
d = ts.Data;
if ndims(d) == 3
    d = reshape(permute(d, [3 1 2]), size(d, 3), []);
elseif size(d, 1) ~= numel(ts.Time)
    d = d.';
end
end


function g = on_grid(r, tg)
[t, iu] = unique(r.t, 'last');
g.eul = interp1(t, r.eul(iu, :), tg);
g.pos = interp1(t, r.pos(iu, :), tg);
end


function plot_compare(tg, M, name, file)
fig = figure('Units', 'inches', 'Position', [1 1 6.5 3.2], 'Color', 'w', 'Visible', 'off');
try
    theme(fig, 'light');
catch
end
lbl = {'\phi roll', '\theta pitch', '\psi yaw'};
for i = 1:3
    ax = subplot(1, 3, i);
    hold(ax, 'on');
    plot(ax, tg, M.A.eul(:, i), '-', 'LineWidth', 1.6);
    plot(ax, tg, M.C.eul(:, i), '--', 'LineWidth', 1.3);
    plot(ax, tg, M.D.eul(:, i), ':', 'LineWidth', 1.6);
    title(ax, lbl{i}); xlabel(ax, 'Time (s)'); grid(ax, 'on');
    if i == 1
        ylabel(ax, 'Angle (deg)');
        legend(ax, {'ours (Simulink)', 'near-hover shortcut', 'Aerospace 6DOF'}, 'Location', 'best', 'FontSize', 7);
    end
end
sgtitle(fig, name);
exportgraphics(fig, file, 'Resolution', 150);
close(fig);
end

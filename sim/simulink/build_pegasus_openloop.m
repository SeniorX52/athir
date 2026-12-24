function build_pegasus_openloop()
%BUILD_PEGASUS_OPENLOOP  Builds pegasus_openloop.slx: the Pegasus quad with no controller.
%   Signal path: motor thrust commands (from the workspace) -> thrust limits 0..Tmax
%   -> motor lag (first order, tau) -> mixer -> equations of motion (quad_eom.m) -> state.
%   Scopes show the inputs and outputs; To Workspace blocks log them for run_openloop.m.
%   The model reads P, x0, T0 and Tcmd from the workspace (run_openloop.m sets them).

here = fileparts(mfilename('fullpath'));
mdl = 'pegasus_openloop';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
file = fullfile(here, [mdl '.slx']);
if isfile(file)
    delete(file);
end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'MaxStep', '0.002', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'StopTime', '3', 'ReturnWorkspaceOutputs', 'on');
% Opened and run by hand (Run button): find quad_eom.m, and if the workspace has no inputs yet,
% start in hover and give motor 2 1 % more thrust at 1 s (the "one motor" test).
set_param(mdl, 'InitFcn', sprintf(['addpath(fileparts(get_param(bdroot, ''FileName'')));\n' ...
    'if ~exist(''P'', ''var''), P = pegasus_openloop_params(); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(12, 1); end\n' ...
    'if ~exist(''T0'', ''var''), T0 = P.Th * ones(4, 1); end\n' ...
    'if ~exist(''Tcmd'', ''var''), Tcmd = [0, P.Th * [1 1 1 1]; 1, P.Th * [1 1.01 1 1]]; end\n']));

% ---------------------------------------------------------------- inputs
add_block('simulink/Sources/From Workspace', [mdl '/Motor thrust commands'], ...
    'VariableName', 'Tcmd', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');
add_block('simulink/Discontinuities/Saturation', [mdl '/Thrust limits'], ...
    'UpperLimit', 'P.Tmax', 'LowerLimit', '0');

% ---------------------------------------------------------------- motors: first-order lag
sub = [mdl '/Motors'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'T_cmd');
set_param([sub '/Out1'], 'Name', 'T');
add_block('simulink/Math Operations/Sum', [sub '/Error'], 'Inputs', '+-', 'IconShape', 'round');
add_block('simulink/Math Operations/Gain', [sub '/One over tau'], 'Gain', '1/P.tau');
add_block('simulink/Continuous/Integrator', [sub '/Motor thrust'], 'InitialCondition', 'T0');
add_line(sub, 'T_cmd/1', 'Error/1', 'autorouting', 'smart');
add_line(sub, 'Error/1', 'One over tau/1', 'autorouting', 'smart');
add_line(sub, 'One over tau/1', 'Motor thrust/1', 'autorouting', 'smart');
add_line(sub, 'Motor thrust/1', 'T/1', 'autorouting', 'smart');
add_line(sub, 'Motor thrust/1', 'Error/2', 'autorouting', 'smart');

% ---------------------------------------------------------------- mixer: [f L M N] = mix*T
add_block('simulink/Math Operations/Gain', [mdl '/Mixer'], 'Gain', 'P.mix', 'Multiplication', 'Matrix(K*u)');

% ---------------------------------------------------------------- rigid body
sub = [mdl '/Quadcopter dynamics'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'f L M N');
set_param([sub '/Out1'], 'Name', 'state x');
fcn = [sub '/Equations of motion'];
add_block('simulink/User-Defined Functions/MATLAB Function', fcn);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fcn);
chart.Script = sprintf(['function xdot = equations_of_motion(x, u, P)\n' ...
    '%% x: position, angles, velocity (world frame, z down), body rates; u = [f L M N]\n' ...
    'xdot = quad_eom(x, u, P);\n']);
pdata = chart.find('-isa', 'Stateflow.Data', 'Name', 'P');
pdata.Scope = 'Parameter';
add_block('simulink/Continuous/Integrator', [sub '/State'], 'InitialCondition', 'x0');
add_line(sub, 'State/1', 'Equations of motion/1', 'autorouting', 'smart');
add_line(sub, 'f L M N/1', 'Equations of motion/2', 'autorouting', 'smart');
add_line(sub, 'Equations of motion/1', 'State/1', 'autorouting', 'smart');
add_line(sub, 'State/1', 'state x/1', 'autorouting', 'smart');

% ---------------------------------------------------------------- outputs for the scopes
add_block('simulink/Signal Routing/Selector', [mdl '/z'], 'InputPortWidth', '12', 'Indices', '3');
add_block('simulink/Math Operations/Gain', [mdl '/Height = -z'], 'Gain', '-1');
add_block('simulink/Signal Routing/Selector', [mdl '/Angles'], 'InputPortWidth', '12', 'Indices', '[4 5 6]');
add_block('simulink/Math Operations/Gain', [mdl '/rad to deg'], 'Gain', '180/pi');
add_block('simulink/Sinks/Scope', [mdl '/Inputs'], 'NumInputPorts', '2');
add_block('simulink/Sinks/Scope', [mdl '/Outputs'], 'NumInputPorts', '2');

% ---------------------------------------------------------------- logging
log = {'Tcmd_log', 'T_log', 'u_log', 'x_log'};
for k = 1:numel(log)
    add_block('simulink/Sinks/To Workspace', [mdl '/' log{k}], 'VariableName', log{k}, ...
        'SaveFormat', 'Timeseries');
end

% ---------------------------------------------------------------- wiring
c = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
c('Motor thrust commands/1', 'Thrust limits/1');
c('Thrust limits/1', 'Motors/1');
c('Motors/1', 'Mixer/1');
c('Mixer/1', 'Quadcopter dynamics/1');
c('Quadcopter dynamics/1', 'z/1');
c('z/1', 'Height = -z/1');
c('Quadcopter dynamics/1', 'Angles/1');
c('Angles/1', 'rad to deg/1');
c('Thrust limits/1', 'Inputs/1');
c('Motors/1', 'Inputs/2');
c('Height = -z/1', 'Outputs/1');
c('rad to deg/1', 'Outputs/2');
c('Thrust limits/1', 'Tcmd_log/1');
c('Motors/1', 'T_log/1');
c('Mixer/1', 'u_log/1');
c('Quadcopter dynamics/1', 'x_log/1');

for s = {mdl, [mdl '/Motors'], [mdl '/Quadcopter dynamics']}
    Simulink.BlockDiagram.arrangeSystem(s{1});
end
p = get_param(fcn, 'Position');                 % a larger equations block, so its ports read clearly
set_param(fcn, 'Position', [p(1), p(2) - 30, p(1) + 230, p(2) + 100]);
Simulink.BlockDiagram.arrangeSystem([mdl '/Quadcopter dynamics']);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('built %s\n', file);
end

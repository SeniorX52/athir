function build_pegasus_closedloop()
%BUILD_PEGASUS_CLOSEDLOOP  Builds pegasus_closedloop.slx: the quad flown by OUR controller (22 Nov 2026).
%   Signal path (each controller block runs the C code of quad/control/pegasus_control.c at 400 Hz,
%   through the S-function pegasus_sfun.c, compiled here):
%     Reference -> Position controller (pg_pos_step: thrust f and desired attitude Rd)
%               -> Attitude controller (pg_att_step: geometric moment + L1 adaptive moment)
%               -> Mixer (pg_mix: four motor thrusts, clipped to 0..Tmax)
%               -> Motors (first-order lag, efficiency) -> Rotor forces (P.mix) -> Quadcopter dynamics
%                  (quad_eom_dist.m: quad_eom.m + the kick) -> Sensors -> back to the controllers.
%   The mixer also returns the moment the clipped thrusts really make; it goes back to the attitude block one
%   step late (as on the drone, where the wrapper reads the motor outputs of the previous step).
%   The model reads P, Pc, x0, T0, ref and kick from the workspace (run_closedloop.m sets them; with an empty
%   workspace InitFcn starts it in hover and kicks it at 1 s).

here = fileparts(mfilename('fullpath'));
ctrl = fullfile(here, '..', '..', 'control');
mex('-silent', '-outdir', here, ['-I' ctrl], fullfile(here, 'pegasus_sfun.c'), fullfile(ctrl, 'pegasus_control.c'));
addpath(here);
[P, Pc] = pegasus_closedloop_params();     % the S-function blocks need them to size their ports
assignin('base', 'P', P);
assignin('base', 'Pc', Pc);

mdl = 'pegasus_closedloop';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
file = fullfile(here, [mdl '.slx']);
if isfile(file)
    delete(file);
end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'MaxStep', '1e-3', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'StopTime', '6', 'ReturnWorkspaceOutputs', 'on');
set_param(mdl, 'InitFcn', sprintf(['addpath(fileparts(get_param(bdroot, ''FileName'')));\n' ...
    'if ~exist(''P'', ''var'') || ~exist(''Pc'', ''var''), [P, Pc] = pegasus_closedloop_params(); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(12, 1); end\n' ...
    'if ~exist(''T0'', ''var''), T0 = P.Th * ones(4, 1); end\n' ...
    'if ~exist(''ref'', ''var''), ref = [0, zeros(1, 10)]; end\n' ...
    'if ~exist(''kick'', ''var''), kick = [0, zeros(1, 6); 1, 0 20 0 0 0 0; 1.15, zeros(1, 6)]; end\n']));

% ---------------------------------------------------------------- reference and kick
add_block('simulink/Sources/From Workspace', [mdl '/Reference'], 'VariableName', 'ref', ...
    'Interpolate', 'on', 'OutputAfterFinalValue', 'Holding final value');
add_block('simulink/Sources/From Workspace', [mdl '/Kick'], 'VariableName', 'kick', ...
    'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');

% ---------------------------------------------------------------- the three C blocks
sfun_sub(mdl, 'Position controller', 1, 'Pc.pos', {'position', 'velocity', 'angles', 'reference'}, ...
    {'thrust f', 'desired attitude Rd'}, 'pg_pos_step (C)');
sfun_sub(mdl, 'Attitude controller', 2, 'Pc.att', {'angles', 'body rates', 'desired attitude Rd', ...
    'applied moment'}, {'moment M', 'terms'}, 'pg_att_step (C): geometric + L1');
sfun_sub(mdl, 'Mixer', 3, '0', {'thrust f', 'moment M'}, {'motor thrusts', 'applied moment', 'clipped'}, ...
    'pg_mix (C)');
add_block('simulink/Discrete/Unit Delay', [mdl '/Last step'], 'SampleTime', 'Pc.Ts', 'InitialCondition', '[0;0;0]');

% ---------------------------------------------------------------- motors: first-order lag, then efficiency
sub = [mdl '/Motors'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'T_cmd');
set_param([sub '/Out1'], 'Name', 'T');
add_block('simulink/Math Operations/Sum', [sub '/Error'], 'Inputs', '+-', 'IconShape', 'round');
add_block('simulink/Math Operations/Gain', [sub '/One over tau'], 'Gain', '1/P.tau');
add_block('simulink/Continuous/Integrator', [sub '/Motor lag'], 'InitialCondition', 'T0');
add_block('simulink/Math Operations/Gain', [sub '/Efficiency'], 'Gain', 'P.eff(:)', ...
    'Multiplication', 'Element-wise(K.*u)');
add_line(sub, 'T_cmd/1', 'Error/1', 'autorouting', 'smart');
add_line(sub, 'Error/1', 'One over tau/1', 'autorouting', 'smart');
add_line(sub, 'One over tau/1', 'Motor lag/1', 'autorouting', 'smart');
add_line(sub, 'Motor lag/1', 'Error/2', 'autorouting', 'smart');
add_line(sub, 'Motor lag/1', 'Efficiency/1', 'autorouting', 'smart');
add_line(sub, 'Efficiency/1', 'T/1', 'autorouting', 'smart');

add_block('simulink/Math Operations/Gain', [mdl '/Rotor forces'], 'Gain', 'P.mix', 'Multiplication', 'Matrix(K*u)');

% ---------------------------------------------------------------- rigid body (+ kick)
sub = [mdl '/Quadcopter dynamics'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'f L M N');
set_param([sub '/Out1'], 'Name', 'state x');
add_block('simulink/Ports & Subsystems/In1', [sub '/kick']);
fcn = [sub '/Equations of motion'];
add_block('simulink/User-Defined Functions/MATLAB Function', fcn);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fcn);
chart.Script = sprintf(['function xdot = equations_of_motion(x, u, d, P)\n' ...
    '%% x: position, angles, velocity (world, z down), body rates; u = [f L M N]; d = kick\n' ...
    'xdot = quad_eom_dist(x, u, d, P);\n']);
pdata = chart.find('-isa', 'Stateflow.Data', 'Name', 'P');
pdata.Scope = 'Parameter';
add_block('simulink/Continuous/Integrator', [sub '/State'], 'InitialCondition', 'x0');
add_line(sub, 'State/1', 'Equations of motion/1', 'autorouting', 'smart');
add_line(sub, 'f L M N/1', 'Equations of motion/2', 'autorouting', 'smart');
add_line(sub, 'kick/1', 'Equations of motion/3', 'autorouting', 'smart');
add_line(sub, 'Equations of motion/1', 'State/1', 'autorouting', 'smart');
add_line(sub, 'State/1', 'state x/1', 'autorouting', 'smart');

% ---------------------------------------------------------------- sensors: the state split for the controllers
sub = [mdl '/Sensors'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'state x');
delete_block([sub '/Out1']);
names = {'position', 'angles', 'velocity', 'body rates'};
idx = {'[1 2 3]', '[4 5 6]', '[7 8 9]', '[10 11 12]'};
for k = 1:4
    add_block('simulink/Signal Routing/Selector', [sub '/' names{k} ' sel'], 'InputPortWidth', '12', ...
        'Indices', idx{k});
    add_block('simulink/Ports & Subsystems/Out1', [sub '/' names{k}]);
    add_line(sub, 'state x/1', [names{k} ' sel/1'], 'autorouting', 'smart');
    add_line(sub, [names{k} ' sel/1'], [names{k} '/1'], 'autorouting', 'smart');
end

% ---------------------------------------------------------------- scopes and terminators
add_block('simulink/Sinks/Scope', [mdl '/State'], 'NumInputPorts', '1');
add_block('simulink/Sinks/Scope', [mdl '/Motor thrusts'], 'NumInputPorts', '1');
add_block('simulink/Sinks/Terminator', [mdl '/End1'], 'ShowName', 'off');
add_block('simulink/Sinks/Terminator', [mdl '/End2'], 'ShowName', 'off');

% ---------------------------------------------------------------- layout: the loop left to right, feedback below
pos = {'Reference', [40 112 120 138]; 'Position controller', [200 60 380 220];
       'Attitude controller', [480 180 690 340]; 'Mixer', [790 60 950 190]; 'Motors', [1040 75 1140 125];
       'Rotor forces', [1200 80 1260 120]; 'Kick', [1190 170 1260 200]; 'Quadcopter dynamics', [1330 75 1490 195];
       'State', [1590 115 1630 155]; 'Motor thrusts', [1200 0 1240 40]; 'Last step', [820 260 860 300];
       'Sensors', [900 420 1090 560]; 'End1', [1000 175 1015 190]; 'End2', [760 310 775 325]};
for k = 1:size(pos, 1)
    set_param([mdl '/' pos{k, 1}], 'Position', pos{k, 2});
end
set_param([mdl '/Sensors'], 'Orientation', 'left');
set_param([mdl '/Last step'], 'Orientation', 'left');
for s = {'Position controller', 'Attitude controller', 'Mixer', 'Motors', 'Quadcopter dynamics', 'Sensors'}
    set_param([mdl '/' s{1}], 'ContentPreviewEnabled', 'off');
end

c = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
c('Reference/1', 'Position controller/4');
c('Sensors/1', 'Position controller/1');
c('Sensors/3', 'Position controller/2');
c('Sensors/2', 'Position controller/3');
c('Position controller/1', 'Mixer/1');
c('Position controller/2', 'Attitude controller/3');
c('Sensors/2', 'Attitude controller/1');
c('Sensors/4', 'Attitude controller/2');
c('Attitude controller/1', 'Mixer/2');
c('Mixer/2', 'Last step/1');
c('Last step/1', 'Attitude controller/4');
c('Mixer/1', 'Motors/1');
c('Motors/1', 'Rotor forces/1');
c('Rotor forces/1', 'Quadcopter dynamics/1');
c('Kick/1', 'Quadcopter dynamics/2');
c('Quadcopter dynamics/1', 'Sensors/1');
c('Quadcopter dynamics/1', 'State/1');
c('Motors/1', 'Motor thrusts/1');
c('Mixer/3', 'End1/1');
c('Attitude controller/2', 'End2/1');

% ---------------------------------------------------------------- signal names on the diagram, and logging (out.logsout)
sig = {'Reference', 1, 'ref', 'ref'; 'Position controller', 1, 'f', 'f'; 'Position controller', 2, 'R_d', 'Rd';
       'Attitude controller', 1, 'M', 'M'; 'Attitude controller', 2, '', 'terms'; 'Mixer', 1, 'T_cmd', 'Tcmd';
       'Mixer', 3, '', 'clipped'; 'Motors', 1, 'T', 'T'; 'Rotor forces', 1, 'f, L, M, N', '';
       'Quadcopter dynamics', 1, 'x', 'x'; 'Kick', 1, 'kick', ''};
for k = 1:size(sig, 1)
    ph = get_param([mdl '/' sig{k, 1}], 'PortHandles');
    h = ph.Outport(sig{k, 2});
    if ~isempty(sig{k, 3})
        set_param(get_param(h, 'Line'), 'Name', sig{k, 3});
    end
    if ~isempty(sig{k, 4})
        set_param(h, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', sig{k, 4});
    end
end
set_param(mdl, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

for s = {[mdl '/Motors'], [mdl '/Quadcopter dynamics'], [mdl '/Sensors']}
    Simulink.BlockDiagram.arrangeSystem(s{1});
end
p = get_param(fcn, 'Position');
set_param(fcn, 'Position', [p(1), p(2) - 30, p(1) + 230, p(2) + 110]);
Simulink.BlockDiagram.arrangeSystem([mdl '/Quadcopter dynamics']);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('built %s\n', file);
end

function sfun_sub(mdl, name, block, opts, ins, outs, label)
% A subsystem with named ports around one pegasus_sfun block (so the diagram shows what goes in and out).
sub = [mdl '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
delete_block([sub '/In1']);
delete_block([sub '/Out1']);
sf = [sub '/' label];
add_block('simulink/User-Defined Functions/S-Function', sf, 'FunctionName', 'pegasus_sfun', ...
    'Parameters', sprintf('%d, Pc.model, Pc.Ts, %s', block, opts));
for k = 1:numel(ins)
    add_block('simulink/Ports & Subsystems/In1', [sub '/' ins{k}]);
    add_line(sub, [ins{k} '/1'], [label '/' num2str(k)], 'autorouting', 'smart');
end
for k = 1:numel(outs)
    add_block('simulink/Ports & Subsystems/Out1', [sub '/' outs{k}]);
    add_line(sub, [label '/' num2str(k)], [outs{k} '/1'], 'autorouting', 'smart');
end
p = get_param(sf, 'Position');
set_param(sf, 'Position', [p(1), p(2), p(1) + 200, p(2) + 40 * max(numel(ins), numel(outs))]);
Simulink.BlockDiagram.arrangeSystem(sub);
end

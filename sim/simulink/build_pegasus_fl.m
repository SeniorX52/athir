function build_pegasus_fl()
%BUILD_PEGASUS_FL  Builds pegasus_fl.slx: the Pegasus quad with the feedback-linearization controller.
%   The plant is the open-loop model's (pegasus_openloop.slx): thrust limits 0..Tmax -> motor lag -> mixer
%   -> equations of motion (quad_eom.m). In front of it:
%     References (from the workspace, every Ts)  -> Controller (MATLAB Function, every Ts = 5 ms):
%     fl_controller.m or pid_controller.m (C.type), position_loop.m when ref(15) = 1  -> one-sample delay
%     (the link from the Raspberry Pi to the flight controller) -> plant.
%   The state reaches the controller through a zero-order hold (Ts). The height integral is a discrete state
%   (Unit Delay). A disturbance [f L M N] (from the workspace) is added after the mixer.
%   Workspace variables: P (controller's model), Pp (plant), C (fl_params), x0, T0, ref, Dist.
%   ref rows: [t, y_d(4), y_d_dot(4), y_d_ddot(4), x_d, y_d_east, position loop on (0/1)].

here = fileparts(mfilename('fullpath'));
mdl = 'pegasus_fl';
if bdIsLoaded(mdl)
    close_system(mdl, 0);
end
file = fullfile(here, [mdl '.slx']);
if isfile(file)
    delete(file);
end
new_system(mdl);
set_param(mdl, 'Solver', 'ode45', 'MaxStep', '0.002', 'RelTol', '1e-6', 'AbsTol', '1e-8', ...
    'StopTime', '8', 'ReturnWorkspaceOutputs', 'on');
% Run button: defaults = feedback linearization, height step 0 -> 1 m at 1 s
set_param(mdl, 'InitFcn', sprintf(['addpath(fileparts(get_param(bdroot, ''FileName'')));\n' ...
    'if ~exist(''P'', ''var''), P = pegasus_openloop_params(); end\n' ...
    'if ~exist(''Pp'', ''var''), Pp = P; end\n' ...
    'if ~exist(''C'', ''var''), C = fl_params(P); end\n' ...
    'if ~exist(''x0'', ''var''), x0 = zeros(12, 1); end\n' ...
    'if ~exist(''T0'', ''var''), T0 = P.Th * ones(4, 1); end\n' ...
    'if ~exist(''ref'', ''var''), ref = [0, zeros(1, 15); 1, -1, zeros(1, 14)]; end\n' ...
    'if ~exist(''Dist'', ''var''), Dist = [0, 0, 0, 0, 0]; end\n' ...
    'if ~exist(''cmds'', ''var''), cmds = [0, zeros(1, 6)]; end\n' ...
    'if ~isfield(Pp, ''ground''), Pp.ground = 0; end\n']));

% ---------------------------------------------------------------- references and disturbance
add_block('simulink/Sources/From Workspace', [mdl '/References'], ...
    'VariableName', 'ref', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', 'C.Ts');
add_block('simulink/Sources/From Workspace', [mdl '/Disturbance'], ...
    'VariableName', 'Dist', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value');

% ---------------------------------------------------------------- controller (discrete, Ts)
add_block('simulink/Discrete/Zero-Order Hold', [mdl '/Sample state'], 'SampleTime', 'C.Ts');
fcn = [mdl '/Controller'];
add_block('simulink/User-Defined Functions/MATLAB Function', fcn);
chart = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fcn);
chart.Script = sprintf([ ...
    'function [Tcmd, u, yd, xi_next] = controller(x, ref, xi, phase, P, C)\n' ...
    '%% One control step every C.Ts: references -> feedback linearization (or PID) -> motor thrusts.\n' ...
    '%% phase = [z_d z_d_dot motors mode] from the Flight phases chart (used when C.fsa = 1).\n' ...
    'yd = ref(1:4); yd1 = ref(5:8); yd2 = ref(9:12);\n' ...
    'if ref(15) > 0.5   %% outer x-y loop sets the wanted roll and pitch (simulation only)\n' ...
    '    [phid, thd] = position_loop(x, ref(13:14), P, C);\n' ...
    '    yd(2) = phid; yd(3) = thd; yd1(2:3) = 0; yd2(2:3) = 0;\n' ...
    'end\n' ...
    'if C.fsa > 0.5   %% the flight phase sets the wanted height\n' ...
    '    yd(1) = phase(1); yd1(1) = phase(2); yd2(1) = 0;\n' ...
    'end\n' ...
    'if C.type == 1\n' ...
    '    [u, xi_next] = fl_controller(x, yd, yd1, yd2, xi, P, C);\n' ...
    'elseif C.type == 3   %% sliding mode (smc_controller.m)\n' ...
    '    [u, xi_next] = smc_controller(x, yd, yd1, yd2, xi, P, C);\n' ...
    'else\n' ...
    '    [u, xi_next] = pid_controller(x, yd, yd1, yd2, xi, P, C);\n' ...
    'end\n' ...
    'Tcmd = C.mixinv * u;   %% mixer inverse: four motor thrusts\n' ...
    'if C.fsa > 0.5 && phase(3) < 0.5   %% DISARMED, ARMED (idle) or FAILSAFE: motors off\n' ...
    '    Tcmd = zeros(4, 1);\n' ...
    '    xi_next = zeros(4, 1);\n' ...
    'end\n']);
for nm = {'P', 'C'}
    d = chart.find('-isa', 'Stateflow.Data', 'Name', nm{1});
    d.Scope = 'Parameter';
end
add_block('simulink/Discrete/Unit Delay', [mdl '/Integral state'], 'InitialCondition', 'zeros(4, 1)', ...
    'SampleTime', 'C.Ts');
add_block('simulink/Discrete/Unit Delay', [mdl '/Link delay'], 'InitialCondition', 'T0', ...
    'SampleTime', 'C.Ts');

% ---------------------------------------------------------------- flight phases (Stateflow, every Ts)
% cmd = [arm takeoff land kill link_lost reset]; outputs the wanted height (z_d, z_d_dot), motors on/off, mode
add_block('simulink/Sources/From Workspace', [mdl '/Commands'], ...
    'VariableName', 'cmds', 'Interpolate', 'off', 'OutputAfterFinalValue', 'Holding final value', ...
    'SampleTime', 'C.Ts');
build_phase_chart([mdl '/Flight phases']);
add_block('simulink/Signal Routing/Mux', [mdl '/Phase'], 'Inputs', '4', 'DisplayOption', 'bar');

% ---------------------------------------------------------------- plant (as in pegasus_openloop.slx)
add_block('simulink/Discontinuities/Saturation', [mdl '/Thrust limits'], ...
    'UpperLimit', 'Pp.Tmax', 'LowerLimit', '0');
sub = [mdl '/Motors'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'T_cmd');
set_param([sub '/Out1'], 'Name', 'T');
add_block('simulink/Math Operations/Sum', [sub '/Error'], 'Inputs', '+-', 'IconShape', 'round');
add_block('simulink/Math Operations/Gain', [sub '/One over tau'], 'Gain', '1/Pp.tau');
add_block('simulink/Continuous/Integrator', [sub '/Motor thrust'], 'InitialCondition', 'T0');
add_line(sub, 'T_cmd/1', 'Error/1', 'autorouting', 'smart');
add_line(sub, 'Error/1', 'One over tau/1', 'autorouting', 'smart');
add_line(sub, 'One over tau/1', 'Motor thrust/1', 'autorouting', 'smart');
add_line(sub, 'Motor thrust/1', 'T/1', 'autorouting', 'smart');
add_line(sub, 'Motor thrust/1', 'Error/2', 'autorouting', 'smart');
add_block('simulink/Math Operations/Gain', [mdl '/Mixer'], 'Gain', 'Pp.mix', 'Multiplication', 'Matrix(K*u)');
add_block('simulink/Math Operations/Sum', [mdl '/Add disturbance'], 'Inputs', '++', 'IconShape', 'round');

sub = [mdl '/Quadcopter dynamics'];
add_block('simulink/Ports & Subsystems/Subsystem', sub);
delete_line(sub, 'In1/1', 'Out1/1');
set_param([sub '/In1'], 'Name', 'f L M N');
set_param([sub '/Out1'], 'Name', 'state x');
eom = [sub '/Equations of motion'];
add_block('simulink/User-Defined Functions/MATLAB Function', eom);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', eom);
ch.Script = sprintf(['function xdot = equations_of_motion(x, u, Pp)\n' ...
    '%% x: position, angles, velocity (world frame, z down), body rates; u = [f L M N]\n' ...
    'xdot = quad_eom(x, u, Pp);\n' ...
    'if Pp.ground > 0 && x(3) > 0   %% ground (flight-phase test only): stiff spring-damper, motion damped\n' ...
    '    xdot(9) = xdot(9) - 400 * x(3) - 40 * x(9);\n' ...
    '    xdot(7:8) = xdot(7:8) - 5 * x(7:8);\n' ...
    '    xdot(10:12) = xdot(10:12) - 20 * x(10:12);\n' ...
    'end\n']);
d = ch.find('-isa', 'Stateflow.Data', 'Name', 'Pp');
d.Scope = 'Parameter';
add_block('simulink/Continuous/Integrator', [sub '/State'], 'InitialCondition', 'x0');
add_line(sub, 'State/1', 'Equations of motion/1', 'autorouting', 'smart');
add_line(sub, 'f L M N/1', 'Equations of motion/2', 'autorouting', 'smart');
add_line(sub, 'Equations of motion/1', 'State/1', 'autorouting', 'smart');
add_line(sub, 'State/1', 'state x/1', 'autorouting', 'smart');

% ---------------------------------------------------------------- scopes and logging
add_block('simulink/Signal Routing/Selector', [mdl '/z'], 'InputPortWidth', '12', 'Indices', '3');
add_block('simulink/Math Operations/Gain', [mdl '/Height = -z'], 'Gain', '-1');
add_block('simulink/Signal Routing/Selector', [mdl '/Angles'], 'InputPortWidth', '12', 'Indices', '[4 5 6]');
add_block('simulink/Math Operations/Gain', [mdl '/rad to deg'], 'Gain', '180/pi');
add_block('simulink/Sinks/Scope', [mdl '/Inputs'], 'NumInputPorts', '2');
add_block('simulink/Sinks/Scope', [mdl '/Outputs'], 'NumInputPorts', '2');
log = {'Tcmd_log', 'T_log', 'u_log', 'x_log', 'yd_log', 'mode_log'};
for k = 1:numel(log)
    add_block('simulink/Sinks/To Workspace', [mdl '/' log{k}], 'VariableName', log{k}, ...
        'SaveFormat', 'Timeseries');
end

% block positions [left top right bottom]: signal flow left to right, feedback below and above
pos = {'Sample state', [80 150 120 180]; 'References', [30 200 120 230]; 'Integral state', [90 250 130 280];
       'Phase', [150 290 155 340]; 'Flight phases', [20 340 110 400]; 'Commands', [-110 370 -30 400];
       'mode_log', [150 430 220 450];
       'Controller', [180 140 360 340]; 'Link delay', [420 150 460 180]; 'u_log', [420 205 490 225];
       'yd_log', [420 255 490 275]; 'Thrust limits', [520 150 560 180]; 'Motors', [610 140 710 190];
       'Mixer', [760 150 820 180]; 'Add disturbance', [860 155 880 175]; 'Disturbance', [740 225 820 255];
       'Quadcopter dynamics', [920 135 1060 195]; 'x_log', [1120 60 1190 80]; 'z', [1120 150 1150 180];
       'Height = -z', [1190 150 1230 180]; 'Angles', [1120 220 1150 250]; 'rad to deg', [1190 220 1230 250];
       'Outputs', [1290 170 1320 230]; 'Tcmd_log', [560 235 630 255]; 'Inputs', [650 280 680 330];
       'T_log', [720 300 790 320]};
for k = 1:size(pos, 1)
    set_param([mdl '/' pos{k, 1}], 'Position', pos{k, 2});
end

c = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');
c('References/1', 'Controller/2');
c('Quadcopter dynamics/1', 'Sample state/1');
c('Sample state/1', 'Controller/1');
c('Integral state/1', 'Controller/3');
c('Controller/4', 'Integral state/1');
c('Controller/1', 'Link delay/1');
c('Link delay/1', 'Thrust limits/1');
c('Thrust limits/1', 'Motors/1');
c('Motors/1', 'Mixer/1');
c('Mixer/1', 'Add disturbance/1');
c('Disturbance/1', 'Add disturbance/2');
c('Add disturbance/1', 'Quadcopter dynamics/1');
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
c('Controller/2', 'u_log/1');
c('Quadcopter dynamics/1', 'x_log/1');
c('Controller/3', 'yd_log/1');
c('Sample state/1', 'Flight phases/1');
c('Commands/1', 'Flight phases/2');
for k = 1:4
    c(sprintf('Flight phases/%d', k), sprintf('Phase/%d', k));
end
c('Phase/1', 'Controller/4');
c('Flight phases/4', 'mode_log/1');

for s = {[mdl '/Motors'], [mdl '/Quadcopter dynamics']}
    Simulink.BlockDiagram.arrangeSystem(s{1});
end
p = get_param(eom, 'Position');
set_param(eom, 'Position', [p(1), p(2) - 30, p(1) + 230, p(2) + 100]);
Simulink.BlockDiagram.arrangeSystem([mdl '/Quadcopter dynamics']);
save_system(mdl, file);
close_system(mdl, 0);
fprintf('built %s\n', file);
end


function build_phase_chart(path)
% The flight phases of the report (Fig. fsa) as a Stateflow chart, run every C.Ts.
% Inputs: x (state, 12) and cmd = [arm takeoff land kill link_lost reset]. Outputs: zd, zd_dot (wanted height,
% z down), motors (1 = the controller drives the motors, 0 = motors off) and mode (1..6, for the plots).
add_block('sflib/Chart', path);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', path);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate = 'DISCRETE';
ch.SampleTime = 'C.Ts';
add_data(ch, 'x', 'Input', '12');
add_data(ch, 'cmd', 'Input', '6');
add_data(ch, 'zd', 'Output', '1');
add_data(ch, 'zd_dot', 'Output', '1');
add_data(ch, 'motors', 'Output', '1');
add_data(ch, 'mode', 'Output', '1');
add_data(ch, 'C', 'Parameter', '');

sD = add_state(ch, [30 60 170 80], sprintf(['DISARMED\nentry:\nmode = 1; motors = 0;\n' ...
    'zd = 0; zd_dot = 0;']));
sP = add_state(ch, [300 30 480 390], 'POWERED');
sA = add_state(sP, [330 80 160 70], sprintf('ARMED\nentry:\nmode = 2; motors = 0;'));
sT = add_state(sP, [580 80 190 120], sprintf(['TAKEOFF\nentry:\nmode = 3; motors = 1;\nzd = x(3); ' ...
    'zd_dot = -C.climb;\nduring:\nzd = max(zd - C.climb*C.Ts, -C.hset);\nif zd <= -C.hset, zd_dot = 0; end']));
sH = add_state(sP, [580 290 190 80], sprintf('HOVER\nentry:\nmode = 4; zd = -C.hset;\nzd_dot = 0;'));
sL = add_state(sP, [330 290 170 90], sprintf(['LAND\nentry:\nmode = 5; zd_dot = C.sink;\nduring:\n' ...
    'zd = zd + C.sink*C.Ts;']));
sF = add_state(ch, [30 330 170 80], sprintf('FAILSAFE\nentry:\nmode = 6; motors = 0;\nzd_dot = 0;'));

add_default(ch, sD);
add_default(sP, sA);
add_tr(ch, sD, sP, '[cmd(1) > 0.5]', 2, 10, [205 40]);                       % arm, checks pass
add_tr(ch, sA, sD, 'after(10, sec)', 9, 4, [215 150]);                         % 10 s idle
add_tr(sP, sA, sT, '[cmd(2) > 0.5]', 3, 9, [495 95]);                          % take-off command
add_tr(sP, sT, sH, '[-x(3) > 0.95*C.hset]', 6, 12, [680 235]);                 % height reached
add_tr(sP, sH, sL, '[cmd(3) > 0.5]', 9, 3, [510 310]);                         % land command
add_tr(ch, sL, sD, '[-x(3) < 0.05]', 9, 5, [215 250]);                         % touchdown
add_tr(ch, sP, sF, '[cmd(4) > 0.5 || cmd(5) > 0.5 || acos(cos(x(4))*cos(x(5))) > pi/4]', 8, 3, [30 425]);
add_tr(ch, sF, sD, '[cmd(6) > 0.5]', 12, 7, [35 230]);                         % reset
end


function add_data(ch, name, scope, sz)
d = Stateflow.Data(ch);
d.Name = name;
d.Scope = scope;
if ~isempty(sz)
    d.Props.Array.Size = sz;
end
end


function s = add_state(parent, pos, label)
s = Stateflow.State(parent);
s.LabelString = label;
s.Position = pos;
end


function add_default(parent, s)
t = Stateflow.Transition(parent);
t.Destination = s;
t.DestinationOClock = 0;
t.SourceEndpoint = t.DestinationEndpoint - [0 25];
t.Midpoint = t.DestinationEndpoint - [0 12];
end


function add_tr(parent, src, dst, label, so, do, lab)
% transition from src (leaving at clock position so) to dst (arriving at do), label placed at lab = [x y]
t = Stateflow.Transition(parent);
t.Source = src;
t.Destination = dst;
t.SourceOClock = so;
t.DestinationOClock = do;
t.LabelString = label;
lp = t.LabelPosition;
t.LabelPosition = [lab, lp(3:4)];
end

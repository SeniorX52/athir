function run_plant(varargin)
%RUN_PLANT  MATLAB physics for SITL (JSON interface), Pegasus quad.
%   The flight firmware (with our controller) runs in WSL and flies THIS model: every
%   SITL step sends the 4 motor PWMs here, and the new state goes back.
%   The two run in lock step, so breakpoints in MATLAB just pause SITL.
%
%   1. In MATLAB:  run_plant                 (wait for "waiting for SITL")
%   2. In WSL:     start the firmware's simulator (SITL) with this plant as its physics model
%   3. Fly it from a ground station (UDP 14550)
%   Ctrl+C stops it.
%
%   Options (name, value):
%     'Duration'   stop after this many seconds of wall time (default Inf)
%     'MassScale'  make the plant heavier than the controller thinks, e.g. 1.2
%     'Port'       UDP port to listen on (default 9002, SITL's default)
%
%   On exit the plant states (50 Hz) are saved in sim/logs/matlab_plant_<time>.mat
%   and left in the workspace as variable plant_log.
%
%   Needs only base MATLAB (Java UDP sockets, no toolbox, no compiled MEX).

opt = struct('Duration', Inf, 'MassScale', 1.0, 'Port', 9002);
for k = 1:2:numel(varargin)
    opt.(varargin{k}) = varargin{k + 1};
end

here = fileparts(mfilename('fullpath'));
addpath(fullfile(here, '..'));
P = pegasus_params();
P.m = P.m * opt.MassScale;

sock = java.net.DatagramSocket(opt.Port, java.net.InetAddress.getByName('127.0.0.1'));
sock.setSoTimeout(1000);
rx = java.net.DatagramPacket(zeros(1, 2048, 'int8'), 2048);

% closes the socket and saves the 50 Hz log when run_plant ends (also on Ctrl+C)
rec = PlantRecorder(sock, P, opt, fullfile(here, '..', '..', 'logs'));

s = initial_state();
t_sim = 0;
last_frame = -1;
connected = false;
n_steps = 0;
next_log = 0;
wall0 = tic;
report = tic;
report_steps = 0;
fprintf('Pegasus MATLAB plant: mass %.2f kg, waiting for SITL on 127.0.0.1:%d ...\n', P.m, opt.Port);

while toc(wall0) < opt.Duration
    try
        sock.receive(rx);
    catch
        % timeout: nothing from SITL for 1 s
        if connected
            fprintf('SITL stopped sending (t = %.1f s)\n', t_sim);
            connected = false;
        end
        continue
    end

    n = rx.getLength();
    data = typecast(rx.getData(), 'uint8');
    data = data(1:n);
    magic = typecast(data(1:2), 'uint16');
    rate = double(typecast(data(3:4), 'uint16'));
    frame = double(typecast(data(5:8), 'uint32'));
    if magic == 18458 && n >= 40            % 16 channels
        pwm = double(typecast(data(9:40), 'uint16'));
    elseif magic == 29569 && n >= 72        % 32 channels
        pwm = double(typecast(data(9:72), 'uint16'));
    else
        continue
    end

    if frame < last_frame
        fprintf('SITL restarted: plant reset\n');
        s = initial_state();
        t_sim = 0;
        next_log = 0;
    elseif frame == last_frame
        continue            % duplicate
    end
    last_frame = frame;
    if ~connected
        fprintf('connected to SITL (%d Hz physics)\n', rate);
        connected = true;
    end

    dt = 1 / max(rate, 1);
    s = quad_plant_step(s, pwm, P, dt);
    t_sim = t_sim + dt;
    n_steps = n_steps + 1;
    if mod(n_steps, 500) == 0
        [U, ~, V] = svd(s.R);        % keep R a rotation
        s.R = U * V';
    end

    R = s.R;
    eul = [atan2(R(3, 2), R(3, 3)), -asin(max(-1, min(1, R(3, 1)))), atan2(R(2, 1), R(1, 1))];
    msg = sprintf(['\n{"timestamp":%.6f,"imu":{"gyro":[%.7f,%.7f,%.7f],"accel_body":[%.6f,%.6f,%.6f]},' ...
                   '"position":[%.5f,%.5f,%.5f],"attitude":[%.7f,%.7f,%.7f],"velocity":[%.5f,%.5f,%.5f]}\n'], ...
                  t_sim, s.w, s.accel_body, s.pos, eul, s.vel);
    bytes = int8(msg);
    sock.send(java.net.DatagramPacket(bytes, numel(bytes), rx.getAddress(), rx.getPort()));

    if t_sim >= next_log
        rec.add([t_sim, s.pos', s.vel', eul, s.w', s.T', pwm(1:4)']);
        next_log = next_log + 0.02;
    end

    report_steps = report_steps + 1;
    if toc(report) > 10
        fps = report_steps / toc(report);
        fprintf('t = %6.1f s  %5.0f steps/s (%3.0f %% of real time)  height %.2f m\n', ...
                t_sim, fps, 100 * fps * dt, -s.pos(3));
        report = tic;
        report_steps = 0;
    end
end
delete(rec);    % close the socket and save the log now
end

function s = initial_state()
s.pos = [0; 0; 0];
s.vel = [0; 0; 0];
s.R = eye(3);
s.w = [0; 0; 0];
s.T = zeros(4, 1);
s.accel_body = [0; 0; -9.80665];
end

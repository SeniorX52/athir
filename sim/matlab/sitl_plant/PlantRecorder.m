classdef PlantRecorder < handle
    %PLANTRECORDER  Keeps run_plant's socket and 50 Hz state log, and saves the
    %   log when it is deleted: at the end of run_plant, on Ctrl+C or on an error.

    properties
        sock            % java.net.DatagramSocket
        L               % log rows: t, pos(3), vel(3), eul(3), w(3), T(4), pwm(4)
        n = 0
        params
        options
        folder          % where the .mat goes
    end

    methods
        function obj = PlantRecorder(sock, params, options, folder)
            obj.sock = sock;
            obj.params = params;
            obj.options = options;
            obj.folder = folder;
            obj.L = zeros(90000, 21);    % 30 min at 50 Hz, grows if needed
        end

        function add(obj, row)
            obj.n = obj.n + 1;
            if obj.n > size(obj.L, 1)
                obj.L = [obj.L; zeros(90000, 21)];
            end
            obj.L(obj.n, :) = row;
        end

        function delete(obj)
            if ~isempty(obj.sock)
                obj.sock.close();
            end
            if obj.n == 0
                fprintf('plant stopped (nothing to save)\n');
                return
            end
            D = obj.L(1:obj.n, :);
            plant_log = struct('t', D(:, 1), 'pos', D(:, 2:4), 'vel', D(:, 5:7), 'eul', D(:, 8:10), ...
                               'w', D(:, 11:13), 'T', D(:, 14:17), 'pwm', D(:, 18:21));
            if ~exist(obj.folder, 'dir')
                mkdir(obj.folder);
            end
            file = fullfile(obj.folder, ['matlab_plant_' char(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) '.mat']);
            params = obj.params; %#ok<NASGU>
            options = obj.options; %#ok<NASGU>
            save(file, 'plant_log', 'params', 'options');
            assignin('base', 'plant_log', plant_log);
            fprintf('plant stopped; %d samples saved to %s (also in the workspace as plant_log)\n', obj.n, file);
        end
    end
end

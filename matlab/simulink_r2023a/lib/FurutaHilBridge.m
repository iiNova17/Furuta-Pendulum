classdef FurutaHilBridge < matlab.System
    %FURUTAHILBRIDGE The real rig as the harness's Rig/Hardware: Simulink runs the controller, the ESP32 applies the duty.
    %   [y, x, i, d, fault, stop] = step(obj, duty), every controller period Ts (no direct feedthrough: the outputs are
    %   the newest state received, the duty is sent after the controller has computed it, in the same period).
    %   The ESP32 runs firmware 1.16+ in host mode (START_HOST): it streams its readings and applies the duty it
    %   receives through its own clip, slew, travel and current trips, and stops the motor (HOST_TIMEOUT) when no duty
    %   arrives in time. desktop/furuta_lab/hil_bridge.py connects it to this block over UDP on this PC:
    %       state  (bridge -> here, port 47001): [t, theta0, theta1, i, applied duty, n], 6 float64
    %       duty   (here -> bridge, port 47002): [duty, k], 2 float64
    %   Timing: the rig's 250 Hz stream sets the pace (each step waits for the next state), so Simulink's own pacing
    %   is off for this rig; a step is compute time only, about 1 ms.
    %   Outputs as the Simulation rig: y = [theta0; theta1; i] (theta1 wrapped, 0 = upright), x = [theta0; theta1; 0; 0]
    %   (the rig's true state is not measured; velocities 0), i, d = the duty the H-bridge applied, fault = 0.
    %   stop = true when the rig stops sending (device stop or fault, or the bridge ended) for LostAfter seconds after
    %   the first state, or when no state arrives within WaitFor seconds: the model's Stop Simulation block ends the run.
    %   At Run (setup), with LaunchBridge true, the block starts the bridge itself (hil_bridge_launch: it zeroes the arm
    %   where it is, so centre it before pressing Run) and waits up to WaitFor seconds for the first state, so the paced
    %   run only starts once the rig is ready. With LaunchBridge false, start the bridge yourself first.
    %   Uses dsp.UDPReceiver / dsp.UDPSender (DSP System Toolbox): about 0.01 ms per call, no Java. Simulate using:
    %   'Code generation' (default; the loop runs as compiled code, needs a C compiler) or 'Interpreted execution'
    %   (block dialog). Interpreted, the MATLAB interpreter paused the loop for 100-600 ms in a desktop MATLAB.

    properties (Nontunable)
        Ts = 0.004              % controller period [s]
        StatePort = 47001
        DutyPort = 47002
        Host = '127.0.0.1'
        LostAfter = 0.25        % [s] without a new state after the first one -> stop
        WaitFor = 30            % [s] for the first state at Run, else the run stops with an error
        LaunchBridge = true     % start desktop/furuta_lab/hil_bridge.py at Run (false: it is already running)
        Port = 'COM11'          % serial port of the ESP32, for the bridge
        BridgeTimeoutMs = 100   % firmware HOST_TIMEOUT: no duty for this long stops the motor
        BridgeSeconds = 600     % the bridge ends after this long at most
    end

    properties (Access = private)
        rx
        tx
        y
        d
        started
        missing
        k
        y0
        d0
    end

    methods
        function obj = FurutaHilBridge(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            coder.extrinsic('hil_bridge_launch');
            obj.rx = dsp.UDPReceiver('LocalIPPort', obj.StatePort, 'MessageDataType', 'double', ...
                'MaximumMessageLength', 6, 'ReceiveBufferSize', 65536);
            obj.tx = dsp.UDPSender('RemoteIPAddress', obj.Host, 'RemoteIPPort', obj.DutyPort);
            obj.y = [0; pi; 0]; obj.d = 0; obj.started = false; obj.missing = 0; obj.k = 0;
            obj.y0 = [0; pi; 0]; obj.d0 = 0;
            if obj.LaunchBridge
                hil_bridge_launch(obj.Port, obj.BridgeSeconds, obj.BridgeTimeoutMs);
            end
            % wait for the rig before the paced run starts (the bridge feeds the firmware duty 0 meanwhile)
            t0 = tic; got = false;
            while ~got && toc(t0) < obj.WaitFor
                v = obj.rx();
                if numel(v) == 6
                    obj.y0 = [v(2); v(3); v(4)]; obj.d0 = v(5); got = true;
                end
            end
            buf = zeros(6, 1); have = false;          % drain what queued up while waiting
            v = obj.rx();
            while ~isempty(v)
                if numel(v) == 6, buf(1:6) = v(1:6); have = true; end
                v = obj.rx();
            end
            if have, obj.y0 = [buf(2); buf(3); buf(4)]; obj.d0 = buf(5); end
            if ~got
                error('hil:noRig', ['No state from the HIL bridge within %g s. Check its window: Furuta Lab closed, ' ...
                    'arm centred, firmware 1.16+, the port free.'], obj.WaitFor);
            end
        end

        function resetImpl(obj)
            obj.y = obj.y0;                         % the rig's state when it became ready
            obj.d = obj.d0;
            obj.started = true;
            obj.missing = 0;
            obj.k = 0;
        end

        % Two phases per step, so the block has no direct feedthrough (no algebraic loop with the controller):
        % outputImpl takes the next state, the controller computes the duty from it, updateImpl sends it at once.
        % The rig sets the pace: each step waits for the next state the ESP32 streams (every Ts on its own clock),
        % so every step sees exactly one fresh reading and the duty leaves as soon as it is computed. If Simulink
        % fell behind, the newest state is used and the older ones are counted as skipped.
        function [y, x, i, d, fault, stop] = outputImpl(obj, ~)
            last = zeros(6, 1); have = false;
            v = obj.rx();
            while ~isempty(v)                       % drain the queue: the controller acts on the newest state
                if numel(v) == 6, last(1:6) = v(1:6); have = true; end
                v = obj.rx();
            end
            t0 = tic;
            while ~have && toc(t0) < obj.LostAfter  % nothing new yet: wait for the rig's next reading
                v = obj.rx();
                if numel(v) == 6, last(1:6) = v(1:6); have = true; end
            end
            if ~have
                obj.missing = round(obj.LostAfter/obj.Ts) + 1;
            else
                obj.y = [last(2); last(3); last(4)];
                obj.d = last(5);
                obj.started = true;
                obj.missing = 0;
            end
            y = obj.y;
            x = [obj.y(1); obj.y(2); 0; 0];
            i = obj.y(3);
            d = obj.d;
            fault = 0;
            limit = obj.WaitFor;
            if obj.started, limit = obj.LostAfter; end
            stop = obj.missing*obj.Ts > limit;
        end

        function updateImpl(obj, duty)
            u = 0;
            if obj.started && isfinite(duty), u = min(max(duty, -1), 1); end
            obj.k = obj.k + 1;
            obj.tx([u; obj.k]);
        end

        function flag = isInputDirectFeedthroughImpl(~, ~), flag = false; end

        function releaseImpl(obj)
            obj.tx([0; obj.k + 1]);                        % last word: duty 0
            release(obj.tx);
            release(obj.rx);
        end

        function n = getNumInputsImpl(~), n = 1; end
        function n = getNumOutputsImpl(~), n = 6; end
        function [s1, s2, s3, s4, s5, s6] = getOutputSizeImpl(~), s1 = [3 1]; s2 = [4 1]; s3 = [1 1]; s4 = [1 1]; s5 = [1 1]; s6 = [1 1]; end
        function [t1, t2, t3, t4, t5, t6] = getOutputDataTypeImpl(~), t1 = 'double'; t2 = 'double'; t3 = 'double'; t4 = 'double'; t5 = 'double'; t6 = 'logical'; end
        function [c1, c2, c3, c4, c5, c6] = isOutputComplexImpl(~), [c1, c2, c3, c4, c5, c6] = deal(false); end
        function [f1, f2, f3, f4, f5, f6] = isOutputFixedSizeImpl(~), [f1, f2, f3, f4, f5, f6] = deal(true); end
        function sts = getSampleTimeImpl(obj), sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts); end
        function [n1, n2, n3, n4, n5, n6] = getOutputNamesImpl(~), [n1, n2, n3, n4, n5, n6] = deal('y', 'x', 'i', 'd', 'fault', 'stop'); end
        function n1 = getInputNamesImpl(~), n1 = 'duty'; end
    end

    methods (Access = protected, Static)
        function flag = showSimulateUsingImpl, flag = true; end
    end
end

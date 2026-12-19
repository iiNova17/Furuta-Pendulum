classdef FurutaHilLink < handle
    %FURUTAHILLINK UDP link to the HIL bridge (desktop/furuta_lab/hil_bridge.py). No toolbox needed.
    %   link = FurutaHilLink();            % listens on 47001, sends to 47002 on this PC
    %   s = link.read(0.1);                % next state, or [] after 0.1 s without one
    %   link.write(duty);                  % duty in [-1,1] (the firmware clips and slew-limits it)
    %   s: t [s], th0 [rad, 0 = centre], th1 [rad, wrapped, 0 = upright], i [A], applied [duty], n (row counter)
    %
    %   Two back ends, chosen automatically (measured on 2026-12-17, Windows, R2023b):
    %   - MATLAB with Java: Java UDP sockets, one call per packet, read() blocks inside Java. A send takes about
    %     0.1 ms, but MATLAB's Java side froze for 100-600 ms every few seconds on this PC (Java collections and
    %     background Java work), longer than the firmware's 50 ms HOST_TIMEOUT.
    %   - MATLAB started with -nojvm: udpport. No freezes (longest gap 34 ms), but a udpport write takes about
    %     14 ms, so the loop runs at about 64 Hz instead of 250 Hz.
    properties
        StatePort = 47001
        DutyPort = 47002
        Host = "127.0.0.1"
    end
    properties (SetAccess = private)
        UsesJava        % true: Java sockets; false: udpport (MATLAB without Java)
    end
    properties (Access = private)
        In              % Java: java.net.DatagramSocket bound to StatePort; no Java: udpport
        Pkt             % Java: java.net.DatagramPacket reused for every state packet
        Out             % Java: java.net.DatagramSocket for the duty
        Addr            % Java: java.net.InetAddress of the bridge
        TimeoutMs = -1  % Java: receive timeout currently set on In
        Count = 0
    end
    methods
        function obj = FurutaHilLink(varargin)
            for k = 1:2:numel(varargin), obj.(varargin{k}) = varargin{k+1}; end
            obj.UsesJava = usejava('jvm');
            if obj.UsesJava
                obj.Addr = java.net.InetAddress.getByName(char(obj.Host));
                obj.In = java.net.DatagramSocket(obj.StatePort, obj.Addr);
                obj.Pkt = java.net.DatagramPacket(zeros(1, 64, 'int8'), 64);
                obj.Out = java.net.DatagramSocket();
            else
                obj.In = udpport("datagram", "LocalPort", obj.StatePort);
            end
        end
        function s = read(obj, timeout)
            %READ The next state (the newest one if several are queued), or [] when none arrives within timeout [s].
            if nargin < 2, timeout = 0.1; end
            s = [];
            if obj.UsesJava
                ms = max(1, round(1e3*timeout));
                if ms ~= obj.TimeoutMs, obj.In.setSoTimeout(ms); obj.TimeoutMs = ms; end
                try
                    obj.In.receive(obj.Pkt);
                catch
                    return                                  % timeout: no packet
                end
                v = typecast(typecast(int8(obj.Pkt.getData()), "uint8"), "double"); skipped = 0;
            else
                t0 = tic;
                while obj.In.NumDatagramsAvailable == 0     % busy-wait: pause() sleeps far longer than asked
                    if toc(t0) >= timeout, return, end
                end
                n = obj.In.NumDatagramsAvailable; d = read(obj.In, n, "uint8");
                v = typecast(uint8(d(end).Data), "double"); skipped = n - 1;
            end
            s = struct("t", v(1), "th0", v(2), "th1", v(3), "i", v(4), "applied", v(5), "n", v(6), "skipped", skipped);
        end
        function write(obj, duty)
            obj.Count = obj.Count + 1;
            b = typecast([double(duty), obj.Count], "uint8");
            if obj.UsesJava
                b = typecast(b, "int8");
                obj.Out.send(java.net.DatagramPacket(b, numel(b), obj.Addr, obj.DutyPort));
            else
                write(obj.In, b, "uint8", obj.Host, obj.DutyPort);
            end
        end
        function delete(obj)
            try, obj.write(0); catch, end
            if obj.UsesJava
                try, obj.Out.close(); catch, end
                try, obj.In.close(); catch, end
            end
            obj.In = [];
        end
    end
end

classdef FurutaHilLink < handle
    %FURUTAHILLINK UDP link to the HIL bridge (desktop/furuta_lab/hil_bridge.py). No toolbox needed.
    %   link = FurutaHilLink();            % listens on 47001, sends to 47002 on this PC
    %   s = link.read(0.1);                % newest state, or [] after 0.1 s without one
    %   link.write(duty);                  % duty in [-1,1] (the firmware clips and slew-limits it)
    %   s: t [s], th0 [rad, 0 = centre], th1 [rad, wrapped, 0 = upright], i [A], applied [duty], n (row counter)
    properties
        StatePort = 47001
        DutyPort = 47002
        Host = "127.0.0.1"
    end
    properties (Access = private)
        U
        Count = 0
    end
    methods
        function obj = FurutaHilLink(varargin)
            for k = 1:2:numel(varargin), obj.(varargin{k}) = varargin{k+1}; end
            obj.U = udpport("datagram", "LocalPort", obj.StatePort);
        end
        function s = read(obj, timeout)
            %READ Newest state; older queued datagrams are dropped (the controller must run on the latest sample).
            if nargin < 2, timeout = 0.1; end
            t0 = tic; s = [];
            while toc(t0) < timeout
                n = obj.U.NumDatagramsAvailable;
                if n > 0
                    d = read(obj.U, n, "uint8");
                    v = typecast(uint8(d(end).Data), "double");
                    s = struct("t", v(1), "th0", v(2), "th1", v(3), "i", v(4), "applied", v(5), "n", v(6), "skipped", n - 1);
                    return
                end
                pause(0.0005);
            end
        end
        function write(obj, duty)
            obj.Count = obj.Count + 1;
            write(obj.U, typecast([double(duty), obj.Count], "uint8"), "uint8", obj.Host, obj.DutyPort);
        end
        function delete(obj)
            try, obj.write(0); catch, end
            obj.U = [];
        end
    end
end

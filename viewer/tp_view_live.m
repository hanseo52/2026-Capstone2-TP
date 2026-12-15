function tp_view_live(action)
% Start/stop the optional 10 Hz display adapter, in the model's MATLAB session.
% No model callbacks, settings, ROS publications or on-disk logs are changed.
if nargin < 1, action = 'start'; end
tag = 'tp_view_live_adapter';
old = timerfindall('Tag', tag);
if ~isempty(old), stop(old); delete(old); end
if strcmpi(action, 'stop'), return; end
address = java.net.InetAddress.getByName('127.0.0.1');
socket = java.net.DatagramSocket();
count = 0; lastTime = -inf; seq = 0; failed = false;
session = char(java.util.UUID.randomUUID());
% Ignore a completed run left in GCS memory when the adapter is started.
if exist('TP_auto_gcs','file')
    snapshot = TP_auto_gcs('result');
    if snapshot.n > 0
        count = snapshot.n;
        lastTime = snapshot.t(end);
    end
end
clock = timer('Tag',tag,'ExecutionMode','fixedRate','BusyMode','drop', ...
    'Period',0.1,'TimerFcn',@tick,'StopFcn',@closeSocket);
start(clock);
fprintf('[TP viewer] LIVE on  |  stop: tp_view_live(''stop'')\n');

    function tick(~,~)
        try
            if ~exist('TP_auto_gcs','file'), return; end
            s = TP_auto_gcs('result');
            if s.n < count || (s.n > 0 && s.t(end) < lastTime)
                count = 0; lastTime = -inf;
                session = char(java.util.UUID.randomUUID());
            end
            if s.n <= count, return; end
            % A bounded batch prevents a slow UI from blocking a simulation.
            rows = s.D(max(count+1,s.n-19):s.n,1:30);
            seq = seq+1;
            packet = struct('session',session,'seq',seq,'gateMode',s.gate_mode);
            packet.rows = num2cell(rows,2);
            if evalin('base','exist(''prm_g'',''var'')')
                packet.params = evalin('base','prm_g(:)''');
            end
            data = int8(jsonencode(packet));
            msg = java.net.DatagramPacket(data, numel(data), address, 18766);
            socket.send(msg);
            count = s.n; lastTime = s.t(end);
            failed = false;
        catch err
            if ~failed, fprintf(2,'[TP viewer] %s\n',err.message); end
            failed = true;
        end
    end

    function closeSocket(~,~)
        socket.close();
    end
end

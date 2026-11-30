function TP_auto_stop(mdl)
%TP_AUTO_STOP  자율주행 모델의 StopFcn — 추력을 0 으로 돌려놓고 상태 전이 기록을 찍는다
%   VRX 추진기 플러그인은 명령이 끊기면 마지막 값을 유지한다. 그래서 끝에서 0 을 보낸다
mdl = char(mdl);
if endsWith(mdl, '_vrx')
    try
        nd = ros2node(sprintf('/tp_auto_stop_%d', randi(9999)));
        for side = {'left', 'right', 'bow'}
            pb = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
            msg = ros2message(pb);  msg.data = 0;
            for k = 1:5, send(pb, msg); pause(0.05); end
        end
        clear pb nd
        fprintf('\n[%s] 추력 셋을 0 으로 돌려놓았다\n', mdl);
    catch e
        warning('TP_auto:stop', '추력 0 을 보내지 못했다 (%s)', e.message);
    end
end
S = TP_auto_gcs('result');
if ~isstruct(S) || S.n < 2, return; end
names = {};
try, names = evalin('base', 'sf_names'); catch, end
fprintf('\n[%s] 주행 %.1f s · %.1f m\n  Stateflow 상태 전이 :', mdl, S.t(end) - S.t(1), S.path);
for k = 1:size(S.trans, 1)
    m = S.trans(k, 2);
    if m + 1 <= numel(names), nm = names{m + 1}; else, nm = num2str(m); end
    if mod(k - 1, 6) == 0, fprintf('\n   '); end
    fprintf(' %s(%.0f)', nm, S.trans(k, 1));
end
fprintf('\n  위치유지 성공 시각 : WP1 %.1f s · WP2 %.1f s\n', S.hold_done);

%  로그 플롯 — 항적·상태 전이·지령 대비 실제를 한 장에. 그림 파일도 남김 (img/run_<모델>_<시각>.png)
if evalin('base', 'exist(''plot_after'', ''var'') && plot_after')
    here = fileparts(get_param(mdl, 'FileName'));
    if ~isfolder(fullfile(here, 'img')), mkdir(fullfile(here, 'img')); end
    png = fullfile(here, 'img', sprintf('run_%s_%s.png', mdl, datestr(now, 'mmdd_HHMM'))); %#ok<TNOW1,DATST>
    TP_auto_plot(S.D, png);
    fprintf('  로그 플롯 : %s\n', png);
end
end

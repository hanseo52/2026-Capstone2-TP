function patch_gate(m, is_vrx)
%PATCH_GATE  이미 있는 모델에 카메라 게이트 추종(gate_mode)을 붙인다 — 다시 빌드하지 않고 블록만 더함
%
%   patch_gate('TP_auto_vrx', true)      % 손으로 고친 모델도 그대로 둔 채
%   patch_gate('TP_auto_offline', false)
%
%   맨 위에 더하는 것 (태그로만 이음 — 하위 상자 구조가 바뀌어도 됨)
%     VRX      Subscribe /tp/gate → Bus Selector(data) ┐
%     오프라인  From x_n·y_n·psi·valid → FakeGate     ┴→ GateFuse → Goto gate_w · gate_ok
%   차트(MissionFSM)에 더하는 것
%     입력 gate_w(2) · gate_ok · 파라미터 gate_mode · gate_acc
%     Gate 상태 du: gate_mode = 1 이고 카메라 값이 지도의 그 게이트에서 gate_acc 안이면 p1 = 카메라 가운데
if getSimulinkBlockHandle([m '/GateFuse']) > 0
    fprintf('%s : 이미 붙어 있음\n', m);  return
end
here = fileparts(fileparts(mfilename('fullpath')));
x = -1150;  y = 1220;
fr = @(nm, tag, yy) add_block('simulink/Signal Routing/From', [m '/' nm], 'GotoTag', tag, ...
                              'Position', [x yy x+70 yy+22]);
fr('FrGateX', 'x_n', y);  fr('FrGateY', 'y_n', y + 40);  fr('FrGatePsi', 'psi', y + 80);
fuse = [m '/GateFuse'];
add_block('simulink/User-Defined Functions/MATLAB Function', fuse, 'Position', [x+300 y x+460 y+200]);
e = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fuse);
e.Script = fileread(fullfile(here, 'TP_auto_GateFuse.m'));
e.ChartUpdate = 'DISCRETE';  e.SampleTime = 'Ts_tp';
add_block('simulink/Sources/Constant', [m '/PrmGate'], 'Value', 'prm_gate', 'Position', [x+180 y+170 x+250 y+195]);
if is_vrx
    sub = [m '/SubGate'];
    add_block('ros2lib/Subscribe', sub, 'Position', [x y+120 x+120 y+170]);
    set_param(sub, 'topicSource', 'Specify your own', 'topic', '/tp/gate', ...
              'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_tp');
    add_block('simulink/Signal Routing/Bus Selector', [m '/SelGate'], 'Position', [x+180 y+130 x+200 y+165]);
    set_param([m '/SelGate'], 'OutputSignals', 'data');
    add_line(m, 'SubGate/2', 'SelGate/1', 'autorouting', 'on');
    add_line(m, 'SubGate/1', 'GateFuse/4', 'autorouting', 'on');
    add_line(m, 'SelGate/1', 'GateFuse/5', 'autorouting', 'on');
else
    fr('FrGateV', 'valid', y + 120);
    fk = [m '/FakeGate'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fk, 'Position', [x+130 y x+230 y+150]);
    e2 = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fk);
    e2.Script = fileread(fullfile(here, 'TP_auto_FakeGate.m'));
    e2.ChartUpdate = 'DISCRETE';  e2.SampleTime = 'Ts_tp';
    src = {'FrGateX', 'FrGateY', 'FrGatePsi', 'FrGateV'};
    for k = 1:4, add_line(m, [src{k} '/1'], sprintf('FakeGate/%d', k), 'autorouting', 'on'); end
    add_block('simulink/Sources/Constant', [m '/GateNew'], 'Value', '1', 'Position', [x+250 y+120 x+280 y+140]);
    add_line(m, 'GateNew/1', 'GateFuse/4', 'autorouting', 'on');
    add_line(m, 'FakeGate/1', 'GateFuse/5', 'autorouting', 'on');
end
add_line(m, 'FrGateX/1', 'GateFuse/1', 'autorouting', 'on');
add_line(m, 'FrGateY/1', 'GateFuse/2', 'autorouting', 'on');
add_line(m, 'FrGatePsi/1', 'GateFuse/3', 'autorouting', 'on');
add_line(m, 'PrmGate/1', 'GateFuse/6', 'autorouting', 'on');
tg = {'gate_w', 'gate_ok'};
for k = 1:2
    add_block('simulink/Signal Routing/Goto', [m '/Go_' tg{k}], 'GotoTag', tg{k}, 'TagVisibility', 'global', ...
              'Position', [x+520 y+40*(k-1) x+600 y+22+40*(k-1)]);
    add_line(m, sprintf('GateFuse/%d', k), ['Go_' tg{k} '/1'], 'autorouting', 'on');
end
a = Simulink.Annotation([m '/카메라 게이트']);
a.Text = ['카메라 게이트 추종 (gate_mode = 1) — 빨강·초록 부표 한 쌍의 가운데' newline ...
          'VRX : /tp/gate (인지 노드) · 오프라인 : FakeGate'];
a.Position = [x y-50 x+400 y-15];

%  차트
c = sfroot().find('-isa', 'Stateflow.Chart');
c = c(arrayfun(@(q) startsWith(q.Path, [m '/']) && endsWith(q.Path, 'MissionFSM'), c));
ch = c(1);
d = Stateflow.Data(ch);  d.Name = 'gate_w';  d.Scope = 'Input';  d.Props.Array.Size = '2';
d = Stateflow.Data(ch);  d.Name = 'gate_ok'; d.Scope = 'Input';
for p = {'gate_mode', 'gate_acc'}, d = Stateflow.Data(ch); d.Name = p{1}; d.Scope = 'Parameter'; end
s = ch.find('-isa', 'Stateflow.State', 'Name', 'Gate');
s.LabelString = [s.LabelString newline ...
    'du: if gate_mode > 1.5 && gate_ok > 0.5 && hypot(gate_w(1) - gate_pts(gi, 1), gate_w(2) - gate_pts(gi, 2)) < gate_acc' newline ...
    '    p1 = gate_w;' newline 'end'];
%  차트 새 입력에 From 을 이음 (차트가 든 상자 안에)
par = get_param(ch.Path, 'Parent');  bp = get_param(ch.Path, 'Position');
pw = ch.find('-isa', 'Stateflow.Data', 'Name', 'gate_w').Port;
pk = ch.find('-isa', 'Stateflow.Data', 'Name', 'gate_ok').Port;
add_block('simulink/Signal Routing/From', [par '/FrGateW'],  'GotoTag', 'gate_w',  'Position', [bp(1)-160 bp(4)+30 bp(1)-90 bp(4)+52]);
add_block('simulink/Signal Routing/From', [par '/FrGateOk'], 'GotoTag', 'gate_ok', 'Position', [bp(1)-160 bp(4)+70 bp(1)-90 bp(4)+92]);
add_line(par, 'FrGateW/1',  sprintf('%s/%d', get_param(ch.Path, 'Name'), pw), 'autorouting', 'on');
add_line(par, 'FrGateOk/1', sprintf('%s/%d', get_param(ch.Path, 'Name'), pk), 'autorouting', 'on');
fprintf('%s : 게이트 블록 · 차트 입력 %d · %d 붙임\n', m, pw, pk);
end

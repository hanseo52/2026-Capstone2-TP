function patch_gatebrg(m, is_vrx)
%PATCH_GATEBRG  카메라 게이트 방식 1 (제공 예제 see_gate.py — 통과 방위) 을 모델에 붙인다. 다시 빌드하지 않음
%
%   patch_gatebrg('TP_auto_vrx', true) · patch_gatebrg('TP_auto_offline', false)
%
%   맨 위에 더하는 것 (태그로만 이음)
%     VRX      Subscribe /tp/gate_brg → Bus Selector(data) ┐
%     오프라인  From x_n·y_n·psi·valid → FakeGateBrg       ┴→ GateHdg (+ psi · sf_mode) → Goto gate_hdg
%     Guide 에 입력 gh 를 하나 더 받음 (From gate_hdg)
%   방식 2 (카메라 + 라이다, patch_gate) 는 gate_mode = 2 일 때만 쓰도록 차트 조건을 바꿈
here = fileparts(fileparts(mfilename('fullpath')));
%  Guide — 새 코드(입력 gh 가 늘어남)
e = sfroot().find('-isa', 'Stateflow.EMChart');
e = e(arrayfun(@(q) startsWith(q.Path, [m '/']) && endsWith(q.Path, '/Guide'), e));
gp = e(1).Path;
e(1).Script = fileread(fullfile(here, 'TP_auto_Guidance.m'));
%  차트 — 방식 2 조건
c = sfroot().find('-isa', 'Stateflow.Chart');
c = c(arrayfun(@(q) startsWith(q.Path, [m '/']) && endsWith(q.Path, 'MissionFSM'), c));
s = c(1).find('-isa', 'Stateflow.State', 'Name', 'Gate');
s.LabelString = strrep(s.LabelString, 'if gate_mode > 0.5 && gate_ok', 'if gate_mode > 1.5 && gate_ok');
if getSimulinkBlockHandle([m '/GateHdg']) > 0
    fprintf('%s : GateHdg 이미 있음 — Guide 코드 · 차트 조건만 고침\n', m);  return
end
x = -1150;  y = 1500;
fr = @(nm, tag, yy) add_block('simulink/Signal Routing/From', [m '/' nm], 'GotoTag', tag, 'Position', [x yy x+70 yy+22]);
fr('FrBrgPsi', 'psi', y);  fr('FrBrgSf', 'sf_mode', y + 40);
h = [m '/GateHdg'];
add_block('simulink/User-Defined Functions/MATLAB Function', h, 'Position', [x+300 y x+460 y+180]);
eh = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', h);
eh.Script = fileread(fullfile(here, 'TP_auto_GateHdg.m'));
eh.ChartUpdate = 'DISCRETE';  eh.SampleTime = 'Ts_tp';
add_block('simulink/Sources/Constant', [m '/PrmGateHdg'], 'Value', '[gate_tmo; Ts_tp; gate_mode]', 'Position', [x+150 y+150 x+260 y+175]);
if is_vrx
    add_block('ros2lib/Subscribe', [m '/SubGateBrg'], 'Position', [x y+80 x+120 y+130]);
    set_param([m '/SubGateBrg'], 'topicSource', 'Specify your own', 'topic', '/tp/gate_brg', ...
              'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_tp');
    add_block('simulink/Signal Routing/Bus Selector', [m '/SelGateBrg'], 'Position', [x+180 y+90 x+200 y+125]);
    set_param([m '/SelGateBrg'], 'OutputSignals', 'data');
    add_line(m, 'SubGateBrg/2', 'SelGateBrg/1', 'autorouting', 'on');
    add_line(m, 'SubGateBrg/1', 'GateHdg/3', 'autorouting', 'on');
    add_line(m, 'SelGateBrg/1', 'GateHdg/4', 'autorouting', 'on');
else
    fr('FrBrgX', 'x_n', y + 80);  fr('FrBrgY', 'y_n', y + 110);  fr('FrBrgP2', 'psi', y + 140);  fr('FrBrgV', 'valid', y + 170);
    fk = [m '/FakeGateBrg'];
    add_block('simulink/User-Defined Functions/MATLAB Function', fk, 'Position', [x+120 y+80 x+220 y+200]);
    ek = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', fk);
    ek.Script = fileread(fullfile(here, 'TP_auto_FakeGateBrg.m'));
    ek.ChartUpdate = 'DISCRETE';  ek.SampleTime = 'Ts_tp';
    src = {'FrBrgX', 'FrBrgY', 'FrBrgP2', 'FrBrgV'};
    for k = 1:4, add_line(m, [src{k} '/1'], sprintf('FakeGateBrg/%d', k), 'autorouting', 'on'); end
    add_block('simulink/Sources/Constant', [m '/GateBrgNew'], 'Value', '1', 'Position', [x+240 y+60 x+270 y+80]);
    add_line(m, 'GateBrgNew/1', 'GateHdg/3', 'autorouting', 'on');
    add_line(m, 'FakeGateBrg/1', 'GateHdg/4', 'autorouting', 'on');
end
add_line(m, 'FrBrgPsi/1', 'GateHdg/1', 'autorouting', 'on');
add_line(m, 'FrBrgSf/1', 'GateHdg/2', 'autorouting', 'on');
add_line(m, 'PrmGateHdg/1', 'GateHdg/5', 'autorouting', 'on');
add_block('simulink/Signal Routing/Goto', [m '/Go_gate_hdg'], 'GotoTag', 'gate_hdg', 'TagVisibility', 'global', ...
          'Position', [x+520 y x+600 y+22]);
add_line(m, 'GateHdg/1', 'Go_gate_hdg/1', 'autorouting', 'on');
a = Simulink.Annotation([m '/카메라 게이트 방식 1']);
a.Text = ['카메라 게이트 방식 1 (gate_mode = 1) — 제공 예제 see_gate.py' newline ...
          '통과 방위 → 목표 선수각 = 선수각 + 통과 방위 (Guide 가 지도 방향과 30° 안일 때만)'];
a.Position = [x y-45 x+430 y-10];
%  Guide 입력 gh ← From gate_hdg (Guide 가 든 상자 안에)
par = get_param(gp, 'Parent');  bp = get_param(gp, 'Position');
ng = e(1).find('-isa', 'Stateflow.Data', 'Name', 'gh').Port;
add_block('simulink/Signal Routing/From', [par '/FrGateHdg'], 'GotoTag', 'gate_hdg', 'Position', [bp(1)-160 bp(4)+30 bp(1)-90 bp(4)+52]);
add_line(par, 'FrGateHdg/1', sprintf('%s/%d', get_param(gp, 'Name'), ng), 'autorouting', 'on');
fprintf('%s : 게이트 방식 1 (GateHdg) 붙임 · Guide 입력 %d\n', m, ng);
end

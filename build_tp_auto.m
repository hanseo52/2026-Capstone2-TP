function build_tp_auto()
%BUILD_TP_AUTO  자율 종합임무 모델 둘을 만든다 — 수동 조종 모델에서 ManualPad 와 GCS 만 바꿈
%
%     TP_auto_offline.slx   가제보 없이. 인지는 FakePercep (월드 좌표로 흉내)
%     TP_auto_vrx.slx       가제보 + WSL 인지 노드 (tp_auto_percep.py 의 /tp/* 토픽)
%
%   최상위 — 왼쪽에서 오른쪽
%     Perception → Mission (Stateflow 차트 하나) → Guidance → Control → Allocation → Thrusters/MotionModel
%     Navigation (그대로) · GCS (TP_auto_gcs) · Logging (그대로, log_tp 열이 늘어남)
%   상자 사이는 Goto/From 태그로 잇는다 (Guidance → Control → Allocation 만 포트)
%
%   원본은 이 폴더의 base/TP_auto_base_{offline,vrx}.slx (수동 조종 모델을 복사해 둔 것) — **읽기만** 함

here = fileparts(mfilename('fullpath'));
src  = fullfile(here, 'base');
addpath(here);  addpath(fullfile(here, 'tools'));
evalin('base', 'setup');
load_system('ros2lib');

for kind = {'offline', 'vrx'}
    a = ['TP_auto_base_' kind{1}];
    m = ['TP_auto_'   kind{1}];
    if bdIsLoaded(a)
        if strcmp(get_param(a, 'Dirty'), 'on')
            error('build_tp_auto:dirty', '%s 가 열려 있고 저장되지 않은 변경이 있음. 저장하거나 닫고 다시 실행', a);
        end
        close_system(a, 0);
    end
    if bdIsLoaded(m), close_system(m, 0); end
    %  덮어쓰기 전에 지금 모델을 backup/ 에 남긴다 — 손으로 고친 것(Scope 등)이 사라지지 않게
    %  손으로 넣을 블록은 원본 base/TP_auto_base_<종류>.slx 에 넣어야 다시 빌드해도 남는다
    cur = fullfile(here, [m '.slx']);
    if exist(cur, 'file')
        bk = fullfile(here, 'backup');
        if ~exist(bk, 'dir'), mkdir(bk); end
        copyfile(cur, fullfile(bk, sprintf('%s_%s.slx', m, datestr(now, 'yyyymmdd_HHMMSS'))));
    end
    load_system(fullfile(src, [a '.slx']));
    save_system(a, fullfile(here, [m '.slx']));
    build_one(m, strcmp(kind{1}, 'vrx'));
    patch_gate(m, strcmp(kind{1}, 'vrx'));            % 카메라 게이트 방식 2 (카메라 + 라이다) — tools/patch_gate.m
    patch_gatebrg(m, strcmp(kind{1}, 'vrx'));         % 카메라 게이트 방식 1 (제공 예제 see_gate.py) — tools/patch_gatebrg.m
    patch_panel(m);                                   % 맨 위 '설정판' — tools/patch_panel.m
    patch_compact(m, 0);                              % 미션 차트 간결화 (go · holdTick · 이름 있는 조건 함수) — tools/patch_compact.m
    patch_llm(m, 0);                                  % LLM 미션 판단 (가산 F1 — 설정판 칸 · orbit_on · orbit_dir · bayOK) — tools/patch_llm.m
    save_system(m);
    close_system(m, 0);
    fprintf('  %s.slx 생성\n', m);
end
end

% =====================================================================
function build_one(m, is_vrx)
set_param(m, 'PostLoadFcn', ...
    'addpath(fileparts(get_param(bdroot,''FileName'')));', ...
    'InitFcn', sprintf('TP_auto_init(''%s'');', m), ...
    'StopFcn', sprintf('TP_auto_stop(''%s'');', m), ...
    'StopTime', '900');

lh = get_param([m '/ManualPad'], 'LineHandles');
delete_line(lh.Outport(ishandle(lh.Outport)));
delete_block([m '/ManualPad']);
delete_block([m '/GCS']);

set_param([m '/Allocation/gain'], 'Value', '[1;1;1]');      % 들어오는 값이 이미 힘 [N]
old = {'surge','sway','turn'};  new = {'X_req','Y_req','N_req'};
for k = 1:3, set_param([m '/Allocation/' old{k}], 'Name', new{k}); end

addPerception(m, [-760 140 -620 320], is_vrx);
addMission(m,    [-560 140 -420 320]);
addGuidance(m,   [-360 140 -220 320]);
addControl(m,    [-160 140  -20 320]);
addGcs(m,        [-560 460 -420 640]);
addDockCmd(m,    [-760 460 -620 640]);
for k = 1:4, add_line(m, sprintf('Guidance/%d', k), sprintf('Control/%d', k), 'autorouting', 'on'); end
for k = 1:3, add_line(m, sprintf('Control/%d', k), sprintf('Allocation/%d', k), 'autorouting', 'on'); end

nt = find_system(m, 'SearchDepth', 1, 'FindAll', 'on', 'Type', 'annotation');
txt = ['텀프로젝트 — 자율 종합임무 (TP_auto)' newline newline ...
       'Perception → Mission(Stateflow) → Guidance → Control → Allocation → 추진기 셋' newline ...
       'Mission 의 차트 하나가 출발선부터 종료 게이트까지 전 구간을 돌린다. 끝나면 모델이 선다.' newline ...
       '먼저 setup 을 한 번 실행해 둔다 (값을 고쳤으면 다시 한 번). Run 은 setup 을 다시 돌리지 않는다.'];
if is_vrx
    txt = [txt newline 'Run 전에 WSL 에서 ~/TP_auto/run_all.sh (가제보 + 인지 노드).'];
end
if ~isempty(nt)
    set_param(nt(1), 'Text', txt);
    set_param(nt(1), 'Position', [-760 -90 -200 -10]);
end
end

% =====================================================================
% Perception — 카메라·라이다 → 베이별 표식 투표 · 정면 부표 색 · 72 방향 거리
% =====================================================================
function addPerception(m, pos, is_vrx)
ss = newSub(m, 'Perception', pos);
if is_vrx
    tp = {'Pl','/tp/placard'; 'By','/tp/buoy'; 'Rg','/tp/ranges'; 'Vl','/tp/placard_vlm'; 'Cm','/tp/cmd'};
    for k = 1:5
        y = 40 + (k-1)*140;
        add_block('ros2lib/Subscribe', [ss '/Sub' tp{k,1}], 'Position', [40 y 170 y+60]);
        set_param([ss '/Sub' tp{k,1}], 'topicSource', 'Specify your own', 'topic', tp{k,2}, ...
                  'messageType', 'std_msgs/Float64MultiArray', 'sampleTime', 'Ts_tp');
        add_block('simulink/Signal Routing/Bus Selector', [ss '/Sel' tp{k,1}], 'Position', [230 y+20 260 y+60]);
        set_param([ss '/Sel' tp{k,1}], 'OutputSignals', 'data');
        add_line(ss, ['Sub' tp{k,1} '/2'], ['Sel' tp{k,1} '/1'], 'autorouting', 'on');
    end
    addFcn(ss, 'Unpack', [340 40 500 580], [ ...
'function [pl, pl_new, by, by_new, rg, rg_age, vl, vl_new, cmd, cmd_n] = Unpack(pn, pd, bn, bd, rn, rd, vn, vd, cn, cd, Ts)' newline ...
'%#codegen' newline ...
'% /tp/* 토픽 (Float64MultiArray) 에서 쓸 칸만 꺼낸다. rg_age = 라이다 값이 들어온 뒤 지난 시간 [s]' newline ...
'% vl = VLM 표식 판정 (/tp/placard_vlm, /tp/placard 와 같은 19 칸) — percep_mode 가 0 이면 오지 않음' newline ...
'% cmd = /tp/cmd 로 받은 도킹 표식 [색 모양] 의 마지막 값, cmd_n = 받은 횟수 (WSL: bash cmd.sh 빨강 삼각)' newline ...
'persistent age cv cnt' newline ...
'if isempty(age), age = 1e3; cv = zeros(2, 1); cnt = 0; end' newline ...
'if cn && numel(cd) >= 2, cv = [cd(1); cd(2)]; cnt = cnt + 1; end' newline ...
'cmd = cv;  cmd_n = cnt;' newline ...
'pl = zeros(19, 1);  by = zeros(3, 1);  rg = 40*ones(72, 1);  vl = zeros(19, 1);' newline ...
'm = min(19, numel(pd));  pl(1:m) = pd(1:m);' newline ...
'm = min(3, numel(bd));   by(1:m) = bd(1:m);' newline ...
'm = min(72, numel(rd));  rg(1:m) = rd(1:m);' newline ...
'm = min(19, numel(vd));  vl(1:m) = vd(1:m);' newline ...
'pl_new = double(pn);  by_new = double(bn);  vl_new = double(vn);' newline ...
'if rn, age = 0; else, age = age + Ts; end' newline ...
'rg_age = age;']);
    add_block('simulink/Sources/Constant', [ss '/Ts'], 'Value', 'Ts_tp', 'Position', [230 610 290 640]);
    w = {'SubPl/1','SelPl/1','SubBy/1','SelBy/1','SubRg/1','SelRg/1','SubVl/1','SelVl/1','SubCm/1','SelCm/1','Ts/1'};   % IsNew · data 순
    for k = 1:11, add_line(ss, w{k}, sprintf('Unpack/%d', k), 'autorouting', 'on'); end
    src = 'Unpack';
    %  인지 노드에 "지금 상태" 와 "인지 모드" 를 알림 — VLM 은 DockLook 에서만, percep_mode > 0 일 때만 부른다
    %  (지령이 아니라 상태 알림. 값은 std_msgs/Float64 하나씩 — 추진기 토픽과 같은 꼴)
    fr(ss, {'sf_mode'}, 40, 700, numel(find_system(ss, 'SearchDepth', 1, 'BlockType', 'From')));
    add_block('simulink/Sources/Constant', [ss '/PercepMode'], 'Value', 'percep_mode', 'Position', [40 800 120 830]);
    pubs = {'SfMode', '/tp/sf_mode'; 'PMode', '/tp/percep_mode'};
    srcs = {sprintf('Fr%d/1', numel(find_system(ss, 'SearchDepth', 1, 'BlockType', 'From'))), 'PercepMode/1'};
    for k = 1:2
        y = 700 + (k-1)*100;
        add_block('ros2lib/Blank Message', [ss '/Blank' pubs{k,1}], 'Position', [200 y 300 y+40], ...
                  'messageType', 'std_msgs/Float64', 'entityType', 'std_msgs/Float64', 'SampleTime', 'Ts_tp');
        add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg' pubs{k,1}], 'Position', [360 y 390 y+50]);
        set_param([ss '/Asg' pubs{k,1}], 'AssignedSignals', 'data');
        add_block('ros2lib/Publish', [ss '/Pub' pubs{k,1}], 'Position', [450 y 560 y+40]);
        set_param([ss '/Pub' pubs{k,1}], 'topicSource', 'Specify your own', 'topic', pubs{k,2}, ...
                  'messageType', 'std_msgs/Float64');
        add_line(ss, ['Blank' pubs{k,1} '/1'], ['Asg' pubs{k,1} '/1'], 'autorouting', 'on');
        add_line(ss, srcs{k}, ['Asg' pubs{k,1} '/2'], 'autorouting', 'on');
        add_line(ss, ['Asg' pubs{k,1} '/1'], ['Pub' pubs{k,1} '/1'], 'autorouting', 'on');
    end
else
    fr(ss, {'x_n','y_n','psi','valid'}, 40, 40);
    addFcn(ss, 'FakePercep', [300 40 460 300], fileread(which('TP_auto_FakePercep.m')));
    for k = 1:4, add_line(ss, sprintf('Fr%d/1', k), sprintf('FakePercep/%d', k), 'autorouting', 'on'); end
    addFcn(ss, 'Unpack', [560 40 700 440], [ ...
'function [pl, pl_new, by, by_new, rg, rg_age, vl, vl_new, cmd, cmd_n] = Unpack(p, b, r)' newline ...
'%#codegen' newline ...
'% 오프라인 — 매 스텝 새 값이 들어온 것으로 둔다. VLM 은 없음 (percep_mode 1 · 2 면 기다렸다가 OpenCV 로)' newline ...
'pl = p;  by = b;  rg = r;  pl_new = 1;  by_new = 1;  rg_age = 0;  vl = zeros(19, 1);  vl_new = 0;' newline ...
'cmd = zeros(2, 1);  cmd_n = 0;   % 오프라인은 명령이 없음 — wait_cmd = 1 이면 시간 초과로 dock_tgt']);
    for k = 1:3, add_line(ss, sprintf('FakePercep/%d', k), sprintf('Unpack/%d', k), 'autorouting', 'on'); end
    src = 'Unpack';
end
%  융합 (공용)
n0 = numel(find_system(ss, 'SearchDepth', 1, 'BlockType', 'From'));
fr(ss, {'x_n','y_n','psi'}, 760, 40, n0);
add_block('simulink/Sources/Constant', [ss '/prmF'], 'Value', 'prm_f', 'Position', [760 620 840 650]);
addFcn(ss, 'Fuse', [900 40 1080 660], fileread(which('TP_auto_PercepFuse.m')));
for k = 1:3, add_line(ss, sprintf('Fr%d/1', n0 + k), sprintf('Fuse/%d', k), 'autorouting', 'on'); end
for k = 1:8, add_line(ss, sprintf('%s/%d', src, k), sprintf('Fuse/%d', k + 3), 'autorouting', 'on'); end
%  상태 번호는 한 스텝 늦춰 받는다 — 차트가 이 블록의 출력으로 상태를 바꾸므로 그대로 받으면 대수 루프
fr(ss, {'sf_mode'}, 760, 560, n0 + 3);
add_block('simulink/Discrete/Unit Delay', [ss '/SfDelay'], 'SampleTime', 'Ts_tp', 'Position', [820 555 850 585]);
add_line(ss, sprintf('Fr%d/1', n0 + 4), 'SfDelay/1', 'autorouting', 'on');
add_line(ss, 'SfDelay/1', 'Fuse/12', 'autorouting', 'on');
add_line(ss, 'prmF/1', 'Fuse/13', 'autorouting', 'on');
go(ss, 'Fuse', {'bay_col','bay_shp','bay_n','buoy_col','rg'}, 1180);
%  VLM 결과를 맨 위 ScopeVLM 이 볼 수 있게 (vl · vl_new = Unpack 출력 7 · 8, Fuse 로 가는 선은 그대로)
tv = {'vlm','vlm_new'};
for k = 1:2
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tv{k}], 'GotoTag', tv{k}, 'TagVisibility', 'global', ...
              'Position', [1180 440+(k-1)*50 1270 462+(k-1)*50]);
    add_line(ss, sprintf('%s/%d', src, 6 + k), ['Go_' tv{k} '/1'], 'autorouting', 'on');
end
%  도킹 명령 (/tp/cmd) — 융합을 거치지 않고 차트로
tg = {'cmd_ros','cmd_n_ros'};             % ROS 명령 — DockCmd 가 Simulink 화면 선택과 합쳐 cmd · cmd_n 으로 냄
for k = 1:2
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tg{k}], 'GotoTag', tg{k}, 'TagVisibility', 'global', ...
              'Position', [1180 340+(k-1)*50 1270 362+(k-1)*50]);
    add_line(ss, sprintf('%s/%d', src, 8 + k), ['Go_' tg{k} '/1'], 'autorouting', 'on');
end
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% Mission — Stateflow 차트 하나 (build_tp_auto_chart.m)
% =====================================================================
function addMission(m, pos)
ss = newSub(m, 'Mission', pos);
build_tp_auto_chart(ss);
ins = {'x_n','y_n','psi','u','v','valid','bay_col','bay_shp','bay_n','buoy_col','cmd','cmd_n'};
fr(ss, ins, 40, 40);
for k = 1:numel(ins), add_line(ss, sprintf('Fr%d/1', k), sprintf('MissionFSM/%d', k), 'autorouting', 'on'); end
outs = {'sf_mode','gmode','p0','p1','psi_h','spd','oc','odir','turns','dock_e','sf_done','bcol','tgt'};
go(ss, 'MissionFSM', outs, 700);
add_block('simulink/Sinks/Stop Simulation', [ss '/Stop'], 'Position', [900 600 930 630]);
add_line(ss, 'MissionFSM/11', 'Stop/1', 'autorouting', 'on');
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% Guidance — 차트가 정한 gmode · 목표 → psi_cmd · u_cmd · v_cmd
% =====================================================================
function addGuidance(m, pos)
ss = newSub(m, 'Guidance', pos);
ins = {'gmode','p0','p1','psi_h','spd','oc','odir','x_n','y_n','psi','rg'};
fr(ss, ins, 40, 40);
add_block('simulink/Sources/Constant', [ss '/prmG'], 'Value', 'prm_g', 'Position', [40 900 120 930]);
addFcn(ss, 'Guide', [300 40 480 760], fileread(which('TP_auto_Guidance.m')));
for k = 1:numel(ins), add_line(ss, sprintf('Fr%d/1', k), sprintf('Guide/%d', k), 'autorouting', 'on'); end
add_line(ss, 'prmG/1', sprintf('Guide/%d', numel(ins) + 1), 'autorouting', 'on');
po = {'ctl_mode',6; 'psi_cmd',1; 'u_cmd',2; 'v_cmd',3};
for k = 1:4
    add_block('simulink/Sinks/Out1', [ss '/' po{k,1}], 'Port', num2str(k), ...
              'Position', [800 40+(k-1)*60 830 54+(k-1)*60]);
    add_line(ss, sprintf('Guide/%d', po{k,2}), [po{k,1} '/1'], 'autorouting', 'on');
end
go(ss, 'Guide', {'psi_cmd','u_cmd','v_cmd','x_cmd','y_cmd','ctl_mode','oa'}, 650);
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% Control — 지령 → 요구 힘 X · Y · N
% =====================================================================
function addControl(m, pos)
ss = newSub(m, 'Control', pos);
ins = {'mode','psi_cmd','u_cmd','v_cmd'};
for k = 1:4
    add_block('simulink/Sources/In1', [ss '/' ins{k}], 'Port', num2str(k), ...
              'Position', [40 40+(k-1)*50 70 54+(k-1)*50]);
end
fr(ss, {'psi','u','v','r','valid'}, 40, 260);
add_block('simulink/Sources/Constant', [ss '/gain'], 'Value', 'ctl_gain', 'Position', [40 520 140 550]);
add_block('simulink/Sources/Constant', [ss '/lim'],  'Value', 'ctl_lim',  'Position', [40 580 140 610]);
addFcn(ss, 'InnerLoop', [260 40 460 620], fileread(which('TP_auto_InnerLoop.m')));
for k = 1:4, add_line(ss, [ins{k} '/1'], sprintf('InnerLoop/%d', k), 'autorouting', 'on'); end
for k = 1:5, add_line(ss, sprintf('Fr%d/1', k), sprintf('InnerLoop/%d', k+4), 'autorouting', 'on'); end
add_line(ss, 'gain/1', 'InnerLoop/10', 'autorouting', 'on');
add_line(ss, 'lim/1',  'InnerLoop/11', 'autorouting', 'on');
outs = {'X','Y','N'};
for k = 1:3
    add_block('simulink/Sinks/Out1', [ss '/' outs{k}], 'Port', num2str(k), ...
              'Position', [600 60+(k-1)*80 630 74+(k-1)*80]);
    add_line(ss, sprintf('InnerLoop/%d', k), [outs{k} '/1'], 'autorouting', 'on');
end
Simulink.BlockDiagram.arrangeSystem(ss);
end

% =====================================================================
% GCS — 신호 28 개를 묶어 TP_auto_gcs 를 부르고, 같은 묶음을 bus_tp 로 내보냄 (Logging 이 받음)
% =====================================================================
function addGcs(m, pos)
ss = newSub(m, 'GCS', pos);
base = {'x_n','y_n','psi','u','v','r','FL','FR','FB','X','Y','N','x_true','y_true','valid'};
ext  = {'sf_mode','psi_cmd','u_cmd','v_cmd','x_cmd','y_cmd','gmode','dock_e','odir','turns','bcol','oa','tgt'};   % tgt 2 칸 → 29 · 30 열
n = numel(base) + 1 + numel(ext);
add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Inputs', num2str(n), 'Position', [260 30 268 30 + n*40]);
fr(ss, base, 40, 40, 0, 40);
for k = 1:numel(base), add_line(ss, sprintf('Fr%d/1', k), sprintf('Mux/%d', k), 'autorouting', 'on'); end
add_block('simulink/Sources/Digital Clock', [ss '/Clk'], 'SampleTime', 'Ts_tp', ...
          'Position', [40 40 + numel(base)*40 110 62 + numel(base)*40]);
add_line(ss, 'Clk/1', sprintf('Mux/%d', numel(base) + 1), 'autorouting', 'on');
fr(ss, ext, 40, 80 + numel(base)*40, numel(base), 40);
for k = 1:numel(ext)
    add_line(ss, sprintf('Fr%d/1', numel(base) + k), sprintf('Mux/%d', numel(base) + 1 + k), 'autorouting', 'on');
end
add_block('simulink/Discrete/Zero-Order Hold', [ss '/Hold'], 'SampleTime', 'Ts_tp', 'Position', [340 560 380 590]);
addFcn(ss, 'GcsFcn', [460 540 620 620], [ ...
'function ok = GcsFcn(bus)' newline '%#codegen' newline ...
'% GCS 창(TP_auto_gcs.m)을 부른다. 그림은 코드 생성 대상이 아니므로 extrinsic' newline ...
'coder.extrinsic(''TP_auto_gcs'');' newline 'ok = 1;' newline 'TP_auto_gcs(bus);']);
add_block('simulink/Sinks/Terminator', [ss '/End'], 'Position', [700 570 720 590]);
add_block('simulink/Signal Routing/Goto', [ss '/Go_bus_tp'], 'GotoTag', 'bus_tp', ...
          'TagVisibility', 'global', 'Position', [460 680 540 705]);
add_line(ss, 'Mux/1', 'Hold/1', 'autorouting', 'on');
add_line(ss, 'Hold/1', 'GcsFcn/1', 'autorouting', 'on');
add_line(ss, 'Hold/1', 'Go_bus_tp/1', 'autorouting', 'on');
add_line(ss, 'GcsFcn/1', 'End/1', 'autorouting', 'on');
end

% =====================================================================
% =====================================================================
% DockCmd — 도킹 표식 명령. Simulink 화면의 라디오 버튼 + ROS /tp/cmd 중 나중에 온 것
% =====================================================================
function addDockCmd(m, pos)
ss = newSub(m, 'DockCmd', pos);
fr(ss, {'cmd_ros','cmd_n_ros'}, 40, 40);
add_block('simulink/Sources/Constant', [ss '/UiColor'], 'Value', '0', 'Position', [40 160 100 190]);
add_block('simulink/Sources/Constant', [ss '/UiShape'], 'Value', '0', 'Position', [40 220 100 250]);
addFcn(ss, 'CmdMerge', [220 40 380 260], [ ...
'function [cmd, cmd_n] = CmdMerge(rc, rn, uc, us)' newline ...
'%#codegen' newline ...
'% 도킹 표식 명령 [색 모양] — 둘 중 나중에 들어온 것' newline ...
'%   ROS  /tp/cmd (WSL: bash cmd.sh 빨강 삼각) — 받은 횟수 rn 이 늘면 새 명령' newline ...
'%   화면 맨 위 라디오 버튼 (UiColor · UiShape) — 색 · 모양을 둘 다 골랐고 바뀌면 새 명령 (주행 중에 골라도 됨)' newline ...
'% cmd_n = 지금까지 받은 명령 수. 차트(CmdWait)는 cmd_n > 0 이면 cmd 로 도킹' newline ...
'persistent c n lastRn lastU' newline ...
'if isempty(c), c = zeros(2, 1); n = 0; lastRn = 0; lastU = [0; 0]; end' newline ...
'u = [round(uc); round(us)];' newline ...
'if u(1) >= 1 && u(1) <= 5 && u(2) >= 1 && u(2) <= 3 && any(u ~= lastU)' newline ...
'    c = u;  n = n + 1;' newline ...
'end' newline ...
'lastU = u;' newline ...
'if rn > lastRn' newline ...
'    c = [rc(1); rc(2)];  n = n + 1;  lastRn = rn;' newline ...
'end' newline ...
'cmd = c;  cmd_n = n;']);
w = {'Fr1/1','Fr2/1','UiColor/1','UiShape/1'};
for k = 1:4, add_line(ss, w{k}, sprintf('CmdMerge/%d', k), 'autorouting', 'on'); end
go(ss, 'CmdMerge', {'cmd','cmd_n'}, 460);
%  맨 위 라디오 버튼 — 주행 중 눌러도 됨. 값은 DockCmd/UiColor · UiShape 의 Value 로 들어감
x = pos(1);  y = pos(4) + 40;
hmi = {'UiColorSel', 'UiColor', '도킹 표식 — 색', {0,1,2,3,4,5}, {'없음','파랑','초록','빨강','노랑','주황'};
       'UiShapeSel', 'UiShape', '도킹 표식 — 모양', {0,1,2,3}, {'없음','네모','원','세모'}};
for k = 1:2
    blk = [m '/' hmi{k,1}];
    add_block('simulink_hmi_blocks/Radio Button', blk, 'Position', [x + (k-1)*130, y, x + (k-1)*130 + 110, y + 150]);
    b = Simulink.HMI.ParamSourceInfo;
    b.BlockPath = Simulink.BlockPath([ss '/' hmi{k,2}]);
    b.ParamName = 'Value';
    set_param(blk, 'Binding', b, 'ButtonGroupName', hmi{k,3}, ...
              'States', struct('Value', hmi{k,4}, 'Label', hmi{k,5})');
end
note = Simulink.Annotation([m '/도킹 표식 명령']);
note.Text = ['도킹 표식 명령 — 색 · 모양을 둘 다 고르면 명령 (주행 중에 바꿔도 됨)' newline ...
             'WSL 의 bash cmd.sh 와 같은 일. 나중에 온 것을 씀. wait_cmd = 1 이면 WP1 뒤 CmdWait 에서 받음'];
note.Position = [x, y + 160, x + 380, y + 200];
end

function ss = newSub(m, name, pos)
ss = [m '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
delete_line(ss, 'In1/1', 'Out1/1');
delete_block([ss '/In1']);
delete_block([ss '/Out1']);
end

function addFcn(sys, name, pos, code)
add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/' name], 'Position', pos);
ch = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', [sys '/' name]);
ch.Script = code;
ch.ChartUpdate = 'DISCRETE';            % persistent 상태가 있어 이산이어야 함 (오프라인은 ode4)
ch.SampleTime  = 'Ts_tp';
set_param([sys '/' name], 'Position', pos);
end

function fr(ss, tags, x, y, n0, dy)
%FR  From 블록 열 — 이름은 Fr<n0+k>
if nargin < 5, n0 = 0; end
if nargin < 6, dy = 50; end
for k = 1:numel(tags)
    add_block('simulink/Signal Routing/From', sprintf('%s/Fr%d', ss, n0 + k), 'GotoTag', tags{k}, ...
              'Position', [x y+(k-1)*dy x+80 y+22+(k-1)*dy]);
end
end

function go(ss, blk, tags, x)
%GO  blk 의 출력 k 를 전역 태그 tags{k} 로
for k = 1:numel(tags)
    add_block('simulink/Signal Routing/Goto', [ss '/Go_' tags{k}], 'GotoTag', tags{k}, ...
              'TagVisibility', 'global', 'Position', [x 40+(k-1)*50 x+90 62+(k-1)*50]);
    add_line(ss, sprintf('%s/%d', blk, k), ['Go_' tags{k} '/1'], 'autorouting', 'on');
end
end

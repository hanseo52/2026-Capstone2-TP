function patch_panel(m, pos)
%PATCH_PANEL  모델 맨 위에 '설정판' 블록을 더한다 — 다시 빌드하지 않고 블록 하나만
%
%   patch_panel('TP_auto_vrx')            % 기본 자리 [-1150 230 -1010 330]
%   더블클릭하면 한 창에서 : 도킹 표식(색·모양) · 게이트/장애물/인지 모드 · 도킹 건너뜀 · 명령 대기 · 속도 넷
%   값은 Run 할 때 TP_auto_init → TP_auto_panel(mdl,'apply') 가 base 에 씀
if nargin < 2, pos = [-1150 230 -1010 330]; end
blk = [m '/설정판'];
if getSimulinkBlockHandle(blk) > 0, fprintf('%s : 설정판 이미 있음\n', m); return; end
add_block('simulink/Ports & Subsystems/Subsystem', blk, 'Position', pos);
delete_line(blk, 'In1/1', 'Out1/1');  delete_block([blk '/In1']);  delete_block([blk '/Out1']);
set_param(blk, 'BackgroundColor', 'lightBlue');
k = Simulink.Mask.create(blk);
k.Type = 'TP_auto 설정판';
k.Description = ['도킹 표식 · 모드 · 속도를 여기서 바꾸고 OK → Run.' newline ...
                 'Run 할 때 이 값이 TP_auto_setup 값 위에 씌워짐 (이 판의 값 사용 을 끄면 setup 값만).' newline ...
                 '채점 주행 : 명령 대기는 끔 (주행 중 수동 명령은 실격 사유)'];
k.Display = 'disp(''설정판\n(더블클릭)'')';
k.addDialogControl('Type', 'group', 'Name', 'gDock', 'Prompt', '도킹 표식 (경기 당일 주어짐)');
k.addParameter('Type', 'popup', 'Name', 'dock_col', 'Prompt', '색', 'TypeOptions', {'1 파랑', '2 초록', '3 빨강', '4 노랑', '5 주황'}, 'Container', 'gDock', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'dock_shp', 'Prompt', '모양', 'TypeOptions', {'1 네모', '2 원', '3 세모'}, 'Container', 'gDock', 'Evaluate', 'off');
k.addParameter('Type', 'checkbox', 'Name', 'dock_skip', 'Prompt', '도킹 건너뜀', 'Container', 'gDock', 'Evaluate', 'off');
k.addDialogControl('Type', 'group', 'Name', 'gMode', 'Prompt', '구간 방식');
k.addParameter('Type', 'popup', 'Name', 'gate_mode', 'Prompt', '① 게이트', 'TypeOptions', {'0 좌표 (gate_pts)', '1 카메라 통과 방위', '2 카메라 + 라이다 가운데점'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'avoid_mode', 'Prompt', '⑥ 장애물 목표', 'TypeOptions', {'0 통로점 따라', '1 목표점만 (종료 게이트)'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'avoid_alg', 'Prompt', '⑥ 회피 방식', 'TypeOptions', {'0 VFH (직선 방향)', '1 호 다발 (선회율 · 3 초)'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'percep_mode', 'Prompt', '③ 표식 인지', 'TypeOptions', {'0 OpenCV', '1 VLM (가산점)', '2 OpenCV + VLM'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'checkbox', 'Name', 'wait_cmd', 'Prompt', '도킹 명령 대기 (가산점용 — 채점 주행은 끔)', 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'search_mode', 'Prompt', '④ 탐색', ...
               'TypeOptions', {'0 부표 셋 모두 (채점)', '1 지정 색 부표 하나만 (가산 · 시연)'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'buoy_tgt', 'Prompt', '④ 찾을 부표 색 (탐색 1 일 때)', ...
               'TypeOptions', {'1 빨강', '2 초록', '4 노랑'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addDialogControl('Type', 'group', 'Name', 'gSpd', 'Prompt', '속도 [m/s] — 최고 속도보다 크게 주면 늘 최대 추력, 지령은 지령 상한에서 잘림');
k.addParameter('Type', 'edit', 'Name', 'v_gate', 'Prompt', '① 게이트', 'Container', 'gSpd', 'Evaluate', 'off');
k.addParameter('Type', 'edit', 'Name', 'v_transit', 'Prompt', '구간 사이 이동', 'Container', 'gSpd', 'Evaluate', 'off');
k.addParameter('Type', 'edit', 'Name', 'v_orbit', 'Prompt', '④ 부표 선회', 'Container', 'gSpd', 'Evaluate', 'off');
k.addParameter('Type', 'edit', 'Name', 'v_obs', 'Prompt', '⑥ 장애물', 'Container', 'gSpd', 'Evaluate', 'off');
k.addParameter('Type', 'edit', 'Name', 'u_max', 'Prompt', '지령 상한 (실제 최고 속도)', 'Container', 'gSpd', 'Evaluate', 'off');
k.addParameter('Type', 'checkbox', 'Name', 'use_panel', 'Prompt', '이 판의 값 사용 (끄면 setup 값만)', 'Value', 'on', 'Evaluate', 'off');
k.addDialogControl('Type', 'pushbutton', 'Name', 'btnLoad', 'Prompt', 'setup 값 불러오기', ...
                   'Callback', 'TP_auto_panel(bdroot(gcb), ''load'')');
TP_auto_panel(m, 'load');                          % 처음 값 = 지금 setup 값
fprintf('%s : 설정판 더함\n', m);
end

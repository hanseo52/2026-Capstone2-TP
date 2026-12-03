function patch_avoidalg(m, save_it)
%PATCH_AVOIDALG  설정판에 '⑥ 회피 방식' (0 VFH · 1 호 다발) 칸을 더하고 모드 문구를 고침 — 설정판 블록만 바꿈
%
%   patch_avoidalg('TP_auto_vrx')        % 바꾸고, 모델이 원래 깨끗했으면 저장
%   patch_avoidalg('TP_auto_offline', 0) % 바꾸기만
%   고르는 값은 TP_auto_panel 이 base 의 avoid_alg · prm_g(17) 로 씀 → Guide 블록(TP_auto_Guidance.m)
if nargin < 2, save_it = 1; end
load_system(m);
wasDirty = strcmp(get_param(m, 'Dirty'), 'on');
blk = [m '/설정판'];
assert(getSimulinkBlockHandle(blk) > 0, '%s : 설정판이 없음 — 먼저 tools/patch_panel', m);
k = Simulink.Mask.get(blk);

relabel(blk, k, 'gate_mode', {'0 좌표 (gate_pts)', '1 카메라 통과 방위', '2 카메라 + 라이다 가운데점'});
relabel(blk, k, 'avoid_mode', {'0 통로점 따라', '1 목표점만 (종료 게이트)'});
k.getParameter('avoid_mode').Prompt = '⑥ 장애물 목표';

if isempty(k.getParameter('avoid_alg'))
    k.addParameter('Type', 'popup', 'Name', 'avoid_alg', 'Prompt', '⑥ 회피 방식', ...
                   'TypeOptions', {'0 VFH (직선 방향)', '1 호 다발 (선회율 · 3 초)'}, 'Container', 'gMode', 'Evaluate', 'off');
    fprintf('%s : 설정판에 회피 방식 칸 더함\n', m);
end
TP_auto_panel(m, 'load');                          % setup 값으로 칸을 채움
if save_it && ~wasDirty
    save_system(m);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

function relabel(blk, k, name, opts)
% 고른 번호는 그대로 두고 보기 글자만 바꿈
q = k.getParameter(name);
i = find(strcmp(q.TypeOptions, get_param(blk, name)), 1);
if isempty(i), i = 1; end
q.TypeOptions = opts;
set_param(blk, name, opts{min(i, numel(opts))});
end

function patch_avoid(mdl, save_it)
%PATCH_AVOID  장애물 구간 avoid_mode 1 (목표점만) 이 입구 게이트 가운데를 먼저 지나게 차트를 고침 — 모델 자리에서 고침
%
%   patch_avoid('TP_auto_vrx')          % 고치고, 모델이 원래 깨끗했으면 저장
%   patch_avoid('TP_auto_offline', 0)   % 고치기만 (저장 안 함 — 시험용)
%
%   전 : Avoid 들어갈 때 avoid_mode 1 이면 곧장 종료 게이트(obs_pts 끝) 를 겨눔
%        → WP2 에서 비스듬히 들어가며 입구 게이트 초록 부표(-20, -30) 를 1.4 m 까지 스침
%   후 : avoid_mode 1 도 obs_pts(1) (입구 게이트 가운데) 를 먼저 지나고, 그다음 곧장 종료 게이트
%        avoid_mode 0 (통로점 모두) 은 그대로
%   사용자가 손본 블록 · Scope 는 건드리지 않음 (차트의 Avoid 상태 글 · 전이 글 두 곳만 바꿈)
if nargin < 2, save_it = 1; end
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Name', 'MissionFSM');
ch = ch(arrayfun(@(c) strcmp(bdroot(c.Path), mdl), ch));
assert(numel(ch) == 1, '%s : MissionFSM 차트를 못 찾음', mdl);
s = ch.find('-isa', 'Stateflow.State', 'Name', 'Avoid');
old_en = 'if avoid_mode > 0.5, k = size(obs_pts, 1); end; ';
if contains(s.LabelString, old_en)
    s.LabelString = strrep(s.LabelString, old_en, '');
end
tr = ch.find('-isa', 'Stateflow.Transition', 'Source', s, 'Destination', s);
assert(numel(tr) == 1, '%s : Avoid → Avoid 전이가 %d 개', mdl, numel(tr));
jump = 'k = k + 1 + double(avoid_mode > 0.5)*(size(obs_pts, 1) - k - 1);';   % 전이 동작에는 if 를 못 씀 — 산술로
tr.LabelString = strrep(tr.LabelString, ['k = k + 1; ' old_en], 'k = k + 1; ');   % 예전 시도 되돌림
if ~contains(tr.LabelString, jump)
    tr.LabelString = strrep(tr.LabelString, 'k = k + 1;', jump);
end
assert(contains(tr.LabelString, jump), '%s : 전이 글을 못 고침 — %s', mdl, tr.LabelString);
fprintf('%s : Avoid 고침\n  en  %s\n  전이 %s\n', mdl, strrep(s.LabelString, newline, ' | '), tr.LabelString);
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

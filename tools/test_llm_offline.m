function R = test_llm_offline()
%TEST_LLM_OFFLINE  LLM(F1) Stateflow 연결 시험 — 오프라인 모델, 저장 안 함
%
%   1) 회귀 : 패치 전 · 후를 공식값(llm_on 0)으로 돌려 log_tp 가 비트 단위로 같은가 (설정 6 가지)
%   2) LLM : 지시를 흉내 낸 값(llm_on 1 · dock_tgt · orbit_on · orbit_dir)으로 돌려 상태 전이 · 베이 · 선회 확인
%            후보 2 개는 오프라인 가짜 인지(FakePercep)의 서쪽 표식을 메모리에서만 빨강으로 바꿔 만듦
%   끝나면 모델을 저장하지 않고 닫음 (패치도 버려짐 — 실제 적용은 patch_llm(mdl, 1))
mdl = 'TP_auto_offline';
here = fileparts(fileparts(mfilename('fullpath')));
cd(here);
if bdIsLoaded(mdl), assert(strcmp(get_param(mdl, 'Dirty'), 'off'), '%s 가 고쳐지는 중 — 저장하거나 닫고 다시', mdl); close_system(mdl, 0); end
load_system(mdl);
set_param([mdl '/설정판'], 'use_panel', 'off');

V = {   % 이름, setup 뒤에 돌릴 것
 'default',  ''
 'search1',  'search_mode = 1; buoy_tgt = 2;'
 'waitcmd',  'wait_cmd = 1; cmd_timeout = 20;'
 'dockskip', 'dock_skip = 1;'
 'gate2',    'gate_mode = 2;'
 'vlm',      'percep_mode = 1; prm_f(8) = percep_mode;'
};
R = struct();
fprintf('== 1) 패치 전\n');
for i = 1:size(V, 1), R.before.(V{i, 1}) = one(V{i, 2}); end
patch_llm(mdl, 0);
fprintf('== 1) 패치 뒤 (공식값)\n');
same = true;
for i = 1:size(V, 1)
    a = one(V{i, 2});  R.after.(V{i, 1}) = a;
    eq = isequaln(a.D, R.before.(V{i, 1}).D);  same = same && eq;
    fprintf('   %-9s log_tp 같음 %d\n', V{i, 1}, eq);
end
R.regression_same = same;

fprintf('== 2) LLM 연결\n');
L = {   % 이름, 설정, 기대 : 도킹 베이 동(NaN = 도킹 안 함) · 선회 [빨 초 노] (+1 시계 · -1 반시계 · 0 안 돎)
 'L1_red_yellowCCW',   'llm_on = 1; dock_tgt = [3 0]; orbit_on = [0 0 1]; orbit_dir = [1 1 -1];', 8.6,  [0 0 -1]
 'L2_blueTri_none',    'llm_on = 1; dock_tgt = [1 3]; cmd_timeout = 10;',                          NaN,  [1 1 -1]
 'L4_dirs_mixed',      'llm_on = 1; dock_tgt = [2 0]; orbit_on = [1 1 1]; orbit_dir = [1 -1 1];',  0,    [1 -1 1]
 'L5_redTri',          'llm_on = 1; dock_tgt = [3 3]; orbit_on = [0 1 1]; orbit_dir = [1 1 1];',  8.6,  [0 1 1]
 'L6_skip_dock_none',  'llm_on = 1; dock_skip = 1; orbit_on = [0 0 0];',                          NaN,  [0 0 0]
};
for i = 1:size(L, 1), R.llm.(L{i, 1}) = judge(one(L{i, 2}), L{i, 3}, L{i, 4}, L{i, 1}); end
% 후보 2 개 — 서쪽 표식을 빨강으로 (메모리에서만)
em = sfroot().find('-isa', 'Stateflow.EMChart');
em = em(arrayfun(@(c) strcmp(bdroot(c.Path), mdl) && contains(c.Script, 'P = [-8.6 1 1;'), em));
assert(numel(em) == 1, 'FakePercep 블록을 못 찾음');
s0 = em.Script;  em.Script = strrep(s0, 'P = [-8.6 1 1;', 'P = [-8.6 3 1;');
R.llm.L3_red_two = judge(one('llm_on = 1; dock_tgt = [3 0]; cmd_timeout = 10;'), NaN, [1 1 -1], 'L3_red_two');
R.llm.L3b_red_two_official = judge(one('dock_tgt = [3 0];'), -8.6, [1 1 -1], 'L3b_official');   % LLM 끔 : 지금처럼 첫 후보
em.Script = s0;
close_system(mdl, 0);
evalin('base', 'setup');
fprintf('== 끝 — 모델 저장 안 함 (닫음)\n');
end

function a = one(cmd)
evalin('base', 'setup');
if ~isempty(cmd), evalin('base', cmd); end
txt = evalc('Rc = TP_auto_check(''offline'');');
L = Rc.out.log_tp;  D = squeeze(L.Data);  if size(D, 1) ~= numel(L.Time), D = D.'; end
a = struct('D', D, 'txt', txt);
end

function j = judge(a, bay, orb, nm)
D = a.D;  v = D(:, 15) > 0.5;  sm = round(D(v, 17));  t = D(v, 16);  x = D(v, 1);  y = D(v, 2);
seq = sm([true; diff(sm) ~= 0]);
docked = any(sm >= 6 & sm <= 9);
if docked, de = D(find(v & round(D(:, 17)) >= 6, 1), 24); else, de = NaN; end
bp = evalin('base', 'buoy_pts');  got = zeros(1, 3);
ob = find(diff([0; sm == 13; 0]) == 1);  oe = find(diff([0; sm == 13; 0]) == -1) - 1;
for n = 1:numel(ob)
    s = ob(n):oe(n);
    [~, k] = min(hypot(mean(x(s)) - bp(:,1), mean(y(s)) - bp(:,2)));
    q = unwrap(atan2(y(s) - bp(k,2), x(s) - bp(k,1)));  tu = (q(end) - q(1))*180/pi;
    if abs(tu) >= 360, got(k) = sign(tu); end
end
wl = 0;  if any(sm == 5), wl = sum(sm == 5)*median(diff(t)); end
okb = (isnan(bay) && ~docked) || (~isnan(bay) && docked && abs(de - bay) < 0.1);
j = struct('pass', okb && isequal(got, orb) && sm(end) == 18, 'dock_e', de, 'orbit', got, 'finish', sm(end) == 18, ...
           'docklook_s', wl, 'T', t(end), 'seq', seq');
fprintf('   %-20s %s  도킹 %s (기대 %s) · 선회 %s (기대 %s) · DockLook %.0f s · 끝 %d · %.0f s\n', nm, ...
        ifs(j.pass, 'PASS', 'FAIL'), num2str(de), num2str(bay), mat2str(got), mat2str(orb), wl, sm(end), t(end));
end

function s = ifs(c, a, b), if c, s = a; else, s = b; end, end

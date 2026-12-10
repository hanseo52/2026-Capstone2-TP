function R = TP_auto_check(what, out)
%TP_AUTO_CHECK  자율 종합임무 한 번을 돌리고 요구조건 4 장 기준으로 채점해 본다
%
%   R = TP_auto_check('offline')        오프라인 (GCS 없이 빨리)
%   R = TP_auto_check('vrx')            가제보 — 먼저 WSL 에서 bash TP_auto/run_all.sh
%   R = TP_auto_check(what, out)        이미 돌린 결과(out)만 채점
%
%   log_tp 열 (build_tp_auto 의 GCS 묶음과 같음)
%     1 x_n 2 y_n 3 psi 4 u 5 v 6 r 7 FL 8 FR 9 FB 10 X 11 Y 12 N 13 x_true 14 y_true 15 valid 16 t
%     17 sf_mode 18 psi_cmd 19 u_cmd 20 v_cmd 21 x_cmd 22 y_cmd 23 gmode 24 dock_e 25 odir 26 turns 27 bcol 28 oa

if nargin < 1, what = 'offline'; end
here = fileparts(mfilename('fullpath'));
addpath(here);
m = ['TP_auto_' lower(what)];
is_vrx = strcmpi(what, 'vrx');
if nargin < 2
    load_system(fullfile(here, [m '.slx']));
    if ~evalin('base', 'exist(''prm_g'', ''var'')')
        evalin('base', 'setup');           % 한 번도 안 돌렸으면 한 번
    end
    si = Simulink.SimulationInput(m);
    if ~is_vrx                                     % 오프라인은 GCS 없이 빨리 — 끝나면 animate 를 되돌림
        an = evalin('base', 'animate');
        assignin('base', 'animate', 0);
        si = si.setModelParameter('EnablePacing', 'off');
    end
    try
        out = sim(si);
    catch e
        if ~is_vrx, assignin('base', 'animate', an); end
        rethrow(e);
    end
    if ~is_vrx, assignin('base', 'animate', an); end
end
B = @(v) evalin('base', v);
L = out.log_tp;
D = squeeze(L.Data);  if size(D, 1) ~= numel(L.Time), D = D.'; end
D = D(D(:, 15) > 0.5, :);
t = D(:, 16);  x = D(:, 1);  y = D(:, 2);
if is_vrx, x = D(:, 13);  y = D(:, 14); end            % 채점은 참값 위치로
psi = D(:, 3);  u = D(:, 4);  v = D(:, 5);  U = hypot(u, v);
sm = round(D(:, 17));  names = B('sf_names');
R = struct('out', out);
fprintf('\n===== %s — %.1f s 주행, 마지막 상태 %s =====\n', m, t(end) - t(1), names{sm(end) + 1});

%% C1 상태 전이 순서
ch = [1; find(diff(sm) ~= 0) + 1];
seq = sm(ch);
fprintf('  상태 전이 %d 번 : ', numel(seq) - 1);
fprintf('%s ', names{seq + 1});  fprintf('\n');
skip = B('dock_skip') > 0.5;
if skip, dk = 10; else, dk = 4:10; end                    % 도킹을 건너뛰면 WP1Hold → DockExit
order = [0 1 2 3 dk repmat([11 12 13], 1, 3) 14 15 16 17 18];
if B('wait_cmd') > 0.5, order = [0 1 2 3 19 dk repmat([11 12 13], 1, 3) 14 15 16 17 18]; end   % WP1 뒤 명령 대기
if B('start_at') == 1                                     % 시험용 — WP1 에서 도킹만 하고 끝
    order = [0 2 3 4:10 18];  if B('wait_cmd') > 0.5, order = [0 2 3 19 4:10 18]; end
    fprintf('  [시험] start_at = 1 — 도킹만 돈 주행. 도킹 밖 항목은 의미 없음\n');
end
R.seq_ok = isequal(seq(:).', order);
fprintf('  C1 전이가 임무 사슬 순서와 같음 %s\n', tf(R.seq_ok));

%% A1 게이트
gate = B('gate_pts');  ng = 0;  i0 = 1;
for g = 1:6
    j = find(x(i0:end-1) < gate(g,1) & x(i0+1:end) >= gate(g,1), 1) + i0 - 1;
    if isempty(j), break; end
    off = y(j) - gate(g,2);   ok = abs(off) <= 4.5 - 1.23;   ng = ng + ok;   i0 = j + 1;
    fprintf('  A1 게이트 %d  중심에서 %+5.2f m  %s\n', g, off, tf(ok));
end
R.gates = ng;

%% A2 · A3 위치유지
wp = [10 0; -14 -20];
for k = 1:2
    best = longest(hypot(x - wp(k,1), y - wp(k,2)) <= 5 & U <= 0.1, t);
    fprintf('  A%d WP%d  링 안 정지 최장 %.1f s  %s\n', k + 1, k, best, tf(best >= 5));
    R.hold(k) = best;
end

%% A4 · B3 도킹
cr = sm == 8 | sm == 9;
if skip
    fprintf('  A4 · B3 도킹 — 건너뜀 (dock_skip = 1)\n');
elseif ~any(sm >= 6 & sm <= 10)
    fprintf('  A4 · B3 도킹 — 도킹 상태(6~10)에 들어가지 않음 (설정판 도킹 건너뜀이었거나 그 전에 끝남)  ** 실패 **\n');
elseif evalin('base', 'exist(''llm_on'', ''var'') && llm_on > 0.5') && ~any(sm >= 6 & sm <= 9)
    fprintf('  A4 · B3 도킹 — [LLM] 지정 표식 [%d %d] 후보를 하나로 못 정해 DockLook 에서 기다린 뒤 건너뜀 (안전 대기)\n', B('dock_tgt'));
else
tgt = B('dock_tgt');  bays = B('dock_bays');
if size(D, 2) >= 30 && D(end, 29) >= 1, tgt = D(end, 29:30); end    % 명령으로 바뀌었으면 그 표식이 정답
truth = [1 1; 2 2; 3 3];                                   % 월드 : 서 파랑 네모 · 가운데 초록 원 · 동 빨강 세모
de = D(find(sm >= 6 & sm <= 10, 1), 24);              % 도킹 상태(6~10)에서 — 19(CmdWait) 는 판정 전
want = bays(truth(:, 1) == tgt(1) & (tgt(2) < 0.5 | truth(:, 2) == tgt(2)));   % 모양 0 = 미지정 (LLM) → 색만
if numel(want) ~= 1, want = NaN; end                      % 월드에 없거나 둘 이상 — 맞출 베이 없음
fprintf('  A4 지정 표식 [색 %d 모양 %d] → 고른 베이 동 %+.1f (정답 %+.1f)  %s\n', tgt, de, want, tf(abs(de - want) < 0.1));
inbay = x > 22.5 + 1.23 & abs(y - de) < 4 - 2.45;
fprintf('  A4 베이 안 정지 최장 %.1f s  %s\n', longest(inbay & U <= 0.1, t), tf(longest(inbay & U <= 0.1, t) >= 2));
eh = abs(wrapd(psi(cr)*180/pi + 90));
vfast = longest(abs(v) > 0.3 & cr, t);
fprintf('  B3 옆걸음  자세오차 최대 %.2f°  |u| 최대 %.3f m/s  |v|>0.3 최장 %.1f s  %s\n', ...
        max(eh), max(abs(u(cr))), vfast, tf(max(eh) <= 5 && max(abs(u(cr))) <= 0.25 && vfast >= 2));
end

%% A5 탐색
bp = B('buoy_pts');  bn = {'빨강','초록','노랑'};  want = [1 1 -1];  code = [1 2 4];
ob = find(diff([0; sm == 13; 0]) == 1);  oe = find(diff([0; sm == 13; 0]) == -1) - 1;
for n = 1:min(3, numel(ob))
    s = ob(n):oe(n);
    [~, k] = min(hypot(mean(x(s)) - bp(:,1), mean(y(s)) - bp(:,2)));   % 선회한 부표 = 선회 중심에 가장 가까운 것 (탐색 방식 1 은 하나만 돎)
    a = unwrap(atan2(y(s) - bp(k,2), x(s) - bp(k,1)));
    turn = (a(end) - a(1))*180/pi;
    good = sign(turn) == want(k) && abs(turn) >= 360;
    fprintf('  A5 %s  읽은 색 %d (정답 %d)  %+5.0f°  최소거리 %.1f m  %s\n', bn{k}, D(s(1), 27), code(k), ...
            turn, min(hypot(x(s) - bp(k,1), y(s) - bp(k,2))), tf(good && D(s(1), 27) == code(k)));
end
if numel(ob) < 3, fprintf('  A5 선회한 부표 %d 개 (채점은 셋 — 탐색 방식 1 이면 하나가 정상)\n', numel(ob)); end
if evalin('base', 'exist(''llm_on'', ''var'') && llm_on > 0.5')     % LLM 사용자 지정 미션 — 공식 채점과 따로 봄
    on = B('orbit_on');  dr = B('orbit_dir');  got = zeros(1, 3);
    for n = 1:numel(ob)
        s = ob(n):oe(n);
        [~, k] = min(hypot(mean(x(s)) - bp(:,1), mean(y(s)) - bp(:,2)));
        a = unwrap(atan2(y(s) - bp(k,2), x(s) - bp(k,1)));  turn = (a(end) - a(1))*180/pi;
        if abs(turn) >= 360, got(k) = sign(turn); end
    end
    cid = '';  if evalin('base', 'exist(''llm_cmd_id'', ''var'')'), cid = B('llm_cmd_id'); end
    fprintf('  [LLM %s] 지시 : 부표 [빨 초 노] 돎 %s · 방향 %s → 실제 %s  %s\n', cid, mat2str(on), ...
            mat2str(dr), mat2str(got), tf(isequal(got, on.*dr)));
end

%% A6 장애물 — 경계선 · 장애물까지의 최소 거리
av = sm == 16 | sm == 17;
zone = av & y < -30 & y > -70;
viol = any(x(zone) > -8 | x(zone) < -46);
cl = arrayfun(@clearance, x(av), y(av));
fprintf('  A6 경계선 안 (북 %.1f ~ %.1f)  %s\n', min(x(zone)), max(x(zone)), tf(~viol));
fprintf('  A6 선체 중심~장애물 최소 %.2f m (선체 반폭 1.23 + 여유 0.6 = 1.83 넘어야 함)  %s\n', ...
        min(cl), tf(min(cl) > 1.83));
ia = find(av);  hc = inf;
for i = 1:numel(ia), [~, ~, ~, h] = TP_auto_obstacles(x(ia(i)), y(ia(i)), D(ia(i), 3)); hc = min(hc, h); end
fprintf('  A6 선체 가장자리(사각형 4.9 × 2.46 m)~장애물 최소 %.2f m — 0 이하면 선미 · 모서리가 닿음  %s\n', hc, tf(hc > 0));

%% B1 · B4
done = sm(end) == 18;
fprintf('  B1 완주 %s   B4 %.1f s (%s)\n', tf(done), t(end) - t(1), ...
        ifelse(t(end) - t(1) <= 450, '7분 30초 안', ifelse(t(end) - t(1) <= 900, '15분 안', '초과')));

%% D4 ~ D7
pas = D(:, 23) == 0 | D(:, 23) == 3;
ep = wrapd((D(:, 18) - psi)*180/pi);
pcu = unwrap(D(:, 18));                                   % 정상상태 = 지난 2 초 지령이 2° 안에서만 움직임
ss = pas & (movmax(pcu, [40 0]) - movmin(pcu, [40 0]) < 2*pi/180);
fprintf('  D4 선수각 RMS — 전체 %.2f° · 지령이 고정된 구간 %.2f°  (기준 5°)\n', rms(ep(pas)), rms(ep(ss)));
fprintf('  D5 전진속도 RMS %.3f m/s (0.2)   D6 횡속도 RMS (옆걸음) %.3f m/s (0.15)\n', ...
        rms(D(sm < 18, 19) - u(sm < 18)), rms(D(cr, 20) - v(cr)));
hw = false(size(t));
for k = [3 15]
    s = sm == k;
    hw = hw | (s & cummax(s & hypot(D(:,21) - x, D(:,22) - y) < 1.0));
end
fprintf('  D7 위치 RMS (WP 유지) 북 %.2f · 동 %.2f m (1.0)\n', rms(D(hw, 21) - x(hw)), rms(D(hw, 22) - y(hw)));
R.D = D;
end

% =====================================================================
function c = clearance(x, y)
%  선체 중심에서 가장 가까운 장애물 표면까지 [m] — 표는 TP_auto_obstacles (GCS 와 같은 표)
[~, ~, c] = TP_auto_obstacles(x, y);
end

function s = tf(b), if b, s = 'OK'; else, s = '** 실패 **'; end, end
function s = ifelse(c, a, b), if c, s = a; else, s = b; end, end
function a = wrapd(a), a = mod(a + 180, 360) - 180; end
function best = longest(m, t)
best = 0;  s = NaN;
for i = 1:numel(m)
    if m(i), if isnan(s), s = t(i); end, best = max(best, t(i) - s); else, s = NaN; end
end
end

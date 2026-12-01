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
        evalin('base', 'TP_auto_setup');           % 한 번도 안 돌렸으면 한 번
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
else
tgt = B('dock_tgt');  bays = B('dock_bays');
if size(D, 2) >= 30 && D(end, 29) >= 1, tgt = D(end, 29:30); end    % 명령으로 바뀌었으면 그 표식이 정답
truth = [1 1; 2 2; 3 3];                                   % 월드 : 서 파랑 네모 · 가운데 초록 원 · 동 빨강 세모
de = D(find(sm >= 6 & sm <= 10, 1), 24);              % 도킹 상태(6~10)에서 — 19(CmdWait) 는 판정 전
want = bays(ismember(truth, tgt, 'rows'));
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
for k = 1:min(3, numel(ob))
    s = ob(k):oe(k);
    a = unwrap(atan2(y(s) - bp(k,2), x(s) - bp(k,1)));
    turn = (a(end) - a(1))*180/pi;
    good = sign(turn) == want(k) && abs(turn) >= 360;
    fprintf('  A5 %s  읽은 색 %d (정답 %d)  %+5.0f°  최소거리 %.1f m  %s\n', bn{k}, D(s(1), 27), code(k), ...
            turn, min(hypot(x(s) - bp(k,1), y(s) - bp(k,2))), tf(good && D(s(1), 27) == code(k)));
end

%% A6 장애물 — 경계선 · 장애물까지의 최소 거리
av = sm == 16 | sm == 17;
zone = av & y < -30 & y > -70;
viol = any(x(zone) > -8 | x(zone) < -46);
cl = arrayfun(@clearance, x(av), y(av));
fprintf('  A6 경계선 안 (북 %.1f ~ %.1f)  %s\n', min(x(zone)), max(x(zone)), tf(~viol));
fprintf('  A6 선체 중심~장애물 최소 %.2f m (선체 반폭 1.23 + 여유 0.6 = 1.83 넘어야 함)  %s\n', ...
        min(cl), tf(min(cl) > 1.83));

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
%  선체 중심에서 가장 가까운 장애물 표면까지 [m] (월드 좌표 — FakePercep 와 같은 표)
C = [-11 -34 .9; -43 -44 .9; -11 -54 .9; -43 -64 .9; -26 -31.8 .9; -40 -31.8 .9; -44.8 -49 .9; ...
     -10.2 -59 .9; -14 -67.5 .9; -8.6 -39 .7; -45.4 -59 .7; -8.6 -67 .7; ...
     -10 -30 .75; -20 -30 .75; -34 -70 .75; -44 -70 .75];
W = [-34 -33.5 91.2; -44 -20.5 88.6; -54 -33.5 91.6; -64 -20.5 88.8];
c = min(hypot(x - C(:,1), y - C(:,2)) - C(:,3));
for j = 1:4
    a = W(j,3)*pi/180;  un = sin(a);  ue = cos(a);
    s = (x - W(j,2))*un + (y - W(j,1))*ue;               % 길이 방향 좌표
    sc = min(max(s, -11), 11);
    d = hypot(x - (W(j,2) + sc*un), y - (W(j,1) + sc*ue)) - 0.45;
    df = min(hypot(x - (W(j,2) + [-11 11]*un), y - (W(j,1) + [-11 11]*ue))) - 0.9;
    c = min([c, d, df]);
end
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

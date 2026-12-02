function S = exp_score(D, P, C)
%EXP_SCORE  한 회차를 요구조건 4 장 배점으로 채점하고, 구간별 시간 · 성공과 비교용 지표를 모음
%
%   S = exp_score(D, P, C)
%     D  log_tp (valid 행만) — 열은 TP_auto_check 와 같음 (13 · 14 참값 위치로 채점)
%     P  회차 설정 struct : method(1·2·3) · bay([색 모양]) · buoy(0 · 1 · 2 · 4) · search_mode
%     C  exp_collision 결과
%   자동 채점 70 점 = A 40 + B 20 + C1 6 + D4~D7 성능 4
%   구조 점수 20 점(C2 5 · C3 3 · D1~D3 8 · D4~D7 실시간 4)은 회차마다 같아서 따로 둠. E(10)는 회차 무관 N/A
%   두 기준
%     원본 — 요구조건 글자 그대로 (A5 · B2 는 부표 셋, C1 은 Wait 부터 고정 순서). TP_auto_check 와 같은 판정
%     방식 — 방식에 맞지 않는 항목은 N/A : ③(탐색 방식 1)은 A5 · B2 대신 '지정 부표 1 회전 + 방향', C1 순서는 지정 색에 맞춘 사슬,
%            맨 앞 Wait 은 기록에서 빠질 수 있어(센서 준비 순간 Gate 로 넘어감 — 로그는 valid 뒤부터) 있어도 없어도 맞음
B = @(v) evalin('base', v);
t = D(:, 16);  n = D(:, 13);  e = D(:, 14);  psi = D(:, 3);  u = D(:, 4);  v = D(:, 5);  U = hypot(u, v);
sm = round(D(:, 17));  T0 = t(1);
S.T_total = t(end) - T0;  S.finished = sm(end) == 18;  S.last_state = sm(end);
S.path_len = sum(hypot(diff(n), diff(e)));

%% 구간별 시간 (그 구간에 처음 들어간 때 → 다음 구간에 처음 들어간 때)
G = {'GATE', 1; 'WP1', [2 3 19]; 'DOCK', 4:10; 'SEARCH', 11:13; 'WP2', [14 15]; 'OBST', [16 17]};
ent = nan(1, 7);
for g = 1:6, k = find(ismember(sm, G{g, 2}), 1); if ~isempty(k), ent(g) = t(k); end, end
k = find(sm == 18, 1); if ~isempty(k), ent(7) = t(k); end
for g = 1:6
    nx = ent(g+1:end);  nx = nx(~isnan(nx));
    if isnan(ent(g)), S.seg_time.(G{g,1}) = NaN;
    elseif isempty(nx), S.seg_time.(G{g,1}) = t(end) - ent(g);       % 끝나지 않은 구간 — 기록 끝까지
    else, S.seg_time.(G{g,1}) = nx(1) - ent(g); end
end

%% A1 게이트
gate = B('gate_pts');  S.gate_off = nan(1, 6);  i0 = 1;
for g = 1:6
    j = find(n(i0:end-1) < gate(g,1) & n(i0+1:end) >= gate(g,1), 1) + i0 - 1;
    if isempty(j), break; end
    S.gate_off(g) = e(j) - gate(g,2);  i0 = j + 1;
end
gp = abs(S.gate_off) <= 4.5 - 1.23;  S.A1 = sum(gp);  S.ok.GATE = S.A1 == 6;

%% A2 · A3 위치유지 — 링 진입 2 + 5 초 유지 2
wp = [10 0; -14 -20];
for k = 1:2
    d = hypot(n - wp(k,1), e - wp(k,2));
    hold_s = longest(d <= 5 & U <= 0.1, t);
    sc = 2*any(d <= 5) + 2*(hold_s >= 5);
    S.(sprintf('A%d', k+1)) = sc;  S.hold_s(k) = hold_s;
end
S.ok.WP1 = S.A2 == 4;  S.ok.WP2 = S.A3 == 4;

%% A4 · B3 도킹
truth = [1 1; 2 2; 3 3];  bays = B('dock_bays');
want = bays(ismember(truth, P.bay, 'rows'));
k = find(sm >= 6 & sm <= 10, 1);
S.dock_e = NaN;  S.dock_select_ok = false;  S.A4 = 0;  S.B3 = 0;  S.dock_hold_s = 0;
S.dock_pos_err = NaN;  S.dock_hdg_err = NaN;  S.B3_items = [NaN NaN NaN];
if ~isempty(k)
    S.dock_e = D(k, 24);  S.dock_select_ok = abs(S.dock_e - want) < 0.1;
    inbay = n > 22.5 + 1.23 & abs(e - want) < 4 - 2.45;       % 정답 베이 안 (선체가 칸막이 안쪽)
    S.dock_hold_s = longest(inbay & U <= 0.1, t);
    S.A4 = 4*S.dock_select_ok + 4*(S.dock_hold_s >= 2);
    cr = sm == 8 | sm == 9;
    if any(cr)
        eh = abs(wrapd(psi(cr)*180/pi + 90));
        it = [max(eh) <= 5, max(abs(u(cr))) <= 0.25, longest(abs(v) > 0.3 & cr, t) >= 2];
        S.B3_items = [max(eh), max(abs(u(cr))), longest(abs(v) > 0.3 & cr, t)];
        S.B3 = 2*sum(it);
    end
    h = sm == 8 & U <= 0.1;                                    % 접안 정지(DockIn) 동안의 위치 · 선수각 오차
    if any(h)
        S.dock_pos_err = mean(hypot(n(h) - B('dock_N1'), e(h) - want));
        S.dock_hdg_err = mean(abs(wrapd(psi(h)*180/pi + 90)));
    end
end
S.ok.DOCK = S.A4 == 8;

%% A5 탐색 — 선회 구간마다 가장 가까운 부표
bp = B('buoy_pts');  code = [1 2 4];  wdir = [1 1 -1];  R0 = B('orbit_R');
ob = find(diff([0; sm == 13; 0]) == 1);  oe = find(diff([0; sm == 13; 0]) == -1) - 1;
S.orbit = struct('buoy', {}, 'turn', {}, 'read', {}, 'rev_ok', {}, 'dir_ok', {}, 'r_mean', {}, 'r_rms_err', {}, 'dmin', {});
for i = 1:numel(ob)
    s = ob(i):oe(i);
    [~, k] = min(hypot(mean(n(s)) - bp(:,1), mean(e(s)) - bp(:,2)));
    a = unwrap(atan2(e(s) - bp(k,2), n(s) - bp(k,1)));
    turn = (a(end) - a(1))*180/pi;  r = hypot(n(s) - bp(k,1), e(s) - bp(k,2));
    S.orbit(end+1) = struct('buoy', code(k), 'turn', turn, 'read', D(s(1), 27), 'rev_ok', abs(turn) >= 360, ...
                            'dir_ok', sign(turn) == wdir(k) && abs(turn) >= 360, 'r_mean', mean(r), ...
                            'r_rms_err', sqrt(mean((r - R0).^2)), 'dmin', min(r));
end
pc = zeros(1, 3);
for k = 1:3
    o = S.orbit([S.orbit.buoy] == code(k));
    if ~isempty(o), pc(k) = 2*any([o.rev_ok]) + any([o.dir_ok]); end
end
S.A5_orig = sum(pc);  S.B2_orig = 4*all(pc == 3);
if P.search_mode > 0.5                                         % ③ — 지정 부표 하나
    kt = find(code == P.buoy);
    others = setdiff(code, P.buoy);
    hit = S.orbit([S.orbit.buoy] == P.buoy);
    wrong = any(ismember([S.orbit.buoy], others));
    S.target_ok = ~isempty(hit) && any([hit.rev_ok]) && any([hit.dir_ok]) && ~wrong;
    S.target_pts = pc(kt);  S.target_wrong_orbit = wrong;
    S.ok.SEARCH = S.target_ok;
else
    S.target_ok = NaN;  S.target_pts = NaN;  S.target_wrong_orbit = NaN;
    S.ok.SEARCH = S.A5_orig == 9;
end

%% A6 장애물 — 경계선 · 접촉
av = sm == 16 | sm == 17;
zone = av & e < -30 & e > -70;
S.boundary_violation = any(n(zone) > -8 | n(zone) < -46);
ev = C.events;
obsName = @(s) ~isempty(regexp(s, '^(barrier|dome|pillar|obs_gate|goal_gate)', 'once'));
isObs = arrayfun(@(q) obsName(q.obj), ev);
lv = {ev.level};
S.obs_contacts = sum(isObs & strcmp(lv, 'contact'));
S.obs_danger = sum(isObs & strcmp(lv, 'danger'));
S.obs_caution = sum(isObs & strcmp(lv, 'caution'));
if any(av)
    S.obs_min_clear = min(C.clr(av));
    ia = find(av);  c0 = inf;
    for i = ia', [~, ~, c] = TP_auto_obstacles(n(i), e(i)); c0 = min(c0, c); end
    S.obs_center_min = c0;                                     % 요구조건 A6 식 (선체 중심 ~ 장애물, 1.83 m 넘어야 함)
else, S.obs_min_clear = NaN; S.obs_center_min = NaN; end
S.A6 = 0;
if any(av) && ~S.boundary_violation, S.A6 = max(0, 9 - 3*S.obs_contacts); end
S.ok.OBST = any(sm == 17) && S.obs_contacts == 0 && ~S.boundary_violation;
S.ok.GOAL = S.finished;
S.contacts_all = C.n_contact;  S.danger_all = C.n_danger;  S.caution_all = C.n_caution;  S.min_clear_all = C.min_clear;

%% C1 상태 전이 순서
seq = sm([true; diff(sm) ~= 0]).';
S.seq = seq;
base = [1 2 3 4:10];
orig = [0 base repmat([11 12 13], 1, 3) 14 15 16 17 18];
S.C1_orig = 3 + 3*isequal(seq, orig);
if P.search_mode > 0.5
    k = find(code == P.buoy);
    srch = [repmat([11 12], 1, k - 1) 11 12 13];
else
    srch = repmat([11 12 13], 1, 3);
end
want_seq = [base srch 14 15 16 17 18];
s2 = seq;  if ~isempty(s2) && s2(1) == 0, s2 = s2(2:end); end
S.C1_method = 3 + 3*isequal(s2, want_seq);
S.wait_missing = isempty(seq) || seq(1) ~= 0;

%% B1 · B4
segs = {'GATE', 'WP1', 'DOCK', 'SEARCH', 'WP2', 'OBST', 'GOAL'};
S.mission_ok = all(cellfun(@(f) logical(S.ok.(f)), segs));
okOrig = S.mission_ok;  if P.search_mode > 0.5, okOrig = okOrig && S.A5_orig == 9; end
S.B1_orig = 8*okOrig;  S.B1_method = 8*S.mission_ok;
S.B4 = S.finished*(2*(S.T_total <= 450) + 1*(S.T_total > 450 && S.T_total <= 900));

%% D4 ~ D7 성능 (TP_auto_check 와 같은 계산)
pas = D(:, 23) == 0 | D(:, 23) == 3;
ep = wrapd((D(:, 18) - psi)*180/pi);
pcu = unwrap(D(:, 18));
ss = pas & (movmax(pcu, [40 0]) - movmin(pcu, [40 0]) < 2*pi/180);
S.D4_rms = rms(ep(ss));  S.D5_rms = rms(D(sm < 18, 19) - u(sm < 18));
cr = sm == 8 | sm == 9;  S.D6_rms = NaN;  if any(cr), S.D6_rms = rms(D(cr, 20) - v(cr)); end
hw = false(size(t));
for k = [3 15]
    s = sm == k;  hw = hw | (s & cummax(s & hypot(D(:,21) - n, D(:,22) - e) < 1.0));
end
S.D7_rms = [rms(D(hw, 21) - n(hw)), rms(D(hw, 22) - e(hw))];
S.Dpts = [S.D4_rms <= 5, S.D5_rms <= 0.2, S.D6_rms <= 0.15, all(S.D7_rms <= 1.0)];

%% 주행 안정성 · 지도 의존도
S.u_mean = mean(u(sm >= 1 & sm < 18));  S.r_rms = rms(D(sm >= 1 & sm < 18, 6))*180/pi;
S.r_max = max(abs(D(sm >= 1 & sm < 18, 6)))*180/pi;
gs = sm == 1;  S.gate_cam_pct = NaN;
if any(gs) && P.gate_mode == 2
    camp = arrayfun(@(i) min(hypot(D(i,21) - gate(:,1), D(i,22) - gate(:,2))) > 0.01, find(gs));
    S.gate_cam_pct = 100*mean(camp);
end
S.vfh_active_pct = NaN;  if any(av), S.vfh_active_pct = 100*mean(abs(D(av, 28)) > 1); end

%% 점수 합
S.auto_orig = S.A1 + S.A2 + S.A3 + S.A4 + S.A5_orig + S.A6 + S.B1_orig + S.B2_orig + S.B3 + S.B4 + S.C1_orig + sum(S.Dpts);
if P.search_mode > 0.5                                         % ③ : A5 · B2 N/A → 지정 부표 3 점 대신 넣지 않고 만점에서 뺌
    S.auto_method = S.A1 + S.A2 + S.A3 + S.A4 + S.A6 + S.B1_method + S.B3 + S.B4 + S.C1_method + sum(S.Dpts);
    S.auto_method_max = 70 - 9 - 4;
else
    S.auto_method = S.A1 + S.A2 + S.A3 + S.A4 + S.A5_orig + S.A6 + S.B1_method + S.B2_orig + S.B3 + S.B4 + S.C1_method + sum(S.Dpts);
    S.auto_method_max = 70;
end
S.fixed = 20;                                                  % C2 5 · C3 3 · D1~D3 8 · D4~D7 실시간 4 (구현 고정)
S.mission_score_s = S.T_total + 30*C.n_contact;                % 규정 임무점수 = 완료 시간 + 접촉 1 회당 30 초
end

% =====================================================================
function best = longest(m, t)
best = 0;  s = NaN;
for i = 1:numel(m)
    if m(i), if isnan(s), s = t(i); end, best = max(best, t(i) - s); else, s = NaN; end
end
end
function a = wrapd(a), a = mod(a + 180, 360) - 180; end

function out = TP_auto_gcs(v, mdl)
%TP_AUTO_GCS  자율주행 GCS — 위성지도 항적 · 선수 방향 · Stateflow 상태 · 지령 대비 실제 그래프 넷
%
%   모델의 GCS/GcsFcn 블록이 제어 주기마다 부름     TP_auto_gcs(v)
%   InitFcn 이 실행 전에 창을 세움                    TP_auto_gcs('init', 모델이름)
%   기록을 돌려받음                                   S = TP_auto_gcs('result')
%   그림 핸들                                         f = TP_auto_gcs()
%
%   v 의 순서 (build_tp_auto.m 의 gcsTags 와 같음 — 순서가 곧 계약)
%     1 x_n  2 y_n  3 psi  4 u  5 v  6 r  7 FL  8 FR  9 FB  10 X  11 Y  12 N
%     13 x_true  14 y_true  15 valid  16 t
%     17 sf_mode  18 psi_cmd  19 u_cmd  20 v_cmd  21 x_cmd  22 y_cmd  23 gmode
%     24 dock_e  25 odir  26 turns  27 bcol  28 oa  29·30 tgt (도킹 표식 [색 모양] — 명령을 받으면 바뀜)
%
%   요구조건 4-D 에 맞춘 화면
%     D1 위성지도 위 GPS 항적        D2 선체 모양 + 선수 방향선
%     D3 현재 모드 = Stateflow 상태 이름 (sf_names 표)
%     D4 psi_cmd vs psi   D5 u_cmd vs u   D6 v_cmd vs v   D7 x·y 지령 vs 실제 — 주행 중에 그림
%   **모니터링 전용** — 버튼·클릭으로 배에 명령을 보내는 기능은 넣지 않음 (규정 4.2(12))
persistent G
if nargin == 0
    out = [];
    if ~isempty(G) && isvalid(G.fig), out = G.fig; end
    return
end
if ischar(v) || isstring(v)
    switch char(v)
        case 'init',   G = build(char(mdl));  if nargout, out = G.fig; end
        case 'result', out = result(G);
    end
    return
end
if nargout, out = 1; end
v = double(v(:)).';
if isempty(G), return; end
if v(15) < 0.5, return; end
t = v(16);

G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 5000, 1) = 0; end
G.D(G.n, 1:numel(v)) = v;

%  위치유지 판정 (요구조건 3-2 절) — 반경 5 m · 0.1 m/s 이하가 5 초 이어지면 성공
dt = t - G.tPrev;   G.tPrev = t;
U = hypot(v(4), v(5));
for k = 1:2
    d = hypot(v(1) - G.wp(k, 1), v(2) - G.wp(k, 2));
    G.dist(k) = d;
    if d <= 5 && U <= 0.1, G.hold(k) = G.hold(k) + max(dt, 0); else, G.hold(k) = 0; end
    if G.hold(k) >= 5 && isnan(G.done(k)), G.done(k) = t; end
end
%  상태 전이 기록 (C1)
m = round(v(17));
%  게이트 구간 — 지금 목표가 카메라 값인지 지도 값인지 (모델 신호를 늘리지 않고 v 로 거꾸로 판정)
if m == 1, G = gate_src(G, v); end
%  장애물 구간 — 선체 중심 ~ 가장 가까운 장애물 표면 (A6 : 1.83 m 넘어야 함)
if m == 16 || m == 17
    [~, ~, G.obsNow, hc] = TP_auto_obstacles(v(1), v(2), v(3));
    G.obsMin = min(G.obsMin, G.obsNow);  G.hullMin = min(G.hullMin, hc);
end
if m ~= G.lastMode
    G.trans(end + 1, :) = [t, m];   G.lastMode = m;
end

if ~G.on || t - G.tDraw < G.every, return; end
G.tDraw = t;
draw(G, v, t);
drawnow limitrate
end

% =====================================================================
function G = build(mdl)
B = @(nm, def) base_or(nm, def);
G.mdl = mdl;
G.on    = logical(B('animate', 1));
G.lat0  = B('lat0_tp', 35.1862095);   G.lon0 = B('lon0_tp', 128.5665903);
G.every = B('animate_every', 0.5);    G.win  = B('gcs_window', 120);
G.scale = B('boat_scale', 3.0);
view    = B('gcs_view', [-105 50 -130 45]);
G.names = B('sf_names', {});          G.desc = B('sf_desc', {});
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.D = zeros(20000, 30);  G.n = 0;  G.tPrev = 0;  G.tDraw = -inf;
G.wp = [10 0; -14 -20];  G.hold = [0 0];  G.done = [NaN NaN];  G.dist = [NaN NaN];
G.trans = zeros(0, 2);   G.lastMode = -1;
%  게이트 방식 표시 — InitFcn 이 설정판 값을 base 에 씌운 뒤에 init 이 불리므로 여기서 읽으면 이번 실행 값
G.gm = round(B('gate_mode', 0));   G.gacc = B('gate_acc', 2.0);
G.gpts = B('gate_pts', zeros(0, 2));
pg = B('prm_g', [0; 3.5]);   G.Delta = pg(2);
G.gk = 0;  G.gp0 = [NaN NaN];  G.gp1 = [NaN NaN];          % 지금 게이트 번호 · LOS 선분 (차트의 p0 · p1 을 따라 만듦)
G.gN = 0;  G.gC = 0;  G.gNow = '';                         % 게이트 구간 표본 수 · 그중 카메라 사용 수 · 지금 판정
G.obsNow = NaN;  G.obsMin = inf;  G.hullMin = inf;          % 장애물 여유 [m] : 선체 중심 지금 · 최소 , 선체 가장자리 최소 (0 이하 = 닿음)
if ~G.on, G.fig = []; return; end

delete(findall(0, 'Type', 'figure', 'Tag', 'TP_auto_gcs'));
scr = get(0, 'ScreenSize');
w = min(1500, scr(3) - 60);   h = min(880, scr(4) - 120);
G.fig = figure('Name', '해양누리공원 GCS — 자율주행 (모니터링 전용)', 'NumberTitle', 'off', ...
               'Tag', 'TP_auto_gcs', 'Color', 'w', 'Position', [scr(3) - w - 20, 60, w, h]);
go = B('gcs_outer', []);                          % 녹화용 — base 에 gcs_outer = [x y 폭 높이] (OuterPosition, 픽셀) 를 두면 그 자리 · 크기로 엶
if numel(go) == 4, set(G.fig, 'Units', 'pixels', 'OuterPosition', go); end

% --- 위성지도 ---
G.gx = geoaxes(G.fig, 'Position', [0.06 0.30 0.45 0.65]);
for b = {B('basemap_name', 'satellite'), 'satellite', 'topographic', 'none'}
    try, geobasemap(G.gx, b{1}); drawnow; break; catch, end
end
hold(G.gx, 'on');
[la, lo] = ll(G, view(1:2), view(3:4));
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';   G.gx.LongitudeLabel.String = '';
%  코스 — 게이트 · 위치유지 링 · 도크 · 탐색 부표 · 장애물 경계
gp = B('gate_pts', zeros(0, 2));
for k = 1:size(gp, 1)
    [a1, o1] = ll(G, gp(k, 1)*[1 1], gp(k, 2) + [-4.5 4.5]);
    geoplot(G.gx, a1, o1, '-', 'Color', [1 1 1 0.6]);
    geoplot(G.gx, a1(2), o1(2), 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'r', 'Color', 'r');
    geoplot(G.gx, a1(1), o1(1), 'o', 'MarkerSize', 4, 'MarkerFaceColor', 'g', 'Color', 'g');
end
th = linspace(0, 2*pi, 73);
for k = 1:2
    [a1, o1] = ll(G, G.wp(k, 1) + 5*cos(th), G.wp(k, 2) + 5*sin(th));
    G.hRing(k) = geoplot(G.gx, a1, o1, '-', 'Color', [1 0.6 0.15], 'LineWidth', 1.6);
end
[a1, o1] = ll(G, [22.5 29.8 29.8 22.5], [-13.2 -13.2 13.2 13.2]);
geoplot(G.gx, a1, o1, '-', 'Color', [0.3 0.6 1], 'LineWidth', 2);
bp = B('buoy_pts', zeros(0, 2));  bc = [1 0.2 0.2; 0.2 0.9 0.3; 1 0.9 0.1];
for k = 1:size(bp, 1)
    [a1, o1] = ll(G, bp(k, 1), bp(k, 2));
    geoplot(G.gx, a1, o1, 'o', 'MarkerSize', 7, 'MarkerFaceColor', bc(k, :), 'Color', 'k');
end
[a1, o1] = ll(G, [-8 -8 -46 -46 -8], [-30 -70 -70 -30 -30]);
geoplot(G.gx, a1, o1, '--', 'Color', [1 0.25 0.25], 'LineWidth', 1.2);
%  장애물 — 돔 · 기둥 · 입구/종료 게이트 부표 (원), 차단벽 (굵은 노랑 + 끝 펜더)  — 표는 TP_auto_obstacles
[OC, OW] = TP_auto_obstacles();
for k = 1:size(OC, 1)
    [a1, o1] = ll(G, OC(k, 1) + OC(k, 3)*cos(th), OC(k, 2) + OC(k, 3)*sin(th));
    geoplot(G.gx, a1, o1, '-', 'Color', [1 1 1], 'LineWidth', 2.2);
end
for k = 1:size(OW, 1)
    a = OW(k, 3)*pi/180;
    [a1, o1] = ll(G, OW(k, 2) + [-11 11]*sin(a), OW(k, 1) + [-11 11]*cos(a));
    geoplot(G.gx, a1, o1, '-', 'Color', [1 0.85 0.1], 'LineWidth', 3.5);
    for e = [-11 11]
        [a2, o2] = ll(G, OW(k, 2) + e*sin(a) + 0.9*cos(th), OW(k, 1) + e*cos(a) + 0.9*sin(th));
        geoplot(G.gx, a2, o2, '-', 'Color', [1 0.85 0.1], 'LineWidth', 1.5);
    end
end
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 0.9 0.1], 'LineWidth', 2.0);
G.hTgt   = geoplot(G.gx, NaN, NaN, 'p', 'MarkerSize', 13, 'MarkerFaceColor', 'm', 'Color', 'w');
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.1 0.95 1], 'LineWidth', 2.2);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1 0.2 0.2], 'LineWidth', 2.0);
title(G.gx, '노랑 항적 · 하늘색 선체 · 빨강 선수 방향 · 자홍 별 = 지금 목표점', 'FontName', 'Malgun Gothic');
G.skip = B('dock_skip', 0) > 0.5;

% --- 오른쪽 그래프 넷 : 지령(점선) vs 실제(실선) ---
ttl = {'D4 선수각 [deg] — \psi_{cmd} (점선) vs \psi   (wrap ±180°)', 'D5 전진속도 u [m/s] — u_{cmd} vs u', ...
       'D6 횡속도 v [m/s] — v_{cmd} vs v', 'D7 위치 [m] — 북 x · 동 y,  지령 vs 실제'};
yb = [0.775 0.545 0.315 0.075];
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [0.585 yb(k) 0.385 0.17]); %#ok<LAXES>
    hold(G.ax(k), 'on');  grid(G.ax(k), 'on');  box(G.ax(k), 'on');
    title(G.ax(k), ttl{k}, 'FontSize', 10);
end
xlabel(G.ax(4), '시간 [s]');
G.hPc = plot(G.ax(1), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.2);
G.hP  = plot(G.ax(1), NaN, NaN, '-',  'Color', [0.86 0.08 0.08], 'LineWidth', 1.4);
G.hUc = plot(G.ax(2), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.2);
G.hU  = plot(G.ax(2), NaN, NaN, '-',  'Color', [0.86 0.08 0.08], 'LineWidth', 1.4);
G.hVc = plot(G.ax(3), NaN, NaN, '--', 'Color', [0.1 0.1 0.1], 'LineWidth', 1.2);
G.hV  = plot(G.ax(3), NaN, NaN, '-',  'Color', [0.09 0.64 0.29], 'LineWidth', 1.4);
G.hXc = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.11 0.31 0.85], 'LineWidth', 1.1);
G.hX  = plot(G.ax(4), NaN, NaN, '-',  'Color', [0.11 0.31 0.85], 'LineWidth', 1.5);
G.hYc = plot(G.ax(4), NaN, NaN, '--', 'Color', [0.05 0.58 0.53], 'LineWidth', 1.1);
G.hY  = plot(G.ax(4), NaN, NaN, '-',  'Color', [0.05 0.58 0.53], 'LineWidth', 1.5);
legend(G.ax(1), [G.hPc G.hP], {'\psi_{cmd} 지령', '\psi 실제'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(2), [G.hUc G.hU], {'u_{cmd} 지령', 'u 실제'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(3), [G.hVc G.hV], {'v_{cmd} 지령', 'v 실제'}, 'Location', 'northwest', 'FontSize', 8);
legend(G.ax(4), {'x_{cmd}', 'x 북', 'y_{cmd}', 'y 동'}, 'Location', 'northwest', 'FontSize', 8);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);

% --- 아래 왼쪽 : 상태판 ---
axT = axes('Parent', G.fig, 'Position', [0.02 0.012 0.50 0.24], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00]);
G.mode = text(axT, 0.02, 0.92, '모드 — 대기', 'FontSize', 15, 'FontWeight', 'bold', ...
              'Color', [0.55 0.10 0.55], 'Interpreter', 'none', 'VerticalAlignment', 'top');
G.txt  = text(axT, 0.02, 0.62, '', 'FontSize', 10, 'Interpreter', 'none', 'VerticalAlignment', 'top');
drawnow
end

% =====================================================================
function draw(G, v, t)
D = G.D(1:G.n, :);
[la, lo] = ll(G, D(:, 1), D(:, 2));               % D 의 열 = v 의 순서 (16 열이 시각)
set(G.hTrail, 'LatitudeData', la, 'LongitudeData', lo);
L = 2.45*G.scale;  Bh = 1.23*G.scale;
bx = L*[-1 -1 0.45 1 0.45 -1];  by = Bh*[1 -1 -1 0 1 1];
c = cos(v(3));  s = sin(v(3));
[a1, o1] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', a1, 'LongitudeData', o1);
[a1, o1] = ll(G, v(1) + [0 2.4*L]*c, v(2) + [0 2.4*L]*s);
set(G.hHead, 'LatitudeData', a1, 'LongitudeData', o1);
[a1, o1] = ll(G, v(21), v(22));                  % 21 x_cmd · 22 y_cmd
set(G.hTgt, 'LatitudeData', a1, 'LongitudeData', o1);
for k = 1:2
    if ~isnan(G.done(k)), set(G.hRing(k), 'Color', [0.2 0.9 0.3], 'LineWidth', 2.6); end
end

i0 = find(D(:, 16) >= t - G.win, 1);  if isempty(i0), i0 = 1; end
E = D(i0:end, :);  T = E(:, 16);
pc = wrapd(E(:, 18));  pa = wrapd(E(:, 3));
pc([false; abs(diff(pc)) > 180]) = NaN;  pa([false; abs(diff(pa)) > 180]) = NaN;   % ±180 건너뛰는 곳은 끊음
set(G.hPc, 'XData', T, 'YData', pc);         set(G.hP, 'XData', T, 'YData', pa);
set(G.hUc, 'XData', T, 'YData', E(:, 19));   set(G.hU, 'XData', T, 'YData', E(:, 4));
set(G.hVc, 'XData', T, 'YData', E(:, 20));   set(G.hV, 'XData', T, 'YData', E(:, 5));
set(G.hXc, 'XData', T, 'YData', E(:, 21));   set(G.hX, 'XData', T, 'YData', E(:, 1));
set(G.hYc, 'XData', T, 'YData', E(:, 22));   set(G.hY, 'XData', T, 'YData', E(:, 2));
te = 20*ceil(max(t, 1)/20);
xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [4 19]), 0.5);  pad_y(G.ax(3), E(:, [5 20]), 0.5);
pad_y(G.ax(4), E(:, [1 2 21 22]), 20);

m = round(v(17));
nm = '?';  ds = '';
if m + 1 >= 1 && m + 1 <= numel(G.names), nm = G.names{m + 1}; end
if m + 1 >= 1 && m + 1 <= numel(G.desc),  ds = G.desc{m + 1}; end
set(G.mode, 'String', sprintf('모드 %d  %s — %s', m, nm, ds));
cname = {'빨강', '초록', '파랑', '노랑', '주황'};
bc = '—';  if v(27) >= 1 && v(27) <= 5, bc = cname{v(27)}; end
dn = {'서(파랑 네모)', '가운데(초록 원)', '동(빨강 삼각)', '건너뜀'};  [~, j] = min(abs([-8.6 0 8.6] - v(24)));
if G.skip, j = 4; end
ws = cell(1, 2);
for k = 1:2
    if ~isnan(G.done(k)), ws{k} = sprintf('WP%d 성공 (t=%.0f s)', k, G.done(k));
    elseif G.dist(k) <= 5, ws{k} = sprintf('WP%d 링 안 %.1f/5 s', k, G.hold(k));
    else, ws{k} = sprintf('WP%d %.1f m', k, G.dist(k)); end
end
[lat, lon] = ll(G, v(1), v(2));
gmn = {'0 지도', '1 카메라 방위', '2 카메라+라이다'};
gl = sprintf('게이트 방식 %s', gmn{min(max(G.gm, 0), 2) + 1});
if m == 1 && ~isempty(G.gNow)
    gl = sprintf('%s  →  %s', gl, G.gNow);
end
if G.gN > 0 && G.gm > 0
    gl = sprintf('%s   · 카메라 사용 %.0f%%', gl, 100*G.gC/G.gN);
end
set(G.txt, 'String', { ...
    gl, ...
    sprintf('t = %.1f s    위도 %.7f°  경도 %.7f°    북 %+7.2f  동 %+7.2f m', t, lat, lon, v(1), v(2)), ...
    sprintf('선수각 %+6.1f° (지령 %+6.1f°)    u %+5.2f (%+5.2f)   v %+5.2f (%+5.2f) m/s', ...
            wrapd(v(3)), wrapd(v(18)), v(4), v(19), v(5), v(20)), ...
    sprintf('추력  좌 %+4.0f  우 %+4.0f  선수 %+4.0f N     회피 수정 %+5.1f°', v(7), v(8), v(9), v(28)), ...
    sprintf('도킹 표식 : %s%s     고른 베이 : %s     읽은 부표 색 : %s  →  %s  (%.2f 바퀴)', ...
            tgt_name(v), ifelse(m == 19, '  (명령 대기 중 — WSL: bash cmd.sh 색 모양)', ''), ...
            dn{j}, bc, ifelse(v(25) > 0, '우현선회', '좌현선회'), v(26)), ...
    [ws{1} '     ' ws{2} obs_line(G)]});
end

% =====================================================================
function G = gate_src(G, v)
%  Gate 상태에서 이번 목표의 출처를 판정 (차트 · Guidance 와 같은 규칙을 v 로 되짚음)
%    방식 2 : 자홍 별(x_cmd, y_cmd) 이 지도 게이트 가운데와 다르면 카메라 + 라이다 값
%    방식 1 : 선수각 지령이 지도 LOS 선수각과 다르면 카메라 통과 방위 (Guidance 32–34 행)
if isempty(G.gpts), return; end
p1 = v(21:22);
[~, k] = min(hypot(G.gpts(:, 1) - p1(1), G.gpts(:, 2) - p1(2)));
if G.gk == 0
    G.gp0 = v(1:2);                                  % Wait → Gate : p0 = 그때 위치
elseif k ~= G.gk
    G.gp0 = G.gp1;                                   % 게이트 넘어감 : p0 = 직전 p1
end
G.gk = k;  G.gp1 = p1;
dmap = hypot(p1(1) - G.gpts(k, 1), p1(2) - G.gpts(k, 2));
cam = false;
switch G.gm
    case 2
        cam = dmap > 0.01;
        if cam, G.gNow = sprintf('게이트 %d 목표 = 카메라 (지도와 %.1f m)', k, dmap);
        else,   G.gNow = sprintf('게이트 %d 목표 = 지도', k); end
    case 1
        ap = atan2(p1(2) - G.gp0(2), p1(1) - G.gp0(1));
        ye = -(v(1) - G.gp0(1))*sin(ap) + (v(2) - G.gp0(2))*cos(ap);
        dpsi = wrapd(v(18) - (ap - atan(ye/G.Delta)));
        cam = abs(dpsi) > 0.2;
        if cam, G.gNow = sprintf('게이트 %d 선수각 = 카메라 (%+.0f°)', k, dpsi);
        else,   G.gNow = sprintf('게이트 %d 선수각 = 지도 LOS', k); end
    otherwise
        G.gNow = sprintf('게이트 %d 지도 좌표', k);
end
G.gN = G.gN + 1;  G.gC = G.gC + cam;
end

function s = obs_line(G)
%  장애물 여유 — 장애물 구간에 들어간 뒤부터 보임
s = '';
if isfinite(G.obsMin)
    s = sprintf('     장애물 여유 중심 %.1f · 최소 %.2f m (1.83↑%s) · 선체 가장자리 최소 %.2f m%s', G.obsNow, G.obsMin, ifelse(G.obsMin > 1.83, '', ' 못 넘음'), G.hullMin, ifelse(G.hullMin > 0, '', ' 닿음'));
end
end

function S = result(G)
S = struct('n', 0);
if isempty(G) || G.n == 0, return; end
D = G.D(1:G.n, :);
S.n = G.n;  S.D = D;  S.t = D(:, 16);
S.x_n = D(:, 1);  S.y_n = D(:, 2);  S.x_true = D(:, 13);  S.y_true = D(:, 14);
S.path = sum(hypot(diff(S.x_true), diff(S.y_true)));
S.hold_done = G.done;  S.trans = G.trans;
S.obs_min = G.obsMin;  S.hull_min = G.hullMin;              % 장애물 최소 여유 [m] : 선체 중심 (A6) · 선체 가장자리
S.gate_mode = G.gm;  S.gate_cam_pct = 100*G.gC/max(G.gN, 1);   % 게이트 구간 중 카메라 값을 쓴 비율 [%]
end

function [lat, lon] = ll(G, x, y)
lat = G.lat0 + x*G.dLat;   lon = G.lon0 + y*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a = 6378137.0;  f = 1/298.257223563;  e2 = f*(2 - f);
W = 1 - e2*sind(lat0)^2;
dLat = rad2deg(1/(a*(1 - e2)/W^1.5));
dLon = rad2deg(1/(a/sqrt(W)*cosd(lat0)));
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end

function a = wrapd(a), a = atan2(sin(a), cos(a))*180/pi; end
function s = ifelse(c, a, b), if c, s = a; else, s = b; end, end

function pad_y(ax, D, step)
%  y 축 = 지금 화면(x 범위) 안에 그려진 모든 선의 최솟값 ~ 최댓값 + 위아래 여유 10 % (최소 step/2) — 선이 잘리지 않게
%  D 는 예비 (선이 아직 없을 때)
xl = get(ax, 'XLim');  v = [];
for h = findobj(ax, 'Type', 'line')'
    x = get(h, 'XData');  y = get(h, 'YData');
    v = [v, y(x >= xl(1) & x <= xl(2))]; %#ok<AGROW>
end
if isempty(v), v = D(:)'; end
lo = min(v);  hi = max(v);
if ~isfinite(lo) || ~isfinite(hi), return; end
m = max(0.1*(hi - lo), step/2);
yl = [lo - m, hi + m];
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end

function s = tgt_name(v)
%  도킹 표식 [색 모양] (29 · 30 열) → 글
cn = {'파랑', '초록', '빨강', '노랑', '주황'};  sn = {'네모', '원', '삼각'};   % 표식 부호 (부표 색 cname 과 다름)
s = '—';
if numel(v) >= 30 && v(29) >= 1 && v(29) <= 5 && v(30) >= 1 && v(30) <= 3
    s = [cn{round(v(29))} ' ' sn{round(v(30))}];
end
end

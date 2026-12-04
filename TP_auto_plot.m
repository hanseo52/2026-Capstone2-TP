function f = TP_auto_plot(out, png)
%TP_AUTO_PLOT  주행 기록(log_tp)을 한 장에 — 항적·상태 전이·지령 대비 실제
%
%   TP_auto_plot(out)               sim 이 돌려준 out (out.log_tp) 으로
%   TP_auto_plot(out, 'run.png')    그림 파일로도 남김
%   TP_auto_plot()                  워크스페이스의 out 으로
%
%   왼쪽   코스 위 항적 (상태마다 색) + 게이트 · WP 링 · 도크 · 탐색 부표 · 장애물 · 경계선
%   오른쪽 Stateflow 상태 / D4 선수각 / D5 u / D6 v / D7 x·y — 점선이 지령, 실선이 실제
%   log_tp 열은 build_tp_auto 의 GCS 묶음 (TP_auto_check 머리말과 같음)
%   TP_auto_plot(D)                 기록 행렬 (TP_auto_gcs('result').D — StopFcn 이 이걸로 부름)
if nargin < 1, out = evalin('base', 'out'); end
if isnumeric(out)
    D = out;
else
    L = out.log_tp;
    D = squeeze(L.Data);  if size(D, 1) ~= numel(L.Time), D = D.'; end
end
D = D(D(:, 15) > 0.5, :);
t = D(:, 16);  sm = round(D(:, 17));
names = {};  try, names = evalin('base', 'sf_names'); catch, end
B = @(nm, def) base_or(nm, def);
gate = B('gate_pts', zeros(0, 2));  bp = B('buoy_pts', zeros(0, 2));  obs = B('obs_pts', zeros(0, 2));

f = figure('Name', '자율 종합임무 — 주행 기록', 'Color', 'w', 'Position', [60 60 1500 860]);
%% 왼쪽 — 코스와 항적 (동 오른쪽, 북 위)
ax = axes(f, 'Position', [0.04 0.07 0.45 0.88]);  hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');
th = linspace(0, 2*pi, 73);
for k = 1:size(gate, 1)
    plot(ax, gate(k,2) + 4.5, gate(k,1), 'o', 'MarkerFaceColor', 'r', 'Color', 'r', 'MarkerSize', 5);
    plot(ax, gate(k,2) - 4.5, gate(k,1), 'o', 'MarkerFaceColor', [0 .7 0], 'Color', [0 .7 0], 'MarkerSize', 5);
end
wp = [10 0; -14 -20];
for k = 1:2, plot(ax, wp(k,2) + 5*sin(th), wp(k,1) + 5*cos(th), '-', 'Color', [1 .6 .15]); end
plot(ax, [-13.2 -13.2 13.2 13.2], [22.5 29.8 29.8 22.5], '-', 'Color', [.3 .5 1], 'LineWidth', 2);
for x = [-4.3 4.3], plot(ax, [x x], [22.5 29.8], '-', 'Color', [.3 .5 1], 'LineWidth', 2); end
bc = [1 .2 .2; .1 .75 .2; .95 .8 0];
for k = 1:size(bp, 1)
    plot(ax, bp(k,2), bp(k,1), 'o', 'MarkerSize', 9, 'MarkerFaceColor', bc(k,:), 'Color', 'k');
end
W = [-34 -33.5 91.2; -44 -20.5 88.6; -54 -33.5 91.6; -64 -20.5 88.8];
for j = 1:4
    a = W(j,3)*pi/180;
    plot(ax, W(j,1) + [-11 11]*cos(a), W(j,2) + [-11 11]*sin(a), '-', 'Color', [.85 .7 0], 'LineWidth', 3);
end
C = [-34 -11; -44 -43; -54 -11; -64 -43; -31.8 -26; -31.8 -40; -49 -44.8; -59 -10.2; -67.5 -14];
plot(ax, C(:,1), C(:,2), 'o', 'MarkerSize', 6, 'MarkerFaceColor', [.9 .9 .9], 'Color', [.4 .4 .4]);
plot(ax, [-30 -70 -70 -30 -30], [-8 -8 -46 -46 -8], '--', 'Color', [1 .25 .25]);
if ~isempty(obs), plot(ax, obs(:,2), obs(:,1), ':+', 'Color', [.5 .5 .5]); end
%  항적 — 상태마다 색을 바꿔 그림
x = D(:, 13);  y = D(:, 14);                      % 참값 (오프라인은 같은 값)
ns = max(20, max(sm) + 1);  cm = hsv(ns);  cm = 0.85*cm(mod((0:ns-1)*7, ns) + 1, :);   % 이웃 상태끼리 색이 멀게 섞음 (상태 수만큼)
seg = [1; find(diff(sm) ~= 0) + 1; numel(sm) + 1];
hs = gobjects(0);  hn = {};
for k = 1:numel(seg) - 1
    s = seg(k):min(seg(k+1), numel(sm));
    h = plot(ax, y(s), x(s), '-', 'Color', cm(sm(s(1)) + 1, :), 'LineWidth', 2);
    nm = num2str(sm(s(1)));  if sm(s(1)) + 1 <= numel(names), nm = names{sm(s(1)) + 1}; end
    if ~ismember(nm, hn), hs(end+1) = h; hn{end+1} = nm; end %#ok<AGROW>
end
plot(ax, y(1), x(1), 'ks', 'MarkerFaceColor', 'k');
legend(ax, hs, hn, 'Location', 'southeast', 'FontSize', 8, 'Interpreter', 'none');
xlabel(ax, '동 y [m]');  ylabel(ax, '북 x [m]');
title(ax, sprintf('항적 — %.0f s · 상태별 색', t(end) - t(1)));
xlim(ax, [-80 20]);  ylim(ax, [-50 38]);

%% 오른쪽 — 시간 그래프 다섯
yb = linspace(0.80, 0.07, 5);  h = 0.145;
a = gobjects(5, 1);
for k = 1:5
    a(k) = axes(f, 'Position', [0.55 yb(k) 0.43 h]);  hold(a(k), 'on');  grid(a(k), 'on');  box(a(k), 'on');
end
stairs(a(1), t, sm, 'Color', [.55 .1 .55], 'LineWidth', 1.4);
if ~isempty(names), set(a(1), 'YTick', 0:numel(names)-1, 'YTickLabel', names, 'FontSize', 7); end
ylim(a(1), [-0.5 18.5]);  title(a(1), 'Stateflow 상태 (C1)');
wr = @(p) cut(atan2(sin(p), cos(p))*180/pi);
plot(a(2), t, wr(D(:,18)), 'k--', t, wr(D(:,3)), 'r-');  title(a(2), 'D4 선수각 [deg]   (wrap ±180°)');
legend(a(2), {'\psi_{cmd} 지령', '\psi 실제'}, 'Location', 'northwest', 'FontSize', 7);
plot(a(3), t, D(:,19), 'k--', t, D(:,4), 'r-');         title(a(3), 'D5 전진속도 u [m/s]');
legend(a(3), {'u_{cmd} 지령', 'u 실제'}, 'Location', 'northwest', 'FontSize', 7);
plot(a(4), t, D(:,20), 'k--');  plot(a(4), t, D(:,5), '-', 'Color', [0 .6 .3]);  title(a(4), 'D6 횡속도 v [m/s]');
legend(a(4), {'v_{cmd} 지령', 'v 실제'}, 'Location', 'northwest', 'FontSize', 7);
plot(a(5), t, D(:,21), '--', 'Color', [.1 .3 .85]);  plot(a(5), t, D(:,1), '-', 'Color', [.1 .3 .85]);
plot(a(5), t, D(:,22), '--', 'Color', [0 .55 .5]);   plot(a(5), t, D(:,2), '-', 'Color', [0 .55 .5]);
legend(a(5), {'x_{cmd} 지령', 'x 북', 'y_{cmd} 지령', 'y 동'}, 'Location', 'northwest', 'FontSize', 7, 'NumColumns', 2);
title(a(5), 'D7 위치 [m] — 북 x · 동 y');  xlabel(a(5), '시간 [s]');
set(a(2), 'YLim', [-200 200], 'YTick', -180:90:180);
linkaxes(a, 'x');  xlim(a(1), [t(1) t(end)]);
if nargin >= 2 && ~isempty(png), exportgraphics(f, png, 'Resolution', 110); end
end

function p = cut(p)
p([false; abs(diff(p)) > 180]) = NaN;            % ±180 건너뛰는 자리는 잇지 않음
end

function val = base_or(nm, def)
val = def;
try, if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end, catch, end
end

function [C, W, c, ch] = TP_auto_obstacles(x, y, psi)
%TP_AUTO_OBSTACLES  장애물 구간의 장애물 표 (월드 haeyangnuri.sdf 와 같은 자리) · 장애물까지 거리
%
%   [C, W] = TP_auto_obstacles()               표만 — GCS 가 지도에 그릴 때
%   [~, ~, c] = TP_auto_obstacles(x, y)         (x 북, y 동) [m] 선체 중심에서 가장 가까운 장애물 표면까지 [m] — A6 판정
%   [~, ~, c, ch] = TP_auto_obstacles(x, y, psi) ch = 선체 사각형(길이 4.9 · 폭 2.46 m) 가장자리에서 장애물까지 [m]
%                                                 0 이하면 닿음. 선미 · 모서리가 밀려나 닿는 것을 봄
%
%   C  원 [북 동 반지름] : 돔 9 · 기둥 3 · 입구 · 종료 게이트 부표 4
%   W  차단벽 [동 북 방향deg] : 길이 22 m · 두께 0.9 m, 양 끝에 반지름 0.9 m 펜더
%   요구조건 A6 : 선체 중심 ~ 장애물 1.83 m (반폭 1.23 + 여유 0.6) 넘어야 함
C = [-11 -34 .9; -43 -44 .9; -11 -54 .9; -43 -64 .9; -26 -31.8 .9; -40 -31.8 .9; -44.8 -49 .9; ...
     -10.2 -59 .9; -14 -67.5 .9; -8.6 -39 .7; -45.4 -59 .7; -8.6 -67 .7; ...
     -10 -30 .75; -20 -30 .75; -34 -70 .75; -44 -70 .75];
W = [-34 -33.5 91.2; -44 -20.5 88.6; -54 -33.5 91.6; -64 -20.5 88.8];
c = [];  ch = [];
if nargin < 2, return; end
c = pt_clear(x, y, C, W);
if nargin < 3, return; end
L = 2.45;  B = 1.23;                                 % 반길이 · 반폭 [m]
s = linspace(-1, 1, 9);
px = [L*s, L*s, L*ones(1, 9), -L*ones(1, 9)];       % 선체 좌표 (앞 +) — 둘레 36 점
py = [B*ones(1, 9), -B*ones(1, 9), B*s, B*s];
ch = inf;
for i = 1:numel(px)
    ch = min(ch, pt_clear(x + px(i)*cos(psi) - py(i)*sin(psi), y + px(i)*sin(psi) + py(i)*cos(psi), C, W));
end
end

function c = pt_clear(x, y, C, W)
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

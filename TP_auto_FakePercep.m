function [placard, buoy, ranges] = TP_auto_FakePercep(x, y, psi, valid)
%#codegen
% 오프라인 인지 — 가제보가 없을 때 tp_auto_percep.py 와 **같은 모양**의 값을 월드 좌표로 만든다
%   Perception/FakePercep 블록의 원본 (오프라인 모델에만 들어감)
%
%   placard  [n, (색 모양 방위deg) x 6]   카메라 화각 ±38°, 25 m 안. 18 m 넘으면 모양을 "모름"(0)
%   buoy     [색 방위deg 면적]             화각 ±35°, 22 m 안의 가장 가까운 탐색 부표
%   ranges   72 칸 — 선체 중심에서 5° 마다 쏜 광선이 처음 닿는 거리 (최대 40 m)
%            차단벽(22 x 0.9 m 사각 + 끝 펜더) · 돔 · 기둥 · 장애물 구간 게이트 부표
%   좌표 출처 — 해양누리 월드 (WSL ~/TP_auto/world/haeyangnuri.sdf, NED [북 동])
placard = zeros(19, 1);  buoy = zeros(3, 1);  ranges = 40*ones(72, 1);
if valid < 0.5, return; end

% ---- 표식 : [동, 색, 모양] (서 파랑 네모 · 가운데 초록 원형 · 동 빨강 삼각형) ----
P = [-8.6 1 1; 0 2 2; 8.6 3 3];      % 파랑 네모 1 1 · 초록 원 2 2 · 빨강 세모 3 3
n = 0;
for j = 1:3
    dn = 29.38 - x;   de = P(j, 1) - y;
    rel = wrapA(atan2(de, dn) - psi);
    d = hypot(dn, de);
    if abs(rel) < 38*pi/180 && d < 25 && dn > 3
        n = n + 1;
        shp = P(j, 3);
        if d > 18, shp = 0; end
        placard(1 + 3*(n-1) + (1:3)) = [P(j, 2); shp; rel*180/pi];
    end
end
placard(1) = n;

% ---- 탐색 부표 [북 동 색] ----
B = [28 -31 1; 23 -57 2; 7 -42 4];
best = 1e9;
for j = 1:3
    dn = B(j, 1) - x;   de = B(j, 2) - y;
    rel = wrapA(atan2(de, dn) - psi);
    d = hypot(dn, de);
    if abs(rel) < 35*pi/180 && d < 22 && d < best
        best = d;
        buoy = [B(j, 3); rel*180/pi; 7000*(10/d)^2];
    end
end

% ---- 라이다 : 탐색 부표와 장애물 구간 둘레에서만 광선을 쏜다 (계산을 아끼려고) ----
if ~(y < 0 && y > -100 && x < 40 && x > -70), return; end
%  원 [북 동 반지름]
C = [B(:,1:2) 0.6*ones(3,1); ...   % 탐색 부표 세 개 (월드 원기둥)
     -11.0 -34.0 0.9; -43.0 -44.0 0.9; -11.0 -54.0 0.9; -43.0 -64.0 0.9; ...   % 목의 돔
     -26.0 -31.8 0.9; -40.0 -31.8 0.9; -44.8 -49.0 0.9; -10.2 -59.0 0.9; -14.0 -67.5 0.9; ...
     -8.6 -39.0 0.7; -45.4 -59.0 0.7; -8.6 -67.0 0.7; ...                       % 기둥
     -10.0 -30.0 0.75; -20.0 -30.0 0.75; -34.0 -70.0 0.75; -44.0 -70.0 0.75];   % 게이트 부표
%  차단벽 [동 북 yaw(deg, ENU) 길이]
W = [-34.0 -33.5 91.2 22; -44.0 -20.5 88.6 22; -54.0 -33.5 91.6 22; -64.0 -20.5 88.8 22];
nC = size(C, 1);
C2 = zeros(nC + 8, 3);
C2(1:nC, :) = C;
for j = 1:4                                       % 끝 펜더
    a = W(j, 3)*pi/180;
    for s = [-1 1]
        nC = nC + 1;
        C2(nC, :) = [W(j, 2) + s*W(j, 4)/2*sin(a), W(j, 1) + s*W(j, 4)/2*cos(a), 0.9];
    end
end
for k = 1:72
    ang = psi + (-pi + (k-1)*2*pi/72);
    dN = cos(ang);  dE = sin(ang);
    best = 40;
    for j = 1:nC                                   % 광선-원
        fx = x - C2(j, 1);  fy = y - C2(j, 2);
        b = fx*dN + fy*dE;  c = fx*fx + fy*fy - C2(j, 3)^2;
        disc = b*b - c;
        if disc >= 0
            t = -b - sqrt(disc);
            if t > 0 && t < best, best = t; end
        end
    end
    for j = 1:4                                    % 광선-사각 (네 변)
        a = W(j, 3)*pi/180;
        ue = cos(a);  un = sin(a);                % 길이 방향 (동, 북)
        L2 = W(j, 4)/2;  H2 = 0.45;
        cn = [ L2  L2 -L2 -L2  L2];
        cw = [ H2 -H2 -H2  H2  H2];
        for q = 1:4
            % 꼭짓점 (북, 동)
            an = W(j, 2) + cn(q)*un + cw(q)*ue;      ae = W(j, 1) + cn(q)*ue - cw(q)*un;
            bn = W(j, 2) + cn(q+1)*un + cw(q+1)*ue;  be = W(j, 1) + cn(q+1)*ue - cw(q+1)*un;
            sn = bn - an;  se = be - ae;
            den = dN*se - dE*sn;
            if abs(den) > 1e-9
                t = ((an - x)*se - (ae - y)*sn)/den;
                s = ((an - x)*dE - (ae - y)*dN)/den;
                if t > 0 && s >= 0 && s <= 1 && t < best, best = t; end
            end
        end
    end
    ranges(k) = best;
end
end

function a = wrapA(a)
a = atan2(sin(a), cos(a));
end

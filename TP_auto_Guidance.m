function [psi_cmd, u_cmd, v_cmd, x_cmd, y_cmd, ctl_mode, oa] = TP_auto_Guidance(gmode, p0, p1, psi_h, spd, oc, odir, x, y, psi, ranges, prm, gh)
%#codegen
% 유도 — Guidance/Guide 블록의 원본 (build_tp_auto 가 블록에 붙여 넣음)
%   미션 차트가 "무엇을" (gmode · 목표점 · 속도) 정하면, 여기서 "어느 쪽으로 얼마나 빨리" 를 낸다
%
%   gmode  0 PASS   p0 → p1 선분을 LOS 로 따라감 (5주차)
%          1 HOLD   p1 에 선수각 psi_h 로 섬. 위치 오차 → 선체 속도 지령 (6주차)
%          2 ORBIT  oc 를 중심으로 반경 R 선회. odir +1 시계(우현선회) · -1 반시계 (7주차 벡터필드)
%          3 AVOID  p0 → p1 LOS 방향을 라이다 거리 72 칸으로 고쳐 냄 (VFH) + 가상경계선 울타리
%                   횡속도는 0 으로 붙잡음 (ctl_mode 1 — 선수추진기)
%          4 STOP   힘 0
%   prm = [Ts Delta Kpos eg0 eg1 R k Dlook Rkeep  Nmin Nmax Emin Emax margin  avoid_mode  u_max]
%   gh  = [쓸 수 있음, 목표 선수각 rad] — GateHdg (gate_mode = 1, Gate 상태에서만 1)
%         avoid_mode 1 — AVOID 에서 선분 LOS 대신 목표점(p1)을 곧장 겨눔 (통로점 없이 라이다로만 길을 찾음)
%   출력 ctl_mode  0 = 횡추력 없음 · 1 = HOLD (선수추진기 씀) · 2 = 힘 0
%        oa        AVOID 에서 VFH 가 LOS 방향을 몇 도 고쳤는가 [deg] (그래프·로그용)
persistent th_prev
if isempty(th_prev), th_prev = 0; end
Delta = prm(2);  Kpos = prm(3);  eg0 = prm(4)*pi/180;  eg1 = prm(5)*pi/180;
R = prm(6);  kf = prm(7);  Dl = prm(8);  Rk = prm(9);
fN0 = prm(10);  fN1 = prm(11);  fE0 = prm(12);  fE1 = prm(13);  fm = prm(14);

psi_cmd = psi;  u_cmd = 0;  v_cmd = 0;  x_cmd = p1(1);  y_cmd = p1(2);  ctl_mode = 0;  oa = 0;

if gmode < 0.5 || (gmode > 2.5 && gmode < 3.5)
    % ---- LOS ----
    ap = atan2(p1(2) - p0(2), p1(1) - p0(1));
    ye = -(x - p0(1))*sin(ap) + (y - p0(2))*cos(ap);
    psi_des = wrapA(ap - atan(ye/Delta));
    if gmode > 2.5 && numel(prm) >= 15 && prm(15) > 0.5
        psi_des = atan2(p1(2) - y, p1(1) - x);      % 목표점만 — 선분에 붙지 않고 곧장 겨눔
    end
    if gmode < 0.5 && gh(1) > 0.5 && abs(wrapA(gh(2) - psi_des)) < 30*pi/180
        psi_des = gh(2);                            % 카메라 게이트 방식 1 — 목표 선수각 = 선수각 + 통과 방위 (지도 방향과 30° 안일 때만)
    end
    if gmode > 2.5
        % ---- VFH : 지나갈 수 있는 방향 가운데 psi_des 에 가장 가까운 것 ----
        [th, ok, dfront] = vfh(ranges, wrapA(psi_des - psi), wrapA(th_prev - psi), Dl, Rk, ...
                               x, y, psi, fN0, fN1, fE0, fE1, fm);
        if ~ok                                   % 다 막힘 — 짧게 보고 다시
            [th, ok, dfront] = vfh(ranges, wrapA(psi_des - psi), wrapA(th_prev - psi), 0.6*Dl, Rk, ...
                                   x, y, psi, fN0, fN1, fE0, fE1, fm);
        end
        psi_cmd = wrapA(psi + th);
        oa = wrapA(psi_cmd - psi_des)*180/pi;
        sc = min(1, max(0.35, (dfront - 2.0)/4.0));   % 앞이 가까우면 천천히
        if ~ok, sc = 0.25; end
        u_cmd = spd*sc*max(0, cos(wrapA(psi_cmd - psi)))^2;
        v_cmd = 0;  ctl_mode = 1;                % 횡속도 0 유지 — 선수추진기로 옆미끄럼을 잡음
                                                 %   안 잡으면 꺾을 때 배가 옆으로 0.5 m/s 넘게 미끄러져 선미가 벽에 닿음
                                                 %   (오프라인 선체 가장자리 여유 0.48 → 1.71 m, 437 → 428 s)
        th_prev = psi_cmd;
    else
        psi_cmd = psi_des;
        u_cmd = spd*max(0, cos(wrapA(psi_cmd - psi)))^2;
        th_prev = psi_cmd;
    end
elseif gmode < 1.5
    % ---- HOLD ----
    ctl_mode = 1;
    psi_cmd = wrapA(psi_h);
    en = p1(1) - x;   ee = p1(2) - y;
    ex =  cos(psi)*en + sin(psi)*ee;
    ey = -sin(psi)*en + cos(psi)*ee;
    e  = wrapA(psi_cmd - psi);
    g  = min(1, max(0, (eg1 - abs(e))/(eg1 - eg0)));
    u_cmd = g*min(max(Kpos*ex, -spd), spd);
    v_cmd = g*min(max(Kpos*ey, -spd), spd);
    th_prev = psi;
elseif gmode < 2.5
    % ---- ORBIT : chi = theta + d*(pi/2 + atan(k (r - R))) ----
    dx = x - oc(1);  dy = y - oc(2);
    r  = max(hypot(dx, dy), 1e-3);
    th = atan2(dy, dx);
    psi_cmd = wrapA(th + odir*(pi/2 + atan(kf*(r - R))));
    u_cmd = spd*max(0, cos(wrapA(psi_cmd - psi)));
    x_cmd = oc(1);  y_cmd = oc(2);
    th_prev = psi_cmd;
else
    ctl_mode = 2;
end
%  속도 지령 상한 u_max (prm(16)) — 배의 실제 최고 속도. v_* 를 크게 줘도 지령은 여기서 잘림
%  cos² 로 줄인 뒤에 자르므로 회전 중에도 최고 속도를 유지하고, 기록되는 지령이 실제와 맞음 (D5)
if numel(prm) >= 16
    u_cmd = min(u_cmd, prm(16));
end
end

% =====================================================================
function [th, ok, dfront] = vfh(rg, th_des, th_last, Dl, Rk, x, y, psi, fN0, fN1, fE0, fE1, fm)
% 후보 방향 -90 ~ +90° (5° 간격, 선수 기준 · 우현 +) 가운데
%   1) 그 방향으로 Dl 만큼 가는 띠(반폭 Rk) 안에 점이 없고
%   2) 그 방향 Dl 앞의 점이 가상경계선 안쪽(여유 fm)이면  → 지나갈 수 있음
% 그 가운데 |th - th_des| + 0.3|th - th_last| 가 가장 작은 것
nb = numel(rg);
ab = -pi + (0:nb-1)'*(2*pi/nb);                 % 칸 각도
dfront = 40;
for k = 1:nb
    if abs(ab(k)) < pi/4 && rg(k) < dfront, dfront = rg(k); end
end
inzone = x > fN0 - 1 && x < fN1 + 1 && y > fE0 && y < fE1;    % 배가 장애물 구간 안에 있음
best = 1e9;  th = th_des;  ok = false;
for c = -18:18
    t = c*5*pi/180;
    blocked = false;
    for k = 1:nb
        if rg(k) < Dl
            d = wrapA(ab(k) - t);
            if abs(d) < pi/2 && rg(k)*abs(sin(d)) < Rk && rg(k)*cos(d) < Dl
                blocked = true;
                break
            end
        end
    end
    if ~blocked && inzone
        pn = x + Dl*cos(psi + t);   pe = y + Dl*sin(psi + t);
        if pe > fE0 && pe < fE1 && (pn < fN0 + fm || pn > fN1 - fm)
            blocked = true;                     % 경계선 밖으로 나가는 방향
        end
    end
    if ~blocked
        cost = abs(wrapA(t - th_des)) + 0.3*abs(wrapA(t - th_last));
        if cost < best, best = cost;  th = t;  ok = true; end
    end
end
end

function a = wrapA(a)
a = atan2(sin(a), cos(a));
end

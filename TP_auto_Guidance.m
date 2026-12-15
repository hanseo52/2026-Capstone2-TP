function [psi_cmd, u_cmd, v_cmd, x_cmd, y_cmd, ctl_mode, oa] = TP_auto_Guidance(gmode, p0, p1, psi_h, spd, oc, odir, x, y, psi, ranges, prm, gh)
%#codegen
% 유도 — Guidance/Guide 블록의 원본 (build_tp_auto 가 블록에 붙여 넣음)
%   미션 차트가 "무엇을" (gmode · 목표점 · 속도) 정하면, 여기서 "어느 쪽으로 얼마나 빨리" 를 낸다
%
%   gmode  0 PASS   p0 → p1 선분을 LOS 로 따라감 (5주차)
%          1 HOLD   p1 에 선수각 psi_h 로 섬. 위치 오차 → 선체 속도 지령 (6주차)
%          2 ORBIT  oc 를 중심으로 반경 R 선회. odir +1 시계(우현선회) · -1 반시계 (7주차 벡터필드)
%                   진입하는 동안(배가 원의 접선 ±25° 로 돌아서기 전)만 원 쪽으로 꺾는 각을 prm(19) 도로 제한
%                   — 원 밖에서 부표를 거의 정면으로 겨누고 들어가다 안쪽으로 파고드는 것을 막음 (가제보 : 선체–부표 0.5 → 3.0 m)
%          3 AVOID  p0 → p1 LOS 방향을 라이다 거리 72 칸으로 고쳐 냄 + 가상경계선 울타리
%                   avoid_alg 0 = VFH   : 직선 방향 37 개 (−90 ~ +90°) 가운데 띠가 빈 것
%                   avoid_alg 1 = 호 다발 : 선회율 21 개 (−12 ~ +12 °/s) 를 3 초 굴려 직사각형 선체가 안 닿는 호
%                   횡속도는 0 으로 붙잡음 (ctl_mode 1 — 선수추진기)
%          4 STOP   힘 0
%          5 SKIP   선회 생략 후 다음 목표까지 감속 VFH. 막히면 전진 0, 다음 주기 재검사
%   prm = [Ts Delta Kpos eg0 eg1 R k Dlook Rkeep  Nmin Nmax Emin Emax margin  avoid_mode  u_max  avoid_alg  arc_margin  orbit_amax]
%   gh  = [쓸 수 있음, 목표 선수각 rad] — GateHdg (gate_mode = 1, Gate 상태에서만 1)
%         avoid_mode 1 — AVOID 에서 선분 LOS 대신 목표점(p1)을 곧장 겨눔 (통로점 없이 라이다로만 길을 찾음)
%   출력 ctl_mode  0 = 횡추력 없음 · 1 = HOLD (선수추진기 씀) · 2 = 힘 0
%        oa        AVOID 에서 VFH 가 LOS 방향을 몇 도 고쳤는가 [deg] (그래프·로그용)
persistent th_prev w_prev orb_on
if isempty(th_prev), th_prev = 0;  w_prev = 0;  orb_on = false; end
if gmode < 1.5 || gmode > 2.5, orb_on = false; end            % ORBIT 밖이면 다음 선회는 다시 진입부터
Delta = prm(2);  Kpos = prm(3);  eg0 = prm(4)*pi/180;  eg1 = prm(5)*pi/180;
R = prm(6);  kf = prm(7);  Dl = prm(8);  Rk = prm(9);
fN0 = prm(10);  fN1 = prm(11);  fE0 = prm(12);  fE1 = prm(13);  fm = prm(14);

psi_cmd = psi;  u_cmd = 0;  v_cmd = 0;  x_cmd = p1(1);  y_cmd = p1(2);  ctl_mode = 0;  oa = 0;

skip = (gmode == 5);
if gmode < 0.5 || (gmode > 2.5 && gmode < 3.5) || skip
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
    alg = 0;  am = 2.0;
    if numel(prm) >= 17, alg = prm(17); end
    if numel(prm) >= 18, am = prm(18); end
    if gmode > 2.5 && alg > 0.5 && ~skip
        % ---- 호 다발 : 낼 수 있는 선회율 21 개를 3 초 굴려 보고, 선체가 안 닿는 호 가운데 목표 쪽 ----
        [psi_cmd, sc, w_prev] = arcbank(ranges, psi_des, w_prev, spd, am, x, y, psi, fN0, fN1, fE0, fE1, fm);
        oa = wrapA(psi_cmd - psi_des)*180/pi;
        u_cmd = spd*sc*max(0, cos(wrapA(psi_cmd - psi)))^2;
        v_cmd = 0;  ctl_mode = 1;                % 횡속도 0 유지 — VFH 와 같음
        th_prev = psi_cmd;
    elseif gmode > 2.5
        w_prev = 0;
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
        if ~ok
            if skip
                sc = 0; psi_cmd = psi; oa = wrapA(psi_cmd - psi_des)*180/pi;
            else
                sc = 0.25;
            end
        end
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
    ang = atan(kf*(r - R));                         % 원 쪽으로 꺾는 각 (밖 +, 안 −)
    if ~orb_on && abs(wrapA(psi - (th + odir*pi/2))) < 25*pi/180
        orb_on = true;                              % 배가 원의 접선 방향으로 돌아섬 — 진입 끝
    end
    if ~orb_on && numel(prm) >= 19, ang = min(ang, prm(19)*pi/180); end   % 진입하는 동안만 각 상한
    psi_cmd = wrapA(th + odir*(pi/2 + ang));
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

function [psi_cmd, sc, w_sel] = arcbank(rg, psi_des, w_last, u, am, x, y, psi, fN0, fN1, fE0, fE1, fm)
% 호 다발 (arc bank)
%   1) 점   : 거리 칸 가운데 0.6 ~ 10 m 를 선체 기준 점으로 (x 선수 · y 우현)
%   2) 깔기 : 선회율 w = −12 ~ +12 °/s 21 개. 속력 u 로 3 초(15 걸음) 굴린 선체 자세
%   3) 지우기 : 굴리는 동안 직사각형 선체(−2.4 ~ +2.5 m × ±1.23 m)와 점의 최소 거리 < am 이면 지움
%              가상경계선 밖으로 나가는 호도 지움
%   4) 점수 : 2 초 뒤 선수각이 목표 방위에 맞는 정도 + 0.3 × 여유 (3 m 면 만점). 큰 쪽
%             직전 호는 새 호가 0.10 넘게 좋지 않으면 그대로 (조타 떨림 방지)
%   5) 목표 쪽 직진이 이미 열려 있으면 그대로 목표 방위
%   6) 다 막히면 호를 0.3 배로 줄이고 "여유 + 0.6 × 정렬" 로 고름, 속력 0.3 배
%   명령 = 고른 호의 2 초 뒤 선수각. 속력 비율 = 여유 am 에서 0.3 → am + 4 m 에서 1
nb = numel(rg);
dA = 2*pi/nb;
px = zeros(nb, 1);  py = zeros(nb, 1);  np = 0;
for k = 1:nb
    r = rg(k);
    if r > 0.6 && r < 10
        a = -pi + (k - 1)*dA;
        np = np + 1;  px(np) = r*cos(a);  py(np) = r*sin(a);
    end
end
inzone = x > fN0 - 1 && x < fN1 + 1 && y > fE0 && y < fE1;
T = 3.0;  Tc = 2.0;  ns = 15;
uu = max(u, 0.3);
% 5) 목표 쪽 직진
thd = wrapA(psi_des - psi);
dd = 1e9;  fenceOK = true;
for s = 0:ns
    t = s*T/ns;
    bx = uu*t*cos(thd);  by = uu*t*sin(thd);
    dd = min(dd, hullclear(px, py, np, bx, by, thd));
    if inzone && ~infence(x, y, psi, bx, by, fN0, fN1, fE0, fE1, fm), fenceOK = false; end
end
if dd >= am && fenceOK
    psi_cmd = psi_des;  w_sel = 0;
    sc = min(1, max(0.3, 0.3 + 0.7*(dd - am)/4));
    return
end
% 2) ~ 4) 호 21 개
best = -1e9;  w_sel = 0;  dsel = 0;  sLast = -1e9;  okAny = false;
for i = 0:20
    w = (-12 + 1.2*i)*pi/180;
    [dmin, fok] = arcclear(px, py, np, w, uu, T, ns, x, y, psi, inzone, fN0, fN1, fE0, fE1, fm);
    if dmin >= am && fok
        al = 1 - abs(wrapA(psi + w*Tc - psi_des))/pi;
        s2 = al + 0.3*min(1, max(0, (dmin - am)/3)) - 1e-6*abs(w);
        if s2 > best, best = s2;  w_sel = w;  dsel = dmin; end
        if abs(w - w_last) < 1e-6, sLast = s2; end
        okAny = true;
    end
end
if okAny
    if sLast > -1e8 && best < sLast + 0.10    % 직전 호 유지
        w_sel = w_last;
        [dsel, ~] = arcclear(px, py, np, w_sel, uu, T, ns, x, y, psi, inzone, fN0, fN1, fE0, fE1, fm);
    end
    psi_cmd = wrapA(psi + w_sel*Tc);
    sc = min(1, max(0.3, 0.3 + 0.7*(dsel - am)/4));
    return
end
% 6) 다 막힘 — 짧게 굴려 여유 + 0.6 정렬
best = -1e9;  w_sel = 0;  dsel = 0;
for i = 0:20
    w = (-12 + 1.2*i)*pi/180;
    [dmin, fok] = arcclear(px, py, np, w, uu, 0.3*T, ns, x, y, psi, inzone, fN0, fN1, fE0, fE1, fm);
    if fok
        al = 1 - abs(wrapA(psi + w*Tc - psi_des))/pi;
        s2 = min(1, max(0, dmin/3)) + 0.6*al;
        if s2 > best, best = s2;  w_sel = w;  dsel = dmin; end
    end
end
psi_cmd = wrapA(psi + w_sel*Tc);
sc = 0.3;
if dsel < 0.5                                    % 고른 호도 0.5 m 안 — 앞으로 가지 않고 제자리에서 돎
    sc = 0;
    if abs(w_sel) < 1e-6, w_sel = 12*pi/180; end
    psi_cmd = wrapA(psi + sign(w_sel)*pi/2);
end
end

function [dmin, fok] = arcclear(px, py, np, w, u, T, ns, x, y, psi, inzone, fN0, fN1, fE0, fE1, fm)
% 선회율 w 로 T 초 — 걸음마다 선체 자세에서 점까지 최소 거리, 경계선 안에 머무는가
dmin = 1e9;  fok = true;
for s = 0:ns
    t = s*T/ns;
    if abs(w) < 1e-6
        bx = u*t;  by = 0;
    else
        bx = u/w*sin(w*t);  by = u/w*(1 - cos(w*t));
    end
    dmin = min(dmin, hullclear(px, py, np, bx, by, w*t));
    if inzone && ~infence(x, y, psi, bx, by, fN0, fN1, fE0, fE1, fm), fok = false; end
end
end

function d = hullclear(px, py, np, bx, by, ph)
% 자세 (bx, by, ph) 의 직사각형 선체에서 점까지 최소 거리 (WAM-V 충돌 형상 −2.4 ~ +2.5 × ±1.23)
d = 1e9;
c = cos(ph);  s = sin(ph);
for j = 1:np
    dx = px(j) - bx;  dy = py(j) - by;
    lx =  c*dx + s*dy;
    ly = -s*dx + c*dy;
    ex = max(max(-2.4 - lx, 0), lx - 2.5);
    ey = max(abs(ly) - 1.23, 0);
    d = min(d, sqrt(ex*ex + ey*ey));
end
end

function ok = infence(x, y, psi, bx, by, fN0, fN1, fE0, fE1, fm)
% 선체 기준 (bx, by) 가 가상경계선 안쪽(여유 fm)인가 — vfh 의 울타리와 같은 기준
pn = x + bx*cos(psi) - by*sin(psi);
pe = y + bx*sin(psi) + by*cos(psi);
ok = ~(pe > fE0 && pe < fE1 && (pn < fN0 + fm || pn > fN1 - fm));
end

function a = wrapA(a)
a = atan2(sin(a), cos(a));
end

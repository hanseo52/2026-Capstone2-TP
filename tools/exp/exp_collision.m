function C = exp_collision(D, geomfile)
%EXP_COLLISION  가제보 실제 위치 · 선수각으로 WAM-V 충돌 형상과 월드의 모든 물체 사이 거리를 매 스텝 재고, 접촉 · 근접 사건을 모음
%
%   C = exp_collision(D)           D = log_tp (valid 행만). 13 x_true(북) 14 y_true(동) 3 psi 16 t 17 sf_mode 4 u 5 v
%   선체 = WAM-V 충돌 형상의 바깥 사각형 (URDF : 선미 엔진 −2.95 ~ 선수 +2.53 m, 폭 ±1.27 m)
%   물체 = world/haeyangnuri.sdf 의 collision 형상 중 수면 높이 띠(−0.3 ~ 1.5 m)에 걸리는 것 전부 (tools/exp/world_geom.json)
%          — 이 월드의 물체는 모두 static 이라 밀리지 않음 → 형상 거리 = 실제 간격
%   거리   = 선체 사각형 가장자리 ~ 물체 표면. 0 이하면 겹침(접촉)
%   등급   접촉 ≤ 0.05 m · 위험 < 0.6 m (요구조건 A6 여유 0.6 m) · 주의 < 1.0 m
%   사건   = 한 물체에 대해 1.0 m 안으로 들어온 연속 구간 (1 s 안의 틈은 이어 붙임)
if nargin < 2, geomfile = fullfile(fileparts(mfilename('fullpath')), 'world_geom.json'); end
TH = struct('contact', 0.05, 'danger', 0.6, 'caution', 1.0);
J = jsondecode(fileread(geomfile));  O = J.objects;
if ~iscell(O), O = num2cell(O); end
t = D(:, 16);  n = D(:, 13);  e = D(:, 14);  ps = D(:, 3);  sm = round(D(:, 17));
cp = cos(ps);  sp = sin(ps);
%  선체 부분 — URDF wamv_tp_auto_lite 의 collision 을 수평 사각형 + 높이 띠로 (선체 좌표 : 앞 + · 우현 +, 수면 z = 0 기준)
%    {x 범위, y 범위, z 범위}  몸통(폰툰 · 선수 · 데크) · 엔진 둘 · 프로펠러 둘(물속)
HP = {[-2.40 2.53], [-1.23 1.23], [0.00 1.20]
      [-2.77 -2.47], [0.955 1.105], [-0.33 0.50]
      [-2.77 -2.47], [-1.105 -0.955], [-0.33 0.50]
      [-2.82 -2.64], [0.79 1.27], [-0.43 0.05]
      [-2.82 -2.64], [-1.27 -0.79], [-0.43 0.05]};
N = numel(t);  M = numel(O);
dist = inf(N, M);  px = zeros(N, M);  py = zeros(N, M);
keep = false(1, M);
for j = 1:M
    o = O{j};
    if min(hypot(n - o.n, e - o.e)) > 25, continue; end        % 25 m 안에 한 번도 안 온 물체는 셈 안 함
    keep(j) = true;
    best = inf(N, 1);  bqx = zeros(N, 1);  bqy = zeros(N, 1);
    for h = 1:size(HP, 1)
        xb = HP{h, 1};  yb = HP{h, 2};  zb = HP{h, 3};
        if o.z1 < zb(1) || o.z0 > zb(2), continue; end         % 높이가 안 겹치면 닿을 수 없음
        if strcmp(o.type, 'circle')
            r = o.r;
            if isfield(o, 'kind') && strcmp(o.kind, 'sphere')  % 공은 이 부분 높이 띠에서 자른 단면 반지름 (가장 큰 것)
                dz = max([0, zb(1) - o.zc, o.zc - zb(2)]);
                r = sqrt(max(o.r^2 - dz^2, 0));
            end
            [bx, by] = toBody(o.n - n, o.e - e, cp, sp);
            [d0, qx, qy] = rectDist(bx, by, xb, yb);
            dk = d0 - r;
            u = dk < best;  best(u) = dk(u);  bqx(u) = qx(u);  bqy(u) = qy(u);
        else
            ca = cos(o.yaw_ne);  sa = sin(o.yaw_ne);
            HC = [xb(1) yb(1); xb(2) yb(1); xb(2) yb(2); xb(1) yb(2)];
            for k = 1:4                                       % 선체 모서리 → 박스까지
                wn = n + HC(k,1)*cp - HC(k,2)*sp;  we = e + HC(k,1)*sp + HC(k,2)*cp;
                [ax, ay] = toBody(wn - o.n, we - o.e, ca, sa);
                dk = rectDist(ax, ay, [-o.hx o.hx], [-o.hy o.hy]);
                u = dk < best;  best(u) = dk(u);  bqx(u) = HC(k,1);  bqy(u) = HC(k,2);
            end
            BC = [-o.hx -o.hy; o.hx -o.hy; o.hx o.hy; -o.hx o.hy];
            for k = 1:4                                       % 박스 모서리 → 선체 부분까지
                wn = o.n + BC(k,1)*ca - BC(k,2)*sa;  we = o.e + BC(k,1)*sa + BC(k,2)*ca;
                [bx, by] = toBody(wn - n, we - e, cp, sp);
                [dk, qx, qy] = rectDist(bx, by, xb, yb);
                u = dk < best;  best(u) = dk(u);  bqx(u) = qx(u);  bqy(u) = qy(u);
            end
        end
    end
    dist(:, j) = best;  px(:, j) = bqx;  py(:, j) = bqy;
end
[clr, jmin] = min(dist, [], 2);
C.t = t;  C.clr = clr;  C.obj = jmin;
C.names = cellfun(@(o) o.model, O, 'uni', 0);
C.TH = TH;
%  물체마다 사건
ev = struct('obj', {}, 'level', {}, 't0', {}, 't1', {}, 'dur', {}, 'dmin', {}, 'tmin', {}, 'state', {}, ...
            'n', {}, 'e', {}, 'part', {}, 'u', {}, 'v', {});
dt = median(diff(t));
for j = find(keep)
    in = dist(:, j) < TH.caution;
    if ~any(in), continue; end
    in = bridge(in, round(1.0/dt));
    s0 = find(diff([0; in]) == 1);  s1 = find(diff([in; 0]) == -1);
    for k = 1:numel(s0)
        r = s0(k):s1(k);
        [dm, i] = min(dist(r, j));  i = r(i);
        lv = 'caution';
        if dm <= TH.contact, lv = 'contact'; elseif dm < TH.danger, lv = 'danger'; end
        ev(end+1) = struct('obj', C.names{j}, 'level', lv, 't0', t(r(1)), 't1', t(r(end)), 'dur', t(r(end)) - t(r(1)), ...
                           'dmin', dm, 'tmin', t(i), 'state', sm(i), 'n', n(i), 'e', e(i), ...
                           'part', part(px(i, j), py(i, j)), 'u', D(i, 4), 'v', D(i, 5)); %#ok<AGROW>
    end
end
if ~isempty(ev), [~, o] = sort([ev.tmin]); ev = ev(o); end
C.events = ev;
lv = {ev.level};
C.n_contact = sum(strcmp(lv, 'contact'));
C.n_danger = sum(strcmp(lv, 'danger'));
C.n_caution = sum(strcmp(lv, 'caution'));
C.min_clear = min(clr);
end

% =====================================================================
function [bx, by] = toBody(dn, de, c, s)
bx = dn.*c + de.*s;  by = -dn.*s + de.*c;
end

function [d, qx, qy] = rectDist(x, y, xr, yr)
%  점 (x, y) 에서 축정렬 사각형까지 — 밖이면 +거리, 안이면 −(가장 가까운 변까지)
qx = min(max(x, xr(1)), xr(2));  qy = min(max(y, yr(1)), yr(2));
d = hypot(x - qx, y - qy);
ins = d == 0;
if any(ins)
    g = min([x(ins) - xr(1), xr(2) - x(ins), y(ins) - yr(1), yr(2) - y(ins)], [], 2);
    d(ins) = -g;
end
end

function in = bridge(in, k)
%  k 스텝 이하의 틈을 메움
g0 = find(diff([1; in]) == -1);  g1 = find(diff([in; 1]) == 1);
for i = 1:numel(g0)
    if g0(i) > 1 && g1(i) < numel(in) && g1(i) - g0(i) + 1 <= k, in(g0(i):g1(i)) = true; end
end
end

function s = part(x, y)
if x > 1.6, a = '선수'; elseif x < -2.0, a = '선미'; else, a = '중앙'; end
if y > 0.6, b = '·우현'; elseif y < -0.6, b = '·좌현'; else, b = ''; end
s = [a b];
end

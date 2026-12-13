function g = TP_auto_FakeGate(x, y, psi, valid)
%#codegen
% 오프라인 게이트 인지 (방식 2) — 가제보가 없을 때 tp_auto_percep.py 의 /tp/gate 와 같은 꼴을 월드 좌표로 만든다
%   g = [찾음, 가운데 앞 f, 가운데 우현 s, 빨강 f, 빨강 s, 초록 f, 초록 s, 간격]  (선체 기준 [m])
%   카메라 화각 ±38°, 1 ~ 22 m 안의 부표만. 쌍 고르는 규칙도 인지 노드와 같음
%     간격 6 ~ 12 m · 빨강이 초록보다 우현 · 가운데가 앞 1 m 넘음 · 그중 가장 가까운 쌍
%   게이트 6 쌍 — 빨강 = 중심 동 + 4.5, 초록 = 중심 동 − 4.5 (월드 make_haeyang_world.py)
g = zeros(8, 1);
if valid < 0.5, return; end
G = [-26.0 0.0; -20.5 2.6; -15.0 2.6; -9.5 0.0; -4.0 -2.6; 1.5 -2.6];   % [북 중심동]
best = 1e9;
for j = 1:size(G, 1)
    [rf, rs, rv] = body(G(j, 1), G(j, 2) + 4.5, x, y, psi);
    [gf, gs, gv] = body(G(j, 1), G(j, 2) - 4.5, x, y, psi);
    if ~(rv && gv), continue; end
    sep = hypot(rf - gf, rs - gs);
    mf = (rf + gf)/2;  ms = (rs + gs)/2;
    if sep < 6 || sep > 12 || rs <= gs || mf < 1, continue; end
    dm = hypot(mf, ms);
    if dm < best
        best = dm;
        g = [1; mf; ms; rf; rs; gf; gs; sep];
    end
end
end

function [f, s, ok] = body(n, e, x, y, psi)
dn = n - x;  de = e - y;
f =  cos(psi)*dn + sin(psi)*de;
s = -sin(psi)*dn + cos(psi)*de;
d = hypot(f, s);
ok = f > 0 && abs(atan2(s, f)) < 38*pi/180 && d > 1 && d < 22;
end

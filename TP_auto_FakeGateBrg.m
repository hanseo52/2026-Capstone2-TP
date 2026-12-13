function b = TP_auto_FakeGateBrg(x, y, psi, valid)
%#codegen
% 오프라인 게이트 방식 1 — /tp/gate_brg 와 같은 꼴을 월드 좌표로 만든다 (제공 예제 see_gate.py 판정을 흉내)
%   see_gate.py : 색마다 가장 큰 덩어리 하나 → 화면에서 가장 큰 것 = 가장 가까운 부표
%   b = [찾음, 통과 방위 deg, 빨강 방위, 초록 방위, 0]   빨강 방위 > 초록 방위 일 때만 찾음 = 1
%   카메라 화각 ±38°, 30 m 안. 게이트 6 쌍 — 빨강 중심 동 + 4.5, 초록 − 4.5
b = zeros(5, 1);
if valid < 0.5, return; end
G = [-26.0 0.0; -20.5 2.6; -15.0 2.6; -9.5 0.0; -4.0 -2.6; 1.5 -2.6];
[br, okr] = nearest(G(:, 1), G(:, 2) + 4.5, x, y, psi);
[bg, okg] = nearest(G(:, 1), G(:, 2) - 4.5, x, y, psi);
if okr && okg && br > bg
    b = [1; (br + bg)/2; br; bg; 0];
end
end

function [brg, ok] = nearest(N, E, x, y, psi)
brg = 0;  ok = false;  best = 1e9;
for j = 1:numel(N)
    dn = N(j) - x;  de = E(j) - y;
    f = cos(psi)*dn + sin(psi)*de;  s = -sin(psi)*dn + cos(psi)*de;
    a = atan2(s, f);  d = hypot(f, s);
    if f > 0 && abs(a) < 38*pi/180 && d < 30 && d < best
        best = d;  brg = a*180/pi;  ok = true;
    end
end
end

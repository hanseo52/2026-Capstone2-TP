function [gate_w, gate_ok] = TP_auto_GateFuse(x, y, psi, gn, gd, prm)
%#codegen
% 카메라 게이트 방식 2 (카메라 + 라이다 가운데점) — Perception/GateFuse 블록의 원본 (gate_mode = 2 일 때 Stateflow Gate 가 씀)
%   인지 노드(/tp/gate)가 낸 "선체 기준 게이트 가운데 [앞 f, 우현 s]" 를 월드 [북 동] 으로 바꾸고 부드럽게 함
%   gd = [찾음, f, s, 빨강 f, 빨강 s, 초록 f, 초록 s, 간격]   (오프라인은 TP_auto_FakeGate 가 같은 꼴로 냄)
%   gate_w  = 게이트 가운데 [북; 동] [m]
%   gate_ok = 1 이면 최근(prm(1) 초 안)에 본 값 — 0 이면 차트는 지도 좌표(gate_pts)로 감
%   prm = [만료 s, 새 값을 섞는 비율, Ts]
persistent est age have
if isempty(est), est = [0; 0];  age = 1e3;  have = false; end
tmo = prm(1);  a = prm(2);  Ts = prm(3);
g = zeros(8, 1);  m = min(8, numel(gd));  g(1:m) = gd(1:m);
if gn > 0.5 && g(1) > 0.5
    f = g(2);  s = g(3);
    w = [x + f*cos(psi) - s*sin(psi); y + f*sin(psi) + s*cos(psi)];
    if ~have || hypot(w(1) - est(1), w(2) - est(2)) > 3      % 다른 게이트로 넘어감 — 새로 잡음
        est = w;
    else
        est = (1 - a)*est + a*w;
    end
    have = true;  age = 0;
else
    age = age + Ts;
end
gate_w = est;
gate_ok = double(have && age < tmo);
end

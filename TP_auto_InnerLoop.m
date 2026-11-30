function [X, Y, N] = TP_auto_InnerLoop(mode, psi_cmd, u_cmd, v_cmd, psi, u, v, r, valid, g, c)
%#codegen
% 안쪽 고리 — Control/InnerLoop 블록의 원본 (build_tp_auto 가 블록에 붙여 넣음)
%
%   g = [Kp_psi; Kd_psi; Kp_u; Ki_u; Kp_v; Ki_v]
%   c = [Xu; Xuu; Yv; Yvv; Xmax; Ymax; Nmax; Ts]
%
%   N  선수각 P-D        N = Kp_psi*ssa(psi_cmd - psi) - Kd_psi*r   (5주차와 같음 — D 는 r 을 되먹임)
%   X  전진속도 앞먹임+PI  X = (Xu + Xuu|u_cmd|)u_cmd + Kp_u*e_u + ∫Ki_u*e_u
%   Y  횡속도  앞먹임+PI  같은 꼴. **HOLD(mode 1)일 때만** — PASS 에서는 선수추진기를 쉬게 둠
%   적분기는 포화 쪽으로 더 쌓이지 않게 막음 (clamping)
persistent iu iv
if isempty(iu), iu = 0;  iv = 0; end
Kp_psi = g(1);  Kd_psi = g(2);  Kp_u = g(3);  Ki_u = g(4);  Kp_v = g(5);  Ki_v = g(6);
Xu = c(1);  Xuu = c(2);  Yv = c(3);  Yvv = c(4);
Xmax = c(5);  Ymax = c(6);  Nmax = c(7);  Ts = c(8);

X = 0;  Y = 0;  N = 0;
if valid < 0.5 || mode > 1.5                      % 센서 전 · 임무 끝 — 힘 0, 적분기 비움
    iu = 0;  iv = 0;
    return
end

% 선수각
e = atan2(sin(psi_cmd - psi), cos(psi_cmd - psi));
N = min(max(Kp_psi*e - Kd_psi*r, -Nmax), Nmax);

% 전진속도
eu = u_cmd - u;
Xr = (Xu + Xuu*abs(u_cmd))*u_cmd + Kp_u*eu + iu;
X  = min(max(Xr, -Xmax), Xmax);
if X == Xr || sign(eu) ~= sign(Xr)
    iu = iu + Ki_u*eu*Ts;
end

% 횡속도
if mode > 0.5
    ev = v_cmd - v;
    Yr = (Yv + Yvv*abs(v_cmd))*v_cmd + Kp_v*ev + iv;
    Y  = min(max(Yr, -Ymax), Ymax);
    if Y == Yr || sign(ev) ~= sign(Yr)
        iv = iv + Ki_v*ev*Ts;
    end
else
    iv = 0;
end
end

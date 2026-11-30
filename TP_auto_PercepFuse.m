function [bay_col, bay_shp, bay_n, buoy_col, rg] = TP_auto_PercepFuse(x, y, psi, placard, pl_new, buoy, by_new, ranges, rg_age, prm)
%#codegen
% 인지 융합 — Perception/Fuse 블록의 원본 (오프라인·VRX 공용)
%   카메라가 낸 "화면 속 방위" 를 월드의 베이 번호로 바꾸고, 여러 장을 투표로 모은다
%
%   표식 : 방위선을 표식 판의 북 좌표(placard_N)까지 늘여 동 좌표를 구하고, 가장 가까운 베이에 표를 준다
%          베이마다 색 표 · 모양 표를 따로 센다 (모양 "모름"=0 은 세지 않음)
%   부표 : 정면 ±문턱 안의 것만 그 부표로 본다 (옆에 보이는 다른 부표를 거름)
%   거리 : 오래된 라이다 값은 "안 보임"(40 m)으로 바꾼다
%   prm = [placard_N, 베이 동 셋, 베이 판정 폭, 부표 방위 문턱 deg, 라이다 만료 s]
persistent Cc Cs
if isempty(Cc), Cc = zeros(3, 5);  Cs = zeros(3, 3); end
pN = prm(1);  bays = prm(2:4);  bw = prm(5);  bth = prm(6);  tmo = prm(7);

%  표식 표는 도크 앞(북 3 m 넘음)에서 북쪽(±60°)을 볼 때만 센다 — 게이트 부표 같은 다른 색 물체를 거름
if pl_new > 0.5 && x > 3 && abs(atan2(sin(psi), cos(psi))) < pi/3
    n = min(6, max(0, round(placard(1))));
    for i = 1:n
        col = round(placard(1 + 3*(i-1) + 1));
        shp = round(placard(1 + 3*(i-1) + 2));
        a   = psi + placard(1 + 3*(i-1) + 3)*pi/180;
        if cos(a) > 0.3 && x < pN - 3
            e = y + (pN - x)*tan(a);
            [dm, j] = min(abs(bays(:) - e));
            if dm < bw
                if col >= 1 && col <= 5, Cc(j, col) = Cc(j, col) + 1; end
                if shp >= 1 && shp <= 3, Cs(j, shp) = Cs(j, shp) + 1; end
            end
        end
    end
end
bay_col = zeros(3, 1);  bay_shp = zeros(3, 1);  bay_n = zeros(3, 1);
for j = 1:3
    [mc, ic] = max(Cc(j, :));
    [ms, is] = max(Cs(j, :));
    if mc > 0, bay_col(j) = ic; end
    if ms > 0, bay_shp(j) = is; end
    bay_n(j) = sum(Cc(j, :));
end

buoy_col = 0;
if by_new > 0.5 && buoy(1) > 0.5 && abs(buoy(2)) < bth
    buoy_col = round(buoy(1));
end

rg = ranges(:);
if rg_age > tmo
    rg = 40*ones(size(rg));
end
for k = 1:numel(rg)
    if rg(k) <= 0.05, rg(k) = 40; end              % 첫 메시지 전의 0 은 "안 보임"
end
end

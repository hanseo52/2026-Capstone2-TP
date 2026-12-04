function [bay_col, bay_shp, bay_n, buoy_col, rg] = TP_auto_PercepFuse(x, y, psi, placard, pl_new, buoy, by_new, ranges, rg_age, vlm, vl_new, sfm, prm)
%#codegen
% 인지 융합 — Perception/Fuse 블록의 원본 (오프라인·VRX 공용)
%   카메라가 낸 "화면 속 방위" 를 월드의 베이 번호로 바꾸고, 여러 장을 투표로 모은다
%
%   표식 : 방위선을 표식 판의 북 좌표(placard_N)까지 늘여 동 좌표를 구하고, 가장 가까운 베이에 표를 준다
%          베이마다 색 표 · 모양 표를 따로 센다 (모양 "모름"=0 은 세지 않음)
%          OpenCV(/tp/placard) 표와 VLM(/tp/placard_vlm) 표를 따로 모으고, percep_mode 로 고른다
%            0 OpenCV 만 (기본 — VLM 표는 보지도 않음)
%            1 VLM    — VLM 표가 있으면 그것만. DockLook 에 들어와 vlm_wait 초가 지나도 없으면 OpenCV
%            2 융합   — OpenCV 표 + VLM 표 (VLM 한 번 = vlm_weight 표). VLM 을 vlm_wait 초까지 기다림
%            1 · 2 모두 VLM 답이 하나 왔으면 두 번째 답을 min(vlm_wait + 6, 24) 초까지 더 기다린 뒤 판정 (아래 VLM_MIN)
%   부표 : 정면 ±문턱 안의 것만 그 부표로 본다 (옆에 보이는 다른 부표를 거름)
%   거리 : 오래된 라이다 값은 "안 보임"(40 m)으로 바꾼다
%   sfm  : 한 스텝 늦춘 Stateflow 상태 번호 (5 = DockLook) — VLM 을 기다린 시간을 잰다
%   prm = [placard_N, 베이 동 셋, 베이 판정 폭, 부표 방위 문턱 deg, 라이다 만료 s,
%          percep_mode, vlm_weight, vlm_wait s, Ts]
%   VLM 은 답을 VLM_MIN(2) 개 모은 뒤에 판정 — 답 하나(= vlm_weight 표)로 판정이 끝나면 첫 사진의 오독 하나가 그대로 결과가 됨
%   (12-03 가제보 : 첫 사진에서 동쪽 끝 빨강 세모를 3/3 잘못 읽고 두 번째부터 맞음). 두 번째 답은 min(vlm_wait + 6, 24) 초까지 기다림
persistent Cc Cs Vc Vs t5 nV
if isempty(Cc)
    Cc = zeros(3, 5);  Cs = zeros(3, 3);  Vc = zeros(3, 5);  Vs = zeros(3, 3);  t5 = 0;  nV = 0;
end
VLM_MIN = 2;
pN = prm(1);  bays = prm(2:4);  bw = prm(5);  bth = prm(6);  tmo = prm(7);
pm = round(prm(8));  vw = prm(9);  vwait = prm(10);  Ts = prm(11);

%  표식 표는 도크 앞(북 3 m 넘음)에서 북쪽(±60°)을 볼 때만 센다 — 게이트 부표 같은 다른 색 물체를 거름
facing = x > 3 && abs(atan2(sin(psi), cos(psi))) < pi/3;
if pl_new > 0.5 && facing
    [Cc, Cs] = vote(Cc, Cs, placard, 1, x, y, psi, pN, bays, bw);
end
if pm > 0 && vl_new > 0.5 && facing
    [Vc, Vs] = vote(Vc, Vs, vlm, vw, x, y, psi, pN, bays, bw);
    nV = nV + 1;
end

if round(sfm) == 5, t5 = t5 + Ts; else, t5 = 0; end
haveV = sum(Vc(:)) > 0;
waitV = (~haveV && t5 < vwait) || (haveV && nV < VLM_MIN && t5 < min(vwait + 6, 24));   % VLM 답을 기다리는 중 — DockLook 25 s 강제 종료 전에 판정
Uc = Cc;  Us = Cs;  hold_off = false;
if pm == 1
    if haveV
        Uc = Vc;  Us = Vs;
    end
    if waitV, hold_off = true; end                   % VLM 응답을 기다림 — 판정을 미룸
elseif pm == 2
    Uc = Cc + Vc;  Us = Cs + Vs;
    if waitV, hold_off = true; end
end

bay_col = zeros(3, 1);  bay_shp = zeros(3, 1);  bay_n = zeros(3, 1);
for j = 1:3
    [mc, ic] = max(Uc(j, :));
    [ms, is] = max(Us(j, :));
    if mc > 0, bay_col(j) = ic; end
    if ms > 0, bay_shp(j) = is; end
    if ~hold_off, bay_n(j) = sum(Uc(j, :)); end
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

% =====================================================================
function [C, S] = vote(C, S, pl, w, x, y, psi, pN, bays, bw)
%  [n, (색 모양 방위deg) x 6] 을 베이별 색 표 · 모양 표에 더한다 (한 표 = w)
n = min(6, max(0, round(pl(1))));
for i = 1:n
    col = round(pl(1 + 3*(i-1) + 1));
    shp = round(pl(1 + 3*(i-1) + 2));
    a   = psi + pl(1 + 3*(i-1) + 3)*pi/180;
    if cos(a) > 0.3 && x < pN - 3
        e = y + (pN - x)*tan(a);
        [dm, j] = min(abs(bays(:) - e));
        if dm < bw
            if col >= 1 && col <= 5, C(j, col) = C(j, col) + w; end
            if shp >= 1 && shp <= 3, S(j, shp) = S(j, shp) + w; end
        end
    end
end
end

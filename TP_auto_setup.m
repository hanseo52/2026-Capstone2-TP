%% TP_auto_setup.m — 자율주행 종합임무의 설정값 (오프라인 · VRX 공용)
%
%   >> TP_auto_setup          ← **한 번만 실행**하면 모델에 필요한 변수가 전부 생긴다
%   그다음 TP_auto_offline.slx 또는 TP_auto_vrx.slx 를 열고 Run 만 누르면 된다.
%   값을 고쳤으면 이 파일을 **다시 한 번** 실행한다 (Run 이 이 파일을 다시 돌리지 않는다)
%
%   이 폴더(TP_auto) 하나만으로 돈다 — 다른 폴더를 path 에 넣지 않는다.
%   0 절은 수동 조종(TP_manual_setup)과 같은 값을 옮겨 적은 것이다 (시간·원점·추진기·선체 계수·ROS).
%   1 절부터가 **임무 · 유도 · 제어 · 인지** 값이다.
%   좌표는 모두 NED [북 동] [m]. 출처는 해양누리 월드 (WSL ~/TP_auto/world/haeyangnuri.sdf)
%
%   이 값들은 Stateflow 차트(Mission/MissionFSM)의 Parameter 로 들어간다.
%   **값을 바꿔도 되지만 행렬의 크기는 바꾸지 말 것** — 바꾸면 build_tp_auto 를 다시 돌린다

%% 0. 경로와 공통값 (수동 조종과 같은 값)
addpath(fileparts(mfilename('fullpath')));

%  시간
Ts_tp    = 0.05;                 % 제어·통신 주기 [s] (20 Hz — GPS 가 약 20 Hz 로 온다)
% T_end_tp = 900;                  % 최대 실행 시간 [s]
T_end_tp = 600;

%  월드 원점 — 3·15 해양누리공원 앞 수역 (가제보 ENU 원점의 위도·경도)
lat0_tp = 35.1862095;            % [deg]
lon0_tp = 128.5665903;           % [deg]

%  추진기 배치와 한계 (6주차 W06_setup.m 5절)
half_beam = 1.027135;            % 선미 좌·우 추진기의 좌우 반폭 [m]
l_bow     = 0.75;                % 선수추진기의 x 위치 [m] (선체 중심에서 앞으로)
F_max     = 500;                 % 선미 추진기 추력 한계 [N]
F_bow_max = 250;                 % 선수추진기 추력 한계 [N]
alloc_prm = [half_beam; l_bow; F_max; F_bow_max];

%  선체 계수 — 오프라인 운동모델만 쓴다 (6주차 W06_setup.m 7절)
m_usv = 226.5;   Izz = 653;
Xu = 100;  Xuu = 150;
Yv = 100;  Yvv = 100;
Nr = 800;  Nrr = 800;
usv_p = [m_usv; Izz; Xu; Xuu; Yv; Yvv; Nr; Nrr; half_beam; l_bow];
x0_tp = [0; 0; 0; -32; 0; 0];    % 오프라인 출발 상태 [u v r x_n y_n psi] — 출발선 (북 -32, 동 0), 선수 북

%  GPS 안테나 자리 — 선체 중심에서 뒤로 [m] (요구조건 7-1 절 실측)
d_gps = 0.85;

%  GCS 화면
animate      = 1;                % 1 = GCS 를 띄운다, 0 = 띄우지 않는다
boat_scale   = 3.0;              % 지도 위 선체 확대 배율 (전장 4.9 m)
gcs_view     = [-105 50 -130 45];% 지도 범위 [북최소 북최대 동최소 동최대] [m]
basemap_name = 'satellite';      % 인터넷이 없으면 다음 지도로 넘어간다

%  위치유지 판정 (요구조건 3-2 절) — 5 m 이내 · 0.1 m/s 이하 · 5 초
hold_radius = 5.0;   hold_speed = 0.1;   hold_time = 5.0;

%  ROS
ros_domain_id = '7';             % WSL 에서 가제보를 띄울 때 준 ROS_DOMAIN_ID 와 같아야 한다

%% 1. 지정 표식 — 경기 당일 주어지는 것. [색 모양]
% ---------------------------------------------------------!!!!!!!!!!!!!!!!!!!!!!
%     색   1 파랑 · 2 초록 · 3 빨강 · 4 노랑 · 5 주황
%     모양 1 네모 · 2 원형 · 3 삼각형(세모)
%     월드의 베이 : 서 파랑 네모 [1 1] · 가운데 초록 원 [2 2] · 동 빨강 세모 [3 3]

dock_tgt = [1 1];   % 파랑 네모
dock_skip = 0;      % 1 = 도킹을 건너뜀 (WP1 → 도크 서쪽 경유점 → 탐색). 0 = 도킹까지 함

%  표식 인지 방식 — 언제든 0 으로 되돌리면 지금까지와 똑같이 돈다
percep_mode = 0;    % 0 = OpenCV 만 (기본) · 1 = VLM (가산 F2) · 2 = OpenCV + VLM 융합
                    %   1 · 2 는 VRX 에서 인지 노드가 DockLook 때만 VLM 을 부름 (WSL 에 GEMINI_API_KEY 필요)
                    %   VLM 이 vlm_wait 초 안에 답하지 않으면 OpenCV 표로 판정 — 본 임무는 멈추지 않음
vlm_weight = 6;     % VLM 응답 한 번을 표 몇 장으로 칠지 (융합 때 OpenCV 표와 섞는 비율)
vlm_wait   = 8;     % DockLook 에서 VLM 응답을 기다리는 최대 시간 [s]

%  도킹 명령 대기 — WP1 위치유지가 끝난 뒤 그 자리에 서서 도킹 표식 명령(/tp/cmd)을 기다림
%    WSL 에서 :  bash cmd.sh 빨강 삼각      (또는  bash cmd.sh 1 1)
%    명령이 오면 그 표식으로, cmd_timeout 초 안에 안 오면 dock_tgt 로 도킹 — 사람이 아무것도 안 해도 완주함
%    주의 : 채점 주행에서 사람이 넣는 명령은 '수동 개입'(실격)으로 볼 수 있음 — 채점은 0 으로 (조교 확인 전까지)

wait_cmd    = 0;    % 0 = 기다리지 않고 dock_tgt 로 바로 도킹 (기본) · 
                    % 1 = 명령을 기다림
cmd_timeout = 60;   % 명령을 기다리는 최대 시간 [s]

%  시험용 — 채점 주행은 반드시 0 (구간을 끊어 돌리면 실격, 요구조건 4-G)
start_at = 0;       % 0 = 출발선부터 전 구간 · 1 = WP1 위치유지점에서 시작해 (명령 대기 →) 도킹만 하고 끝냄

%% 2. 임무 지점
gate_pts = [-26.0 0.0; -20.5 2.6; -15.0 2.6; -9.5 0.0; -4.0 -2.6; 1.5 -2.6];   % 게이트 중심 6
wp1_pt   = [ 6.6 -2.9];          % WP1 위치유지점 — 게이트 6 에서 곧장 북쪽 LOS 로 들어와 섬 (옆걸음 없음)
                                 %   부표(10,0)까지 4.5 m (링 5 m 안). 선수 우현 모서리~부표 1.4 m
dock_look_pre = [13.0 -6.5];     % WP1 부표 서쪽으로 크게 돌아감 (진행선~부표 4 m)

dock_look = [16.0  0.0];         % 표식 셋이 한 화면에 드는 자리 (표식까지 13.4 m, 좌우 ±33° < 화각 ±40°)
                                 %   부표 북쪽 6 m — 선미가 부표에 걸리지 않음 (14 m 일 때 선미~부표 1 m 남짓)
dock_bays = [-8.6 0 8.6];        % 베이 중심 동 [서 가운데 동]
dock_N0   = 17.0;                % 베이 앞 정렬점 북
dock_N1   = 25.5;                % 베이 안 정지점 북 (입구 22.5, 뒷벽 29.8)
dock_exit = [18.0 -16.0];        % 도크 서쪽 모서리를 돌아 나가는 점

buoy_pts  = [28 -31; 23 -57; 7 -42];     % 탐색 부표 (빨강 · 초록 · 노랑 순서로 돈다)
buoy_def_dir = [1 1 -1];                 % 색을 못 읽었을 때만 쓰는 선회 방향 (로그에 남김)
look_D    = 10.0;                        % 부표 몇 m 앞에서 색을 볼 것인가
orbit_R   = 5.5;   % 선회 반경 [m]

wp2_pts   = [-2.0 -28.0; -9.0 -22.5];    % 장애물 경계 북동 모서리(-8,-30)를 피해 들어감
wp2_pt    = [-11.5 -22.5];       % WP2 위치유지점 (부표 (-14,-20) 에서 3.5 m)
%  장애물 구간 — 큰길(지도)만 준다. 장애물은 라이다로 피한다 (VFH)
%    진입 게이트 → 목 넷(차단벽 끝) 사이 → 종료 게이트
obs_pts = [-15.0 -30.0                % 진입 게이트 한가운데
           -16.5 -34.0                % 1 열 북쪽 목
           -27.0 -39.0
           -37.0 -44.0                % 2 열 남쪽 목
           -27.0 -49.0
           -16.5 -54.0                % 3 열 북쪽 목
           -27.0 -59.0
           -37.0 -64.0                % 4 열 남쪽 목
           -38.5 -68.0
           -39.0 -71.5];              % 종료 게이트를 지남
goal_pt = [-39.0 -74.5];

if start_at == 1                 % 도킹만 시험 — 배를 WP1 위치유지점에 북쪽을 보고 둠
    x0_tp = [0; 0; 0; wp1_pt(1); wp1_pt(2); 0];      % 오프라인 출발 상태
end                              %   VRX 는 Run 할 때 InitFcn 이 같은 자리로 옮김 (set_pose)

%% 3. 속도 [m/s] · 판정
v_gate    = 1.0;   % ① 게이트 구간
v_transit = 4.0;   % 구간 사이 이동 (WP1·도킹 출구·탐색·WP2 로 갈 때)
% v_orbit   = 1.2;   % ④ 부표 선회
v_orbit   = 5.0;
v_obs     = 1.5;   % ⑥ 장애물 구간

hold_T = 6.0;                    % 위치유지 정지 시간 [s] (규정 5 s + 여유)

%% 4. 유도
Delta_tp  = 3.5;                 % LOS 전방주시거리 [m]

K_pos     = 0.4;                 % HOLD 위치 오차 → 속도 지령 [1/s] (6주차)
head_gate = [3 12];              % HOLD : 선수각 오차가 3° 안이면 그대로, 12° 넘으면 위치 지령 0

orbit_k   = 0.5;                 % 선회 벡터필드 — 반경 오차에 얼마나 세게 끌어당길지 [1/m]

D_look    = 8.0;                 % VFH : 이 거리 안의 점만 본다 [m]
R_keep    = 2.3;                 % VFH : 진행선에서 이만큼 옆까지 비어 있어야 한다 (반폭 1.23 + 1.07)

fence     = [-46 -8 -70 -30 2.0];% 가상경계선 [북최소 북최대 동최소 동최대 여유] — 넘는 방향은 막음

avoid_mode = 1;                  % 장애물 구간 
                                 % 0 = 통로점(obs_pts) 따라 VFH (기본) · 
                                 % 1 = 목표점(종료 게이트)만 주고 VFH
prm_g = [Ts_tp; Delta_tp; K_pos; head_gate(:); orbit_R; orbit_k; D_look; R_keep; fence(:); avoid_mode];

%% 5. 제어 — 5·6주차와 같은 게인
Kp_psi = 400;   Kd_psi = 200;
Kp_u   = 300;   Ki_u   = 100;
Kp_v   = 300;   Ki_v   = 100;
ctl_gain = [Kp_psi; Kd_psi; Kp_u; Ki_u; Kp_v; Ki_v];
ctl_lim  = [Xu; Xuu; Yv; Yvv; 2*F_max; F_bow_max; 2*F_max*half_beam; Ts_tp];

%% 6. 인지 이음새 — 토픽 (WSL 의 tp_auto_percep.py 가 냄)
%     /tp/placard  [n, (색 모양 방위deg) x 6]   19 칸
%     /tp/buoy     [색 방위deg 면적]             3 칸
%     /tp/ranges   72 칸 — 선체 중심 기준 5° 간격 최근접 거리 [m]. 1 번 칸 -180°, 우현 +
placard_N = 29.38;               % 표식 판의 북 좌표 (뒷벽 남쪽 면)
n_bins    = 72;
percep_timeout = 1.0;            % 라이다 값이 이보다 오래되면 "안 보임" 으로 둔다 [s]
prm_f = [placard_N; dock_bays(:); 3.0; 20; percep_timeout; percep_mode; vlm_weight; vlm_wait; Ts_tp];
%        [표식 북, 베이 셋, 베이 판정 폭 m, 부표 정면 문턱 deg, 라이다 만료 s, 인지 모드, VLM 무게, VLM 대기 s, Ts]

%% 7. 상태 이름 — Stateflow 차트의 상태 순서와 **같아야** 한다 (GCS 가 이 표로 이름을 띄움)
sf_names = {'Wait','Gate','WP1Go','WP1Hold','DockLookGo','DockLook','DockGo','DockAlign', ...
            'DockIn','DockOut','DockExit','SearchGo','SearchLook','SearchOrbit', ...
            'WP2Go','WP2Hold','Avoid','Goal','Finish','CmdWait'};   % CmdWait = 19 (맨 뒤)

sf_desc  = {'센서 대기','① 항로추종 — 게이트 여섯','② WP1 로 감','② WP1 위치유지', ...
            '③ 도킹 — 표식 보러 감','③ 도킹 — 표식 판정','③ 도킹 — 베이 앞으로','③ 도킹 — 선수 서쪽 정렬', ...
            '③ 도킹 — 옆걸음 진입','③ 도킹 — 옆걸음 이탈','③ 도킹 — 도크를 벗어남','④ 탐색 — 부표로 감', ...
            '④ 탐색 — 색 판정','④ 탐색 — 선회','⑤ WP2 로 감','⑤ WP2 위치유지','⑥ 장애물회피 (라이다 VFH)', ...
            '⑦ 종료 게이트 통과·정지','완료','② 도킹 명령 대기 (/tp/cmd)'};

%% 8. 가제보 — Run 할 때 InitFcn 이 배를 풀어 줌 (WSL 의 gz 를 부름). 직접 풀 거면 0
auto_release = 1;
gz_partition = 'hy1';           % run_all.sh 와 같아야 함

%% 9. GCS · 로그 플롯
plot_after    = 1;              % 1 = 주행이 끝나면 TP_auto_plot 으로 기록 한 장을 띄우고 img/ 에 남김
gcs_window    = 120;
animate_every = 0.5;

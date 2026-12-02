function TP_auto_init(mdl)
%TP_AUTO_INIT  자율주행 모델의 InitFcn — Run 만 누르면 되게 한다
%
%   1. 경로        이 폴더만
%   2. 설정        **돌리지 않는다** — TP_auto_setup 을 한 번 실행해 둔 값을 그대로 씀.
%                  변수가 아예 없을 때(MATLAB 을 막 켰을 때)만 한 번 대신 돌려 준다
%   3. VRX 준비    (`*_vrx` 만) ROS 2 서버 고장 검사 · Domain ID · 토픽 확인 · RTF → 페이싱 · 배 풀기
%   4. GCS         TP_auto_gcs 창을 첫 스텝 전에 세움

mdl  = char(mdl);
here = fileparts(get_param(mdl, 'FileName'));
addpath(here);

if ~evalin('base', 'exist(''prm_g'', ''var'') && exist(''Ts_tp'', ''var'')')
    fprintf('[%s] 설정 변수가 없어 TP_auto_setup 을 한 번 돌린다\n', mdl);
    evalin('base', 'TP_auto_setup');
end
TP_auto_panel(mdl, 'apply');                       % 맨 위 '설정판' 값을 setup 값 위에 씌움 (판이 없으면 아무것도 안 함)
B = @(v) evalin('base', v);

if endsWith(mdl, '_vrx')
    TP_auto_rosfix();                              % 표준 핸들이 죽은 MATLAB 이면 고침 (멀쩡하면 아무것도 안 함)
    dom = B('ros_domain_id');
    try
        prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
        dp = double(prof{1}.DomainID);
    catch
        dp = [];
    end
    if ~isempty(dp) && dp ~= str2double(dom)
        error('TP_auto:domain', ['Simulink ROS 프로필의 Domain ID 는 %d, ros_domain_id 는 %s 이다.\n' ...
              '  Simulink 툴스트립 시뮬레이션 -> ROS 네트워크 에서 Domain ID 를 %s 로 바꾸고 다시 Run'], dp, dom, dom);
    end
    setenv('ROS_DOMAIN_ID', dom);
    fprintf('\n[%s] VRX 준비 1/2 — ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, dom);
    tl = ros2('topic', 'list');
    need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
            '/wamv/sensors/position/ground_truth_odometry'};
    miss = need(~ismember(need, tl));
    if ~isempty(miss)
        error('TP_auto:notopic', ['가제보 토픽이 안 보임 : %s\n' ...
              '  WSL 에서  cd ~/TP_auto && bash run_all.sh'], strjoin(miss, ', '));
    end
    pc = {'/tp/placard', '/tp/buoy', '/tp/ranges'};
    miss = pc(~ismember(pc, tl));
    if ~isempty(miss)
        error('TP_auto:nopercep', ['인지 노드 토픽이 안 보임 : %s\n' ...
              '  WSL 에서  cd ~/TP_auto && bash ros/run_percep.sh  (run_all.sh 가 함께 띄움)'], strjoin(miss, ', '));
    end
    fprintf('     OK — 가제보 · 인지 노드 토픽 모두 보임\n');
    if B('start_at') == 1                          % 시험용 — 배를 WP1 위치유지점으로 옮김 (선수 북)
        wp = B('wp1_pt');
        %  ENU — x 동 · y 북, yaw 90° (북을 봄). wsl.exe 인자 안의 \" 는 bash 에 " 로 넘어감
        req = ['''name: \"wamv\", position: {x: ' num2str(wp(2)) ', y: ' num2str(wp(1)) ...
               ', z: 0}, orientation: {z: 0.7071068, w: 0.7071068}'''];
        cmd = ['wsl.exe -e bash -lc "export GZ_PARTITION=' B('gz_partition') '; ' ...
               'gz service -s /world/haeyangnuri/set_pose --reqtype gz.msgs.Pose ' ...
               '--reptype gz.msgs.Boolean --timeout 3000 --req ' req '"'];
        [st, o] = system(cmd);
        if st ~= 0 || ~contains(o, 'true')
            error('TP_auto:setpose', '시험 시작점(WP1)으로 배를 옮기지 못함 : %s', strtrim(o));
        end
        pause(3);
        fprintf('     [시험] start_at = 1 — 배를 WP1 위치유지점 (북 %.1f, 동 %.1f) 으로 옮김. 도킹만 하고 끝남\n', wp(1), wp(2));
    end
    fprintf('[%s] VRX 준비 2/2 — RTF 측정 (10 초)\n', mdl);
    nd = ros2node(sprintf('/tp_auto_rtf_%d', randi(9999)));
    sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
    m0 = receive(sb, 15);  w = tic;
    t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
    pause(10);
    m1 = receive(sb, 15);  tw = toc(w);
    t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
    clear sb nd
    RTF = (t1 - t0)/tw;
    assignin('base', 'TP_RTF', RTF);
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF, 0.1), 1.0)));
    fprintf('     배 (북 %.2f, 동 %.2f) m,  RTF = %.3f → 페이싱\n', ...
            m0.pose.pose.position.y, m0.pose.pose.position.x, RTF);
    if B('start_at') == 0 && hypot(m0.pose.pose.position.y + 32, m0.pose.pose.position.x) > 3
        warning('TP_auto:start', '배가 출발선(북 -32, 동 0)에 있지 않음 — 월드를 다시 띄울 것 (구간을 끊어 돌리면 실격)');
    end
    if B('auto_release')
        cmd = sprintf(['wsl.exe -e bash -lc "export GZ_PARTITION=%s; ' ...
                       'gz topic -t /vrx/release -m gz.msgs.Empty -p ''''"'], B('gz_partition'));
        [st, o] = system(cmd);
        if st == 0
            fprintf('     배를 풀었다 (/vrx/release)\n');
        else
            warning('TP_auto:release', ['배를 풀지 못함 (%s)\n  WSL 에서 직접 : export GZ_PARTITION=%s; ' ...
                    'gz topic -t /vrx/release -m gz.msgs.Empty -p ""'], strtrim(o), B('gz_partition'));
        end
    end
end

TP_auto_gcs('init', mdl);
fprintf('[%s] 지정 표식 [색 %d · 모양 %d],  장애물 큰길 %d 점\n', mdl, B('dock_tgt(1)'), ...
        B('dock_tgt(2)'), size(B('obs_pts'), 1));
end

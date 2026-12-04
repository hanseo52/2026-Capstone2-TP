function R = exp_run(id, method, bay, buoy, opts)
%EXP_RUN  가제보 반복 실험 한 회차 — 초기화 → 기동 → 설정판(이번 회차만) → 주행 → 기록 · 채점 → 끄기
%
%   R = exp_run('M2_B1_R01', 2, [1 1], 0)
%   R = exp_run('M3_Y_R03', 3, [3 3], 4, struct('record', true))
%     method 1 기본 웨이포인트 (게이트 0 좌표 · 장애물 0 통로점 · 인지 0 OpenCV · 탐색 0 셋)
%            2 카메라 · 라이다  (게이트 2 카메라+라이다 · 장애물 1 목표점 VFH · 인지 0 · 탐색 0)
%            3 가산 VLM         (게이트 2 · 장애물 1 · 인지 1 VLM · 탐색 1 지정 색)
%     bay  도킹 표식 [색 모양] · buoy  탐색 방식 1 의 부표 색 (1 빨강 2 초록 4 노랑, 방식 1 · 2 는 0)
%   결과 폴더 exp_runs/<id>/ (이미 있으면 _2, _3 … — 덮어쓰지 않음)
%   알고리즘 · 파라미터는 건드리지 않음. 설정판 값만 이번 회차 동안 바꾸고 되돌리며 모델은 저장하지 않음
if nargin < 5, opts = struct(); end
if ~isfield(opts, 'record'), opts.record = false; end
TP = 'C:\Users\user\Desktop\[26-2]\TP_auto';  WTP = '/mnt/c/Users/user/Desktop/[26-2]/TP_auto';
X = fullfile(TP, 'tools', 'exp');  WX = [WTP '/tools/exp'];
base = fullfile(TP, 'exp_runs');  if ~exist(base, 'dir'), mkdir(base); end
out = fullfile(base, id);  k = 1;
while exist(out, 'dir'), k = k + 1; out = fullfile(base, sprintf('%s_%d', id, k)); end
mkdir(out);  [~, leaf] = fileparts(out);  wout = [WTP '/exp_runs/' leaf];
cd(TP);  addpath(TP);  addpath(fullfile(TP, 'tools'));  addpath(X);
P = struct('id', leaf, 'method', method, 'bay', bay, 'buoy', buoy, 'search_mode', double(method == 3), ...
           'gate_mode', ifelse(method == 1, 0, 2), 'avoid_mode', double(method ~= 1), 'percep_mode', double(method == 3), ...
           'record', opts.record, 'started', datestr(now, 'yyyy-mm-dd HH:MM:SS'));
R = struct('P', P, 'dir', out, 'stage', '', 'error', '');
lg = fopen(fullfile(out, 'driver.log'), 'w', 'n', 'UTF-8');  cl = onCleanup(@() fclose(lg));
note = @(s) fprintf(lg, '[%s] %s\n', datestr(now, 'HH:MM:SS'), s);

%% 1. 초기화
R.stage = '초기화';
[~, a] = system(['wsl.exe -e bash "' WX '/exp_reset.sh"']);  note(strtrim(a));  P.reset = strtrim(a);
[~, vl0] = system('wsl.exe -e bash -c "wc -l < /tmp/tp_vlm_log.jsonl 2>/dev/null || echo 0"');  vl0 = str2double(strtrim(vl0));
if isnan(vl0), vl0 = 0; end

%% 2. 기동 + 감시
R.stage = '가제보 기동';
[~, b] = system(['wsl.exe -e bash "' WX '/exp_start.sh" "' wout '"']);  note(strtrim(b));  P.start = strtrim(b);
wstop = fullfile(out, 'winmon.stop');
wps = fullfile(tempdir, 'exp_winmon.ps1');  copyfile(fullfile(X, 'exp_winmon.ps1'), wps);   % -File 은 경로의 [26-2] 를 못 받음
ps = System.Diagnostics.ProcessStartInfo('powershell.exe', sprintf('-NoProfile -ExecutionPolicy Bypass -File "%s" -Out "%s" -Stop "%s"', ...
     wps, fullfile(out, 'monitor_win.csv'), wstop));
ps.CreateNoWindow = true;  ps.UseShellExecute = false;  System.Diagnostics.Process.Start(ps);
if opts.record, R.rec = rec_start(out, WTP); note('녹화 시작'); end

%% 3. 설정판 (이번 회차만)
mdl = 'TP_auto_vrx';  load_system(mdl);  pb = [mdl '/설정판'];
names = {'gate_mode', 'avoid_mode', 'percep_mode', 'search_mode', 'buoy_tgt', 'dock_col', 'dock_shp', 'dock_skip', 'wait_cmd', 'use_panel'};
hasAlg = ~isempty(Simulink.Mask.get(pb).getParameter('avoid_alg'));   % 회피 방식 칸 (patch_avoidalg) — 실험은 VFH(0) 로 고정
if hasAlg, names{end+1} = 'avoid_alg'; end
keep = cellfun(@(p) get_param(pb, p), names, 'uni', 0);
setopt(pb, 'gate_mode', P.gate_mode);  setopt(pb, 'avoid_mode', P.avoid_mode);  setopt(pb, 'percep_mode', P.percep_mode);
setopt(pb, 'search_mode', P.search_mode);  setopt(pb, 'buoy_tgt', max(buoy, 1));
setopt(pb, 'dock_col', bay(1));  setopt(pb, 'dock_shp', bay(2));
set_param(pb, 'dock_skip', 'off', 'wait_cmd', 'off', 'use_panel', 'on');
if hasAlg, setopt(pb, 'avoid_alg', 0); end
P.panel = cell2struct(cellfun(@(p) get_param(pb, p), [names {'v_gate','v_transit','v_orbit','v_obs','u_max'}], 'uni', 0), ...
                      [names {'v_gate','v_transit','v_orbit','v_obs','u_max'}], 2);

%% 4. 주행
R.stage = '주행';
evalin('base', 'TP_auto_setup; animate = 0;');
if opts.record                                                 % 녹화 회차 : GCS 를 켜서 화면 위 오른쪽 1280 x 930 에 엶 (MATLAB 좌표는 왼쪽 아래 원점)
    s0 = get(0, 'ScreenSize');
    assignin('base', 'animate', 1);  assignin('base', 'gcs_outer', [s0(3) - 1280 + 1, s0(4) - 930 + 1, 1280, 930]);
else
    evalin('base', 'clear gcs_outer');
end
if isfield(opts, 'setcode') && ~isempty(opts.setcode), evalin('base', opts.setcode); P.setcode = opts.setcode; end   % 이번 회차만 바꾸는 설정 (시험용)
P.sim_start = posixtime(datetime('now', 'TimeZone', 'local'));
gz_out = [];  tic;
try
    txt = evalc('gz_out = sim(Simulink.SimulationInput(mdl));');
catch ME
    txt = '';  R.error = ME.message;  note(['sim 오류 : ' ME.message]);
end
P.wall_s = toc;  P.sim_end = posixtime(datetime('now', 'TimeZone', 'local'));
for i = 1:numel(names), set_param(pb, names{i}, keep{i}); end
set_param(mdl, 'Dirty', 'off');
fid = fopen(fullfile(out, 'console.txt'), 'w', 'n', 'UTF-8'); fwrite(fid, txt, 'char'); fclose(fid);
P.gps_lost_warn = numel(strfind(txt, '손실된 메시지'));

%% 5. 감시 멈춤 · 로그 모음
if opts.record, rec_stop(R.rec); note('녹화 끝'); end
fclose(fopen(wstop, 'w'));
system(['wsl.exe -e bash -c "touch /tmp/exp_monitor.stop; sleep 1; cp /tmp/tp_auto_gz.log /tmp/tp_auto_percep.log ''' wout '/'' 2>/dev/null; ' ...
        'tail -n +' num2str(vl0 + 1) ' /tmp/tp_vlm_log.jsonl > ''' wout '/vlm_log.jsonl'' 2>/dev/null"']);
R.stage = '끄기';
[~, a] = system(['wsl.exe -e bash "' WX '/exp_reset.sh"']);  note(['끝 ' strtrim(a)]);
img = dir(fullfile(TP, 'img', 'run_TP_auto_vrx_*.png'));
img = img([img.datenum] >= datenum(P.started, 'yyyy-mm-dd HH:MM:SS') - 1/86400);
for i = 1:numel(img), copyfile(fullfile(img(i).folder, img(i).name), out); end

%% 6. 채점 · 저장
R.stage = '채점';
S = [];  C = [];  D = [];  chk = '';
if ~isempty(gz_out)
    save(fullfile(out, 'gz_out.mat'), 'gz_out');
    L = gz_out.log_tp;  D = squeeze(L.Data);  if size(D, 1) ~= numel(L.Time), D = D.'; end
    D = D(D(:, 15) > 0.5, :);
end
if ~isempty(D) && size(D, 1) > 20
    try, chk = evalc('TP_auto_check(''vrx'', gz_out);'); catch ME, chk = ['TP_auto_check 오류 : ' ME.message]; end
    C = exp_collision(D);  S = exp_score(D, P, C);
    writetable(array2table(D, 'VariableNames', {'x_n','y_n','psi','u','v','r','FL','FR','FB','X','Y','N','x_true','y_true','valid','t', ...
               'sf_mode','psi_cmd','u_cmd','v_cmd','x_cmd','y_cmd','gmode','dock_e','odir','turns','bcol','oa','tgt_col','tgt_shp'}), ...
               fullfile(out, 'log_tp.csv'));
    if ~isempty(C.events), writetable(struct2table(C.events), fullfile(out, 'collision_events.csv')); end
    traj_plot(D, C, P, S, fullfile(out, 'trajectory_events.png'));
    R.stage = '완료';
else
    R.error = strtrim([R.error ' 로그가 비었거나 너무 짧음']);
end
fid = fopen(fullfile(out, 'check_original.txt'), 'w', 'n', 'UTF-8'); fwrite(fid, chk, 'char'); fclose(fid);
close all force                                                % 회차마다 쌓이는 로그 플롯 창을 닫음 (다음 회차에 부하가 남지 않게)
R.P = P;  R.S = S;  R.C = C;
save(fullfile(out, 'result.mat'), 'R', 'D');
fid = fopen(fullfile(out, 'params.json'), 'w', 'n', 'UTF-8'); fwrite(fid, jsonencode(P, 'PrettyPrint', true), 'char'); fclose(fid);
if ~isempty(S)
    fprintf('%s : %.1f s 완주 %d 미션 %d | 접촉 %d 위험 %d 주의 %d · 최소 %.2f m | 자동 원본 %d · 방식 %d/%d\n', leaf, S.T_total, S.finished, ...
            S.mission_ok, C.n_contact, C.n_danger, C.n_caution, C.min_clear, S.auto_orig, S.auto_method, S.auto_method_max);
else
    fprintf('%s : 결과 없음 — %s (%s)\n', leaf, R.error, R.stage);
end
end

% =====================================================================
function setopt(pb, p, val)
q = Simulink.Mask.get(pb).getParameter(p);
o = q.TypeOptions;  k = find(startsWith(o, sprintf('%d ', val)), 1);
assert(~isempty(k), '설정판 %s 에 %d 가 없음', p, val);
set_param(pb, p, o{k});
end

function s = ifelse(c, a, b), if c, s = a; else, s = b; end, end

function traj_plot(D, C, P, S, f)
fg = figure('Visible', 'off', 'Position', [0 0 1100 900], 'Color', 'w');
ax = axes(fg);  hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');
J = jsondecode(fileread(fullfile(fileparts(mfilename('fullpath')), 'world_geom.json')));  O = J.objects;
if ~iscell(O), O = num2cell(O); end
th = linspace(0, 2*pi, 40);
for j = 1:numel(O)
    o = O{j};
    if ~isempty(regexp(o.model, 'shore', 'once')), continue; end
    if strcmp(o.type, 'circle'), plot(ax, o.e + o.r*sin(th), o.n + o.r*cos(th), 'Color', [.4 .4 .4]);
    else
        ca = cos(o.yaw_ne); sa = sin(o.yaw_ne); B = [-o.hx -o.hy; o.hx -o.hy; o.hx o.hy; -o.hx o.hy; -o.hx -o.hy];
        plot(ax, o.e + B(:,1)*sa + B(:,2)*ca, o.n + B(:,1)*ca - B(:,2)*sa, 'Color', [.4 .4 .4]);
    end
end
scatter(ax, D(:,14), D(:,13), 4, D(:,17), 'filled');  colormap(ax, turbo(20));  caxis(ax, [0 19]);
cb = colorbar(ax);  cb.Label.String = 'Stateflow 상태 번호';
col = struct('contact', [0.85 0 0], 'danger', [1 0.5 0], 'caution', [0.9 0.8 0]);
for k = 1:numel(C.events)
    ev = C.events(k);
    plot(ax, ev.e, ev.n, 'o', 'MarkerSize', 10, 'LineWidth', 2, 'Color', col.(ev.level));
    text(ax, ev.e + 1, ev.n, sprintf('%s %.2f', ev.obj, ev.dmin), 'FontSize', 7, 'Color', col.(ev.level), 'Interpreter', 'none');
end
xlabel(ax, '동 [m]');  ylabel(ax, '북 [m]');
title(ax, sprintf('%s — %.1f s · 미션 %d · 접촉 %d · 위험 %d · 주의 %d (빨강 접촉 · 주황 위험 <0.6 m · 노랑 주의 <1.0 m)', ...
      P.id, S.T_total, S.mission_ok, C.n_contact, C.n_danger, C.n_caution), 'Interpreter', 'none', 'FontSize', 9);
exportgraphics(fg, f, 'Resolution', 110);  close(fg);
end

function r = rec_start(out, WTP)
%  완주 녹화 (가장 큰 모니터) — 위 왼쪽 가제보 · 위 오른쪽 GCS · 가운데 아래 rqt(인식 그림 /tp/vision_image), 빈 곳은 검은 배경
%   1) exp_rec_gui.sh norviz : rqt 를 띄우고 가제보 시점이 배를 따라가게 함 (RViz 는 녹화 안 함)
%   2) exp_xresize.py : 가제보 · rqt 크기는 WSL(X) 쪽에서 맞춤 — Windows 쪽에서 바꾸면 창이 멈춤
%   3) exp_xclick.py : 가제보 오른쪽 패널 셋(Component inspector · Entity tree · View Angle) 의 X 를 눌러 닫음
%   4) 검은 배경(exp_rec_backdrop) → 가제보 · rqt 배치(exp_rec_layout2) → 주행 시작 때 뜨는 GCS 를 맨 위로(exp_rec_gcswatch)
%   GCS 위치 · 크기는 MATLAB 이 base 의 gcs_outer 로 정함 (아래 주행 단계에서 넣음)
XW = [WTP '/tools/exp'];
[~, g] = system(['wsl.exe -e bash "' XW '/exp_rec_gui.sh" norviz']);
pause(5);
[~, z] = system(['wsl.exe -e bash -c "cd ''' XW ''' && python3 exp_xresize.py ''Gazebo Sim'' 1204 833; ' ...
                 'python3 exp_xresize.py rqt_image_view__ImageView 984 365; sleep 2; python3 exp_xclick.py ''Gazebo Sim'' 1162 71 3"']);
r.gui = strtrim([g newline z]);
X = fullfile(fileparts(mfilename('fullpath')));
for nm = {'exp_rec_backdrop.ps1', 'exp_rec_layout2.ps1', 'exp_rec_gcswatch.ps1'}   % PowerShell 5.1 용 BOM 붙은 사본 (경로의 [26-2] 도 피함)
    fid = fopen(fullfile(X, nm{1}), 'r');  b = fread(fid, inf, '*uint8').';  fclose(fid);   % 바이트 그대로 (fileread 는 한글을 다시 인코딩해 깨뜨림)
    if numel(b) < 3 || ~isequal(b(1:3), uint8([239 187 191])), b = [uint8([239 187 191]) b]; end
    fid = fopen(fullfile(tempdir, nm{1}), 'w');  fwrite(fid, b, 'uint8');  fclose(fid);
end
r.bstop = fullfile(tempdir, 'exp_rec_backdrop.stop');  if exist(r.bstop, 'file'), delete(r.bstop); end
system(sprintf('start "" /B powershell -NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File "%s" -Stop "%s"', ...
       fullfile(tempdir, 'exp_rec_backdrop.ps1'), r.bstop));
system(sprintf('start "" /B powershell -NoProfile -WindowStyle Hidden -ExecutionPolicy Bypass -File "%s" -Stop "%s"', ...
       fullfile(tempdir, 'exp_rec_gcswatch.ps1'), r.bstop));      % 같은 Stop 파일로 함께 끝남
pause(3);
[~, L] = system(sprintf('powershell -NoProfile -ExecutionPolicy Bypass -File "%s"', fullfile(tempdir, 'exp_rec_layout2.ps1')));
r.layout = strtrim(L);
a = regexp(L, 'AREA (\d+) (\d+) (\d+) (\d+)', 'tokens', 'once');  a = str2double(a);
ff = dir(fullfile(getenv('LOCALAPPDATA'), 'Microsoft', 'WinGet', 'Packages', 'Gyan.FFmpeg*', '**', 'ffmpeg.exe'));
exe = fullfile(ff(1).folder, ff(1).name);
r.file = fullfile(out, 'recording.mp4');
psi = System.Diagnostics.ProcessStartInfo(exe, sprintf(['-y -f gdigrab -framerate 15 -offset_x %d -offset_y %d -video_size %dx%d -i desktop ' ...
      '-c:v libx264 -preset ultrafast -crf 26 -pix_fmt yuv420p "%s"'], a(1), a(2), a(3), a(4), r.file));
psi.CreateNoWindow = true;  psi.UseShellExecute = false;  psi.RedirectStandardInput = true;  psi.RedirectStandardError = true;
r.proc = System.Diagnostics.Process.Start(psi);
r.err = r.proc.StandardError.ReadToEndAsync();
end

function rec_stop(r)
try
    r.proc.StandardInput.Write('q');  r.proc.StandardInput.Flush();
    r.proc.WaitForExit(20000);
    fid = fopen(strrep(r.file, '.mp4', '_ffmpeg.log'), 'w', 'n', 'UTF-8');
    fprintf(fid, '%s\n%s\n', r.gui, r.layout);  fwrite(fid, char(r.err.Result), 'char');  fclose(fid);
catch
end
fclose(fopen(r.bstop, 'w'));                                   % 검은 배경 창 닫기
end

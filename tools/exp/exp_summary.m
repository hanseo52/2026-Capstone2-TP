function T = exp_summary(pattern)
%EXP_SUMMARY  exp_runs/ 의 회차 결과를 모아 한 표로 — summary_runs.csv · summary_events.csv · summary_stats.txt
%   T = exp_summary()            정식 회차 (M1_* · M2_* · M3_* 중 REC_EXTRA 제외) + 추가 녹화 회차는 따로 표시
TP = 'C:\Users\user\Desktop\[26-2]\TP_auto';  base = fullfile(TP, 'exp_runs');
if nargin < 1, pattern = 'M*'; end
d = dir(fullfile(base, pattern));  d = d([d.isdir]);
rows = {};  evs = {};
for i = 1:numel(d)
    f = fullfile(base, d(i).name, 'result.mat');
    if ~exist(f, 'file'), continue; end
    L = load(f);  R = L.R;  P = R.P;  S = R.S;  C = R.C;
    if isempty(S), continue; end
    r = struct();
    r.id = string(P.id);  r.official = ~contains(P.id, 'REC');                % 녹화용 추가 회차(REC_EXTRA · REC_LAST)는 통계에서 뺌
    r.method = P.method;  r.bay = sprintf('[%d %d]', P.bay);  r.buoy = P.buoy;
    r.T_total = S.T_total;  r.finished = S.finished;  r.mission_ok = S.mission_ok;
    for g = {'GATE','WP1','DOCK','SEARCH','WP2','OBST'}, r.(['t_' g{1}]) = S.seg_time.(g{1}); r.(['ok_' g{1}]) = S.ok.(g{1}); end
    r.gates = S.A1;  r.gate_abs_mean = mean(abs(S.gate_off), 'omitnan');  r.gate_abs_max = max(abs(S.gate_off));
    r.dock_select_ok = S.dock_select_ok;  r.dock_hold_s = S.dock_hold_s;  r.dock_pos_err = S.dock_pos_err;  r.dock_hdg_err = S.dock_hdg_err;
    r.B3 = S.B3;
    r.target_ok = S.target_ok;  r.orbits = numel(S.orbit);
    r.orbit_r_mean = mean([S.orbit.r_mean]);  r.orbit_r_rms_err = mean([S.orbit.r_rms_err]);
    r.contacts = C.n_contact;  r.danger = C.n_danger;  r.caution = C.n_caution;  r.min_clear = C.min_clear;
    r.obs_contacts = S.obs_contacts;  r.obs_danger = S.obs_danger;  r.obs_min_clear = S.obs_min_clear;  r.obs_center_min = S.obs_center_min;
    r.boundary_violation = S.boundary_violation;
    r.A1 = S.A1; r.A2 = S.A2; r.A3 = S.A3; r.A4 = S.A4; r.A5_orig = S.A5_orig; r.A6 = S.A6;
    r.B1_orig = S.B1_orig; r.B1_method = S.B1_method; r.B2_orig = S.B2_orig; r.B4 = S.B4;
    r.C1_orig = S.C1_orig; r.C1_method = S.C1_method; r.wait_missing = S.wait_missing;
    r.D4 = S.D4_rms; r.D5 = S.D5_rms; r.D6 = S.D6_rms; r.D7 = max(S.D7_rms); r.Dpts = sum(S.Dpts);
    r.auto_orig = S.auto_orig;  r.auto_method = S.auto_method;  r.auto_method_max = S.auto_method_max;
    r.total_orig_90 = S.auto_orig + S.fixed;  r.total_method = S.auto_method + S.fixed;  r.total_method_max = S.auto_method_max + S.fixed;
    r.mission_score_s = S.mission_score_s;  r.path_len = S.path_len;
    r.u_mean = S.u_mean;  r.r_rms = S.r_rms;  r.r_max = S.r_max;  r.gate_cam_pct = S.gate_cam_pct;  r.vfh_pct = S.vfh_active_pct;
    %  시스템 — WSL / Windows 감시 · VLM
    [r.rtf_mean, r.rtf_min, r.img5_min, r.pc5_min, r.cpu_gz, r.cpu_percep] = deal(NaN);
    fw = fullfile(base, d(i).name, 'monitor_wsl.csv');
    if exist(fw, 'file')
        M = readtable(fw);  M = M(M.epoch >= P.sim_start & M.epoch <= P.sim_end, :);
        if height(M)
            r.rtf_mean = mean(M.rtf, 'omitnan');  r.rtf_min = min(M.rtf);  r.img5_min = min(M.img_5s);  r.pc5_min = min(M.pc_5s);
            r.cpu_gz = mean(M.cpu_gzserver + M.cpu_gzgui, 'omitnan');  r.cpu_percep = mean(M.cpu_percep, 'omitnan');
        end
    end
    [r.cpu_total_win, r.cpu_matlab, r.gpu3d] = deal(NaN);
    fw = fullfile(base, d(i).name, 'monitor_win.csv');
    if exist(fw, 'file')
        M = readtable(fw);  M = M(M.epoch >= P.sim_start & M.epoch <= P.sim_end, :);
        if height(M), r.cpu_total_win = mean(M.cpu_total, 'omitnan'); r.cpu_matlab = mean(M.cpu_matlab, 'omitnan'); r.gpu3d = mean(M.gpu3d, 'omitnan'); end
    end
    [r.vlm_calls, r.vlm_fail, r.vlm_lat_mean, r.vlm_lat_max, r.vlm_buoy_calls] = deal(0, 0, NaN, NaN, 0);
    fv = fullfile(base, d(i).name, 'vlm_log.jsonl');
    if exist(fv, 'file')
        Lv = strsplit(strtrim(fileread(fv)), newline);  Lv = Lv(~cellfun(@isempty, Lv));
        lat = [];
        for k = 1:numel(Lv)
            j = jsondecode(Lv{k});  r.vlm_calls = r.vlm_calls + 1;  r.vlm_fail = r.vlm_fail + ~j.ok;  lat(end+1) = j.latency; %#ok<AGROW>
            if isfield(j, 'kind'), r.vlm_buoy_calls = r.vlm_buoy_calls + 1; end
        end
        if ~isempty(lat), r.vlm_lat_mean = mean(lat); r.vlm_lat_max = max(lat); end
    end
    r.gps_lost_warn = P.gps_lost_warn;  r.wall_s = P.wall_s;
    rows{end+1} = r; %#ok<AGROW>
    for k = 1:numel(C.events)
        e = C.events(k);  evs{end+1} = struct('id', string(P.id), 'method', P.method, 'obj', string(e.obj), 'level', string(e.level), ...
            't0', e.t0, 't1', e.t1, 'dur', e.dur, 'dmin', e.dmin, 'tmin', e.tmin, 'state', e.state, 'n', e.n, 'e', e.e, ...
            'part', string(e.part), 'u', e.u, 'v', e.v); %#ok<AGROW>
    end
end
T = struct2table([rows{:}]);
E = struct2table([evs{:}]);
writetable(T, fullfile(base, 'summary_runs.csv'), 'Encoding', 'UTF-8');
writetable(E, fullfile(base, 'summary_events.csv'), 'Encoding', 'UTF-8');
save(fullfile(base, 'summary.mat'), 'T', 'E');
fprintf('회차 %d 개 (정식 %d) · 사건 %d 개 → summary_runs.csv · summary_events.csv\n', height(T), sum(T.official), height(E));
end

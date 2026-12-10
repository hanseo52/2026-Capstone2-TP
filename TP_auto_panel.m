function TP_auto_panel(mdl, act)
%TP_AUTO_PANEL  모델 맨 위 '설정판' 블록 — 도킹 표식 · 모드 · 속도를 한 창에서 바꾼다
%
%   설정판을 더블클릭 → 값을 고르고 OK → Run.  Run 할 때 InitFcn 이 이 판의 값을 base 에 씀
%   TP_auto_panel(mdl, 'apply')   판의 값 → base 변수 (TP_auto_init 이 부름)
%   TP_auto_panel(mdl, 'load')    base 변수(setup 값) → 판  ('setup 값 불러오기' 단추)
%   TP_auto_panel(mdl, 'try')     LLM 지시를 해석만 해 미리보기 ('지시 해석해 보기' 단추 — tools/patch_llm 이 더함)
%   LLM 이 켜져 있으면 apply 끝에 TP_auto_llm 이 한 번 해석 → 미리보기 · 확인 → 확인했을 때만 base 에 씀
%
%   판에 없는 값은 그대로 setup.m 에서 온다. '이 판의 값 사용' 을 끄면 setup 값만 씀
mdl = char(mdl);
blk = [mdl '/설정판'];
if getSimulinkBlockHandle(blk) <= 0, return; end
B = @(v) evalin('base', v);
switch act
    case 'apply'
        if ~strcmp(get_param(blk, 'use_panel'), 'on')
            fprintf('[%s] 설정판 꺼짐 — setup 값으로 돎\n', mdl);  return
        end
        evalin('base', 'llm_on = 0; orbit_on = [1 1 1]; orbit_dir = [1 1 -1];');   % 지난 LLM 설정이 남지 않게 — 공식값부터
        num = @(p) str2double(strtok(get_param(blk, p)));
        dt = [num('dock_col') num('dock_shp')];
        v = struct('dock_tgt', dt, 'gate_mode', num('gate_mode'), 'avoid_mode', num('avoid_mode'), ...
                   'percep_mode', num('percep_mode'), 'dock_skip', double(strcmp(get_param(blk, 'dock_skip'), 'on')), ...
                   'wait_cmd', double(strcmp(get_param(blk, 'wait_cmd'), 'on')), ...
                   'v_gate', num('v_gate'), 'v_transit', num('v_transit'), 'v_orbit', num('v_orbit'), 'v_obs', num('v_obs'), ...
                   'u_max', num('u_max'));
        for f = {'v_gate', 'v_transit', 'v_orbit', 'v_obs', 'u_max'}
            if ~(v.(f{1}) > 0), error('TP_auto:panel', '설정판 %s 값이 잘못됨 : %s', f{1}, get_param(blk, f{1})); end
        end
        if v.v_orbit > 2.0
            warning('TP_auto:panel', '선회 속도 %.1f — 2.0 을 넘기면 선회할 추력이 모자라 원이 부풀 수 있음', v.v_orbit);
        end
        if has(blk, 'search_mode')                         % 탐색 방식 칸 (tools/patch_search 가 더함)
            v.search_mode = num('search_mode');  v.buoy_tgt = num('buoy_tgt');
        end
        if has(blk, 'avoid_alg')                           % 회피 방식 칸 (tools/patch_avoidalg 가 더함)
            v.avoid_alg = num('avoid_alg');
        end
        for f = fieldnames(v)', assignin('base', f{1}, v.(f{1})); end
        evalin('base', 'prm_g(15) = avoid_mode; prm_g(16) = u_max; prm_f(8) = percep_mode;');   % 묶음 벡터 안의 값도 맞춤
        if isfield(v, 'avoid_alg'), evalin('base', 'prm_g(17) = avoid_alg;'); end
        cn = {'파랑', '초록', '빨강', '노랑', '주황'};  sn = {'네모', '원', '세모'};
        fprintf(['[%s] 설정판 — 도킹 %s %s · 게이트 %s · 장애물 %s · 인지 %s%s%s\n' ...
                 '            속도 게이트 %.1f · 이동 %.1f · 선회 %.1f · 장애물 %.1f · 지령 상한 %.1f m/s\n'], mdl, cn{dt(1)}, sn{dt(2)}, ...
                ifelse(v.gate_mode == 1, '카메라 방위', ifelse(v.gate_mode == 2, '카메라+라이다', '좌표')), ...
                [ifelse(v.avoid_mode > 0.5, '목표점', '통로점') ifelse(isfield(v, 'avoid_alg') && v.avoid_alg > 0.5, ' + 호 다발', ' + VFH')], ...
                ifelse(v.percep_mode == 0, 'OpenCV', ifelse(v.percep_mode == 1, 'VLM', '융합')), ...
                ifelse(v.dock_skip > 0.5, ' · 도킹 건너뜀', ''), ifelse(v.wait_cmd > 0.5, ' · 명령 대기(가산점용)', ''), ...
                v.v_gate, v.v_transit, v.v_orbit, v.v_obs, v.u_max);
        if isfield(v, 'search_mode') && v.search_mode > 0.5
            bn = {'빨강', '초록', '', '노랑'};
            fprintf('            탐색 — %s 부표 하나만 찾아 선회 (가산 · 시연)\n', bn{min(max(v.buoy_tgt, 1), 4)});
        end
        if has(blk, 'llm_mode')                            % LLM 칸 (tools/patch_llm 이 더함) — 위 판 값 위에 씌움
            lm = num('llm_mode');  txt = strtrim(get_param(blk, 'llm_text'));
            assignin('base', 'llm_mode', lm);  assignin('base', 'llm_text', txt);
            if lm > 0.5 && isempty(txt)
                fprintf(2, '[%s] LLM 켜짐인데 지시가 비어 있음 — 공식 설정으로 시작\n', mdl);
            elseif lm > 0.5
                TP_auto_llm(mdl, txt, lm);
            end
        end
    case 'try'                                             % '지시 해석해 보기' 단추 — 해석 · 미리보기만, 아무것도 안 바꿈
        txt = strtrim(get_param(blk, 'llm_text'));
        if isempty(txt), msgbox('지시가 비어 있음', 'LLM 미션 설정 (F1)');  return, end
        r = TP_auto_llm(mdl, txt, str2double(strtok(get_param(blk, 'llm_mode'))), 'parse');
        msgbox(r.preview, 'LLM 해석 미리보기 (적용 안 됨 — Run 할 때 다시 해석)');
    case 'load'
        if ~evalin('base', 'exist(''prm_g'', ''var'')'), evalin('base', 'setup'); end
        dt = B('dock_tgt');
        po = @(p, k) set_param(blk, p, opt(blk, p, k));
        po('dock_col', dt(1));  po('dock_shp', dt(2));
        po('gate_mode', B('gate_mode') + 1);  po('avoid_mode', B('avoid_mode') + 1);  po('percep_mode', B('percep_mode') + 1);
        set_param(blk, 'dock_skip', onoff(B('dock_skip')), 'wait_cmd', onoff(B('wait_cmd')));
        for f = {'v_gate', 'v_transit', 'v_orbit', 'v_obs', 'u_max'}, set_param(blk, f{1}, num2str(B(f{1}))); end
        if has(blk, 'avoid_alg') && evalin('base', 'exist(''avoid_alg'', ''var'')')
            po('avoid_alg', B('avoid_alg') + 1);
        end
        if has(blk, 'search_mode') && evalin('base', 'exist(''search_mode'', ''var'')')
            po('search_mode', B('search_mode') + 1);
            po('buoy_tgt', find([1 2 4] == B('buoy_tgt'), 1));
        end
        if has(blk, 'llm_mode') && evalin('base', 'exist(''llm_mode'', ''var'')')
            po('llm_mode', B('llm_mode') + 1);  set_param(blk, 'llm_text', B('llm_text'));
        end
        fprintf('[%s] 설정판에 setup 값을 불러옴\n', mdl);
end
end

function s = opt(blk, p, k)
m = Simulink.Mask.get(blk);  q = m.getParameter(p);
s = q.TypeOptions{min(max(round(k), 1), numel(q.TypeOptions))};
end
function s = onoff(b), if b > 0.5, s = 'on'; else, s = 'off'; end, end
function r = has(blk, p), r = ~isempty(Simulink.Mask.get(blk).getParameter(p)); end
function s = ifelse(c, a, b), if c, s = a; else, s = b; end, end

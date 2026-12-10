function r = TP_auto_llm(mdl, text, mode, ask)
%TP_AUTO_LLM  자연어 지시 → LLM 해석 → 미리보기 · 확인 → base 변수 (가산 F1)
%
%   TP_auto_llm(mdl, '빨간 표지판에 도킹하고 노란 부표만 반시계로 돌아', 2)
%   설정판(TP_auto_panel 'apply') 이 Run 할 때 한 번 부름. 제어 주기마다 부르지 않음
%
%   mode  1 공식 경기 (규정과 다르면 경고 · 기본 단추 = 공식 설정)
%         2 사용자 지정 미션 (기본 단추 = 이 설정)
%   ask   true (기본) 대화상자 · 'yes' / 'no' 자동 답 (시험용) · 'parse' 해석만 하고 아무것도 안 바꿈
%
%   해석 : WSL python3 bonus/llm/llm_mission.py (키 GEMINI_API_KEY 는 WSL ~/.bashrc — 그래서 bash -ic)
%   적용 (확인했을 때만) : dock_tgt [색 모양(0 = 미지정)] · dock_skip · orbit_on · orbit_dir · llm_on = 1 · search_mode = 0
%   취소 · 호출 실패 · 검증 실패 → 아무것도 안 바꿈 = 공식 설정으로 시작 (사용자 결정 12-10)
%   기록 : exp_runs/llm/llm_log.jsonl (해석은 python 이, 확인 · 적용은 여기서 한 줄 더)
if nargin < 4
    ask = true;
    if evalin('base', 'exist(''llm_autoyes'', ''var'') && llm_autoyes > 0.5')   % [시험용] 대화상자 없는 batch 주행 — base 에 llm_autoyes = 1
        ask = 'yes';  fprintf(2, '[%s] llm_autoyes = 1 — 확인 대화상자 없이 자동 확인 (시험용)\n', mdl);
    end
end
mdl = char(mdl);
root = fileparts(mfilename('fullpath'));
d = fullfile(root, 'exp_runs', 'llm');
if ~exist(d, 'dir'), mkdir(d); end
req = fullfile(d, 'req.txt');  out = fullfile(d, 'resp.json');  logf = fullfile(d, 'llm_log.jsonl');
if exist(out, 'file'), delete(out); end
fid = fopen(req, 'w', 'n', 'UTF-8');  fwrite(fid, unicode2native(char(text), 'UTF-8'));  fclose(fid);

w = ['/mnt/' lower(root(1)) strrep(root(3:end), '\', '/')];        % C:\a\b → /mnt/c/a/b
cmd = sprintf(['wsl.exe -e bash -ic "cd ''%s/bonus/llm'' && python3 llm_mission.py ' ...
               '--in ../../exp_runs/llm/req.txt --out ../../exp_runs/llm/resp.json --timeout 15"'], w);
fprintf('[%s] LLM 해석 중 … (WSL · 한 번만)\n', mdl);
t0 = tic;  [st, o] = system(cmd);  el = toc(t0);
if st ~= 0 || ~exist(out, 'file')
    r = struct('ok', false, 'status', 'error', 'preview', sprintf('[LLM 미션 설정 — 적용 안 함]\n- WSL 호출 실패 (%d) : %s', st, strtrim(o)));
else
    r = jsondecode(fileread(out, 'Encoding', 'UTF-8'));
end
r.wall = el;
fprintf('%s\n', r.preview);

if ischar(ask) && strcmp(ask, 'parse'), return; end
apply = false;
if r.ok
    msg = r.preview;
    if mode < 1.5 && ~isempty(r.deviations)
        msg = sprintf('※ 공식 경기 모드인데 지시가 규정과 다릅니다.\n\n%s', msg);
    end
    b1 = '이 설정으로 시작';  b2 = '공식 설정으로 시작';
    if mode < 1.5 && ~isempty(r.deviations), def = b2; else, def = b1; end
    if ischar(ask)
        apply = strcmp(ask, 'yes');
    else
        a = questdlg([msg newline newline '이 설정으로 미션을 시작할까요?'], 'LLM 미션 설정 (F1)', b1, b2, def);
        apply = strcmp(a, b1);
    end
elseif ~ischar(ask)
    questdlg([r.preview newline newline '공식 설정으로 시작합니다.'], 'LLM 미션 설정 (F1)', '확인', '확인');
end

B = @(v) evalin('base', v);
if apply
    if strcmp(r.dock.mode, 'target')
        assignin('base', 'dock_tgt', [r.dock.col r.dock.shp]);  assignin('base', 'dock_skip', 0);
    elseif strcmp(r.dock.mode, 'skip')
        assignin('base', 'dock_skip', 1);
    end
    assignin('base', 'orbit_on', r.orbit_on(:)');  assignin('base', 'orbit_dir', r.orbit_dir(:)');
    assignin('base', 'search_mode', 0);  assignin('base', 'llm_on', 1);
    fprintf('[%s] LLM 설정 적용 (%s) — 표식 [%d %d] · 도킹 건너뜀 %d · 부표 [%d %d %d] · 방향 [%+d %+d %+d]\n', mdl, ...
            r.command_id, B('dock_tgt'), B('dock_skip'), r.orbit_on, r.orbit_dir);
else
    fprintf(2, '[%s] LLM 설정 적용 안 함 — 공식 설정으로 시작\n', mdl);
end
r.applied = apply;
cid = '';  if isfield(r, 'command_id'), cid = r.command_id; end
assignin('base', 'llm_cmd_id', cid);
rec = struct('time', char(datetime('now', 'Format', 'yyyy-MM-dd''T''HH:mm:ss')), 'command_id', cid, ...
             'event', 'decision', 'model', mdl, 'llm_mode', mode, 'status', r.status, 'confirmed', apply, 'auto_confirm', ischar(ask), ...
             'applied', struct('llm_on', B('llm_on'), 'dock_tgt', B('dock_tgt'), 'dock_skip', B('dock_skip'), ...
                               'orbit_on', B('orbit_on'), 'orbit_dir', B('orbit_dir'), 'search_mode', B('search_mode')));
fid = fopen(logf, 'a', 'n', 'UTF-8');  fwrite(fid, unicode2native([jsonencode(rec) newline], 'UTF-8'));  fclose(fid);
end

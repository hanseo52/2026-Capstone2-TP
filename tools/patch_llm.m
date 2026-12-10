function patch_llm(mdl, save_it)
%PATCH_LLM  LLM 미션 판단(가산 F1)을 받도록 설정판 · MissionFSM 을 제자리 패치 — 다시 빌드하지 않음
%
%   patch_llm('TP_auto_vrx', 0)      % 고치기만 (저장 안 함)
%   patch_llm('TP_auto_offline', 1)  % 고치고 저장 (원래 Dirty 가 아니었을 때만)
%
%   설정판 : 'LLM 미션 판단' 묶음 — llm_mode (0 끔 · 1 공식 경기 · 2 사용자 지정) · llm_text (자연어) · '해석해 보기' 단추
%   차트   : Parameter orbit_on [빨 초 노] · orbit_dir [±1] · llm_on
%            새 함수 bayOK · cmdTake · want / 고친 함수 colorSeen · searchSkip · searchMiss · colorDir
%            DockLook→DockGo 셋에 '&& bayOK()' · 색 못 읽음 선회에 orbit_on(b) · orbit_dir(b)
%            새 전이 하나 DockLook→DockExit : LLM 모드에서 후보를 25 + cmd_timeout 초 기다려도 못 정하면 도킹 건너뜀
%   공식값 (llm_on 0 · orbit_on [1 1 1] · orbit_dir [1 1 -1]) 이면 고치기 전과 같은 동작 (오프라인 비트 비교로 확인)
%   원래 글이 예상과 다르면 (사용자가 그 사이 고쳤으면) 아무것도 안 바꾸고 멈춤
if nargin < 2, save_it = 0; end
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Name', 'MissionFSM');
ch = ch(arrayfun(@(c) strcmp(bdroot(c.Path), mdl), ch));
assert(numel(ch) == 1, '%s : MissionFSM 차트를 못 찾음', mdl);
if ~isempty(ch.find('-isa', 'Stateflow.EMFunction', 'Name', 'bayOK'))
    if fix_cn0(ch, mdl)
        fprintf('%s : LLM 패치 이미 됨 — cn0 고침만 더함\n', mdl);
        if save_it && ~wasDirty, save_system(mdl);  fprintf('  저장함\n'); end
    else
        fprintf('%s : LLM 패치 이미 됨\n', mdl);
    end
    return
end

%% 1) 먼저 모두 확인 — 하나라도 다르면 아무것도 안 바꿈
dl = ch.find('-isa', 'Stateflow.State', 'Name', 'DockLook');
de = ch.find('-isa', 'Stateflow.State', 'Name', 'DockExit');
assert(numel(dl) == 1 && numel(de) == 1, '%s : DockLook / DockExit 를 못 찾음', mdl);
S_OLD = sprintf('DockLook\nen: go(5); p1 = dock_look'';\ndu: dwell = holdTick(1);');
S_NEW = sprintf('DockLook\nen: go(5); p1 = dock_look'';\ndu: dwell = holdTick(1); cmdTake();');
assert(strcmp(nz(dl.LabelString), nz(S_OLD)), '%s : DockLook 글이 예상과 다름\n  지금 : %s', mdl, nz(dl.LabelString));
T = {   % 옛 글 (공백 무시) → 새 글
 '[dwell >= 2 && sum(bay_n) >= 6] {dock_e = pickBay();}', sprintf('[dwell >= 2 && sum(bay_n) >= 6 && bayOK()]\n{dock_e = pickBay();}')
 '[percep_mode < 0.5 && after(15, sec)] {dock_e = pickBay();}', sprintf('[percep_mode < 0.5 && after(15, sec) && bayOK()]\n{dock_e = pickBay();}')
 '[after(25, sec)]{dock_e = pickBay();}', sprintf('[after(25, sec) && bayOK()]\n{dock_e = pickBay();}')
 '[search_mode < 0.5 && lt >= 10] {odir = buoy_def_dir(b); bcol = 0;}', sprintf('[search_mode < 0.5 && lt >= 10 && orbit_on(b) > 0.5]\n{odir = orbit_dir(b); bcol = 0;}')
};
tr = ch.find('-isa', 'Stateflow.Transition');
hit = zeros(size(T, 1), 1);  ti = zeros(size(T, 1), 1);
for i = 1:numel(tr)
    j = find(strcmp(T(:, 1), nz(tr(i).LabelString)));
    if ~isempty(j), hit(j) = hit(j) + 1;  ti(j) = i; end
end
assert(all(hit == 1), '%s : 전이 글을 못 찾음 — %s', mdl, strjoin(T(hit ~= 1, 1), ' | '));
F = fun_table();
for i = 1:size(F, 1)
    f = ch.find('-isa', 'Stateflow.EMFunction', 'Name', F{i, 1});
    if F{i, 3}, assert(isempty(f), '%s : 함수 %s 가 이미 있음', mdl, F{i, 1});
    else,       assert(numel(f) == 1, '%s : 함수 %s 가 %d 개', mdl, F{i, 1}, numel(f)); end
end
dd = ch.find('-isa', 'Stateflow.Data');
ref = dd(strcmp({dd.Name}, 'buoy_def_dir'));  ref1 = dd(strcmp({dd.Name}, 'search_mode'));
assert(numel(ref) == 1 && numel(ref1) == 1, '%s : 본보기 Parameter(buoy_def_dir · search_mode) 를 못 찾음', mdl);
assert(~any(ismember({dd.Name}, {'orbit_on', 'orbit_dir', 'llm_on'})), '%s : orbit_on · orbit_dir · llm_on 이 이미 있음', mdl);
sig0 = tsig(ch);

%% 2) 고침
for nm = {'orbit_on', 'orbit_dir', 'llm_on'}
    q = Stateflow.Data(ch);  q.Name = nm{1};  q.Scope = 'Parameter';
    if strcmp(nm{1}, 'llm_on'), r0 = ref1; else, r0 = ref; end
    q.DataType = r0.DataType;  q.Props.Array.Size = r0.Props.Array.Size;
end
dl.LabelString = S_NEW;
for j = 1:size(T, 1), tr(ti(j)).LabelString = T{j, 2}; end
fn0 = ch.find('-isa', 'Stateflow.EMFunction', '-depth', 1);
P = vertcat(fn0.Position);  yb = max(P(:, 2));  row = P(P(:, 2) == yb, :);  x = max(row(:, 1) + row(:, 3)) + 20;
for i = 1:size(F, 1)
    if F{i, 3}
        f = Stateflow.EMFunction(ch);
        w = max(130, 7*numel(F{i, 2}) + 30);  f.Position = [x yb w 45];  x = x + w + 20;
    else
        f = ch.find('-isa', 'Stateflow.EMFunction', 'Name', F{i, 1});
    end
    f.LabelString = F{i, 2};
    f.Script = F{i, 4};
end
g = dl.getParent;                                   % DOCK (부분 차트)
t = Stateflow.Transition(g);
t.Source = dl;  t.Destination = de;
t.SourceOClock = 7;  t.DestinationOClock = 1;
t.LabelString = sprintf('[llm_on > 0.5 && after(25 + cmd_timeout, sec)]\n{p0 = [x; y];}');
fix_cn0(ch, mdl);

%% 3) 확인 — 새 전이 하나만 늘었는가
sig1 = tsig(ch);
add = setdiff(sig1, sig0);  gone = setdiff(sig0, sig1);
assert(isempty(gone) && numel(add) == 1 && startsWith(add, sprintf('%d>%d#', dl.Id, de.Id)), ...
       '%s : 전이 구조가 예상과 다름 (저장하지 말고 close_system(''%s'', 0) 으로 버릴 것)\n  사라짐 %s\n  늘어남 %s', ...
       mdl, mdl, strjoin(gone, ' '), strjoin(add, ' '));
fprintf('%s : LLM 패치 — Parameter 3 · 함수 새 3 / 고침 4 · 전이 글 4 · 새 전이 %s\n', mdl, add);

%% 4) 설정판에 LLM 칸
blk = [mdl '/설정판'];
if getSimulinkBlockHandle(blk) > 0
    k = Simulink.Mask.get(blk);
    if isempty(k.getParameter('llm_mode'))
        k.addDialogControl('Type', 'group', 'Name', 'gLLM', 'Prompt', 'LLM 미션 판단 (가산 F1) — Run 할 때 한 번 해석 → 미리보기 · 확인');
        k.addParameter('Type', 'popup', 'Name', 'llm_mode', 'Prompt', 'LLM', 'TypeOptions', ...
                       {'0 끔 (채점 주행)', '1 켬 — 공식 경기 (규정과 다르면 경고)', '2 켬 — 사용자 지정 미션'}, ...
                       'Container', 'gLLM', 'Evaluate', 'off');
        k.addParameter('Type', 'textarea', 'Name', 'llm_text', 'Prompt', '자연어 지시', 'Value', '', ...
                       'Container', 'gLLM', 'Evaluate', 'off');
        k.addDialogControl('Type', 'pushbutton', 'Name', 'btnLLM', 'Prompt', '지시 해석해 보기 (적용 안 함)', ...
                           'Callback', 'TP_auto_panel(bdroot(gcb), ''try'')', 'Container', 'gLLM');
        fprintf('%s : 설정판에 LLM 칸 더함\n', mdl);
    end
end
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

%% ---------------------------------------------------------------- 함수 표
function F = fun_table()
L = @(varargin) strjoin(varargin, newline);
F = {
 % 이름, 라벨, 새로 만듦?, 글
 'bayOK', 'r = bayOK()', true, L('function r = bayOK()', ...
   '% LLM 모드 — 지정 표식 tgt [색 모양(0 = 미지정)] 과 맞는 베이가 꼭 하나일 때만 도킹.', ...
   '%   0 · 2 개 이상이면 DockLook 에 서서 기다림 (cmd.sh 로 고를 수 있음). LLM 을 안 쓰면 늘 참', ...
   'r = true;', ...
   'if llm_on > 0.5', ...
   '    n = 0;', ...
   '    for j = 1:3', ...
   '        if bay_n(j) > 0 && bay_col(j) == tgt(1) && (tgt(2) < 0.5 || bay_shp(j) == tgt(2))', ...
   '            n = n + 1;', ...
   '        end', ...
   '    end', ...
   '    r = n == 1;', ...
   'end')
 'cmdTake', 'cmdTake()', true, L('function cmdTake()', ...
   '% LLM 모드에서 도킹 후보를 기다릴 때 /tp/cmd 로 온 표식 [색 모양] 을 새 목표로', ...
   'if llm_on > 0.5 && cmdOK()', ...
   '    tgt = cmd(:);', ...
   'end')
 'want', 'r = want(qc)', true, L('function r = want(qc)', ...
   '% 부표 색 부호 qc (1 빨강 2 초록 4 노랑) 를 돌 것인가 — orbit_on [빨 초 노] (공식 : 셋 다)', ...
   'r = (qc == 1 && orbit_on(1) > 0.5) || (qc == 2 && orbit_on(2) > 0.5) || (qc == 4 && orbit_on(3) > 0.5);')
 'colorSeen', 'r = colorSeen()', false, L('function r = colorSeen()', ...
   '% 부표 색을 읽었고 (부표를 1 s 넘게 겨눔 · 한 색 5 표 이상) 돌 부표 — 방식 0 은 orbit_on 의 색, 방식 1 은 지정 색만', ...
   'c = topColor(cv);', ...
   'r = dwell >= 1 && max(cv) >= 5 && ((search_mode < 0.5 && want(c)) || (search_mode > 0.5 && c == buoy_tgt));')
 'searchSkip', 'r = searchSkip()', false, L('function r = searchSkip()', ...
   '% 선회 없이 다음 부표 (셋째 부표 전까지)', ...
   '%   방식 1 — 지정 색이 아니거나 10 s 동안 못 읽음 · 방식 0 — 돌지 않을 색 (orbit_on 0) 을 읽음 또는 못 읽었는데 그 자리 부표가 0', ...
   'rd = dwell >= 1 && max(cv) >= 5;', ...
   'if search_mode > 0.5', ...
   '    r = b < 3 && (rd || lt >= 10);', ...
   'else', ...
   '    r = b < 3 && ((rd && ~want(topColor(cv))) || (~rd && lt >= 10 && orbit_on(b) < 0.5));', ...
   'end')
 'searchMiss', 'r = searchMiss()', false, L('function r = searchMiss()', ...
   '% 셋째 부표도 돌 부표가 아님 → 선회 없이 WP2 (방식 1 — 지정 색 아님 또는 못 읽음 · 방식 0 — orbit_on 0)', ...
   'rd = dwell >= 1 && max(cv) >= 5;', ...
   'if search_mode > 0.5', ...
   '    r = b >= 3 && ((rd && topColor(cv) ~= buoy_tgt) || (lt >= 10 && max(cv) < 5));', ...
   'else', ...
   '    r = b >= 3 && ((rd && ~want(topColor(cv))) || (~rd && lt >= 10 && orbit_on(b) < 0.5));', ...
   'end')
 'colorDir', '[d, col] = colorDir(qcv)', false, L('function [d, col] = colorDir(qcv)', ...
   '% 표가 가장 많은 색 → 선회 방향 orbit_dir [빨 초 노] (공식 규정 5.2(6) : 빨강·초록 우현선회 +1, 노랑 좌현선회 -1)', ...
   'codes = [1 2 4];', ...
   '[~, j] = max(qcv);', ...
   'col = codes(j);', ...
   'd = orbit_dir(j);')
};
end

%% ---------------------------------------------------------------- 도움
function done = fix_cn0(ch, mdl)
% cmdTake 는 DockLook 에 들어온 **뒤** 새로 온 명령만 받음 (12-10 가제보에서 찾음 :
%   맨 위 라디오 버튼 DockCmd/UiColor·UiShape 에 남은 선택이 시작 때 명령 1 회로 잡혀 LLM 목표를 바로 덮었음)
%   Local cn0 = DockLook 들어갈 때의 cmd_n.  이미 고쳤으면 아무것도 안 함 (false)
done = false;
dd = ch.find('-isa', 'Stateflow.Data');
if any(strcmp({dd.Name}, 'cn0')), return, end
dl = ch.find('-isa', 'Stateflow.State', 'Name', 'DockLook');
S1 = sprintf('DockLook\nen: go(5); p1 = dock_look'';\ndu: dwell = holdTick(1); cmdTake();');
S2 = sprintf('DockLook\nen: go(5); p1 = dock_look''; cn0 = cmd_n;\ndu: dwell = holdTick(1); cmdTake();');
assert(strcmp(nz(dl.LabelString), nz(S1)), '%s : DockLook 글이 예상과 다름 (cn0 고침)\n  지금 : %s', mdl, nz(dl.LabelString));
ref = dd(strcmp({dd.Name}, 'cw'));
assert(numel(ref) == 1, '%s : 본보기 Local(cw) 를 못 찾음', mdl);
q = Stateflow.Data(ch);  q.Name = 'cn0';  q.Scope = 'Local';  q.DataType = ref.DataType;  q.Props.Array.Size = ref.Props.Array.Size;
dl.LabelString = S2;
f = ch.find('-isa', 'Stateflow.EMFunction', 'Name', 'cmdTake');
f.Script = strjoin({'function cmdTake()', ...
    '% LLM 모드에서 도킹 후보를 기다릴 때 /tp/cmd (또는 맨 위 라디오 버튼) 로 **DockLook 에 들어온 뒤** 새로 온 표식 [색 모양] 을 새 목표로', ...
    '%   cn0 = 들어갈 때의 cmd_n — 그 전에 남아 있던 선택은 쓰지 않음', ...
    'if llm_on > 0.5 && cmd_n > cn0 && cmdOK()', ...
    '    tgt = cmd(:);', ...
    'end'}, newline);
done = true;
end

function s = tsig(ch)
% 전이마다 "출발>도착#실행순서@부모"
t = ch.find('-isa', 'Stateflow.Transition');
s = strings(numel(t), 1);
for i = 1:numel(t)
    if isempty(t(i).Source), a = 'def'; else, a = num2str(t(i).Source.Id); end
    s(i) = sprintf('%s>%d#%d@%d', a, t(i).Destination.Id, t(i).ExecutionOrder, t(i).getParent.Id);
end
end

function s = nz(s)
s = regexprep(strtrim(s), '\s+', ' ');
end

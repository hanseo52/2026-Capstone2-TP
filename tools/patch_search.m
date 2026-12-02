function patch_search(mdl, save_it)
%PATCH_SEARCH  ④ 탐색에 '지정 색 부표 하나만' 방식(search_mode 1)을 더함 — 모델 자리에서 고침 (다시 빌드 안 함)
%
%   patch_search('TP_auto_vrx')          % 고치고, 모델이 원래 깨끗했으면 저장
%   patch_search('TP_auto_offline', 0)   % 고치기만
%
%   search_mode 0 (기본 · 채점) : 지금처럼 부표 셋을 차례로 — 색 판정 → 색에 맞는 방향으로 선회
%   search_mode 1 (가산 · 시연) : 부표를 차례로 다가가 색을 보고, buoy_tgt 색이면 선회한 뒤 바로 WP2 로.
%                                 아니면 선회하지 않고 다음 부표로. 셋 다 아니면 WP2 로
%   buoy_tgt : 1 빨강 · 2 초록 · 4 노랑 (부표 부호)
%   색은 /tp/buoy — 인지 모드(percep_mode) 가 1 · 2 면 인지 노드가 SearchLook 에서 VLM 답으로 냄
%   설정판에 '④ 탐색' · '찾을 부표 색' 두 칸도 더함. 사용자가 손본 다른 블록 · Scope 는 안 건드림
if nargin < 2, save_it = 1; end
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Name', 'MissionFSM');
ch = ch(arrayfun(@(c) strcmp(bdroot(c.Path), mdl), ch));
assert(numel(ch) == 1, '%s : MissionFSM 차트를 못 찾음', mdl);
if ~isempty(ch.find('-isa', 'Stateflow.Data', 'Name', 'search_mode'))
    fprintf('%s : 탐색 방식 이미 있음\n', mdl);
else
    %  데이터 · 함수
    for p = {'search_mode', 'buoy_tgt'}
        d = Stateflow.Data(ch);  d.Name = p{1};  d.Scope = 'Parameter';
    end
    d = Stateflow.Data(ch);  d.Name = 'lt';  d.Scope = 'Local';  d.Props.InitialValue = '0';
    f0 = ch.find('-isa', 'Stateflow.EMFunction', 'Name', 'colorDir');
    f = Stateflow.EMFunction(ch);
    f.LabelString = 'c = topColor(qcv)';
    f.Position = f0.Position + [0 70 0 0];
    f.Script = ['function c = topColor(qcv)' newline ...
                '% 표가 가장 많은 부표 색 부호 (1 빨강 2 초록 4 노랑). 표가 없으면 0' newline ...
                'codes = [1 2 4];' newline '[m, j] = max(qcv);' newline 'c = codes(j);' newline ...
                'if m <= 0' newline '    c = 0;' newline 'end' newline];
    %  SearchLook — 머문 시간 lt (바깥 전이는 after() 를 못 써서 직접 셈)
    sl = ch.find('-isa', 'Stateflow.State', 'Name', 'SearchLook');
    lab = sl.LabelString;
    lab = strrep(lab, 'dwell = 0; cv = [0; 0; 0];', 'dwell = 0; cv = [0; 0; 0]; lt = 0;');
    lab = strrep(lab, ['du: if abs(wrapA(psi_h - psi)) < 0.14'], ['du: lt = lt + Ts_tp;' newline 'if abs(wrapA(psi_h - psi)) < 0.14']);
    assert(contains(lab, 'lt = 0;') && contains(lab, 'lt = lt + Ts_tp;'), '%s : SearchLook 글을 못 고침', mdl);
    sl.LabelString = lab;
    so = ch.find('-isa', 'Stateflow.State', 'Name', 'SearchOrbit');
    sg = ch.find('-isa', 'Stateflow.State', 'Name', 'SearchGo');
    grp = sl.getParent;                                    % SEARCH 묶음 (서브차트)
    %  SearchLook → SearchOrbit : 색을 읽음 — 방식 1 은 지정 색일 때만
    t = trans(ch, sl, so, 'max(cv) >= 5');
    t.LabelString = strrep(t.LabelString, '[dwell >= 1 && max(cv) >= 5]', ...
                           '[dwell >= 1 && max(cv) >= 5 && (search_mode < 0.5 || topColor(cv) == buoy_tgt)]');
    %  SearchLook → SearchOrbit : 10 초 동안 못 읽음 — 방식 0 만 (기본 방향으로 선회)
    t = trans(ch, sl, so, 'after(10, sec)');
    t.LabelString = strrep(t.LabelString, '[after(10, sec)]', '[search_mode < 0.5 && lt >= 10]');
    %  SearchLook → SearchGo (새) : 방식 1, 지정 색이 아님 → 선회 없이 다음 부표
    t = Stateflow.Transition(grp);
    t.Source = sl;  t.Destination = sg;
    t.SourceOClock = 10;  t.DestinationOClock = 2;
    t.LabelString = ['[search_mode > 0.5 && b < 3 && ((dwell >= 1 && max(cv) >= 5) || lt >= 10)]' ...
                     '{bcol = topColor(cv); b = b + 1;}'];
    t.ExecutionOrder = 3;
    %  SearchOrbit → SearchGo : 방식 0 만 (방식 1 은 선회 한 번이면 끝)
    t = trans(ch, so, sg, 'b < 3');
    t.LabelString = strrep(t.LabelString, '[b < 3 &&', '[search_mode < 0.5 && b < 3 &&');
    %  SEARCH → WP2 (선회 끝) : 방식 1 은 b 와 상관없이
    w2 = ch.find('-isa', 'Stateflow.State', 'Name', 'WP2');
    tw = ch.find('-isa', 'Stateflow.Transition', 'Source', grp, 'Destination', w2);
    assert(numel(tw) == 1, '%s : SEARCH → WP2 전이가 %d 개', mdl, numel(tw));
    tw.LabelString = strrep(tw.LabelString, 'b >= 3 &&', '(b >= 3 || search_mode > 0.5) &&');
    %  SEARCH → WP2 (새) : 방식 1, 마지막 부표도 지정 색이 아님 → 선회 없이 WP2
    t = Stateflow.Transition(ch);
    t.Source = grp;  t.Destination = w2;
    t.SourceOClock = 7;  t.DestinationOClock = 1;
    t.LabelString = ['[in(SEARCH.SearchLook) && search_mode > 0.5 && b >= 3 && ' ...
                     '((dwell >= 1 && max(cv) >= 5 && topColor(cv) ~= buoy_tgt) || (lt >= 10 && max(cv) < 5))]' ...
                     '{bcol = topColor(cv); k = 1; p0 = [x; y];}'];
    t.ExecutionOrder = 2;  tw.ExecutionOrder = 1;
    fprintf('%s : 탐색 방식 (search_mode · buoy_tgt) 차트에 더함\n', mdl);
end
%  WP2Go : 방식 1 은 라이다 회피(VFH, gmode 3)로 — 지정 색 부표를 돈 뒤 WP2 로 곧장 가면 남은 부표에 걸림
%  (가제보 : 초록을 돈 뒤 노랑 부표에 막혀 400 s 멈춤). 방식 0 은 노랑을 마지막에 돌아 길이 비어 있어 그대로 LOS
w = ch.find('-isa', 'Stateflow.State', 'Name', 'WP2Go');
old = 'gmode = 0; spd = v_transit; p1 = wp2_pts(k, :)'';';
new = 'gmode = 3*double(search_mode > 0.5); spd = v_transit; p1 = wp2_pts(k, :)'';';
if contains(w.LabelString, old)
    w.LabelString = strrep(w.LabelString, old, new);
    fprintf('%s : WP2Go — 탐색 방식 1 이면 라이다 회피로\n', mdl);
end
assert(contains(w.LabelString, new), '%s : WP2Go 글을 못 고침', mdl);
add_panel(mdl);
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

function t = trans(ch, a, b, key)
t = ch.find('-isa', 'Stateflow.Transition', 'Source', a, 'Destination', b);
t = t(arrayfun(@(q) contains(q.LabelString, key), t));
assert(numel(t) == 1, '%s → %s (%s) 전이가 %d 개', a.Name, b.Name, key, numel(t));
end

function add_panel(mdl)
blk = [mdl '/설정판'];
if getSimulinkBlockHandle(blk) <= 0, return; end
k = Simulink.Mask.get(blk);
if ~isempty(k.getParameter('search_mode')), return; end
k.addParameter('Type', 'popup', 'Name', 'search_mode', 'Prompt', '④ 탐색', ...
               'TypeOptions', {'0 부표 셋 모두 (채점)', '1 지정 색 부표 하나만 (가산 · 시연)'}, 'Container', 'gMode', 'Evaluate', 'off');
k.addParameter('Type', 'popup', 'Name', 'buoy_tgt', 'Prompt', '④ 찾을 부표 색 (탐색 1 일 때)', ...
               'TypeOptions', {'1 빨강', '2 초록', '4 노랑'}, 'Container', 'gMode', 'Evaluate', 'off');
set_param(blk, 'search_mode', '0 부표 셋 모두 (채점)', 'buoy_tgt', '1 빨강');
fprintf('%s : 설정판에 탐색 방식 · 부표 색 칸 더함\n', mdl);
end

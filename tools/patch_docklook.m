function patch_docklook(mdl, save_it)
%PATCH_DOCKLOOK  차트 DockLook → DockGo 시간 초과를 인지 방식별로 나눔 — 모델 자리에서
%
%   patch_docklook('TP_auto_vrx')         % 바꾸고, 모델이 원래 깨끗했으면 저장
%   patch_docklook('TP_auto_offline', 0)  % 바꾸기만
%
%   percep_mode 0 (OpenCV) : 15 s 그대로 — OpenCV 는 표는 금방 모이지만 위치유지 dwell 2 s 가 늦게 차서,
%                           실제로는 늘 이 15 s 시간 초과로 판정해 왔음 (가제보 기록 모두 15.0 s). 늘리면 ①② 가 느려짐
%   percep_mode 1 · 2 (VLM) : 25 s — 배가 북쪽을 본 뒤(약 7 s) 찍고 답이 2 ~ 8 s 걸려, 15 s 안에 VLM 답 2 개가 못 옴 (12-03)
%   차트에 Parameter percep_mode 를 더하고, 시간 초과 전이 둘 : [percep_mode < 0.5 && after(15, sec)] · [after(25, sec)]
if nargin < 2, save_it = 1; end
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Name', 'MissionFSM');
ch = ch(arrayfun(@(c) strcmp(bdroot(c.Path), mdl), ch));
if isempty(ch.find('-isa', 'Stateflow.Data', 'Name', 'percep_mode'))
    d = Stateflow.Data(ch);  d.Name = 'percep_mode';  d.Scope = 'Parameter';
end
a = ch.find('-isa', 'Stateflow.State', 'Name', 'DockLook');  b = ch.find('-isa', 'Stateflow.State', 'Name', 'DockGo');
T = ch.find('-isa', 'Stateflow.Transition', 'Source', a, 'Destination', b);
t = T(arrayfun(@(q) contains(q.LabelString, 'after(') && ~contains(q.LabelString, 'percep_mode'), T));
assert(numel(t) == 1, '%s : DockLook → DockGo 시간 초과 전이가 %d 개', mdl, numel(t));
act = regexp(t.LabelString, '\{.*\}', 'match', 'once');
t.LabelString = ['[after(25, sec)]' act];
t2 = T(arrayfun(@(q) contains(q.LabelString, 'percep_mode < 0.5'), T));
if isempty(t2)
    t2 = Stateflow.Transition(a.getParent);
    t2.Source = a;  t2.Destination = b;
    t2.SourceOClock = t.SourceOClock + 0.4;  t2.DestinationOClock = t.DestinationOClock + 0.4;
end
t2.LabelString = ['[percep_mode < 0.5 && after(15, sec)]' act];
%  실행 순서 : 정상 판정(1) → OpenCV 15 s → 25 s
n = numel(T) + isempty(T(arrayfun(@(q) q == t2, T)));
t2.ExecutionOrder = 2;  t.ExecutionOrder = 3;
fprintf('%s : DockLook 시간 초과 — OpenCV 15 s · VLM 25 s\n', mdl);
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

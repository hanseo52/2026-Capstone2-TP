function patch_guide(mdl, save_it)
%PATCH_GUIDE  Guide 블록(MATLAB Function) 코드를 TP_auto_Guidance.m 로 바꿈 — 모델 자리에서, 다른 블록은 안 건드림
%
%   patch_guide('TP_auto_vrx')          % 바꾸고, 모델이 원래 깨끗했으면 저장
%   patch_guide('TP_auto_offline', 0)   % 바꾸기만
if nargin < 2, save_it = 1; end
here = fileparts(fileparts(mfilename('fullpath')));
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
b = find_system(mdl, 'LookUnderMasks', 'all', 'Name', 'Guide');
assert(numel(b) == 1, '%s : Guide 블록이 %d 개', mdl, numel(b));
e = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b{1});
code = fileread(fullfile(here, 'TP_auto_Guidance.m'));
if strcmp(e.Script, code)
    fprintf('%s : Guide 이미 같음\n', mdl);  return
end
e.Script = code;
fprintf('%s : %s 코드 바꿈\n', mdl, b{1});
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

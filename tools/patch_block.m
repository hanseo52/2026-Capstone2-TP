function patch_block(mdl, blk, src, save_it)
%PATCH_BLOCK  MATLAB Function 블록 하나의 코드를 .m 원본으로 바꿈 — 모델 자리에서, 다른 블록은 안 건드림
%
%   patch_block('TP_auto_vrx', 'Fuse', 'TP_auto_PercepFuse.m')        % 바꾸고, 모델이 원래 깨끗했으면 저장
%   patch_block('TP_auto_offline', 'Guide', 'TP_auto_Guidance.m', 0)  % 바꾸기만
%   (patch_guide 는 이것의 Guide 전용판)
if nargin < 4, save_it = 1; end
here = fileparts(fileparts(mfilename('fullpath')));
load_system(mdl);
wasDirty = strcmp(get_param(mdl, 'Dirty'), 'on');
b = find_system(mdl, 'LookUnderMasks', 'all', 'Name', blk);
assert(numel(b) == 1, '%s : %s 블록이 %d 개', mdl, blk, numel(b));
e = sfroot().find('-isa', 'Stateflow.EMChart', 'Path', b{1});
assert(~isempty(e), '%s 는 MATLAB Function 블록이 아님', b{1});
code = fileread(fullfile(here, src));
if strcmp(e.Script, code)
    fprintf('%s : %s 이미 같음\n', mdl, blk);  return
end
e.Script = code;
fprintf('%s : %s ← %s\n', mdl, b{1}, src);
if save_it && ~wasDirty
    save_system(mdl);  fprintf('  저장함\n');
elseif save_it
    fprintf('  모델이 이미 고쳐지는 중(Dirty)이라 저장 안 함 — 직접 저장하세요\n');
end
end

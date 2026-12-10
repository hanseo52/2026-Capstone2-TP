function test_llm_e2e(texts)
%TEST_LLM_E2E  자연어 → LLM(WSL) → 검증 → 적용 → 오프라인 Stateflow 주행 → 채점 출력 (끝에서 끝, 저장 안 함)
%   test_llm_e2e({'빨간색 표지판이 있는 베이에 도킹하고, 노란색 부표에서만 반시계 방향으로 한 바퀴 회전해.'})
%   확인 대화상자 대신 'yes' 로 자동 확인. 모델은 저장하지 않고 닫음
mdl = 'TP_auto_offline';
cd(fileparts(fileparts(mfilename('fullpath'))));
if bdIsLoaded(mdl), assert(strcmp(get_param(mdl, 'Dirty'), 'off'), '%s 가 고쳐지는 중', mdl); close_system(mdl, 0); end
load_system(mdl);  patch_llm(mdl, 0);
set_param([mdl '/설정판'], 'use_panel', 'off');          % 판 값이 아래 LLM 적용을 덮지 않게 (실제는 판 apply 끝에서 부름)
for i = 1:numel(texts)
    evalin('base', 'setup');
    fprintf('\n######## 지시 %d : %s\n', i, texts{i});
    r = TP_auto_llm(mdl, texts{i}, 2, 'yes');
    fprintf('   LLM %s · %.2f s (WSL 포함 %.1f s) · 적용 %d\n', r.status, r.latency, r.wall, r.applied);
    txt = evalc('TP_auto_check(''offline'');');
    L = strsplit(txt, newline);
    disp(strjoin(L(contains(L, {'A4', 'A5', 'LLM', '전이', '상태'})), newline));
end
close_system(mdl, 0);  evalin('base', 'setup');
end

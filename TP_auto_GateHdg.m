function gh = TP_auto_GateHdg(psi, sfm, bn, bd, prm)
%#codegen
% 카메라 게이트 방식 1 (제공 예제 see_gate.py) — GateHdg 블록의 원본
%   see_gate.py 가 남긴 "이 상대방위를 목표 선수각으로 바꿔 Simulink 로 보내는 한 줄" 을 하는 곳
%   목표 선수각 = 잰 순간의 선수각 + 통과 방위 (/tp/gate_brg 의 2 번 칸, 우현 +)
%   bd  = [찾음, 통과 방위 deg, 빨강 방위, 초록 방위, 화면 거리 px]   (오프라인은 TP_auto_FakeGateBrg)
%   sfm = Stateflow 상태 번호 — Gate(1) 일 때만 씀
%   prm = [만료 s, Ts, gate_mode]
%   gh  = [쓸 수 있음 0/1, 목표 선수각 rad] → Guide 가 지도 방향과 30° 안일 때만 씀
persistent tgt age have
if isempty(tgt), tgt = 0;  age = 1e3;  have = false; end
tmo = prm(1);  Ts = prm(2);  gm = round(prm(3));
b = zeros(5, 1);  m = min(5, numel(bd));  b(1:m) = bd(1:m);
if bn > 0.5 && b(1) > 0.5
    a = psi + b(2)*pi/180;
    tgt = atan2(sin(a), cos(a));
    age = 0;  have = true;
else
    age = age + Ts;
end
ok = gm == 1 && have && age < tmo && round(sfm) == 1;
gh = [double(ok); tgt];
end

function build_tp_auto_chart(sys)
%BUILD_TP_AUTO_CHART  미션 Stateflow 차트 하나를 sys/MissionFSM 에 그린다 — 전 구간을 이 차트가 돌림 (C1)
%
%   차트가 하는 일 — "지금 무엇을 할 차례인가" 와 "그때 유도에 무엇을 줄 것인가"
%     입력   x y psi u v valid · 베이별 표식 투표(bay_col bay_shp bay_n) · 정면 부표 색(buoy_col)
%     출력   sf_mode (상태 번호) · gmode (유도 종류) · p0 p1 (선분/목표점) · psi_h · spd
%            oc odir (선회 중심·방향) · turns · dock_e (고른 베이) · bcol (읽은 부표 색) · done
%   판단 둘이 차트 안에 있음
%     pickBay   지정 표식 [색 모양] 과 같은 베이를 고름 (모양이 갈리지 않으면 색만으로)
%     colorDir  부표 색 → 선회 방향 (빨강·초록 +1 우현선회 · 노랑 -1 좌현선회, 규정 5.2(6))
%   상태 이름과 번호는 TP_auto_setup.m 의 sf_names 와 같은 순서임

ch = add_chart(sys);
mkdata(ch, {'x','y','psi','u','v','valid'}, 'Input', '1');
mkdata(ch, {'bay_col','bay_shp','bay_n'}, 'Input', '3');
mkdata(ch, {'buoy_col'}, 'Input', '1');
mkdata(ch, {'cmd'}, 'Input', '2');                 % /tp/cmd 로 받은 도킹 표식 [색 모양] (마지막 것)
mkdata(ch, {'cmd_n'}, 'Input', '1');               % 지금까지 받은 명령 수 — 0 이면 아직 안 옴
outs = {'sf_mode','1'; 'gmode','1'; 'p0','2'; 'p1','2'; 'psi_h','1'; 'spd','1'; 'oc','2'; ...
        'odir','1'; 'turns','1'; 'dock_e','1'; 'done','1'; 'bcol','1'; 'tgt','2'};
for k = 1:size(outs, 1), mkdata(ch, outs(k, 1), 'Output', outs{k, 2}); end
mkdata(ch, {'gi','k','b','dwell','acc','thp','th','cw','lt'}, 'Local', '1');
mkdata(ch, {'cv'}, 'Local', '3');
mkdata(ch, {'Ts_tp','gate_pts','wp1_pt','dock_look_pre','dock_look','dock_tgt', ...
            'dock_bays','dock_N0','dock_N1','dock_exit','buoy_pts','buoy_def_dir','look_D', ...
            'wp2_pts','wp2_pt','obs_pts','goal_pt','hold_T','v_gate','v_transit','v_orbit','v_obs', ...
            'dock_skip','start_at','wait_cmd','cmd_timeout','avoid_mode','search_mode','buoy_tgt','percep_mode'}, ...
       'Parameter', '');

H = @(R) sprintf('du: dwell = holdTick(dwell, p1, x, y, u, v, psi, psi_h, %g, Ts_tp);', R);
S = {   % 이름            en: 동작                                                                du: 동작
 'Wait',       ['gmode = 4; p0 = [x; y]; p1 = [x; y]; psi_h = psi; spd = 0;' newline ...
                'oc = [0; 0]; odir = 1; turns = 0; dock_e = 0; done = 0; bcol = 0;' newline ...
                'gi = 1; k = 1; b = 1; dwell = 0; acc = 0; thp = 0; th = 0; cv = [0; 0; 0];' newline ...
                'tgt = dock_tgt(:); cw = 0;'], ''
 'Gate',       'gmode = 0; spd = v_gate; p1 = gate_pts(gi, :)'';', ''
 'WP1Go',      'gmode = 0; spd = 0.6; p1 = wp1_pt'';', ''
 'WP1Hold',    'gmode = 1; spd = 0.4; p1 = wp1_pt''; psi_h = psi; dwell = 0;', H(1.0)
 'DockLookGo', 'gmode = 0; spd = 0.6; p1 = dock_look_pre'';', ''
 'DockLook',   'gmode = 1; spd = 0.4; p1 = dock_look''; psi_h = 0; dwell = 0;', H(1.0)
 'DockGo',     'gmode = 1; spd = 0.6; p1 = [dock_N0; dock_e]; psi_h = 0; dwell = 0;', H(1.0)
 'DockAlign',  'gmode = 1; spd = 0.3; p1 = [dock_N0; dock_e]; psi_h = -pi/2; dwell = 0;', H(0.7)
 'DockIn',     'gmode = 1; spd = 0.5; p1 = [dock_N1; dock_e]; psi_h = -pi/2; dwell = 0;', H(0.6)
 'DockOut',    'gmode = 1; spd = 0.5; p1 = [dock_N0; dock_e]; psi_h = -pi/2; dwell = 0;', H(1.0)
 'DockExit',   'gmode = 0; spd = v_transit; p1 = dock_exit'';', ''
 'SearchGo',   ['gmode = 0; spd = v_transit; oc = buoy_pts(b, :)''; p0 = [x; y];' newline ...
                'p1 = lookPt(oc, x, y, look_D);'], ''
 'SearchLook', ['gmode = 1; spd = 0.4; p1 = [x; y]; psi_h = atan2(oc(2) - y, oc(1) - x);' newline ...
                'dwell = 0; cv = [0; 0; 0]; lt = 0;'], ...
               ['du: lt = lt + Ts_tp;' newline 'if abs(wrapA(psi_h - psi)) < 0.14' newline ...
                '    dwell = dwell + Ts_tp;' newline 'end' newline ...
                'if buoy_col == 1' newline '    cv(1) = cv(1) + 1;' newline ...
                'elseif buoy_col == 2' newline '    cv(2) = cv(2) + 1;' newline ...
                'elseif buoy_col == 4' newline '    cv(3) = cv(3) + 1;' newline 'end']
 'SearchOrbit',['gmode = 2; spd = v_orbit; acc = 0; turns = 0;' newline ...
                'thp = atan2(y - oc(2), x - oc(1));'], ...
               ['du: th = atan2(y - oc(2), x - oc(1));' newline ...
                'acc = acc + wrapA(th - thp); thp = th; turns = acc/(2*pi);']
 'WP2Go',      'gmode = 3*double(search_mode > 0.5); spd = v_transit; p1 = wp2_pts(k, :)'';', ''
 'WP2Hold',    'gmode = 1; spd = 0.4; p1 = wp2_pt''; psi_h = psi; dwell = 0;', H(1.0)
 'Avoid',      'gmode = 3; spd = v_obs; p1 = obs_pts(k, :)'';', ''   % avoid_mode 1 : 입구 게이트 가운데(obs_pts 1) 다음 곧장 종료 게이트 (patch_avoid)
 'Goal',       'gmode = 1; spd = 0.4; p1 = goal_pt''; psi_h = psi; dwell = 0;', H(1.5)
 'Finish',     'gmode = 4; done = 1;', ''
 'CmdWait',    'gmode = 1; spd = 0.4; psi_h = psi; cw = 0;', 'du: cw = cw + Ts_tp;'};   % 19 — 맨 뒤에 붙여 앞 번호를 그대로 둠

%  구간 묶음 — 맨 위에는 구간 상자 여덟 개만 보인다 (상자를 더블클릭하면 안의 상태가 열림)
%    {묶음 이름, 설명, 안의 상태}.  상태 번호(sf_mode)는 위 S 표 순서 그대로
G = {
 'START',  '센서 대기 · 초기화',                                       {'Wait'}
 'GATE',   '① 항로추종 — 게이트 여섯 (LOS)',                          {'Gate'}
 'WP1',    ['② WP1 — LOS 로 곧장 들어와 위치유지' newline ...
            '   (wait_cmd = 1 이면 그 자리에서 /tp/cmd 도킹 명령을 cmd_timeout 초까지 기다림)'], ...
           {'WP1Go','WP1Hold','CmdWait'}
 'DOCK',   ['③ 도킹 — 표식 판정 → 베이 앞 → 선수 서쪽 → 옆걸음 접안·이탈' newline ...
            '   (dock_skip = 1 이면 DockExit 로 바로)'], ...
           {'DockLookGo','DockLook','DockGo','DockAlign','DockIn','DockOut','DockExit'}
 'SEARCH', '④ 탐색 — 부표 셋 : 다가가 색 판정 → 선회 (× 3)',            {'SearchGo','SearchLook','SearchOrbit'}
 'WP2',    '⑤ WP2 — 경유점 둘 → 위치유지',                            {'WP2Go','WP2Hold'}
 'OBST',   '⑥ 장애물회피 (라이다 VFH) → ⑦ 종료 게이트 정지',            {'Avoid','Goal'}};
%  맨 위 배치 — 두 줄 ㄹ자 :  START  GATE  WP1  DOCK
%                             Finish OBST  WP2  SEARCH
top = {'START',1,1; 'GATE',1,2; 'WP1',1,3; 'DOCK',1,4; 'SEARCH',2,4; 'WP2',2,3; 'OBST',2,2; 'Finish',2,1};
bw = 240;  bh = 80;  bgx = 140;  bgy = 170;
tpos = @(r, c) [60 + (c-1)*(bw + bgx), 80 + (r-1)*(bh + bgy), bw, bh];

%  상태 상자 — 묶음 안에서 줄마다 왼→오 (한 줄 넷)
st = containers.Map();  grp = containers.Map();
W = 440;  Hh = 140;  gx = 230;  gy = 130;  nrow = 4;  y0 = 900;
for g = 1:size(G, 1)                                % 묶음 상자는 처음엔 크게 그려 안에 상태를 담는다
    mem = G{g, 3};  nr = ceil(numel(mem)/nrow);  nc = min(numel(mem), nrow);
    P = Stateflow.State(ch);
    P.Name = G{g, 1};
    P.Position = [20, y0, 2*gx + nc*(W + gx), 2*gy + nr*(Hh + gy) + 20];
    grp(G{g, 1}) = P;
    for m = 1:numel(mem)
        r = floor((m-1)/nrow);  c = mod(m-1, nrow);
        s = Stateflow.State(P);
        s.Name = mem{m};
        s.Position = [20 + gx + c*(W + gx), y0 + gy + 20 + r*(Hh + gy), W, Hh];
        st(mem{m}) = s;
    end
    a = Stateflow.Annotation(P);                    % 묶음 안 맨 위 설명
    a.Text = G{g, 2};
    a.Position = [40, y0 + 30, 600, 40];
    y0 = y0 + P.Position(4) + 120;
end
s = Stateflow.State(ch);  s.Name = 'Finish';  st('Finish') = s;
for n = 1:size(S, 1)                                % 이름 · 동작 — S 순서 = sf_mode 번호
    s = st(S{n, 1});
    lab = [S{n, 1} newline sprintf('en: sf_mode = %d;', n - 1) newline S{n, 2}];
    if ~isempty(S{n, 3}), lab = [lab newline S{n, 3}]; end
    s.LabelString = lab;
end

%  전이 — {출발, 도착, 글, 실행 순서}.  도착이 묶음 이름이면 그 묶음의 기본 전이로 들어감
T = {
 'Wait','WP1',             '[start_at > 0.5 && valid > 0.5]{p0 = [x; y];}', 1   % 시험용 — WP1 위치유지부터 (명령 대기 · 도킹)
 'Wait','GATE',            '[valid > 0.5]{gi = 1; p0 = [x; y];}', 2
 'Gate','Gate',            '[gi < 6 && passedPt(p0, p1, x, y, 1.5)]{p0 = p1; gi = gi + 1; p1 = gate_pts(gi, :)'';}', 1
 'Gate','WP1',             '[gi >= 6 && passedPt(p0, p1, x, y, 1.5)]{p0 = p1;}', 2
 'WP1Go','WP1Hold',        '[passedPt(p0, p1, x, y, 1.2)]{p0 = p1;}', 1
 'WP1Hold','CmdWait',      '[wait_cmd > 0.5 && dwell >= hold_T]', 1
 'WP1Hold','DOCK',         '[wait_cmd < 0.5 && dwell >= hold_T]{p0 = p1;}', 2
 'CmdWait','DOCK',         '[cmd_n > 0.5 && cmd(1) >= 1 && cmd(1) <= 5 && cmd(2) >= 1 && cmd(2) <= 3]{tgt = cmd; p0 = p1;}', 3
 'CmdWait','DOCK',         '[cw >= cmd_timeout]{p0 = p1;}', 4   % 명령이 안 오면 dock_tgt 그대로
 'DockLookGo','DockLook',  '[passedPt(p0, p1, x, y, 1.5)]{p0 = p1;}', 1
 'DockLook','DockGo',      '[dwell >= 2 && sum(bay_n) >= 6]{dock_e = pickBay(bay_col, bay_shp, bay_n, tgt, dock_bays);}', 1
 'DockLook','DockGo',      '[percep_mode < 0.5 && after(15, sec)]{dock_e = pickBay(bay_col, bay_shp, bay_n, tgt, dock_bays);}', 2   % OpenCV — 늘 이 시간 초과로 판정 (dwell 2 s 가 늦게 참)
 'DockLook','DockGo',      '[after(25, sec)]{dock_e = pickBay(bay_col, bay_shp, bay_n, tgt, dock_bays);}', 3   % VLM — 답 2 개 기다림 (12-03, tools/patch_docklook)
 'DockGo','DockAlign',     '[dwell >= 0.5]', 1
 'DockAlign','DockIn',     '[dwell >= 2]', 1
 'DockIn','DockOut',       '[dwell >= 5]', 1
 'DockOut','DockExit',     '[dwell >= 1]{p0 = [x; y];}', 1
 'DockExit','Finish',      '[start_at > 0.5 && passedPt(p0, p1, x, y, 2.0)]', 1   % 시험용 — 도킹만 하고 끝
 'DockExit','SEARCH',      '[passedPt(p0, p1, x, y, 2.0)]{b = 1;}', 2
 'SearchGo','SearchLook',  '[passedPt(p0, p1, x, y, 1.5)]', 1
 'SearchLook','SearchOrbit','[dwell >= 1 && max(cv) >= 5 && (search_mode < 0.5 || topColor(cv) == buoy_tgt)]{[odir, bcol] = colorDir(cv);}', 1
 'SearchLook','SearchOrbit','[search_mode < 0.5 && lt >= 10]{odir = buoy_def_dir(b); bcol = 0;}', 2
 'SearchLook','SearchGo',  '[search_mode > 0.5 && b < 3 && ((dwell >= 1 && max(cv) >= 5) || lt >= 10)]{bcol = topColor(cv); b = b + 1;}', 3   % 탐색 방식 1 : 지정 색이 아님 → 다음 부표
 'SearchOrbit','SearchGo', '[search_mode < 0.5 && b < 3 && odir*turns >= 1.02 && aimed(buoy_pts(b + 1, :)'', x, y, psi, odir)]{b = b + 1;}', 1
 'SearchOrbit','WP2',      '[(b >= 3 || search_mode > 0.5) && odir*turns >= 1.02 && aimed(wp2_pts(1, :)'', x, y, psi, odir)]{k = 1; p0 = [x; y];}', 2
 'SearchLook','WP2',       '[search_mode > 0.5 && b >= 3 && ((dwell >= 1 && max(cv) >= 5 && topColor(cv) ~= buoy_tgt) || (lt >= 10 && max(cv) < 5))]{bcol = topColor(cv); k = 1; p0 = [x; y];}', 3   % 방식 1 : 셋 다 아님
 'WP2Go','WP2Go',          '[k < 2 && passedPt(p0, p1, x, y, 1.5)]{p0 = p1; k = k + 1; p1 = wp2_pts(k, :)'';}', 1
 'WP2Go','WP2Hold',        '[k >= 2 && passedPt(p0, p1, x, y, 1.2)]{p0 = p1;}', 2
 'WP2Hold','OBST',         '[dwell >= hold_T]{p0 = p1; k = 1;}', 1
 'Avoid','Avoid',          '[k < size(obs_pts, 1) && passedPt(p0, p1, x, y, 2.0)]{p0 = p1; k = k + 1 + double(avoid_mode > 0.5)*(size(obs_pts, 1) - k - 1); p1 = obs_pts(k, :)'';}', 1
 'Avoid','Goal',           '[k >= size(obs_pts, 1) && passedPt(p0, p1, x, y, 2.0)]{p0 = p1;}', 2
 'Goal','Finish',          '[dwell >= 3]', 1};
%  묶음 안 전이부터 (묶음이 아직 펼쳐져 있을 때).  묶음 사이 전이는 서브차트로 접은 뒤 맨 위에서 그림
inner = cellfun(@(d) isKey(st, d) && ~strcmp(d, 'Finish'), T(:, 2));
tr = cell(size(T, 1), 1);
for n = find(inner)'
    a = st(T{n, 1});  b = st(T{n, 2});
    t = Stateflow.Transition(a.getParent);
    t.Source = a;  t.Destination = b;
    if strcmp(T{n, 1}, T{n, 2})                     % 제자리 — 다음 점은 전이 동작이 직접 정함 (en 이 다시 돈다고 믿지 않음)
        t.SourceOClock = 1;  t.DestinationOClock = 11;
    elseif abs(a.Position(2) - b.Position(2)) < 1   % 같은 줄
        t.SourceOClock = 3 + 0.6*(T{n, 4} - 1);  t.DestinationOClock = 9 + 0.6*(T{n, 4} - 1);
    else                                            % 다음 줄로
        t.SourceOClock = 6 + 0.6*(T{n, 4} - 1);  t.DestinationOClock = 0 + 0.6*(T{n, 4} - 1);
    end
    t.LabelString = T{n, 3};
    tr{n} = t;
end

%  기본 전이 — 차트 → START, 묶음마다 → 첫 상태.  DOCK 은 갈림점에서 dock_skip 을 봄
dflt(ch, grp('START'));
for g = 1:size(G, 1)
    if ~strcmp(G{g, 1}, 'DOCK'), dflt(grp(G{g, 1}), st(G{g, 3}{1})); end
end
P = grp('DOCK');  q = st('DockLookGo').Position;
J = Stateflow.Junction(P);
J.Position.Center = [q(1) - 35, q(2) + q(4)/2];  J.Position.Radius = 8;
dflt(P, J);
j1 = Stateflow.Transition(P);  j1.Source = J;  j1.Destination = st('DockExit');
j1.LabelString = '[dock_skip > 0.5]';                 % 도킹을 건너뜀 — 도크 서쪽 경유점만 찍음
j2 = Stateflow.Transition(P);  j2.Source = J;  j2.Destination = st('DockLookGo');
j2.DestinationOClock = 9;
j1.ExecutionOrder = 1;  j2.ExecutionOrder = 2;

%  묶음을 서브차트로 접고 맨 위에 ㄹ자로 놓음 + 상자 밑에 설명
for k = 1:size(top, 1)
    p = tpos(top{k, 2}, top{k, 3});
    if isKey(grp, top{k, 1})
        P = grp(top{k, 1});
        P.IsSubchart = true;
        P.Position = p;
        d = G{strcmp(G(:, 1), top{k, 1}), 2};
    else
        s = st(top{k, 1});  s.Position = p;
        d = '완료 — 추진기 0';
    end
    a = Stateflow.Annotation(ch);
    a.Text = d;
    a.Position = [p(1), p(2) + bh + 8, bw + bgx - 30, 50];
end

%  묶음 사이 전이 — 묶음 상자의 바깥 전이. 묶음 안 상태가 여럿이면 in(마지막 상태) 를 조건에 붙임
%  (바깥 전이는 안 상태의 du: 보다 먼저 검사되므로, 마지막 상태에서 나가던 전이와 같은 때 나감)
for n = find(~inner)'
    if isKey(grp, T{n, 1}), a = grp(T{n, 1}); else, a = st(T{n, 1}).getParent; end
    b = ifbox(T{n, 2}, st, grp);
    lab = T{n, 3};
    if numel(a.find('-isa', 'Stateflow.State', '-depth', 1)) > 2     % 자기 자신 + 안 상태 둘 이상
        lab = ['[in(' a.Name '.' T{n, 1} ') && ' lab(2:end)];
    end
    t = Stateflow.Transition(ch);
    t.Source = a;  t.Destination = b;
    pa = a.Position;  pb = b.Position;
    d = 0.7*(T{n, 4} - 1);                          % 같은 상자에서 둘 나가면 조금 비켜 그림
    if abs(pa(2) - pb(2)) > 1,  t.SourceOClock = 6 - d;  t.DestinationOClock = 0 + d;   % 아랫줄로
    elseif pb(1) > pa(1),       t.SourceOClock = 3 - d;  t.DestinationOClock = 9 + d;   % 오른쪽으로
    else,                       t.SourceOClock = 9 + d;  t.DestinationOClock = 3 - d;   % 왼쪽으로
    end
    t.LabelString = lab;
    tr{n} = t;
end
%  실행 순서는 한 상태에서 나가는 전이가 다 생긴 뒤에 매긴다 — 만들면서 매기면 뒤에 생긴 것이 1 을 가져감
%  출발 상자(상태 또는 묶음)마다 T 의 넷째 칸 순으로 1, 2, … 를 준다 (묶음 상자로 옮겨진 전이는 그 상자 안에서 셈)
%  묶음 상자의 바깥 전이는 안 전이보다 먼저 검사됨 — 조건이 서로 배타라서 순서가 결과를 바꾸지 않음
sid = cellfun(@(t) t.Source.Id, tr);
for s = unique(sid(:))'
    idx = find(sid == s);
    [~, o] = sort([T{idx, 4}]);
    idx = idx(o);
    for i = 1:numel(idx), tr{idx(i)}.ExecutionOrder = i; end
end

%  차트 안 함수 — 판단에 쓰는 작은 계산들
%  인자 이름은 차트 데이터(x y psi u v b cv …)와 겹치지 않게 q 로 시작한다 — 겹치면 가린다는 경고가 남
F = {
 'r = passedPt(qa, qb, qx, qy, qR)', ...
 ['% 선분 qa→qb 에서 qb 의 수직선을 넘었거나 qb 의 반경 qR 안이면 참' newline ...
  'L = hypot(qb(1) - qa(1), qb(2) - qa(2));' newline ...
  'r = hypot(qb(1) - qx, qb(2) - qy) < qR;' newline ...
  'if L > 1e-6' newline ...
  '    s = ((qx - qa(1))*(qb(1) - qa(1)) + (qy - qa(2))*(qb(2) - qa(2)))/L;' newline ...
  '    r = r || (s >= L - qR);' newline 'end']
 'd = holdTick(qd, qp, qx, qy, qu, qv, qpsi, qph, qR, qTs)', ...
 ['% 위치유지 판정 — 반경 안 · 대지속력 0.1 m/s 이하 · 선수각 오차 5° 안이면 시간을 쌓음' newline ...
  'e = atan2(sin(qph - qpsi), cos(qph - qpsi));' newline ...
  'if hypot(qp(1) - qx, qp(2) - qy) < qR && hypot(qu, qv) < 0.1 && abs(e) < 5*pi/180' newline ...
  '    d = qd + qTs;' newline 'else' newline '    d = 0;' newline 'end']
 'e = pickBay(cc, ss, nn, qtg, bays)', ...
 ['% 지정 표식 [색 모양] 과 같은 베이. 모양까지 맞는 것 → 색만 맞는 것 → 가운데 순' newline ...
  'e = bays(2);' newline 'found = false;' newline ...
  'for j = 1:3' newline ...
  '    if ~found && nn(j) > 0 && cc(j) == qtg(1) && ss(j) == qtg(2)' newline ...
  '        e = bays(j); found = true;' newline '    end' newline 'end' newline ...
  'for j = 1:3' newline ...
  '    if ~found && nn(j) > 0 && cc(j) == qtg(1)' newline ...
  '        e = bays(j); found = true;' newline '    end' newline 'end']
 '[d, col] = colorDir(qcv)', ...
 ['% 표가 가장 많은 색 → 선회 방향 (규정 5.2(6) : 빨강·초록 우현선회 +1, 노랑 좌현선회 -1)' newline ...
  'codes = [1 2 4];' newline '[~, j] = max(qcv);' newline 'col = codes(j);' newline ...
  'if col == 4' newline '    d = -1;' newline 'else' newline '    d = 1;' newline 'end']
 'c = topColor(qcv)', ...
 ['% 표가 가장 많은 부표 색 부호 (1 빨강 2 초록 4 노랑). 표가 없으면 0 — 탐색 방식 1 (search_mode)' newline ...
  'codes = [1 2 4];' newline '[m, j] = max(qcv);' newline 'c = codes(j);' newline ...
  'if m <= 0' newline '    c = 0;' newline 'end']
 'r = aimed(qt, qx, qy, qpsi, qdir)', ...
 ['% 선회를 끝내고 점 qt 로 빠져나가도 되는가' newline ...
  '%   부표는 선회 안쪽(qdir 쪽)에 있다. 안쪽으로 꺾는 것은 35° 까지만 (부표를 가로지르지 않게),' newline ...
  '%   바깥쪽으로 꺾는 것은 115° 까지 허용 — 다음 점을 정확히 겨눌 때까지 한 바퀴를 더 돌지 않게' newline ...
  'a = atan2(qt(2) - qy, qt(1) - qx) - qpsi;' newline ...
  'e = qdir*atan2(sin(a), cos(a));' newline ...
  'r = e < 0.6 && e > -2.0;']
 'p = lookPt(qc, qx, qy, qD)', ...
 ['% 부표 qc 에서 지금 자리 쪽으로 qD 만큼 떨어진 점 — 여기 서서 색을 본다' newline ...
  'dd = max(hypot(qx - qc(1), qy - qc(2)), 1e-3);' newline ...
  'p = qc + qD*[qx - qc(1); qy - qc(2)]/dd;']
 'a = wrapA(qa)', 'a = atan2(sin(qa), cos(qa));'};
for n = 1:size(F, 1)
    f = Stateflow.EMFunction(ch);
    f.LabelString = F{n, 1};
    f.Position = [60 + (n-1)*200, 80 + 2*(bh + bgy) + 40, 180, 50];
    f.Script = ['function ' F{n, 1} newline F{n, 2} newline];
end
end

% =====================================================================
function ch = add_chart(sys)
blk = [sys '/MissionFSM'];
add_block('sflib/Chart', blk, 'Position', [300 60 520 460]);
ch = sfroot().find('-isa', 'Stateflow.Chart', 'Path', blk);
ch.ActionLanguage = 'MATLAB';
ch.ChartUpdate    = 'DISCRETE';
ch.SampleTime     = 'Ts_tp';
%  기본 생성되는 빈 자료 정리
d = ch.find('-isa', 'Stateflow.Data');
delete(d);
end

function b = ifbox(nm, st, grp)
%  이름 → 상태 (묶음 이름이면 묶음 상자)
if isKey(st, nm), b = st(nm); else, b = grp(nm); end
end

function dflt(P, dst)
%  P 안의 기본 전이 → dst (상태 또는 갈림점)
t = Stateflow.Transition(P);
t.Destination = dst;
if isa(dst, 'Stateflow.Junction')
    c = dst.Position.Center;
    t.SourceEndPoint = [c(1), c(2) - 40];  t.MidPoint = [c(1), c(2) - 20];
else
    p = dst.Position;  t.DestinationOClock = 0;
    t.SourceEndPoint = [p(1) + p(3)/2, p(2) - 40];  t.MidPoint = [p(1) + p(3)/2, p(2) - 20];
end
end

function mkdata(ch, names, scope, sz)
for k = 1:numel(names)
    d = Stateflow.Data(ch);
    d.Name = names{k};
    d.Scope = scope;
    if ~isempty(sz), d.Props.Array.Size = sz; end
end
end

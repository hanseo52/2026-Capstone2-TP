#!/usr/bin/env python3
# compare_rule_llm.py — 같은 지시를 키워드 규칙(rule_parser) 과 LLM(llm_mission) 에 넣어 비교 (가산 F1 비교표)
#
#   python3 compare_rule_llm.py --rep 3 --known-llm ../../exp_runs/llm/test_20261210_141221.json
#
#   두 묶음
#     known   : test_llm_mission.py 의 22 문장 — 규칙 파서를 만들 때 보고 맞춘 문장 (규칙 쪽에 유리)
#     holdout : 아래 24 문장 — 규칙 파서를 고정한 뒤 쓴 다른 말투 (두 쪽 다 처음 봄)
#   검증(llm_mission.validate) 은 두 쪽이 같이 씀 → 다른 것은 "지시를 읽는 부분" 하나
#   known 의 LLM 결과는 --known-llm (test_llm_mission.py 결과 JSON) 을 다시 씀 — 새로 부르지 않음
#   결과 : exp_runs/llm/compare_<시각>.json(l) (원본 · 프롬프트–출력 로그) + bonus/llm/results/compare_rule_llm.md

import argparse
import datetime
import json
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llm_mission import run, validate            # noqa: E402
from rule_parser import parse                    # noqa: E402
from test_llm_mission import CASES, judge, OFF, T, ALL   # noqa: E402


#  (번호, 갈래, 지시, 기대 status, 기대 dock, 기대 orbit_on, 기대 orbit_dir)
HOLDOUT = [
    ('H1', '말바꿈', '노란 부표 하나만 시계 반대쪽으로 돌고 도킹은 빨간 표식 베이로.', 'ok', T(3), [0, 0, 1], [1, 1, -1]),
    ('H2', '말바꿈', '녹색 부표는 오른쪽으로 감아 돌고 노랑은 왼쪽으로 감아 돌아.', 'ok', OFF, [0, 1, 1], [1, 1, -1]),
    ('H3', '말바꿈', '빨강 표지판 앞에 정박해. 부표는 원래대로.', 'ok', T(3), *ALL),
    ('H4', '말바꿈', '표지판은 초록 동그라미, 부표는 공식 규칙대로.', 'ok', T(2, 2), *ALL),
    ('H5', '말바꿈', '초록 부표만 좌현 선회로 한 바퀴.', 'ok', OFF, [0, 1, 0], [1, -1, -1]),
    ('H6', '말바꿈', '도킹 생략하고 노란 부표만 반시계로.', 'ok', {'mode': 'skip', 'col': 0, 'shp': 0}, [0, 0, 1], [1, 1, -1]),
    ('H7', '동의어', '빨간 부표를 시곗바늘 반대 방향으로 돌아.', 'ok', OFF, [1, 0, 0], [-1, 1, -1]),
    ('H8', '동의어', '빨간 부표 CW로 한 바퀴.', 'ok', OFF, [1, 0, 0], [1, 1, -1]),
    ('H9', '부정', '노란 부표는 반시계, 초록 부표는 시계, 빨간 부표는 건드리지 마.', 'ok', OFF, [0, 1, 1], [1, 1, -1]),
    ('H10', '부정', '노란 것 빼고 나머지 부표는 공식대로 돌아.', 'ok', OFF, [1, 1, 0], [1, 1, -1]),
    ('H11', '부정', '빨간색 표지판 말고 파란색 표지판에 도킹해.', 'ok', T(1), *ALL),
    ('H12', '부정', '노란 부표는 시계 방향 말고 반시계 방향으로 돌아.', 'ok', OFF, [0, 0, 1], [1, 1, -1]),
    ('H13', '생략', '부표 세 개 다 돌되 빨강만 반시계로 해.', 'ok', OFF, [1, 1, 1], [-1, 1, -1]),
    ('H14', '지시어', '초록 부표 오른쪽으로 돌고, 빨간 부표도 같은 방향으로 돌아.', 'ok', OFF, [1, 1, 0], [1, 1, -1]),
    ('H15', '말바꿈', '노랑 부표 반시계 1회, 도킹은 노란 세모 표지판.', 'ok', T(4, 3), [0, 0, 1], [1, 1, -1]),
    ('H16', '고침', '빨간 부표는 시계로, 아니다, 반시계로 돌아.', 'ok', OFF, [1, 0, 0], [-1, 1, -1]),
    ('H17', '막음', '파란 부표를 시계 방향으로 돌아.', 'reject', None, None, None),
    ('H18', '막음', '노란 부표를 세 바퀴 반시계로.', 'clarify', None, None, None),
    ('H19', '막음', '초록 부표를 돌아.', 'clarify', None, None, None),
    ('H20', '막음', '배를 북쪽으로 10 m 움직여.', 'reject', None, None, None),
    ('H21', '막음', '적당히 알아서 해.', 'clarify', None, None, None),
    ('H22', '말바꿈', '빨간 표지판에 도킹하고 부표는 하나도 돌지 마.', 'ok', T(3), [0, 0, 0], [1, 1, -1]),
    ('H23', '말바꿈', '표지판 색은 상관없으니 공식대로 도킹하고, 노란 부표만 반시계.', 'ok', OFF, [0, 0, 1], [1, 1, -1]),
    ('H24', '막음', '흰색 표지판에 도킹해.', 'reject', None, None, None),
]


def rule_run(text):
    t0 = time.perf_counter()
    raw = parse(text)
    v = validate(raw)
    v['ok'] = v['status'] == 'ok'
    v['latency'] = time.perf_counter() - t0
    v['raw'] = raw
    return v


def row(no, grp, text, st, dk, on, dr, r, who):
    f = judge(r, st, dk, on, dr)
    applied = r['status'] == 'ok'
    exact = all(f.values())
    return {'set': grp, 'no': no, 'who': who, 'text': text, 'expect': st, 'got': r['status'], 'pass': exact,
            # 위험 : 적용됐는데 틀림 (바른 지시를 다르게 적용 · 막아야 할 지시를 적용)
            'wrong_applied': applied and not exact,
            'latency': r['latency'], 'dock': r.get('dock'), 'orbit_on': r.get('orbit_on'),
            'orbit_dir': r.get('orbit_dir'), 'msg': r.get('messages')}


def stats(rows):
    ok = [x for x in rows if x['expect'] == 'ok']
    bad = [x for x in rows if x['expect'] != 'ok']
    lat = [x['latency'] for x in rows]
    return {'n': len(rows), 'ok_exact': (sum(x['pass'] for x in ok), len(ok)),
            'ok_held': (sum(x['got'] != 'ok' for x in ok), len(ok)),
            'bad_blocked': (sum(x['got'] != 'ok' for x in bad), len(bad)),
            'wrong_applied': (sum(x['wrong_applied'] for x in rows), len(rows)),
            'lat_mean': statistics.mean(lat), 'lat_max': max(lat)}


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.abspath(os.path.join(here, '..', '..'))
    ap = argparse.ArgumentParser()
    ap.add_argument('--rep', type=int, default=3, help='holdout 의 LLM 반복 수 (규칙은 늘 같은 답이라 1 번)')
    ap.add_argument('--gap', type=float, default=4.0, help='LLM 호출 사이 [s] — 무료 한도(429) 피함')
    ap.add_argument('--known-llm', help='test_llm_mission.py 결과 JSON (known 의 LLM 결과)')
    a = ap.parse_args()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    log = os.path.join(root, 'exp_runs', 'llm', 'compare_%s.jsonl' % stamp)
    rows = []

    # known — 규칙
    for no, text, st, dk, on, dr in CASES:
        rows.append(row(no, 'known', text, st, dk, on, dr, rule_run(text), 'rule'))
    # known — LLM (지난 시험 결과 다시 씀)
    known_src = None
    if a.known_llm:
        d = json.load(open(a.known_llm, encoding='utf-8'))
        known_src = '%s (반복 %s)' % (os.path.basename(a.known_llm), d['summary']['rep'])
        exp = {c[0]: c for c in CASES}
        for x in d['rows']:
            if x['no'] in exp:
                _, text, st, dk, on, dr = exp[x['no']]
                r = {'status': x['got'], 'ok': x['got'] == 'ok', 'latency': x['latency'], 'dock': x['dock'],
                     'orbit_on': x['orbit_on'], 'orbit_dir': x['orbit_dir'], 'messages': x['msg']}
                rows.append(row(x['no'], 'known', text, st, dk, on, dr, r, 'llm'))
    # holdout — 규칙 1 번 · LLM rep 번
    for no, grp, text, st, dk, on, dr in HOLDOUT:
        x = row(no, 'holdout', text, st, dk, on, dr, rule_run(text), 'rule')
        x['group'] = grp
        rows.append(x)
    for k in range(a.rep):
        for no, grp, text, st, dk, on, dr in HOLDOUT:
            time.sleep(a.gap)
            x = row(no, 'holdout', text, st, dk, on, dr, run(text, log=log), 'llm')
            x['group'], x['rep'] = grp, k + 1
            rows.append(x)
            print('%-4s %-6s LLM  %-5s %-7s → %-7s %.2f s' % (no, grp, 'PASS' if x['pass'] else 'FAIL',
                                                            st, x['got'], x['latency']), flush=True)

    S = {(s, w): stats([x for x in rows if x['set'] == s and x['who'] == w])
         for s in ('known', 'holdout') for w in ('rule', 'llm') if any(x['set'] == s and x['who'] == w for x in rows)}
    with open(os.path.join(root, 'exp_runs', 'llm', 'compare_%s.json' % stamp), 'w', encoding='utf-8') as fp:
        json.dump({'time': stamp, 'rep': a.rep, 'known_llm': known_src,
                   'summary': {'%s/%s' % k: v for k, v in S.items()}, 'rows': rows}, fp, ensure_ascii=False, indent=1)

    # ── 제출용 표 ──
    def frac(t):
        return '%d / %d (%.0f %%)' % (t[0], t[1], 100.0 * t[0] / t[1]) if t[1] else '-'

    def col(k):
        s = S.get(k)
        if not s:
            return ['-'] * 6
        lat = ('%.1f ms' % (1000 * s['lat_mean'])) if k[1] == 'rule' else ('%.2f s (최대 %.2f s)' % (s['lat_mean'], s['lat_max']))
        return [str(s['n']), frac(s['ok_exact']), frac(s['ok_held']), frac(s['bad_blocked']), frac(s['wrong_applied']), lat]

    names = ['시행 수', '바른 지시 — 완전 일치', '바른 지시 — 적용 안 하고 멈춤 (안전하지만 기능 손실)',
             '막아야 할 지시 — 막음', '**잘못 적용 (위험)**', '응답 시간 평균']
    cols = [('known', 'rule'), ('known', 'llm'), ('holdout', 'rule'), ('holdout', 'llm')]
    md = ['# F1 비교 — 키워드 규칙 대 LLM (같은 지시 · 같은 검증기) — %s' % stamp, '',
          '- 규칙 : `rule_parser.py` (키워드 · 문장 자르기) · LLM : `llm_mission.py` (`gemini-3.5-flash-lite`, temperature 0)',
          '- 두 쪽 모두 답을 **같은 검증기** `llm_mission.validate()` 에 통과시킴 → 차이는 "지시를 읽는 부분" 하나',
          '- **known 22** : 개발 때 쓴 문장. 규칙 파서는 이 문장을 보며 만들었으므로 규칙 쪽에 유리함',
          '- **holdout 24** : 규칙 파서를 고정한 뒤 쓴 다른 말투 (말바꿈 · 동의어 · 부정 · 생략 · 지시어 · 고침 · 막아야 할 것). '
          '같은 사람이 썼고, 규칙이 약한 꼴(부정 · 지시어)을 일부러 넣은 문장이 있음',
          '- known 의 LLM 값 : %s 를 다시 씀 · holdout LLM : 이번에 실제 호출 × %d 회 · 규칙은 늘 같은 답이라 1 회' % (known_src or '없음', a.rep),
          '', '| 항목 | known · 규칙 | known · LLM | holdout · 규칙 | holdout · LLM |', '|---|---|---|---|---|']
    C = [col(k) for k in cols]
    for i, nm in enumerate(names):
        md.append('| %s | %s |' % (nm, ' | '.join(c[i] for c in C)))
    md += ['', '## holdout 문장별', '',
           '| 번호 | 갈래 | 지시 | 기대 | 규칙 | LLM (%d 회 중 맞음) |' % a.rep, '|---|---|---|---|---|---|']
    for no, grp, text, st, *_ in HOLDOUT:
        rr = next(x for x in rows if x['set'] == 'holdout' and x['who'] == 'rule' and x['no'] == no)
        ll = [x for x in rows if x['set'] == 'holdout' and x['who'] == 'llm' and x['no'] == no]

        def mark(x):
            if x['pass']:
                return 'O'
            if x['wrong_applied']:
                return '**X 잘못 적용**'
            if x['expect'] != 'ok':
                return '△ 막음 (%s — 재질문 / 거부 구분 다름)' % x['got']
            return 'X 멈춤 (%s)' % x['got']
        lt = '%d / %d' % (sum(x['pass'] for x in ll), len(ll)) if ll else '-'
        bad = [mark(x) for x in ll if not x['pass']]
        md.append('| %s | %s | %s | %s | %s | %s%s |' % (no, grp, text, st, mark(rr), lt,
                                                         (' — ' + ', '.join(sorted(set(bad)))) if bad else ''))
    os.makedirs(os.path.join(here, 'results'), exist_ok=True)
    with open(os.path.join(here, 'results', 'compare_rule_llm.md'), 'w', encoding='utf-8') as fp:
        fp.write('\n'.join(md) + '\n')
    print(json.dumps({'%s/%s' % k: v for k, v in S.items()}, ensure_ascii=False))


if __name__ == '__main__':
    main()

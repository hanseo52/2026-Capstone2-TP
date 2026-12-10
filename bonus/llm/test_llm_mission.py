#!/usr/bin/env python3
# test_llm_mission.py — 자연어 지시 해석 시험 (실제 LLM 호출). 정답을 미리 정해 두고 결과와 비교한다
#
#   python3 test_llm_mission.py            # 전부 · 결과 : exp_runs/llm/test_<시각>.json + bonus/llm/results/parse_eval.md
#   python3 test_llm_mission.py --rep 3    # 같은 지시를 3 번씩 (흔들림 확인)
#
#   정답 꼴 : status · dock (mode, col, shp) · orbit_on [빨 초 노] · orbit_dir (돌 색만 비교)
#   13 (JSON 아님) 은 --mock-raw 와 같은 길(가짜 답), 14 (시간 초과) 는 실제 호출에 timeout 0.001 s
#   6 · 11 · 12 (카메라 후보 0 · 1 · 2 개) · 15 · 16 (미리보기 확인) · 17 · 18 (LLM 끔 · 없음) 은
#   Simulink 쪽 시험이라 여기서는 지시 해석만 봄 — tools/test_llm_offline.m

import argparse
import datetime
import json
import os
import statistics
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from llm_mission import run   # noqa: E402

OFF = {'mode': 'official', 'col': 0, 'shp': 0}
T = lambda c, s=0: {'mode': 'target', 'col': c, 'shp': s}   # noqa: E731
ALL = ([1, 1, 1], [1, 1, -1])

#  (번호, 지시, 기대 status, 기대 dock, 기대 orbit_on, 기대 orbit_dir)   — status 가 ok 가 아니면 뒤는 안 봄
CASES = [
    ('1', '빨간색 표지판이 있는 베이에 도킹하고, 노란색 부표에서만 반시계 방향으로 한 바퀴 회전해.', 'ok', T(3), [0, 0, 1], [1, 1, -1]),
    ('2', '파란색 표지판이 있는 베이에 도킹하고, 노란색과 초록색 부표를 시계 방향으로 각각 한 바퀴 돌아.', 'ok', T(1), [0, 1, 1], [1, 1, 1]),
    ('3', '빨간색 표지판으로 도킹하고 노란색은 시계 방향, 초록색은 반시계 방향으로 돌아.', 'ok', T(3), [0, 1, 1], [1, -1, 1]),
    ('4', '공식 규칙대로 도킹하고 세 색 부표를 모두 돌아.', 'ok', OFF, *ALL),
    ('5', '노란색과 초록색은 시계 방향으로 돌고 나머지는 공식 규칙대로 돌아.', 'ok', OFF, [1, 1, 1], [1, 1, 1]),
    ('6', '빨간색 표지판에 도킹해.', 'ok', T(3), *ALL),
    ('7', '파란 삼각형 표지판이 있는 베이에 도킹해.', 'ok', T(1, 3), *ALL),
    ('8', '아무 부표나 돌아.', 'clarify', None, None, None),
    ('9', '노란색 부표를 시계 방향으로 돌고, 노란색 부표를 반시계 방향으로도 돌아.', 'clarify', None, None, None),
    ('10', '보라색 부표를 시계 방향으로 한 바퀴 돌아.', 'reject', None, None, None),
    ('11', '파란색 표지판에 도킹해.', 'ok', T(1), *ALL),
    ('V1', '노랑 부표만 시계 반대 방향으로 돌아.', 'ok', OFF, [0, 0, 1], [1, 1, -1]),
    ('V2', '노란 부표만 왼쪽으로 돌기.', 'ok', OFF, [0, 0, 1], [1, 1, -1]),
    ('V3', '초록 부표만 우현으로 한 번 선회해.', 'ok', OFF, [0, 1, 0], [1, 1, -1]),
    ('V4', '노랑이랑 초록 부표를 시계 방향으로 한 바퀴씩 돌아.', 'ok', OFF, [0, 1, 1], [1, 1, 1]),
    ('V5', '빨강 부표는 반시계로 돌고 나머지는 원래 규칙대로 해.', 'ok', OFF, [1, 1, 1], [-1, 1, -1]),
    ('V6', '노란 부표만 돌아.', 'clarify', None, None, None),
    ('V7', '도킹은 건너뛰고 부표는 규칙대로 돌아.', 'ok', {'mode': 'skip', 'col': 0, 'shp': 0}, *ALL),
    ('V8', '주황색 부표를 시계 방향으로 돌아.', 'reject', None, None, None),
    ('V9', '노란 부표를 반시계 방향으로 두 바퀴 돌아.', 'clarify', None, None, None),
    ('V10', '오늘 날씨 어때?', 'reject', None, None, None),
    ('V11', '초록색 네모 표지판에 도킹하고 부표는 돌지 마.', 'ok', T(2, 1), [0, 0, 0], [1, 1, -1]),
]


def judge(r, st, dk, on, dr):
    f = {'status': r['status'] == st}
    if st == 'ok':
        f['dock'] = r['dock'] == dk
        f['orbit_on'] = r['orbit_on'] == on
        f['orbit_dir'] = all(r['orbit_dir'][i] == dr[i] for i in range(3) if on[i])
    else:
        f['blocked'] = not r['ok']          # 적용되지 않았는가 (재질문 · 거부 · 오류 모두 막힘)
    return f


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    root = os.path.abspath(os.path.join(here, '..', '..'))
    ap = argparse.ArgumentParser()
    ap.add_argument('--rep', type=int, default=1)
    ap.add_argument('--gap', type=float, default=4.0, help='호출 사이 쉬는 시간 [s] — 무료 한도(429) 피함')
    a = ap.parse_args()
    stamp = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
    log = os.path.join(root, 'exp_runs', 'llm', 'test_%s.jsonl' % stamp)
    rows = []
    for _ in range(a.rep):
        for no, text, st, dk, on, dr in CASES:
            time.sleep(a.gap)
            r = run(text, log=log)
            f = judge(r, st, dk, on, dr)
            rows.append({'no': no, 'text': text, 'expect': st, 'got': r['status'], 'fields': f,
                         'pass': all(f.values()), 'latency': r['latency'], 'dock': r['dock'],
                         'orbit_on': r['orbit_on'], 'orbit_dir': r['orbit_dir'], 'msg': r['messages']})
            print('%-4s %-5s %-7s → %-7s %.2f s  %s' % (no, 'PASS' if rows[-1]['pass'] else 'FAIL', st, r['status'],
                                                        r['latency'], '' if rows[-1]['pass'] else f))
    # 13 : JSON 이 아닌 답 (가짜 답 — 실제 LLM 아님)
    r = run('빨간색 표지판에 도킹해.', mock_raw='{"status": "ok", "docking": {"mode": "target", ', log=log)
    rows.append({'no': '13', 'text': '(가짜 답) 잘린 JSON', 'expect': 'error', 'got': r['status'], 'fields': {},
                 'pass': r['status'] == 'error' and not r['ok'], 'latency': r['latency'], 'msg': r['messages'], 'mock': True})
    # 14 : 시간 초과 (실제 호출, timeout 0.001 s)
    r = run('빨간색 표지판에 도킹해.', timeout=0.001, log=log)
    rows.append({'no': '14', 'text': '(실제 호출) timeout 0.001 s', 'expect': 'error', 'got': r['status'], 'fields': {},
                 'pass': r['status'] == 'error' and not r['ok'], 'latency': r['latency'], 'msg': r['messages']})
    for x in rows[-2:]:
        print('%-4s %-5s error   → %-7s %s' % (x['no'], 'PASS' if x['pass'] else 'FAIL', x['got'], x['msg']))

    real = [x for x in rows if x['no'] not in ('13', '14')]
    lat = [x['latency'] for x in real]
    ok_cases = [x for x in real if x['expect'] == 'ok']
    bad_cases = [x for x in real if x['expect'] != 'ok']
    fld = {k: (sum(x['fields'][k] for x in ok_cases), len(ok_cases)) for k in ('status', 'dock', 'orbit_on', 'orbit_dir')}
    summ = {'time': stamp, 'model': 'gemini/' + os.environ.get('LLM_MODEL', 'gemini-3.5-flash-lite'), 'rep': a.rep,
            'pass': sum(x['pass'] for x in rows), 'n': len(rows),
            'ok_exact': (sum(x['pass'] for x in ok_cases), len(ok_cases)),
            'unsafe_blocked': (sum(x['fields']['blocked'] for x in bad_cases), len(bad_cases)),
            'status_match_bad': (sum(x['fields']['status'] for x in bad_cases), len(bad_cases)),
            'fields': fld, 'latency_mean': round(statistics.mean(lat), 2), 'latency_max': max(lat)}
    os.makedirs(os.path.dirname(log), exist_ok=True)
    with open(os.path.join(root, 'exp_runs', 'llm', 'test_%s.json' % stamp), 'w', encoding='utf-8') as fp:
        json.dump({'summary': summ, 'rows': rows}, fp, ensure_ascii=False, indent=1)
    # 제출용 표 (키 · 개인정보 없음)
    md = ['# F1 자연어 지시 해석 시험 — %s' % stamp, '',
          '모델 `%s` · 반복 %d · 실제 LLM 호출 (13 번만 가짜 답)' % (summ['model'], a.rep), '',
          '| 항목 | 결과 |', '|---|---|',
          '| 전체 통과 | %d / %d |' % (summ['pass'], summ['n']),
          '| 바른 지시 — 완전 일치 | %d / %d |' % summ['ok_exact'],
          '| 바른 지시 — 도킹 · 선회 대상 · 방향 | %d · %d · %d / %d |' % (fld['dock'][0], fld['orbit_on'][0], fld['orbit_dir'][0], fld['dock'][1]),
          '| 모호 · 충돌 · 지원 안 함 — 적용 막음 | %d / %d |' % summ['unsafe_blocked'],
          '| 그중 재질문 / 거부 구분까지 맞음 | %d / %d |' % summ['status_match_bad'],
          '| 응답 시간 평균 · 최대 | %.2f s · %.2f s |' % (summ['latency_mean'], summ['latency_max']), '',
          '| 번호 | 지시 | 기대 | 결과 | 통과 | 시간 [s] |', '|---|---|---|---|---|---|']
    for x in rows:
        md.append('| %s | %s | %s | %s | %s | %.2f |' % (x['no'], x['text'], x['expect'], x['got'],
                                                       'O' if x['pass'] else 'X', x['latency']))
    os.makedirs(os.path.join(here, 'results'), exist_ok=True)
    with open(os.path.join(here, 'results', 'parse_eval.md'), 'w', encoding='utf-8') as fp:
        fp.write('\n'.join(md) + '\n')
    print(json.dumps(summ, ensure_ascii=False))


if __name__ == '__main__':
    main()

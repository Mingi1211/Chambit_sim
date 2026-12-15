#!/usr/bin/env python3
"""곡선 주행 중 손이 상대 로봇 쪽으로 뻗은 거리 (리더 vs 팔로워). 김민기 (11/25).

손 위치 = impedance_node 기록 `<tag>_task_robotN.csv`의 px (base_link x = 상대 로봇 방향, +면 뻗음)
기준 = 베이스 이동 시작 이벤트 직전 5 s 중앙값, 구간 = 베이스 노드 MOVING(정렬 끝, 패턴 시작) ~ 도착 이벤트
시간 = `_clock.csv`(벽시계↔시뮬)가 있으면 패턴 시작부터의 시뮬 시간, 없으면 벽시계
사용: python3 follower_stretch.py --dir ../../real_logs/1124_final --tags V5 V6 V7 [--bins]
"""
import argparse
import json
import os

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('--dir', required=True)
ap.add_argument('--tags', nargs='+', required=True)
ap.add_argument('--bins', action='store_true', help='팔로워 손 뻗음을 1 s 구간 평균으로도 출력')
a = ap.parse_args()

for tag in a.tags:
    p = os.path.join(a.dir, tag)
    ev = {}
    for line in open(p + '_events.csv').readlines()[1:]:
        name, t = line.rsplit(',', 1)
        ev[name.strip()] = float(t)
    t0 = [v for k, v in ev.items() if k.startswith('4 베이스')][0]
    t1 = [v for k, v in ev.items() if '도착' in k][0]
    mv = [json.loads(s)['t_wall'] for s in open(p + '_status.jsonl') if json.loads(s).get('state') == 'MOVING'][0]
    ck = np.genfromtxt(p + '_clock.csv', delimiter=',', names=True) if os.path.exists(p + '_clock.csv') else None
    to_sim = (lambda t: np.interp(t, ck['t_wall'], ck['t_sim']) - np.interp(mv, ck['t_wall'], ck['t_sim'])) if ck is not None \
        else (lambda t: np.asarray(t) - mv)
    out = []
    for r in ('robot1', 'robot2'):
        d = np.genfromtxt(f'{p}_task_{r}.csv', delimiter=',', names=True, dtype=None, encoding=None)
        for s in ('r', 'l'):
            x = d[d['side'] == s]
            m = (x['t'] >= mv) & (x['t'] <= t1)
            pre = (x['t'] >= t0 - 5) & (x['t'] < t0)
            dp = x['px'][m] - np.median(x['px'][pre])
            k = int(dp.argmax())
            out.append(f'{r[-1]}{s} {dp.max() * 1e3:+.0f} mm @ {float(to_sim(x["t"][m][k])):.1f} s')
            if a.bins and r == 'robot2':
                ts = to_sim(x['t'][m])
                print(f'  {tag} robot2/{s} 1 s 평균 [mm]:', ' '.join(f'{dp[(ts >= b) & (ts < b + 1)].mean() * 1e3:+.0f}'
                                                       for b in range(0, 11) if ((ts >= b) & (ts < b + 1)).any()))
    print(f'{tag}: 손 x 최대 뻗음 (출발 전 대비, robot1 = 리더, robot2 = 팔로워)  ' + ' | '.join(out))

#!/usr/bin/env python3
"""Per-run table in the team format:
판 | 파라미터와 값 | 초기화 시각 | 수렴 시간(s) | 위치 오차(m) | 유효 표본/미수렴·비고

The initialisation time of each run is the "SETTING POSE" line in the PF log
(run_all.sh initialises the PF 15 times for convergence, then 3 times for driving,
per configuration, in that order).

Usage: make_runs_table.py <result dir>
"""
import csv
import datetime
import os
import re
import sys

RES = sys.argv[1]
KST = datetime.timezone(datetime.timedelta(hours=9))
PARAMS = {'default': 'max_particles=3000, range_method=rm',
          'lite': 'max_particles=1000, range_method=glt'}
DIRS = {0: '앞', 90: '왼쪽', -90: '오른쪽'}


def read(path):
    with open(path, encoding='utf-8') as f:
        return list(csv.DictReader(f))


def init_times(label):
    times = []
    with open(os.path.join(RES, f'pf_{label}.log'), encoding='utf-8', errors='replace') as f:
        for line in f:
            if 'SETTING POSE' in line:
                times.append(float(re.search(r'\[(\d+\.\d+)\]', line).group(1)))
    return times


def fmt_time(t):
    return datetime.datetime.fromtimestamp(t, KST).strftime('%Y-%m-%d %H:%M:%S')


def samples_after_init(trace):
    """Samples from the first jump of the estimate (= PF got the initial pose) onward."""
    for i in range(1, len(trace)):
        dx = float(trace[i]['est_x']) - float(trace[i - 1]['est_x'])
        dy = float(trace[i]['est_y']) - float(trace[i - 1]['est_y'])
        if (dx * dx + dy * dy) ** 0.5 > 0.02:
            return trace[i:]
    return trace


conv = read(os.path.join(RES, 'conv.csv'))
err = read(os.path.join(RES, 'err.csv'))
rows = []
for label in ['default', 'lite']:
    times = init_times(label)
    c_runs = [r for r in conv if r['label'] == label]
    e_runs = [r for r in err if r['label'] == label]
    assert len(times) == len(c_runs) + len(e_runs), (label, len(times))
    for r, t in zip(c_runs + e_runs, times):
        if 'offset_m' in r:
            off, d, yaw = float(r['offset_m']), int(float(r['dir_deg'])), float(r['yaw_deg'])
            tag = f"{r['offset_m']}y15" if yaw else r['offset_m']
            tr = read(os.path.join(RES, 'traces', f'conv_{label}_{tag}_{d}.csv'))
            valid = samples_after_init(tr)
            peak = max(float(x['err_xy']) for x in valid if float(x['t']) < 3.0)
            cond = '정지, 초기 오차 0 m' if off == 0 else f'정지, 초기 오차 {off} m ({DIRS[d]})'
            if yaw:
                cond += f' + {yaw:.0f}°'
            conv_ok = r['converged'] == 'True'
            note = (f"{len(valid)}개 / {'수렴' if conv_ok else '미수렴'}, "
                    f"초기 최대 오차 {peak:.2f} m")
            rows.append(dict(kind='수렴', label=label, param=f'{label}: {PARAMS[label]} / {cond}',
                             time=fmt_time(t), conv=r['conv_time_s'] if conv_ok else '미수렴',
                             err=f"{float(r['final_err_m']):.3f}", note=note))
        else:
            tr = read(os.path.join(RES, 'traces', f"err_{label}_{r['speed_limit']}.csv"))
            moving = [x for x in tr if float(x['v']) > 0.3]
            col = '충돌 없음' if r['collision'] == 'none' else f"벽 충돌 ({r['duration_s']} s)"
            note = (f"{len(moving)}개 (주행 중) / 95% {float(r['err_p95_m']):.2f} m, "
                    f"최대 {float(r['err_max_m']):.2f} m, {col}")
            rows.append(dict(kind='주행', label=label,
                             param=f"{label}: {PARAMS[label]} / 주행 global_limit={r['speed_limit']} "
                                   f"(평균 {r['v_mean']} m/s)",
                             time=fmt_time(t), conv='- (주행 측정)',
                             err=f"{float(r['err_mean_m']):.3f} (평균)", note=note))

header = ['판', '파라미터와 값', '초기화 시각', '수렴 시간(s)', '위치 오차(m)', '유효 표본/미수렴·비고']
with open(os.path.join(RES, 'runs_table.csv'), 'w', newline='', encoding='utf-8-sig') as f:
    w = csv.writer(f)
    w.writerow(header)
    for i, r in enumerate(rows, 1):
        w.writerow([i, r['param'], r['time'], r['conv'], r['err'], r['note']])

md = ['| ' + ' | '.join(header) + ' |', '|' + '---|' * len(header)]
for i, r in enumerate(rows, 1):
    md.append(f"| {i} | {r['param']} | {r['time']} | {r['conv']} | {r['err']} | {r['note']} |")
with open(os.path.join(RES, 'runs_table.md'), 'w', encoding='utf-8') as f:
    f.write('\n'.join(md) + '\n')
print('\n'.join(md))

#!/usr/bin/env python3
"""Turns the CSVs written by run_all.sh into figures and Markdown tables.

Usage: make_report.py <result dir> <figure dir>
"""
import csv
import glob
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

RES, FIG = sys.argv[1], sys.argv[2]
os.makedirs(FIG, exist_ok=True)
CONFIGS = ['default', 'lite']
NAMES = {'default': 'default (3000 particles, rm)', 'lite': 'lite (1000 particles, glt)'}
COLORS = {'default': '#d1495b', 'lite': '#2e86ab'}


def read(path):
    with open(path) as f:
        return list(csv.DictReader(f))


def trace(name):
    p = os.path.join(RES, 'traces', name)
    return read(p) if os.path.exists(p) else []


conv = read(os.path.join(RES, 'conv.csv'))
err = read(os.path.join(RES, 'err.csv'))
cpu = {}
for c in CONFIGS:
    p = os.path.join(RES, f'cpu_{c}.txt')
    if os.path.exists(p):
        cpu[c] = open(p).read().strip()

# ---------------------------------------------------------------- tables
out = []
out.append('### 수렴 시간\n')
out.append('| 설정 | 일부러 준 위치 오차 | 일부러 준 방향 오차 | 측정된 최대 오차 [cm] | 수렴 성공 | 수렴 시간 평균 [s] | 수렴 시간 최대 [s] | 수렴 후 오차 [cm] |')
out.append('|---|---|---|---|---|---|---|---|')
groups = defaultdict(list)
for r in conv:
    groups[(r['label'], float(r['offset_m']), float(r['yaw_deg']))].append(r)


def peak_err(r):
    """Largest error seen in the first 3 s after the PF initialisation."""
    off = r['offset_m']
    name = (f"conv_{r['label']}_{off}y15_{int(float(r['dir_deg']))}.csv" if float(r['yaw_deg'])
            else f"conv_{r['label']}_{off}_{int(float(r['dir_deg']))}.csv")
    t = trace(name)
    # The PF receives the initial pose ~0.1 s after it is sent; until then it may still
    # sit at its previous estimate. Start counting at the first jump of the estimate.
    start = 0
    for i in range(1, len(t)):
        dx = float(t[i]['est_x']) - float(t[i - 1]['est_x'])
        dy = float(t[i]['est_y']) - float(t[i - 1]['est_y'])
        if (dx * dx + dy * dy) ** 0.5 > 0.02:
            start = i
            break
    return max((float(x['err_xy']) for x in t[start:] if float(x['t']) < 3.0), default=float('nan'))


conv_summary = {}
for (lab, off, yaw), rs in sorted(groups.items(), key=lambda k: (CONFIGS.index(k[0][0]), k[0][2], k[0][1])):
    ok = [float(r['conv_time_s']) for r in rs if r['converged'] == 'True']
    fin = sum(float(r['final_err_m']) for r in rs) / len(rs)
    peak = max(peak_err(r) for r in rs)
    mean = sum(ok) / len(ok) if ok else None
    conv_summary[(lab, off, yaw)] = (mean, len(ok), len(rs))
    out.append(f'| {lab} | {off:.1f} m | {yaw:.0f}° | {peak*100:.0f} | {len(ok)}/{len(rs)} | '
               f'{mean:.2f} | {max(ok):.2f} | {fin*100:.1f} |' if ok else
               f'| {lab} | {off:.1f} m | {yaw:.0f}° | {peak*100:.0f} | 0/{len(rs)} | - | - | {fin*100:.1f} |')

out.append('\n### 주행 중 위치 오차\n')
out.append('| 설정 | 속도 제한 | 평균 속도 [m/s] | 최고 속도 [m/s] | PF 갱신 [Hz] | 평균 오차 [cm] | 95% 오차 [cm] | 최대 오차 [cm] | 평균 방향 오차 [°] | 충돌 |')
out.append('|---|---|---|---|---|---|---|---|---|---|')
for r in sorted(err, key=lambda r: (CONFIGS.index(r['label']), float(r['speed_limit']))):
    col = '없음' if r['collision'] == 'none' else f"**{r['collision']}** ({r['duration_s']} s)"
    out.append(f"| {r['label']} | {r['speed_limit']} | {r['v_mean']} | {r['v_max']} | {r['pf_rate_hz']} | "
               f"{float(r['err_mean_m'])*100:.1f} | {float(r['err_p95_m'])*100:.1f} | "
               f"{float(r['err_max_m'])*100:.1f} | {r['yaw_mean_deg']} | {col} |")
if cpu:
    out.append('\n### PF CPU 사용률 (ps 평균, 100% = 코어 1개)\n')
    out.append('| 설정 | CPU |')
    out.append('|---|---|')
    for c in CONFIGS:
        if c in cpu:
            out.append(f'| {c} | {cpu[c]}% |')
with open(os.path.join(RES, 'tables.md'), 'w') as f:
    f.write('\n'.join(out) + '\n')
print('\n'.join(out))

# ---------------------------------------------------------------- figure 1: convergence time
fig, ax = plt.subplots(figsize=(8, 4.2))
cases = sorted({(k[1], k[2]) for k in conv_summary}, key=lambda k: (k[1], k[0]))
width = 0.38
for i, c in enumerate(CONFIGS):
    xs, ys, labels = [], [], []
    for j, (off, yaw) in enumerate(cases):
        mean, nok, n = conv_summary.get((c, off, yaw), (None, 0, 0))
        xs.append(j + (i - 0.5) * width)
        ys.append(mean if mean is not None else 0)
        labels.append(f'{nok}/{n}')
    bars = ax.bar(xs, ys, width, color=COLORS[c], label=NAMES[c])
    for b, lab, y in zip(bars, labels, ys):
        ax.text(b.get_x() + b.get_width() / 2, y + 0.05, lab, ha='center', va='bottom', fontsize=8)
ax.set_xticks(range(len(cases)))
ax.set_xticklabels([f'{o:.1f} m' + (f'\n+{y:.0f} deg' if y else '') for o, y in cases])
ax.set_xlabel('initial pose offset given to the PF')
ax.set_ylabel('time to converge [s]')
ax.set_title('PF convergence time (car standing still, label = converged runs)')
ax.legend(frameon=False)
ax.spines[['top', 'right']].set_visible(False)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'convergence_time.png'), dpi=130)

# ---------------------------------------------------------------- figure 2: convergence traces
fig, ax = plt.subplots(figsize=(8, 4.2))
for c in CONFIGS:
    for k, name in enumerate([f'conv_{c}_1.0_90.csv', f'conv_{c}_0.5y15_90.csv']):
        t = trace(name)
        if t:
            ax.plot([float(r['t']) for r in t], [float(r['err_xy']) for r in t], color=COLORS[c],
                    ls='-' if k == 0 else '--', lw=1.6,
                    label=f"{c}: {'1.0 m left' if k == 0 else '0.5 m left + 15 deg'}")
ax.axhline(0.10, color='gray', lw=0.8, ls=':')
ax.text(ax.get_xlim()[1], 0.10, ' 10 cm', va='center', fontsize=8, color='gray')
ax.set_yscale('log')
ax.set_xlabel('time after PF initialisation [s]')
ax.set_ylabel('position error [m]')
ax.set_title('PF error after a wrong initial pose')
ax.legend(frameon=False, fontsize=8)
ax.spines[['top', 'right']].set_visible(False)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'convergence_traces.png'), dpi=130)

# ---------------------------------------------------------------- figure 3: error vs speed
fig, ax = plt.subplots(figsize=(7, 4.2))
for c in CONFIGS:
    rs = sorted([r for r in err if r['label'] == c], key=lambda r: float(r['speed_limit']))
    sp = [float(r['speed_limit']) for r in rs]
    ax.plot(sp, [float(r['err_mean_m']) * 100 for r in rs], 'o-', color=COLORS[c], label=f'{c} mean')
    ax.plot(sp, [float(r['err_p95_m']) * 100 for r in rs], 's--', color=COLORS[c], alpha=0.7,
            label=f'{c} 95th percentile')
    for r, s in zip(rs, sp):
        if r['collision'] != 'none':
            ax.annotate('crash', (s, float(r['err_p95_m']) * 100), textcoords='offset points',
                        xytext=(0, 8), ha='center', fontsize=8, color=COLORS[c])
ax.set_xlabel('speed limit (global_limit)')
ax.set_ylabel('position error [cm]')
ax.set_title('PF error while driving')
ax.legend(frameon=False, fontsize=8)
ax.spines[['top', 'right']].set_visible(False)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'error_vs_speed.png'), dpi=130)

# ---------------------------------------------------------------- figure 4: error on the track
speeds = sorted({r['speed_limit'] for r in err}, key=float)
spd = '0.5' if '0.5' in speeds else (speeds[-1] if speeds else '0.5')
fig, axes = plt.subplots(1, 2, figsize=(10, 5.2), sharex=True, sharey=True)
sc = None
for ax, c in zip(axes, CONFIGS):
    t = trace(f'err_{c}_{spd}.csv')
    if t:
        sc = ax.scatter([float(r['gt_x']) for r in t], [float(r['gt_y']) for r in t],
                        c=[min(float(r['err_xy']), 0.5) * 100 for r in t], cmap='viridis',
                        s=4, vmin=0, vmax=50)
    ax.set_title(f'{NAMES[c]}, speed limit {spd}', fontsize=10)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
axes[0].set_ylabel('y [m]')
if sc is not None:
    fig.colorbar(sc, ax=axes, label='position error [cm] (clipped at 50)', shrink=0.8)
fig.suptitle('Where on the berlin track the PF error grows (ground-truth path)')
fig.savefig(os.path.join(FIG, 'error_map.png'), dpi=130, bbox_inches='tight')

# ---------------------------------------------------------------- figure 5: error and speed over time
fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
for c in CONFIGS:
    t = trace(f'err_{c}_{spd}.csv')
    if t:
        ts = [float(r['t']) for r in t]
        axes[0].plot(ts, [float(r['err_xy']) * 100 for r in t], color=COLORS[c], lw=1, label=NAMES[c])
        axes[1].plot(ts, [float(r['v']) for r in t], color=COLORS[c], lw=1)
axes[0].set_ylabel('error [cm]')
axes[0].legend(frameon=False, fontsize=8)
axes[1].set_ylabel('speed [m/s]')
axes[1].set_xlabel('time [s]')
axes[0].set_title(f'PF error and speed over time (speed limit {spd})')
for a in axes:
    a.spines[['top', 'right']].set_visible(False)
fig.tight_layout()
fig.savefig(os.path.join(FIG, 'error_over_time.png'), dpi=130)
print('figures:', sorted(glob.glob(os.path.join(FIG, '*.png'))))

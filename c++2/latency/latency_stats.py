#!/usr/bin/env python3
"""mppi_racer profile.csv(t,callback_ms) 집계: 중앙값, p95, p99, 최대, 25 ms(40 Hz 주기) 초과 비율.

사용: python3 latency_stats.py <profile.csv> [<profile.csv> ...]
"""
import csv
import sys


def pct(xs, p):
    k = (len(xs) - 1) * p / 100.0
    lo = int(k)
    hi = min(lo + 1, len(xs) - 1)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def main(paths):
    print('파일 | 주기 수 | 중앙값 | p95 | p99 | 최대 | 25 ms 초과')
    for path in paths:
        with open(path) as f:
            ms = sorted(float(r['callback_ms']) for r in csv.DictReader(f) if r.get('callback_ms'))
        if not ms:
            print(f'{path} | 0 | - | - | - | - | -')
            continue
        over = sum(1 for x in ms if x > 25.0) / len(ms) * 100.0
        print(f'{path} | {len(ms)} | {pct(ms, 50):.2f} | {pct(ms, 95):.2f} | {pct(ms, 99):.2f} | {ms[-1]:.2f} | {over:.2f}%')


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])

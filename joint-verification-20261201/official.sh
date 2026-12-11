#!/usr/bin/env bash
set -euo pipefail
ref=${REF:-/tmp/adp-off-eNM27s}
n=$1
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
python3 -B "$ref/collect.py" "$OUT/release$n" "$OUT/official$n"
python3 -B "$ref/compare.py" "$ref/baseline" "$OUT/official$n"

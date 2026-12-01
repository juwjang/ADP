#!/usr/bin/env bash
set -euo pipefail
cd "$OUT"
find official-reference joint extra side official1 official2 official1-bin official2-bin observer-build core-probe -type f -print0 |
  sort -z | xargs -0 sha256sum > payloads.sha256
find . -maxdepth 1 -type f \( -name '*.log' -o -name '*.json' \) -print0 |
  sort -z | xargs -0 sha256sum > logs.sha256
find ros -type f \( -name 'smoke.log' -o -name 'node.log' -o -name 'callback.csv' \) -print0 |
  sort -z | xargs -0 sha256sum >> logs.sha256
sha256sum -c payloads.sha256 --quiet
sha256sum -c logs.sha256 --quiet

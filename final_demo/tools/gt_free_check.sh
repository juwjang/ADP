#!/usr/bin/env bash
# Usage: ./gt_free_check.sh /mppi_racer /detect /tracking ...
# Give every driving node explicitly; simulator/race manager are excluded.
set -uo pipefail
if [ "$#" -eq 0 ]; then
  echo "FAIL: provide the complete list of driving node names." >&2
  exit 2
fi
bad=0
for node in "$@"; do
  echo "===== $node ====="
  if ! info="$(ros2 node info "$node" 2>&1)"; then
    echo "$info"
    bad=1
    continue
  fi
  echo "$info"
  # Only subscriptions, not publishers: bridge may legitimately publish GT.
  subs="$(printf '%s\n' "$info" | awk '/Subscribers:/{on=1;next} /Publishers:|Service Servers:|Service Clients:|Action Servers:|Action Clients:/{on=0} on')"
  if printf '%s\n' "$subs" | grep -Eiq '(^|[/[:space:]])[^[:space:]]*(_GT|ground_truth)|/sim/obstacles([:[:space:]]|$)'; then
    echo "FAIL: forbidden subscription in $node" >&2
    bad=1
  fi
done
echo "TF lookup sources and hidden/renamed GT cannot be proven by graph inspection."
echo "Manually inspect detect tf_source, frame configuration and source code."
exit "$bad"

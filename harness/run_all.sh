#!/usr/bin/env bash
# Score every package and write logs to results/.
# Usage: harness/run_all.sh
set -u
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$ROOT/results"
D=40
for pkg in hy4-flash muse-ember-1.1 deepseek-v4.1-flash_run2; do
  D=$((D + 1))
  "$ROOT/harness/score.sh" "$ROOT/packages/$pkg/safety_stop" "$D" --spec --extra \
    2>&1 | tee "$ROOT/results/$pkg.log"
done
# The hardened package intentionally changes two spec behaviours (REP-117),
# so it is scored in hardened mode plus the hidden edge cases.
"$ROOT/harness/score.sh" "$ROOT/packages/deepseek-v4.1-flash_run1_hardened/safety_stop" 49 --extra \
  2>&1 | tee "$ROOT/results/deepseek-v4.1-flash_run1_hardened.log"

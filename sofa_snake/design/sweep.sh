#!/usr/bin/env bash
# runs the design sweep, two SOFA processes at a time
cd "$(dirname "$0")/.."
run() { "$PY" design/study.py run "$@" 2>&1 | grep '^{' ; }
J=0
for M in 1 2 4; do for MU in 0.003 0.01 0.03; do
  run $M $MU 10 0.25 16 &
  J=$((J+1)); if [ $((J % 2)) -eq 0 ]; then wait; fi
done; done; wait

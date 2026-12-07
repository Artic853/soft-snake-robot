#!/usr/bin/env bash
# runs the given full-model configurations one after another
cd "$(dirname "$0")/.."; source ~/sofa/env.sh
for n in "$@"; do "$PY" design/full_runs.py run "$n" 2>&1 | grep -E '^\{|Error|Traceback' ; done

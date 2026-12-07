#!/usr/bin/env bash
# runs every realism configuration, one at a time (each ~2-5 min)
cd "$(dirname "$0")/.."
for n in $("$PY" design/realism_runs.py list); do
  "$PY" design/realism_runs.py run "$n" 2>&1 | grep -E '^\{|Error|Traceback' ;
done

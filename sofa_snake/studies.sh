#!/bin/bash
# Re-runs every case quoted in GUIDE.md (about 30 min on two cores) and rebuilds the figure.
# Usage: bash studies.sh        (set up SOFA's environment variables first, see GUIDE.md section 2)
PY=${PY:-python}
cd "$(dirname "$0")"; mkdir -p logs
r(){ n=$1; shift; $PY run_headless.py --name $n "$@" > logs/$n.log 2>&1; }
# 6.1 friction sweep, Rev C at 1 Hz
r mu_0.003 --T 6 --mu 0.003 & r mu_0.01 --T 6 --mu 0.01 & wait
r mu_0.03  --T 6 --mu 0.03  & r mu_0.1  --T 6 --mu 0.1  & wait
r mu_0.3   --T 6 --mu 0.3   &
# 6.2 stronger strips on the same floor, 0.5 Hz
r M10 --preview --T 10 --freq 0.5 --moment 10 & wait
r M30 --preview --T 10 --freq 0.5 --moment 30 &
# 6.4 the configuration that crawls
r demo --demo & wait
$PY make_figures.py

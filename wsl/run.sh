#!/usr/bin/env bash
# Runs the snake in SOFA inside WSL.  Called by the windows\w*.bat files, or directly:
#   bash wsl/run.sh sofa                    SOFA window, the configuration that crawls
#   bash wsl/run.sh sofa_revc               SOFA window, Rev C exactly as designed (does not crawl)
#   bash wsl/run.sh sofa_revd               SOFA window, Rev D: the improved design (crawls with sideways grip)
#   bash wsl/run.sh sofa_real               SOFA window, Rev D with a real driver, bumpy floor and tether
#   bash wsl/run.sh sofa_full               SOFA window, the full model (FULL_MODEL.md): film layer, rocks,
#                                           driver, breakdown, on-board parts
#   bash wsl/run.sh fit [folder]            fit bench measurements (sofa_snake/ident/README.md)
#   bash wsl/run.sh sofa_measured [preset]  SOFA window using the fitted values
#   bash wsl/run.sh sofa_reve [preset]      SOFA window, Rev E: heavier, fully equipped, faster (REV_E.md);
#                                           preset reve_steady = steadier camera (IMPROVED.md)
#   bash wsl/run.sh rods_setup              install PyElastica + Py-DiSMech (rodsim/README.md)
#   bash wsl/run.sh pyelastica [preset] [T] Rev E in PyElastica, then opens the animation
#   bash wsl/run.sh dismech [preset] [T]    Rev E in Py-DiSMech, then opens the animation
#   bash wsl/run.sh rods_compare            all designs in both rod simulators + comparison with SOFA
#   bash wsl/run.sh rods_stop               stop any running rod simulation
#   bash wsl/run.sh checks                  health checks of all three simulators (PASS / FAIL)
#   bash wsl/run.sh demo                    no window: 16 s run + plot (sofa_snake/results/demo.png)
#   bash wsl/run.sh hrl_gui [task] [policy] SOFA window, four-layer controller (ILOS, or a trained .pt)
#   bash wsl/run.sh ilos [task]             no window: ILOS brain on a task + plot
#   bash wsl/run.sh train [workers] [hours] [name]
#   bash wsl/run.sh evaluate [name] [task]
set -e
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# the rod simulators run in their own Python (~/sofa/rodvenv), without SOFA's environment
RODPY="$HOME/sofa/rodvenv/bin/python"
rodpy() { [ -x "$RODPY" ] || { echo "Run rods_setup first (windows\\w13_wsl_setup_rod_sims.bat)."; exit 1; }
          env -u PYTHONHOME -u PYTHONPATH -u LD_LIBRARY_PATH MPLBACKEND=Agg "$RODPY" -W ignore "$@"; }
show() { command -v explorer.exe >/dev/null && explorer.exe "$(wslpath -w "$1")" || echo "see $1"; }
case "${1:-}" in
  rods_setup) bash "$HERE/wsl/setup_rods.sh"; exit ;;
  pyelastica) cd "$HERE/rodsim"; rodpy elastica_snake.py "${2:-reve}" "${3:-12}"
              rodpy render3d.py "out/elastica_${2:-reve}.npz" "out/elastica_${2:-reve}_3d.gif" "${2:-reve}"
              show "out/elastica_${2:-reve}_3d.gif"; exit ;;
  dismech)    cd "$HERE/rodsim"; rodpy dismech_snake.py "${2:-reve}" "${3:-12}"
              rodpy render3d.py "out/dismech_${2:-reve}.npz" "out/dismech_${2:-reve}_3d.gif" "${2:-reve}"
              show "out/dismech_${2:-reve}_3d.gif"; exit ;;
  rods_compare) cd "$HERE/rodsim"; rodpy compare.py run both; rodpy compare.py figure; show three_simulators.png; exit ;;
  rods_stop)  pkill -f "rodsim/.*\.py|elastica_snake.py|dismech_snake.py|compare.py" && echo "stopped" || echo "nothing running"; exit ;;
esac
[ -f "$HOME/sofa/env.sh" ] || { echo "Run setup first (windows\\w1_wsl_setup.bat)."; exit 1; }
source "$HOME/sofa/env.sh"
P="$HERE/sofa_snake"
cmd="${1:-sofa}"; shift || true
case "$cmd" in
  sofa)       cd "$P"; SNAKE_PRESET=demo runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_revc)  cd "$P"; SNAKE_PRESET=revc runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_revd)  cd "$P"; SNAKE_PRESET=revd runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_real)  cd "$P"; SNAKE_PRESET=revd_real runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_full)  cd "$P"; SNAKE_PRESET=revd_full runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_reve)  cd "$P"; SNAKE_PRESET="${1:-reve}" runSofa -a -l SofaPython3 snake_scene.py ;;
  sofa_measured) cd "$P"; SNAKE_MEASURED=1 SNAKE_PRESET="${1:-revd_full}" runSofa -a -l SofaPython3 snake_scene.py ;;
  fit)        cd "$P"; "$PY" ident/fit_all.py "${1:-ident/data}" ;;
  checks)     cd "$P"; set +e; "$PY" tests/hold_test.py
              "$PY" -c "import json,sys; d=abs(json.load(open('tests/hold_test.json'))['bristle']); ok=d<2.0; print(('PASS' if ok else 'FAIL')+'  SOFA: holds still on a 2 deg slope            slid %.2f mm in 4 s' % d); sys.exit(0 if ok else 1)"; s1=$?
              cd "$HERE/rodsim"; rodpy checks.py; s2=$?
              [ $s1 -eq 0 ] && [ $s2 -eq 0 ] && echo "ALL CHECKS PASSED" || echo "SOME CHECKS FAILED" ;;
  full_table) cd "$P"; "$PY" design/full_runs.py table ;;
  realism)    cd "$P"; "$PY" design/realism_runs.py table ;;
  demo)       cd "$P"; "$PY" run_headless.py --demo ;;
  hrl_gui)    cd "$P/hrl"; HRL_TASK="${1:-goal_left}" HRL_POLICY="${2:-}" runSofa -a -l SofaPython3 hier_scene.py ;;
  ilos)       cd "$P/hrl"; "$PY" run_ilos.py "${1:-goal_left}" ;;
  train)      cd "$P/hrl"; "$PY" train.py --workers "${1:-4}" --hours "${2:-8}" --name "${3:-ppoc}" ;;
  evaluate)   cd "$P/hrl"; "$PY" evaluate.py "runs/${1:-ppoc}/best.pt" "${2:-goal_left}" ;;
  *) echo "unknown command: $cmd"; exit 1 ;;
esac

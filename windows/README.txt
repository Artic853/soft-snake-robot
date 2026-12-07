Soft snake robot in SOFA - Windows
==================================

Folder layout (Documents\SofaSnake):
  SOFA_v24.06.00_Win64\   SOFA itself, downloaded by 1_setup.bat
  sofa_snake\             the snake project (scene, controller, guide)
  windows\                these scripts
  env310\                 Python 3.10 environment, created by 1_setup.bat

Double-click, in order:
  1_setup.bat         once: downloads SOFA, makes the Python 3.10 environment, checks SOFA loads
  2_run_demo.bat      runs the crawling configuration without a window (about 2-4 min), opens the plot
  3_open_sofa.bat     opens the SOFA window; press Animate
  4_open_sofa_revc.bat  the design exactly as specified (it does not crawl; see the guide)

In the SOFA window the body is 600 mm long but only 4.5 mm wide: scroll to zoom,
drag with the left mouse button to rotate. It runs much slower than real time.

Four-layer controller (CPG spine + self-sensing PI loop + ILOS or learned PPOC brain),
folder sofa_snake\hrl, guide sofa_snake\hrl\HRL_GUIDE.md:
  5_hrl_setup.bat     once: installs PyTorch (CPU) and Gymnasium
  6_hrl_ilos.bat      classical brain on a task, no window (about 7-15 min); opens the plot
                      e.g.  6_hrl_ilos.bat band_L2
  7_hrl_gui.bat       the same in the SOFA window (green square = goal, grey = polished patch)
  8_hrl_train.bat     trains the learned brain: 8_hrl_train.bat [workers] [hours] [name]
                      e.g.  8_hrl_train.bat 6 12 ppoc   (leave 1-2 CPU cores free)
  9_hrl_evaluate.bat  runs a trained brain on a task: 9_hrl_evaluate.bat ppoc band_L2

If you already have the October version in Documents\SofaSnake: unzip this over it and
let it replace files. SOFA and env310 stay; then run 5_hrl_setup.bat once.

IF WINDOWS BLOCKS SOFA ("An Application Control policy has blocked this file"):
Windows 11 Smart App Control blocks SOFA's unsigned Windows files. Instead of turning it
off, run the same open-source SOFA (its Linux build) inside WSL. Follow
windows\w0_install_wsl.txt, then use the w1-w7 scripts instead of 1-9:
  w1_wsl_setup.bat            once: SOFA v24.06 (Linux) + Python 3.10 + PyTorch + Gymnasium in Ubuntu
  w2_wsl_open_sofa.bat        SOFA window, the configuration that crawls
  w3_wsl_open_sofa_revc.bat   SOFA window, Rev C exactly as designed
  w4_wsl_hrl_gui.bat [task]   SOFA window, four-layer controller
  w5_wsl_ilos.bat [task]      four-layer controller without a window, with a plot
  w6_wsl_train.bat            train the PPOC brain
  w7_wsl_evaluate.bat         run a trained brain
  w8_wsl_open_sofa_revd.bat   SOFA window, Rev D: the improved design that crawls with sideways grip
                              (sofa_snake\design\DESIGN_STUDY.md)
  w9_wsl_open_sofa_real.bat   SOFA window, Rev D made realistic: real films, current-limited
                              driver, bumpy floor, tether drag (sofa_snake\design\REALISM.md)
  w10_wsl_open_sofa_full.bat  SOFA window, the full model: film layer, rocks, driver, breakdown,
                              on-board parts (sofa_snake\design\FULL_MODEL.md)
  w11_wsl_fit_measurements.bat  fit your bench measurements (sofa_snake\ident\README.md)
                              and open SOFA with the fitted values
  w12_wsl_open_sofa_reve.bat  SOFA window, Rev E: heavier, fully equipped, faster
                              (sofa_snake\design\REV_E.md)
  w13_wsl_setup_rod_sims.bat  install PyElastica and Py-DiSMech (once)
  w14_wsl_run_pyelastica.bat  Rev E in PyElastica (Cosserat rod), opens an animation
  w15_wsl_run_dismech.bat     Rev E in Py-DiSMech (discrete elastic rod), opens an animation
  w16_wsl_compare_simulators.bat  every design in all three simulators (rodsim\README.md)
  w17_wsl_stop_rod_sims.bat   stop a PyElastica / Py-DiSMech run that is still going
  w18_wsl_run_checks.bat      health checks of all three simulators: PASS / FAIL (IMPROVED.md)
  w19_wsl_open_sofa_reve_steady.bat  SOFA window, Rev E with the steadier camera head

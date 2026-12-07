# Soft snake robot driven by dielectric elastomer strips: a three-simulator study

A 600 mm, 81 g soft snake robot (Rev E), actuated by 24 dielectric elastomer strips and
crawling on an anisotropic belly, modelled in three independent open-source simulators:
**SOFA** (3-D finite elements), **PyElastica** (Cosserat rod) and **Py-DiSMech** (discrete
elastic rod).

**The full report is in [`REPORT/`](REPORT/)** (PDF, and an HTML version with the
animations). It covers the robot, the method, the results, the limitations, the proposed
next steps and the references.

## Main results

| | SOFA | PyElastica | Py-DiSMech |
|---|---|---|---|
| Rev E cruising speed, 40 s average | 126.6 mm/s | 125.6 mm/s | 125.5 mm/s |
| Rev E speed, 12 s run | 108 mm/s | 117 mm/s | 119 mm/s |
| Turning rate at 4 1/m steering command | 12.5 °/s | 13.4 °/s | 14.1 °/s |
| Computer time for 12 s of motion | 201 s | 100 s | 96 s |

- The three simulators agree on the cruising speed within 1 % (about 125 mm/s, 0.2 body
  lengths per second) and on the turning radius (0.41–0.47 m).
- Of all the unmeasured inputs, only **strip force** and **forward belly friction** matter
  much. Strips 20 % weaker than designed cut the speed by 86 %; a 75-layer version
  (`reve75`, +3.2 g) keeps a safety margin.
- Most material values are not yet measured. The next step is a two-module bench test
  (`sofa_snake/ident/README.md`).

## Folder layout

| Folder / file | Contents |
|---|---|
| `REPORT/` | The report: `Soft_Snake_Simulation_Study.pdf` and `.html` (open in a browser) |
| `START_HERE.txt` | How to install and run the three simulators on Windows |
| `IMPROVED.md` | Detailed log of the three improvement rounds, with every number |
| `sofa_snake/` | The SOFA model: scene, controller, parameters (`params.py`), shared friction law (`friction.py`) |
| `sofa_snake/design/` | Design studies and write-ups: `REV_E.md`, `FULL_MODEL.md`, `REALISM.md`, `DESIGN_STUDY.md`, with figures and run data |
| `sofa_snake/ident/` | Bench tests and fitting scripts to measure the real parameters |
| `sofa_snake/hrl/` | Four-layer controller (CPG, PI, ILOS guidance, learned PPOC brain) |
| `sofa_snake/tests/` | Calibration and stiction tests |
| `rodsim/` | The PyElastica and Py-DiSMech models (`elastica_snake.py`, `dismech_snake.py`, shared `common.py`), comparison, studies, 3-D renderer |
| `rodsim/out/` | Rod-model results (`.json` summaries, `.npz` time series, `.gif` animations); `diagnostics/` holds the runs used to trace differences between the models |
| `windows/` | Double-click launchers (`w12` SOFA, `w14` PyElastica, `w15` Py-DiSMech, …), see `windows/README.txt` |
| `wsl/` | The Linux side of the launchers (setup and run scripts) |

## Run it

On Windows 10/11 (details in `START_HERE.txt`):

1. `windows\w0_install_wsl.bat` (once, then restart), `windows\w1_wsl_setup.bat` (once),
   `windows\w13_wsl_setup_rod_sims.bat` (once).
2. `windows\w12_wsl_open_sofa_reve.bat` opens SOFA; `windows\w14_wsl_run_pyelastica.bat`
   and `windows\w15_wsl_run_dismech.bat` run the rod models and open their 3-D animations.
3. `windows\w18_wsl_run_checks.bat` checks that all three work (PASS / FAIL).

## Software

- SOFA v24.06: https://www.sofa-framework.org/download/
- PyElastica 1.0.0: https://pyelastica.readthedocs.io/en/latest/index.html
- Py-DiSMech: https://github.com/structuresComp/dismech-python

All references are listed at the end of the report.

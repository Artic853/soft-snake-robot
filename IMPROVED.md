# Improvements to all three simulators (SOFA, PyElastica, Py-DiSMech)

The goal was more accurate physics, the same physics in all three, faster runs, and bugs found
and fixed. The numbers below are 12 s runs of Rev E unless stated.

## 1. Belly friction that really sticks (all three)

**Before.** All three used a smoothed Coulomb law, F = −μN·tanh(v/v_ε). It cannot hold anything
still: under any load the body creeps at a few mm/s. That overstated sliding on slopes and
blurred every push.

**Now.** There is one shared stick-slip law (`sofa_snake/friction.py`), which all three
simulators call. Each contact point carries a small deflection of the belly scales, z
(pre-sliding 0.5 mm). The force −(N/z₀)·z holds any load below μN exactly and slides at μN
above it. It is anisotropic:
- along the body, capped at μ_f when the point is pushed head-first and μ_b when pushed
  tail-first;
- across the body, capped at ημ_f.

Py-DiSMech also gets its exact Jacobian for the implicit Newton solve.

**Stiction check** (`tests/hold_test.py`, `rodsim/holdtest.py`). Rev E lies still with the strips
off, on a 2° uphill slope, with a scale belly whose backward grip is 0.05 > tan 2° = 0.035:

| Slide in 4 s | old smooth law | **stick-slip law** |
|---|---|---|
| SOFA | 33.2 mm | **0.8 mm** |
| PyElastica | 35.8 mm | **0.02 mm** |
| Py-DiSMech | 34.2 mm | **0.02 mm** |

All three now agree that it holds, and all three agreed it crept with the old law.

**Effect on the gait.** Rev E (60 layers, η 15) with the old tuning crawls at 108 mm/s without
head holding (116 mm/s with the smooth law). The head hold that was free before (gain −8) now
costs 27 % of the speed, because a pinned head no longer slips into its push. So the gait was
re-tuned:
1. Py-DiSMech, the fast model, did a sweep (`rodsim/sweep_bristle.py`) and pointed to a bigger
   bend command (12–13 1/m).
2. SOFA confirmed it.

| Rev E, stick-slip belly, SOFA | Speed | Head swing |
|---|---|---|
| bend 11, no head hold | 108 mm/s | ±65° |
| bend 11, hold −8 | 79 mm/s | ±35° |
| bend 11, hold −4 | 102 mm/s | ±48° |
| bend 12, no head hold | 115 mm/s | ±69° |
| **bend 12, hold −4 (new `reve` preset)** | **108 mm/s** | **±52°** |

SOFA speeds here are measured from the end of the first gait cycle (3.3 s at 0.3 Hz), the
same window as the rod models. The first version of this table measured from 4 s and read
about 6 % higher (114 mm/s for `reve`); `design/reve.py respeed` corrected every saved run.

## 2. SOFA

- **Time step checked.**
  - Old smooth friction: 4 ms gives exactly the 2 ms answer (115.9 mm/s both), at half the
    computer time.
  - Stick-slip friction (updated once per step in SOFA): converged at 2 ms (78.6 mm/s at both
    2 ms and 1 ms), but 4 ms overshoots by 13 %.
  - So `reve` runs at 2 ms. Use `dt=4e-3` only with `friction_model="regularised"`.
- **Profiled.** 95 % of the time is SOFA's own solve (27 ms per step); the Python controller is
  5 %.
- **Multithreaded FEM.** SOFA's `ParallelHexahedronFEMForceField` (MultiThreading plugin)
  crashes on this explicit child-node mesh in v24.06, so the scene keeps the sequential FEM.
- **Every design rerun with the stick-slip belly** (table in section 5).

## 3. PyElastica

- **Same friction law and the same floor as Py-DiSMech.** The belly stands on Py-DiSMech's own
  smooth floor contact (`common.floor_force`, with critical damping of the bounce), and the
  friction is loaded by that contact force, so the weight shifts along the body as it rocks.
  (First version: each node's fixed weight, fading out over its last 1 mm of lift.)
- **Strip force rises with the film stretch** (true field, ∝ (1 + κd)²), as in SOFA's film
  elements.
- **Mesh-independent strip length.** Before, a strip's moment acted only at rod nodes strictly
  inside the electrode, so its active length was 40 mm at 60 elements but 35 mm at 120 — 12.5 %
  weaker. Each node now carries the strip moment in proportion to how much of its stretch of
  rod is electroded.
- **No numerical filter.** PyElastica's `LaplaceDissipationFilter` at its usual order 5
  slowed the crawl by about 40 % (59 vs 101 mm/s at 60 elements) and made the result depend on
  the element count. Order 15 (the first fix) was still not harmless: it cut the slow
  "Rev D gait" design from 33 to 9 mm/s. With the silicone's own damping in (next point) the
  filter is not needed, so it is off (`laplace=15` or `5` brings it back).
- **Shear and stretch damped too** (third round, section 8). A Cosserat rod's 10 mm elements
  can shear; the silicone's damping now acts on that as well, solved implicitly together with
  the element spins.
- **The head point is fixed at 20 mm,** as in SOFA. The head-holding loop read the head's
  direction from "node 4", which was 20–80 mm behind the nose depending on the element count.
- **The silicone's own damping, now stable.** SOFA damps the body with Rayleigh stiffness
  damping and Py-DiSMech with the same Kelvin–Voigt couple, rk·EI·dκ/dt. PyElastica had none:
  done explicitly it needs 5 µs steps (rk·ω²·dt < 2), so it was off. Without it the body's own
  1–2 Hz sideways modes rang on every stick-slip event: in the η 10 design the modules bent
  twice as far as commanded (±22 vs ±11 1/m) and it crawled at 57 mm/s where the other two
  gave 100–107. The new `KelvinVoigtDamper` applies the couple implicitly, as one small
  linear solve per step on the elements' spin, so it is stable at the usual 50 µs step and
  conserves angular momentum. Bending now follows the command (±10 1/m) and that design
  crawls at 88 mm/s.

## 4. Py-DiSMech

- **Bug found in Py-DiSMech itself.** `TimeStepper._compute_forces_and_jacobian` subtracts the
  gravity force twice (once at the start of the external forces, once at the end), so every
  rod weighs double. `dismech_snake.py` detects the duplicate and adds one copy back; the floor
  contact then carries exactly the weight. Worth reporting upstream.
- **Same friction law, with its Jacobian** in the implicit Newton solve.
- **Normal load from Py-DiSMech's own floor contact.**
- **The silicone's damping** as Kelvin–Voigt bending damping (rk × bending stiffness), with its
  Jacobian. The implicit solver takes it at 2 ms steps.
- **Strip stretch and exact strip length,** and the head point fixed at 20 mm, as for PyElastica.
- **No more crashes when Newton struggles.** A step that does not converge is retried with
  Py-DiSMech's line search, then as two half steps (down to dt/8), and Newton gets 60
  iterations instead of 30.
- **Rigid boards stiffen the whole section.** A flat FR4 board bonded on top locks the top
  face: sideways bending ×25 (as SOFA's board truss), vertical bending ×4 (it bends about the
  top face, W·H³/3 instead of W·H³/12) and twist ×4. Stiffening only the sideways bending
  (as before) left a section 25 times stiffer one way than the other. It then buckled
  sideways-torsionally, lifting 3 mm off the floor, and Newton could not converge. The same
  rule is now used in PyElastica (`common.py`).
- **The geometry plot no longer opens a window that blocks the run** (`MPLBACKEND=Agg`).

## 5. Results after the improvements

**Element count** (`rodsim/convergence.py`, Rev E, 12 s, computer time in brackets):

| Elements | PyElastica | Py-DiSMech |
|---|---|---|
| 60 (10 mm) | 117.2 mm/s | 118.5 mm/s |
| 120 (5 mm) | 116.6 mm/s | 116.7 mm/s |

60 elements is within 0.5–1.5 % of 120, and at 120 the two rod models agree to 0.1 mm/s. 60
is the default. (Py-DiSMech's time step is checked too: 1 ms gives 116.0 mm/s against 116.4 at
2 ms, second round.)

**Same robot, three simulators** (`rodsim/compare.py`, `rodsim/three_simulators.png`; 12 s,
stick-slip belly, speed after the first gait cycle):

| Design | SOFA (3-D FEM) | PyElastica | Py-DiSMech |
|---|---|---|---|
| Rev D (51.5 g, 40 layers, 0.25 Hz) | 58 | 79 | 82 |
| Rev E body, Rev D gait (76 g) | 24 | 47 | 38 |
| **Rev E (`reve` preset)** | **108** | **117** | **119** |
| Rev E, η 10, bend 11, no head hold | 100 | 93 | 83 |
| same, rigid boards over the strips | 2 | 60 | 26 |
| Computer time for 12 s of motion | 201 s | 100 s | 96 s |

Speeds in mm/s, after the third round (section 8: shear damping in PyElastica, SOFA's strip
electrics in both rod models). Before any of this work the Rev E row
read 123 / 82 / 109 and the "Rev D gait" row 33 / 13 / 72.

What it says:
- **Rev E, the design that matters, agrees:** 108–119 mm/s in 12 s, and **within 1 % over
  40 s** (126.6 / 125.6 / 125.5 mm/s, section 8). The 12 s figure is lower in SOFA because its
  body is still speeding up in the second and third cycles.
- **Rev D is faster in the rod models** (79–82 vs 58), which have no film layer of their own
  to resist bending.
- **The slow and the borderline designs stay model-dependent.** The "Rev D gait" design
  barely moves in any of them (24–47). η 10 sits on a knife edge: in Py-DiSMech, switching off
  either the film's slow creep or the converter's power limit takes it from 83 to 110 mm/s.
- **Rigid boards over the strips are a bad idea in every model** (−45 to −98 %). How bad
  depends on the model: SOFA's 3-D body rolls 56° onto its side under the boards, which a rod
  cannot do.

## 6. 3-D animations for the rod simulators

`rodsim/render3d.py` draws each run as the real snake:
- the 16 × 4.5 mm body swept along the rod;
- each strip lit by its actual voltage from the controller log;
- the boards, battery and camera nose on its back;
- a floor grid and the path, with the camera following the snake.

Outputs are `out/elastica_reve_3d.gif` and `out/dismech_reve_3d.gif`.
`windows\w14` and `windows\w15` now open these.

## 7. Second round: what else could be done here

![round 2](rodsim/round2.png)

### 7.1 Where the simulators disagreed, and why (`rodsim/compare.py`)

Changed one thing at a time in PyElastica, against Py-DiSMech:

| Change in PyElastica | Rev D gait | Rev E | η 10 |
|---|---|---|---|
| first round (weight-fade floor, order-15 filter) | 12 | 109 | 88 |
| + Py-DiSMech's floor contact | 9 | 106 | 73 |
| + no Laplace filter (**now**) | **33** | **114** | **84** |
| + 10 × stiffer shear (test only) | | | 95 |
| Py-DiSMech, 2 ms / 1 ms / 0.5 ms | 35 / 40 / 37 | 116 / 116 / | 107 / 101 / |

The Laplace filter was most of the gap. With the silicone's own damping now in PyElastica it
is not needed, so it is off. What is left for η 10 is shear: a Cosserat rod's 10 mm elements
can shear at ~200 Hz, the real silicone would overdamp that, and PyElastica has no way to damp
it. (An implicit shear damper that took the element spins from the step went unstable; doing it
right needs the node velocities and spins solved together, which is left for later.)

### 7.2 Long runs: the 12 s figures undersell Rev E

Rev E for 40 s (12 gait cycles), speed over each cycle after the warm-up one:

| | 40 s average | per cycle, from the 3rd on |
|---|---|---|
| SOFA | 122.7 mm/s | 126.6 ± 4.3 mm/s |
| PyElastica | 122.2 mm/s | 124.9 ± 1.4 mm/s |
| Py-DiSMech | 122.3 mm/s | 124.8 ± 2.5 mm/s |

All three agree within 0.4 % over 40 s. The first full cycle is the slow one (69–106 mm/s);
after that the speed is steady to a few percent. The 12 s comparisons keep their window (it is
the same in all three), but Rev E's real cruising speed is about **125 mm/s, 0.2 body
lengths/s**. (These runs are without the head-hold rate term of 7.3. Section 8 repeats them with
the final physics and preset: 126.6 / 125.6 / 125.5 mm/s.)

A bug fixed on the way: `design/reve.py` measured every SOFA run from t = 4 s whatever the gait
frequency (the rod models use one gait cycle). At 0.3 Hz that read ~6 % high; `reve.py
respeed` corrected the saved runs.

### 7.3 A steadier camera head

Two new controls, in all three simulators (`head_stab_d`, `head_taper` in `params.py`):
- a **rate term** in the head hold: the head module also bends against how fast the camera is
  swinging (phase lead);
- a **quieter head module**: its share of the body wave scaled down (the next module gets the
  average).

| Rev E, 12 s | SOFA speed | SOFA swing | Py-DiSMech speed | Py-DiSMech swing |
|---|---|---|---|---|
| no head hold | 115 | ±69° | 117 | ±78° |
| hold −4 (first round) | 108 | ±52° | 116 | ±54° |
| **hold −4, rate −1 (new `reve`)** | **108** | **±49°** | **118** | **±49°** |
| hold −8 | 96 | ±46° | 112 | ±44° |
| **head 0.8, hold −4, rate −1 (`reve_steady`)** | **97** | **±39°** | | |
| head 0.7, hold −2, rate −1 | 89 | ±37° | 114 | ±39° |
| head 0.5, no hold | 65 | ±34° | 109 | ±38° |

- The rate term is free: 7 % less swing at the same speed in both. It is now part of `reve`.
- A quieter head buys more steadiness per mm/s lost than a stronger hold does, but SOFA and
  Py-DiSMech disagree on the price. Py-DiSMech says it is almost free; SOFA, whose 3-D head
  carries the camera and converter above a real belly, charges 10 % at 0.8 and 40 % at 0.5.
  `reve_steady` (head 0.8) is the SOFA-checked compromise: −10 % speed, −20 % swing
  (`windows\w19`).
- ±39° is still a lot for a camera. A mechanical answer (a small yaw gimbal, or image
  stabilisation in software) remains the better route; the body alone cannot do it without
  giving up speed.

### 7.4 Steering

`turn` adds the same curvature to every module's command (1/m):

| Turn command | SOFA | PyElastica | Py-DiSMech |
|---|---|---|---|
| 0 | 0.4 °/s | 0.0 °/s | 0.4 °/s |
| 2 1/m | | 5.9 °/s, radius 1.0 m | 5.8 °/s, radius 1.1 m |
| 4 1/m | 12.5 °/s, radius 0.47 m | 13.4 °/s, radius 0.43 m | 14.1 °/s, radius 0.41 m |
| −4 1/m | | −9.9 °/s, radius 0.69 m | −11.1 °/s, radius 0.61 m |

The three agree within 12 %. Rev E turns on a circle of about 0.45 m (0.75 body lengths) at
4 1/m, and its speed along the path drops only from 117 to 101 mm/s. Left and right turns are
not quite symmetric in the rod models (right turns are ~20 % slower to turn); the cause was
not traced.

### 7.5 What the unmeasured inputs are worth (`rodsim/study.py sens`, Py-DiSMech)

Each input changed by ±20 % on its own, Rev E, 12 s (nominal 116 mm/s):

| Input | −20 % | +20 % |
|---|---|---|
| **strip force** | **−86 %** | −8 % |
| **forward grip μ_f** | −5 % | **−27 %** |
| sideways grip η | −8 % | −3 % |
| strip lag, silicone stiffness, silicone damping, scale flex z₀, backward grip | −2 to +2 % | −0 to +2 % |

**This is the most important finding of the round.** Rev E sits close to a cliff: with strips
20 % weaker than modelled (or a belly 20 % grippier), the strips can no longer bend the body
against its own belly friction and it nearly stops. A smaller bend command does not help
(strips −20 %: 13, 9 and 6 mm/s at bend 11, 10 and 9). More strip force does:

| | Py-DiSMech | SOFA |
|---|---|---|
| Rev E, 60 layers (80.6 g) | 118 | 108 |
| strips −20 % | 17 | 10 |
| **75 layers (+3.2 g, preset `reve75`)** | 118 | **127** |
| 75 layers, strips −20 % | 104 | 79 |
| 75 layers, grip +20 % | 120 | |

(Py-DiSMech runs with and without the head-hold rate term of 7.3 differ by under 2 %.)
SOFA agrees on the cliff (10 mm/s with strips −20 %) and likes 75 layers even more: 127
mm/s, the same camera swing (±48°), 251 mW instead of 200. So before building, either
measure the strip force and forward grip (the bench tests in `sofa_snake/ident/`), or build
with 75 layers (`reve75`, `bash wsl/run.sh sofa_reve reve75`). The other inputs hardly
matter.

### 7.6 Faster runs

- **Py-DiSMech 35 % faster** (143 → 96 s per 12 s): the damping reused the strain gradient
  that the bending energy had just computed, instead of rebuilding it (identical results).
- **PyElastica** 55 s (no filter; 100 s since the shear damping of section 8). **SOFA** unchanged at 201 s: 95 % is SOFA's own solver, and
  its multithreaded FEM crashes on this mesh.
- Py-DiSMech's sparse solver needs Intel's Pardiso and would bypass the added friction and
  damping Jacobians, so it was not used.

### 7.7 Health checks and a bug report

- `windows\w18_wsl_run_checks.bat` (`bash wsl/run.sh checks`, about 5 min): the slope stiction
  test in all three simulators, a short Rev E crawl in both rod models, and their agreement.
  It prints PASS / FAIL.
- `rodsim/DISMECH_ISSUE.md`: the Py-DiSMech gravity bug written up as an issue, with a second
  bug found while checking it (`selfFriction` subtracts a Jacobian it never computed). It has
  not been posted; that needs your go-ahead.

### 7.8 Still open after round 2 (see section 8 for what round 3 closed)

- **Measurements of the real robot** (strip force and forward grip first, see 7.5).
- `reve75` is checked in SOFA and Py-DiSMech for 12 s only; a 40 s run and the camera and
  steering checks have not been repeated for it.
- Shear damping in PyElastica (7.1).
- Rocks, strip breakdown, leakage and creep exist only in SOFA.
- Why SOFA charges more for a quiet head than the rod models (7.3).

## 8. Third round

### 8.1 PyElastica: the silicone damps shear too

The last physics gap between the rod models (7.1) was shear. Each 10 mm Cosserat element
can shear at ~200 Hz; the real silicone overdamps that, PyElastica had nothing on it, and those
wiggles fed into the stick-slip belly. `KelvinVoigtDamper(shear=True)` now damps the shear and
stretch rate of every element, s = Δv / l − ω × t (zero for any rigid motion), with the force
rk·S·s on its nodes and the matching couple on its spin. Node velocities and spins are solved
together, implicitly, as one banded system per step (bandwidth 8, LAPACK `dgbsv`, ~0.13 ms).
Checked: rigid motions untouched to 10⁻¹², momentum conserved to 10⁻¹⁸, energy only removed.

With the same controller as before, it moved the η 10 design from 84 to 101 mm/s (SOFA 100,
Py-DiSMech 107) and Rev E from 116.5 to 117.0. It costs computer time: PyElastica now takes
100 s for 12 s of motion instead of 55.

Under the rigid boards it made the run blow up (curvature running away even at half the time
step), so elements under a board are left out of it: the FR4 there does not need the
silicone's damping. The rigid-board design then runs at 60 mm/s (57 with no shear damping at
all).

### 8.2 SOFA's strip electrics in both rod models

The rod models' controller had only a current-limited driver. It now has everything SOFA's
full model has (`common.Controller.driver` and `breakdown_check`, ported line for line):
- each strip a capacitor with a leakage resistor, charged through a 0.2 mA switch from a
  0.5 W converter (the converter's power limit binds when many strips charge at once);
- pull-in failure above the free-film pull-in field, with the true field V·λ/h;
- breakdown: Weibull flaws plus field-accelerated ageing, self-clearing electrodes that lose
  5 % of their area per event;
- the film's slow creep (+10 % force over ~10 s under a held voltage).

Power is now counted the same way in all three (Rev E, 12 s: SOFA 200, PyElastica 188,
Py-DiSMech 207 mW). Over 12 s the effect on Rev E is small. It is not small on the η 10 design: in
Py-DiSMech, switching off creep alone or the power limit alone gives 110 mm/s, both on gives 83.
That design is on a knife edge, which is also why the three disagree on it (100 / 93 / 83).

### 8.3 Everything rerun

| Rev E, 40 s | 40 s average | per cycle, 3rd on | camera swing |
|---|---|---|---|
| SOFA | 126.6 mm/s | 132.2 ± 5.2 mm/s | ±55° |
| PyElastica | 125.6 mm/s | 128.5 ± 0.6 mm/s | ±49° |
| Py-DiSMech | 125.5 mm/s | 127.8 ± 0.2 mm/s | ±50° |

All three within 1 % over 40 s. (Camera swing over 40 s is measured about one straight line
fitted to the whole run, so it reads a little higher than over 12 s.)

Element count, 12 s: PyElastica 117.2 / 116.6 mm/s and Py-DiSMech 118.5 / 116.7 mm/s at 60 /
120 elements. The other comparisons are in section 5.

### 8.4 The 75-layer Rev E (`reve75`), checked properly

| `reve75` | SOFA | PyElastica | Py-DiSMech |
|---|---|---|---|
| 12 s | 127 mm/s | | 118 mm/s* |
| 40 s average | **131.5 mm/s** | **123.8 mm/s** | 103.3 mm/s |
| per cycle, 3rd on | 132.6 ± 5.0 | 125.0 ± 1.9 | 101 ± 15 |
| camera swing, 40 s | ±52° | ±51° | ±76° |
| turn at 4 1/m | 13.9 °/s, radius 0.46 m | | 15.3 °/s |
| power | 247 mW | 246 mW | 340 mW |

*before the electrics were ported.

- **SOFA and PyElastica agree:** `reve75` cruises at 124–132 mm/s, 4 % faster than `reve` in
  SOFA over 40 s (the 18 % of the 12 s window is mostly a quicker start), with the same camera
  swing and steering, and it keeps crawling with strips 20 % weaker than modelled (7.5).
- **Py-DiSMech crawls it unevenly:** 75 to 128 mm/s from one cycle to the next, drifting
  sideways, with a wider camera swing. Not a time-step effect (1 ms gives the same). SOFA and
  PyElastica are steady, so this looks like a Py-DiSMech-specific behaviour with the stronger
  strips; the cause was not found.
- One breakdown event in 40 s in all three, self-cleared; no strip failed.

### 8.5 Still open

- **Measurements of the real robot** (strip force and forward grip first, 7.5). This is the
  biggest remaining uncertainty by far.
- Why Py-DiSMech crawls `reve75` unevenly (8.4).
- The borderline designs (η 10, the Rev D gait) stay model-dependent (section 5).
- Rocks and slopes with obstacles exist only in SOFA.
- Why SOFA charges more for a quiet head than the rod models (7.3).

## 9. On the PC

1. Run `windows\w13_wsl_setup_rod_sims.bat` once more. It adds the 3-D renderer (pyvista).
2. Open the runs:
   - `windows\w14_wsl_run_pyelastica.bat`: Rev E in PyElastica, then its 3-D animation;
   - `windows\w15_wsl_run_dismech.bat`: the same in Py-DiSMech;
   - `windows\w12_wsl_open_sofa_reve.bat`: Rev E in SOFA, now with the stick-slip belly;
   - `windows\w19_wsl_open_sofa_reve_steady.bat`: the same with the steadier camera head.
3. `windows\w16_wsl_compare_simulators.bat` reruns the comparison (about 15 min).
   `windows\w17_wsl_stop_rod_sims.bat` stops a rod run.
4. `windows\w18_wsl_run_checks.bat` checks all three simulators (PASS / FAIL).

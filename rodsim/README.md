# The snake in PyElastica and Py-DiSMech

The same robot as the SOFA model, simulated as a slender rod in two rod simulators:

| | **SOFA** (`sofa_snake/`) | **PyElastica** (`elastica_snake.py`) | **Py-DiSMech** (`dismech_snake.py`) |
|---|---|---|---|
| Body | 3-D FEM: hexahedral or Neo-Hookean tetrahedral body + film layer | one Cosserat rod: stretch, shear, bend, twist | one discrete elastic rod: stretch, bend, twist |
| Time stepping | implicit Euler, direct solver, dt 2 ms | explicit Position Verlet, dt 0.05 ms | implicit Euler + Newton, dt 2 ms (halved automatically, down to dt/8, when Newton does not converge) |
| Strips | Maxwell stress inside the film elements | rest curvature κ₀ = M/EI, M ∝ (1 + κd)² (true field), weighted by how much of each node's stretch of rod is electroded | natural curvature of the bend springs (κ₀ × Voronoi length), same weighting |
| Belly | stick-slip "bristle" law (`sofa_snake/friction.py`) | the same law as a forcing, on a frictionless plane contact | the same law in the implicit solve, with its Jacobian |
| Floor and normal load | penalty contact per bottom node | Py-DiSMech's smooth floor contact (`common.floor_force`) + critical damping | Py-DiSMech's own floor contact |
| Damping | Rayleigh (stiffness), rk | Kelvin–Voigt damping of bending and of shear/stretch (rk × stiffness), both implicit (`KelvinVoigtDamper`); no Laplace filter | Kelvin–Voigt bending damping rk·EI·dκ/dt, with its Jacobian (the rod cannot shear) |
| Strip electrics | driver (RC + leakage, current and power limits), pull-in, breakdown with self-clearing, creep | the same, ported into the shared controller (`common.Controller`) | the same |

**Shared by all three** (`common.py`). Everything is read from `sofa_snake/params.py`, so a
preset is the same robot everywhere:
- the section's sideways stiffness EI = E_s·H·W³/12 + 2·E_a·b·t_a·d² (body + films held in
  height), its vertical, torsional and axial stiffness;
- the mass of every part at its place along the body;
- the strip moment M = b·t_a·d·ε·V²/h²;
- the 200 Hz controller: serpenoid reference, PI loop with the same gains and anti-windup,
  actuator lag τ, and the current-limited driver.

**Which sign and component is sideways bending.** This is checked by a static test that holds every left strip at half voltage:

| Simulator | Component | Sign | Module curvature at the free ends vs beam theory |
|---|---|---|---|
| PyElastica | κ about d₁ (= z) | + | 7.1 vs 7.7 1/m |
| Py-DiSMech | bend-spring component 1 | − | 6.8 vs 7.7 1/m |

In both, the middle of the body stays straight: belly friction stops a static bend there, the
same lock-up as in SOFA.

**Why the belly uses the same friction law everywhere.** PyElastica's own
`RodPlaneContactWithAnisotropicFriction` (option `friction="elastica"`) switches between stick
and slip. On Rev E its result depends almost entirely on the slip tolerance:

| Slip tolerance | Speed |
|---|---|
| 10 mm/s | 59 mm/s |
| 1 mm/s | 3 mm/s |
| no static friction | 7 mm/s |

The three simulators should differ in how they treat the body, not in the friction law, so all
three call the same function, `sofa_snake/friction.py`. Each contact point carries a small
deflection z of the belly scales (pre-sliding distance z₀ = 0.5 mm): the force −(N/z₀)·z holds
any load below μN exactly and slides at μN above it, with μ_f / μ_b along the body (by the sign
of the push) and ημ_f across. The older smooth law, −μN·tanh(v/v_ε), is still there
(`friction_model="regularised"`) but it cannot hold anything still: on a 2° slope it creeps
34–36 mm in 4 s in every simulator, where the stick-slip law moves 0.02 mm
(`holdtest.py`).

**Rigid boards** (`payload` items marked `"rigid"`) multiply the section's sideways bending
by 25, its vertical bending by 4 and its twist by 4 under the board (`common.py`).

**A bug in Py-DiSMech itself.** `TimeStepper._compute_forces_and_jacobian` subtracts the gravity
force twice, so every rod weighs double. `dismech_snake.py` detects this and adds one copy back.

**Element count** (`convergence.py`, Rev E, 12 s):

| Elements | PyElastica | Py-DiSMech |
|---|---|---|
| 60 (10 mm) | 117.2 mm/s | 118.5 mm/s |
| 120 (5 mm) | 116.6 mm/s | 116.7 mm/s |

60 elements is within 0.5–1.5 % and is the default.

**Studies** (`study.py run|table <group>`): `camera` / `camera2` (steadying the head), `steer`
(turning), `sens` (±20 % on every unmeasured input), `margin` (more strip force), `long` (40 s), `r75` (the 75-layer Rev E).
`round2_figure.py` draws `round2.png`. `checks.py` is the quick health check.

## Running

On the PC:
1. Install once (run it again after this update, for the 3-D renderer): `windows\w13_wsl_setup_rod_sims.bat`. This puts PyElastica and Py-DiSMech
   (cloned from GitHub; it needs Python 3.13) into `~/sofa/rodvenv` inside WSL.
2. Run either simulator:
   - `windows\w14_wsl_run_pyelastica.bat`: Rev E for 12 s, then opens the 3-D animation
     `out/elastica_reve_3d.gif` (`render3d.py`: the real body, strips lit by their voltage,
     boards, battery and camera nose).
   - `windows\w15_wsl_run_dismech.bat`: the same in Py-DiSMech.
   - `windows\w17_wsl_stop_rod_sims.bat` stops a run.
3. `windows\w16_wsl_compare_simulators.bat` runs every design in both and draws
   `three_simulators.png` next to the SOFA results.

From a shell:

```bash
bash wsl/run.sh pyelastica reve 12      # any preset from sofa_snake/params.py
bash wsl/run.sh dismech reve 12
bash wsl/run.sh rods_compare
```

## Results

![three simulators](three_simulators.png)

See `IMPROVED.md` (top folder) for the numbers and what changed.

Sources: [PyElastica](https://github.com/GazzolaLab/PyElastica) ·
[pyelastica on PyPI](https://pypi.org/project/pyelastica/) ·
[Py-DiSMech](https://github.com/StructuresComp/dismech-python) ·
[DisMech paper](https://arxiv.org/abs/2311.18126) ·
[Py-DiSMech paper](https://arxiv.org/abs/2512.09911)

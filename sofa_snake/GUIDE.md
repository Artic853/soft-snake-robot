# Soft snake robot in SOFA

A SOFA (SofaPython3) model of the Rev C soft snake: a 600 × 4.5 × 12 mm silicone body with
twelve pairs of dielectric-elastomer (DEA) strips on its left and right faces. It uses the
same gait, controller and actuator physics as `snake_sim.py`, but the body is a 3-D
finite-element solid lying on a floor under gravity. Nothing about the shape is prescribed:
the strips push on the silicone, and the silicone and the floor push back.

That difference matters. **The SOFA model shows that Rev C, as designed, cannot crawl on an
ordinary floor.** Section 6 explains why and what would have to change. The scene is set up
so you can test those changes.

---

**New: the four-layer controller** from the final review (CPG spine, capacitive PI loop,
ILOS and PPOC brains, Gymnasium environment) is in `hrl/`. See `hrl/HRL_GUIDE.md`.

## 1. Files

| File | What it does |
|---|---|
| `snake_scene.py` | The SOFA scene. Open it in `runSofa`, or import `build()` from Python. |
| `snake_controller.py` | Python controller run by SOFA before every time step: gait, sensing, curvature control, the DEA actuator model, floor contact and friction. |
| `params.py` | Every number (Rev C design, materials, gait, floor, control gains, mesh, time step) and the derived quantities. |
| `run_headless.py` | Runs a crawl without a GUI, prints progress, and saves `results/<name>.npz` and a plot. |
| `tests/calibrate.py` | Mesh calibration: bends a free piece of body with the strips and compares it with beam theory. |
| `tests/cantilever.py` | Second mesh check: sideways tip load on a cantilever. |
| `make_figures.py` | Builds `results/sofa_findings.png` from the runs. |
| `studies.sh` | Re-runs every case quoted in this guide (about 30 minutes on two cores). |
| `results/`, `logs/` | Saved runs (`.npz` + plot) and their console output. |
| `snake_scene.py.view` | Starting camera for runSofa's viewer. |
| `hrl/` | The four-layer controller: CPG, self-sensing PI, ILOS, PPOC, Gymnasium environment, training. Guide: `hrl/HRL_GUIDE.md`. |

Running any scene writes its visual meshes (body, 24 strips, floor) into `mesh/`.

## 2. Install SOFA

The scene was built and tested with **SOFA v24.06.00** (Linux binary release) and its bundled
SofaPython3 plugin, using **Python 3.10** and NumPy. Later releases should work; the component
names used are all from the standard `Sofa.Component.*` set.

**Windows**

1. Install Python 3.10 (64-bit) from python.org and run `py -3.10 -m pip install numpy matplotlib`.
2. Download the Windows binary for v24.06.00 from the SOFA releases page on GitHub
   (github.com/sofa-framework/sofa/releases) and unzip it, for example to `C:\SOFA`.
   Only the Linux build was tested here; on Windows, check the release notes for the Python
   version the binary expects.
3. In a terminal:
   ```bat
   set SOFA_ROOT=C:\SOFA
   set PYTHONPATH=%SOFA_ROOT%\plugins\SofaPython3\lib\python3\site-packages
   set PATH=%SOFA_ROOT%\bin;%PATH%
   ```
4. Check: `py -3.10 -c "import Sofa; print('ok')"`.

**Linux** (what was used here)

```bash
unzip SOFA_v24.06.00_Linux.zip
export SOFA_ROOT=$PWD/SOFA_v24.06.00_Linux
export PYTHONPATH=$SOFA_ROOT/plugins/SofaPython3/lib/python3/site-packages
export LD_LIBRARY_PATH=$SOFA_ROOT/lib:$SOFA_ROOT/plugins/SofaPython3/lib:$LD_LIBRARY_PATH
python3.10 -c "import Sofa; print('ok')"
```

**macOS**: use the macOS release zip with the same three variables (`DYLD_LIBRARY_PATH`
instead of `LD_LIBRARY_PATH`).

The binary release's Python version must match the Python you run. If `import Sofa` fails,
that mismatch is the usual cause.

## 3. Run it

**With the GUI**

```bash
runSofa -l SofaPython3 snake_scene.py
```

The GUI opens the configuration that crawls (section 6.4). To open Rev C exactly as designed:
`SNAKE_PRESET=revc runSofa -l SofaPython3 snake_scene.py` (Windows: `set SNAKE_PRESET=revc` first).

Press **Animate**. The body is drawn in silicone colour with red (robot-left) and blue
(robot-right) strips; the arrows show the strip forces. Physics runs at 0.25–2 ms per step, so the
GUI runs slower than real time: the demo uses 2 ms steps with the direct solver (about 8 s of
computing per simulated second without the GUI); Rev C needs 0.25 ms steps and is much slower.
Use the mouse to orbit and zoom: the body is 600 mm long but only 4.5 mm wide, so zoom in to
see the strips. The starting view comes from `snake_scene.py.view`; **Save View** overwrites it.

**Without the GUI**

```bash
python run_headless.py --demo                  # the configuration that crawls (16 s, about 2 min)
python run_headless.py                         # Rev C on its design floor, 8 s: stays locked
python run_headless.py --mu 0.03 --freq 0.5    # lower friction, slower gait
python run_headless.py --moment 10 --mu 0.03 --freq 0.5   # strips with 10x the moment
python run_headless.py --preview ...           # dt 0.5 ms: about twice as fast
```

Options: `--T` duration, `--mu` forward friction μ_f, `--eta` sideways/forward ratio,
`--alpha` gait amplitude, `--freq` gait frequency, `--ff` feedforward only, `--gain` plant
weaker or stronger than the controller believes, `--moment` strip moment multiplier.

## 4. How the scene is built, and why

```
root                                   gravity −z, dt 0.25 ms
 ├─ DefaultAnimationLoop
 └─ Snake
     ├─ EulerImplicitSolver            implicit integration, Rayleigh stiffness damping 0.024 s
     ├─ CGLinearSolver                 conjugate gradient, 80 iterations
     ├─ RegularGridTopology            121 × 3 × 3 nodes, 5 mm cells along the body
     ├─ MechanicalObject               node positions and velocities
     ├─ UniformMass                    35.6 g
     ├─ HexahedronFEMForceField        corotational, E = 68.4 kPa, ν = 0.45
     ├─ ConstantForceField "actuation" strip loads, rewritten every step
     ├─ ConstantForceField "ground"    floor and friction, rewritten every step
     ├─ SnakeController                (snake_controller.py)
     └─ Visual                         body, 24 strips and floor, BarycentricMapping
```

| Component | Choice | Why | Rejected |
|---|---|---|---|
| Body mesh | Structured hexahedral grid generated by SOFA | The body is a box; a grid needs no external mesher, gives a clean node numbering for the controller, and 5 mm cells line up exactly with the 50 mm modules and 5 mm strip margins | Tetrahedral mesh from Gmsh (fine, but needs a mesher and an index map for the strips) |
| Elasticity | Corotational linear FEM (`method="large"`) | Large rotations (the body curls through more than 90°) with small strains; much cheaper than hyperelastic | Neo-Hookean / Mooney–Rivlin (strains here are under 5 %, so no gain) |
| Strip stiffness | Smeared into the body: E_eff = EI/I = 119.7 kPa | The strips are 0.1 mm thick and cannot be meshed at 5 mm cells. Smearing keeps the lateral bending stiffness exact (58 % of it comes from the strips) | Separate thin layer (needs 0.1 mm elements); springs on the face (tried first: they buckle at element scale under compression) |
| Mesh locking | E_FEM = E_eff × 0.572 | Linear hexes are too stiff in bending. The factor is measured under the strips' own load (`tests/calibrate.py`) and the result is checked to 0.3 % | Quadratic elements (not available for hexes in core SOFA); a much finer mesh (5–10× slower) |
| Actuator | Strip load applied as forces on the face nodes it is bonded to | A blocked strip carries compression N = p·b·t_a and pushes on the body like a compressed string: outward at its ends, and along its length toward the outside of the bend. This load sums to zero force and moment, as an internal actuator's must | SoftRobots `CableConstraint` (a cable pulls; a DEA expands, and the axial force has the wrong sign); end forces only (tried: leaves a net sideways force on a curved strip, which grows without limit) |
| Actuator physics | Maxwell pressure at the true field, 80 ms viscoelastic lag, pull-in breakdown | The same model as `snake_sim.py` (report D1, D8, D12) | — |
| Floor | Penalty normal force + regularised anisotropic Coulomb friction, written by the controller | SOFA's built-in contact friction is isotropic. This robot depends entirely on friction that differs forward, backward and sideways | SOFA collision pipeline + `GenericConstraintSolver` (correct sticking, but isotropic and much slower) |
| Time integration | Implicit Euler, dt 0.25 ms | Implicit keeps the stiff FEM stable; 0.25 ms keeps the explicit friction term stable (dt < 2v_ε/(g μ_n n_z)) | Explicit integration (needs dt ~ 10 µs for this FEM) |
| Linear solver | Conjugate gradient | At dt = 0.25 ms the system is dominated by M/dt², so CG converges quickly and is about 4× faster than a direct factorisation. Checked against `SparseLDLSolver`: same response | `SparseLDLSolver` (used by the calibration) |
| Damping | Rayleigh stiffness 0.024 s | Gives a loss tangent of about 0.15 at 1 Hz, typical of soft platinum silicone | None (the body's bending modes then ring for many seconds) |
| Controller | The `snake_sim.py` controller, unchanged | Serpenoid gait with sinc averaging and a soft start; feedforward + PI + anti-windup at 200 Hz; exact true-field inverse | — |

**The controller measures what a real robot could measure.** Module curvature is taken from
the mesh centreline, and only 40 of every 50 mm carries a strip. Its feedforward gain is
therefore coverage × G = 0.8 G. This also lowers Rev C's real curvature margin: the
module-averaged peak is 0.8 × 13.6 = 10.9 m⁻¹ against a demand of 9.96 m⁻¹, a margin of 1.09
rather than the 1.37 in the report, which treats the whole module as bending. Narrowing the
electrode margins from 5 mm to 2 mm would bring it back to 1.26.

## 5. Verification

`tests/calibrate.py` bends a free 100 mm piece of the body (two modules) with its left strips
and compares the curvature inside the strips with beam theory, κ = G·u / (1 − r u).

| Mesh (ny × nz) | Uncalibrated / beam | Factor | u = 0.25 u_max | u = u_max | u_max, true-field coupling |
|---|---|---|---|---|---|
| 3 × 3 (default) | 0.572 | 0.572 | 1.003 | 1.021 | 1.041 |
| 5 × 4 (fine) | 0.650 | 0.650 | 1.002 | 1.017 | 1.034 |

The 2–4 % excess at full drive is geometric nonlinearity: the piece curls through about 80°.
Module-averaged curvature comes out at 0.80 × the strip curvature, as expected from the 80 %
electrode coverage.

## 6. What the SOFA model shows about Rev C

All numbers below come from `bash studies.sh`, which re-runs every case and rebuilds
`results/sofa_findings.png`.

### 6.1 The strips are far too weak for the floor

Rev C on a floor with η = 3 at 1 Hz, feedback on, for different friction levels:

| μ_f (forward) | μ_n (sideways) | Module curvature reached (command 8.9 m⁻¹) | Advance |
|---|---|---|---|
| 0.003 | 0.009 | 9.3 m⁻¹, but lagging by about half a cycle (tracking error 7.7 m⁻¹ RMS) | 0 |
| 0.01 | 0.03 | 7.9 m⁻¹, lagging (7.1 m⁻¹ RMS) | 0 |
| 0.03 | 0.09 | 2.1 m⁻¹ | 0 |
| 0.1 | 0.3 | 0.9 m⁻¹ | 0 |
| 0.3 (Rev C floor) | 0.9 | 0.5 m⁻¹ | 0 |

The reason is a simple balance. A full-voltage strip produces a bending moment
M = b·t_a·d·p = 1.5 × 10⁻⁴ N·m. To form a wave of wavenumber k = 2π/λ from a straight body,
that moment must push the body sideways with a load of about k²·M = 0.016 N/m. Sideways
friction resists with μ_n·m′·g, which is 0.52 N/m at μ_n = 0.9: **32 times more**. The body
stays locked where it lies. `snake_sim.py` never sees this, because it imposes the body's
shape and then computes the motion; the floor never pushes back on the actuator.

### 6.2 Stronger strips make the body tip over

With the strip moment multiplied by 10 and 30 (same floor, 0.5 Hz):

| Strip moment | Maximum roll | Bottom nodes lifted | Advance |
|---|---|---|---|
| × 10 | 42° | 14 % | 0 |
| × 30 | 89° (on its side; two strips pass pull-in as the body twists) | 23 % | 0 |

The body is 4.5 mm wide and 12 mm tall. Sideways friction acts at the floor, so it tries to roll
the body about its bottom edge. Weight resists that roll only while μ_n < W/H = 0.375. The η = 3
skin that propulsion needs gives μ_n = 0.9, so a strong enough actuator capsizes the body
before it can slide it.

### 6.3 The gait is faster than the body's own bending modes

The body's free bending frequencies are 0.13, 0.37, 0.72 and 1.20 Hz. A one-wavelength wave on
this body has a natural frequency of 0.24 Hz. At the 1 Hz gait, moving the body's own mass
sideways needs about 1.7 × 10⁻³ N·m, 12 times what the strips can supply, even with no friction.
At 0.25 Hz the requirement drops to about the strips' capacity.

### 6.4 What does crawl

The same robot does crawl in SOFA under three conditions:

* forward friction μ_f = 0.003 and sideways μ_n = 0.03 (η = 10), roughly passive wheels with good
  bearings or a skate-like belly on a smooth floor. This keeps the strips' sideways load above
  the friction (6.1) and the roll-over limit far away (6.2);
* a 0.25 Hz gait, where the strips can supply the inertial moment (6.3);
* the unchanged Rev C body, strips, 450 V supply and controller.

| Result (`python run_headless.py --demo`) | Value |
|---|---|
| Distance in 16 s | 615 mm, almost straight (12 mm sideways) |
| Advance per cycle, after the start-up | 238 mm/cycle = 0.10 BL/s |
| Module curvature amplitude | 8.9 m⁻¹ (command 8.9) |
| Tracking error | 3.0 m⁻¹ RMS: the curvature lags and carries ripple from the body's bending modes |
| Maximum roll | 1.5° |
| `snake_sim.py` for the same floor and gait | 480 mm/cycle |

**Correction (November 2026).** An earlier version of this table gave 447 mm and
167 mm/cycle. That run used the conjugate-gradient solver capped at 80 iterations at
dt = 0.5 ms, which stopped short of convergence. With the direct solver the answer
converges: 607, 609, 615 and 621 mm at dt = 0.5, 1, 2 and 4 ms. The demo preset now uses
the direct solver at 2 ms (about 7x faster as well). The Rev C friction-lock result in 6.1
is unchanged: re-run with the direct solver at 0.25 ms it reaches 0.46 m⁻¹ (0.47 before).

SOFA reaches about half of what the shape-imposed reference model predicts. The difference
is the imperfect, lagging curvature: the shape is never quite the serpenoid the reference model
assumes. This run also confirms that the floor and friction code produces locomotion when the
physics allows it. It is the default scene in the GUI (`SNAKE_PRESET=demo`).

![SOFA findings](results/sofa_findings.png)

### 6.5 The controller also needs redesigning for the real body

The PI gains came from `snake_sim.py`, where the actuator is a first-order lag with τ = 80 ms.
On the SOFA body the plant also has bending modes at 0.13–1.2 Hz and friction that sticks and
slips. At low friction the curvature overshoots and lags (6.1), and with 10× stronger strips the
same loop oscillated at about 2 Hz in an earlier run. Before trusting closed-loop results, identify
the plant from SOFA (step or chirp in u, measure κ) and retune, or use the SoftRobots inverse
solver (section 7).

### 6.6 What this means for the design

| Requirement | Rev C | What it would take |
|---|---|---|
| Strip moment ≫ friction: k²·M_act / (μ_n m′g) ≳ 3 | 0.03 at μ_n = 0.9 | Much stronger actuators, a much lighter body, or a very low-friction floor |
| No roll-over: μ_n < W/H | 0.9 vs 0.375 | A wide, flat belly or skids (snakes have one), or a lower, wider section |
| Gait below the body's bending modes: k²·M_act / (m′ω²A) ≳ 3 | 0.09 at 1 Hz | Slower gait (≈ 0.1–0.25 Hz), stiffer body, or stronger actuator |

DEA stacks can gain perhaps 10× in moment by going from 10 to about 100 layers. The friction
requirement needs 30–100× on an ordinary floor. Realistic routes are:

1. **Swim instead of crawl.** In water the weight is carried by buoyancy and friction disappears;
   DEA swimmers of this size have been built. The scene can model this by switching the floor
   off and adding a drag force.
2. **Change the actuator.** HASEL or pneumatic bending actuators give 10–100× more moment per
   module at this size.
3. **Make the body lighter and flatter.** A foam or hollow body with a wide belly reduces m′g and
   fixes the roll-over, and should be combined with 1 or 2.

These conclusions come from a model, not hardware. The first hardware test is the same as
before: measure curvature against voltage on one module, then repeat it with the module lying
on the intended floor.

## 7. Using the scene for your own design studies

* **Change the design:** edit `params.py` (W, H, layers, field, gait). If you change the mesh
  cross-section (`ny`, `nz`), run `python tests/calibrate.py <ny> <nz>` and add the factor to
  `MESH_FACTORS`.
* **Stronger actuators:** `--moment 10` multiplies the strip moment (roughly 10× more layers) and
  tells the controller. It only matters once strips saturate, because the controller still asks
  for the same curvature.
* **Model error:** `--gain 0.8` makes the strips 20 % weaker than the controller believes.
* **Different floor:** `--mu`, `--eta`, and `mu_b_ratio` in `params.py`.
* **Swimming:** in `build()`, pass `ground=False` and add a drag force in the controller
  (resistive-force theory: drag coefficients sideways about twice forward).
* **SoftRobots inverse control:** the SoftRobots plugin ships with the binaries. Its QP-based
  inverse solver can compute strip commands for a desired shape, if each strip is written as an
  actuator constraint. That is a natural next step once the body can actually bend.

## 8. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `ModuleNotFoundError: Sofa` | `PYTHONPATH` not set, or the Python version differs from the one SOFA was built with (3.10 for v24.06). |
| `runSofa`: `No module named 'encodings'` | The embedded Python cannot find its standard library. Set `PYTHONHOME` to your Python 3.10 installation (and add your site-packages with NumPy to `PYTHONPATH`). |
| `runSofa`: `libOpenGL.so.0: cannot open shared object file` (Linux) | Install the OpenGL runtime: `sudo apt install libopengl0 libgl1`. |
| `OglModel is not in the factory` | Same cause: the `Sofa.GL` plugin did not load because OpenGL is missing. The headless runner does not need it. |
| `Check the 'threshold' data field` printed once at start | CG solver on the first step, when the residual is exactly zero. Harmless. |
| Body jitters or explodes | dt too large for the friction step. Keep dt ≤ 2·v_ε/(g·μ_n·n_z); the defaults satisfy it. |
| Curvature far from the command with no floor | The free body's bending modes are very low (0.13–1.2 Hz). Lower the gait frequency or increase damping. |
| GUI very slow | Expected: 4000 steps per simulated second. Use `run_headless.py --preview` for studies. |

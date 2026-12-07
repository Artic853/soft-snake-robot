# The four-layer controller in SOFA

This folder runs the controller from the final review deck on the 3-D SOFA model of the
soft snake:

| Layer | Deck name | What runs here | File |
|---|---|---|---|
| L4 | Brain | **ILOS** guidance (classical baseline) or a **PPOC** option-critic policy (learned) | `ilos.py`, `ppoc.py`, `train.py` |
| L3 | Spine | 12 coupled **Matsuoka** oscillators → curvature reference κ_ref(t) | `cpg.py` |
| L2 | Inner loop | **Capacitive self-sensing** + the 200 Hz **PI** curvature loop → V_L, V_R ≤ 450 V | `hier_controller.py` (+ `../snake_controller.py`) |
| L1 | Plant | SOFA FEM silicone body, DEA strips, anisotropic floor **with slippery patches** | `../snake_scene.py`, `hier_controller.py` |

`sim.py` builds a scene with all four layers, `env.py` wraps it as a Gymnasium
environment (roadmap phase 1), `tasks.py` holds the benchmark tasks, `hier_scene.py` opens
it in the SOFA window, and `run_ilos.py` / `evaluate.py` run and plot one task.

**Read section 5 before quoting any result.** In short:

* every layer works in SOFA and is checked (section 4);
* with Rev C's own strips the brain has almost no steering authority, so the hierarchy
  is developed with the strip moment doubled (section 4.1);
* the classical ILOS brain follows its line for about half a metre and then stalls, and
  it cannot cross a polished band half a body long;
* the RL pipeline (environment, PPOC, training loop, checkpoints, evaluation) runs, but
  here it was trained only for a short smoke test. Real training needs a multi-core
  machine for many hours (section 7).

---

## 1. Files

| File | What it does |
|---|---|
| `cpg.py` | `MatsuokaCPG`: the spine. Frequency option K_f, tonic drive u_i, FOC clip, warm start, slew limit, phase gate. |
| `hier_controller.py` | `HierController`: SOFA controller with the CPG reference, capacitive sensing, floor patches and the brain-facing state (travel heading, velocity). `FloorMap`. |
| `sim.py` | `HierSim`: builds and steps one headless scene. `HRL_PARAMS` (the development configuration), `OPTIONS_KF`, `run_brain()`. |
| `ilos.py` | `ILOSBrain`: integral line-of-sight guidance + heading law → u. |
| `tasks.py` | Benchmark tasks: `goal_left`, `goal_right`, `band_L4`, `band_L2`. |
| `env.py` | `SnakeSofaEnv`: Gymnasium environment (observation, action, reward, task sampling). |
| `ppoc.py` | `PPOC`: Proximal Policy Option-Critic in PyTorch, with a line-of-sight prior. |
| `train.py` | Parallel training: one SOFA process per worker; logs to `runs/<name>/log.csv`. |
| `evaluate.py` | Runs a trained policy on a task and plots it like the ILOS baseline. |
| `run_ilos.py` | Runs the classical baseline on a task; saves `results/ilos_<task>.png/.npz`. |
| `hier_scene.py` | The same in the SOFA GUI (ILOS or a trained policy). |
| `tests/cpg_check.py` | Layer-3 checks: frequency, phase lag, amplitude, bias line, FOC range. |
| `tests/steer_sign.py` | Open-loop runs in SOFA: straight crawl and constant bias; capacitive vs mesh curvature. |
| `tests/env_smoke.py` | Phase-1 check of the Gymnasium wrapper. |
| `results/`, `runs/` | Saved runs and plots; training runs. |

## 2. Install

Everything from `../GUIDE.md` section 2 (SOFA v24.06, Python 3.10, NumPy, Matplotlib),
plus PyTorch and Gymnasium for the learned brain:

```bash
python3.10 -m pip install torch --index-url https://download.pytorch.org/whl/cpu
python3.10 -m pip install gymnasium
```

On Windows, run `windows\5_hrl_setup.bat` once after `1_setup.bat`.
The classical baseline (`run_ilos.py`, `hier_scene.py` without a policy) does not need
PyTorch or Gymnasium.

## 3. Run

```bash
cd hrl
python tests/cpg_check.py                  # layer 3 on its own (no SOFA), 1 min
python run_ilos.py goal_left               # four layers with the ILOS brain, ~7 min
python run_ilos.py band_L2                 # polished band L/2 wide across the path
python run_ilos.py goal_left --nogate      # without the phase gate (section 4.3)
runSofa -l SofaPython3 hier_scene.py       # in the SOFA window (HRL_TASK=band_L2 for another task)
python train.py --workers 6 --hours 12     # train the PPOC brain
python evaluate.py runs/ppoc/best.pt goal_left
```

Windows: `6_hrl_ilos.bat [task]`, `7_hrl_gui.bat [task] [policy]`,
`8_hrl_train.bat [workers] [hours] [name]`, `9_hrl_evaluate.bat [name] [task]`.

## 4. The layers: what, why, and how each is checked

### 4.1 L1 Plant, and the development configuration

The plant is the SOFA model from `../GUIDE.md`, unchanged except that friction and
anisotropy are now looked up per contact node from a `FloorMap`, so patches can be laid on
the floor. A "polished" patch keeps the forward friction and sets η = 1 (no extra sideways
grip): the case that stalls the classical gait in the deck.

**Which floor and which strips.** Rev C cannot crawl on its design floor (`../GUIDE.md`
section 6), so the hierarchy runs on the demo floor where it does crawl (μ_f = 0.003, η = 10,
base gait 0.25 Hz). On that floor, with Rev C's own strips, the brain still has almost no
authority:

| Strip moment | Bending reached, mid-body (command 6.5 per m, bias −2.5) | Effect of a full steering bias |
|---|---|---|
| × 1 (Rev C) | 3.2–4.4 per m, bias −0.7 | almost none |
| × 2 | wave 9–10 per m (command 8.9), bias −3 to −4 (command −3) | turns and keeps crawling |
| × 3 | up to 31 per m | PI loop goes unstable |

So `HRL_PARAMS` (in `sim.py`) uses **twice Rev C's strip moment** (`moment_scale = 2`, for
example 20 film layers instead of 10). This is a design change, the same direction as the
"stronger strips" item in the future-work slides; `REVC_STRIPS` keeps Rev C's strips for
comparison (`run_ilos.py --revc`).

### 4.2 L2 Inner loop: capacitive self-sensing + PI

**What.** The PI loop, feedforward lag compensation, exact actuator inverse and
anti-windup are the original controller's (`../snake_controller.py`), at 200 Hz. What
changes is what it measures: instead of reading curvature off the mesh, it estimates it
from the strips' own capacitance, as the deck proposes.

**How.** A strip's capacitance is C = C₀ λ² (when the film stretches by λ its area grows
by λ and its thickness falls by 1/λ). So each strip's stretch is λ = √(C/C₀), and the
difference between the right and left strips gives the curvature of the electroded region:
κ_strip = (λ_L − λ_R)/W. The module curvature the loop regulates is coverage × κ_strip,
since only the electroded 80 % of a module bends much.

**Check** (`tests/steer_sign.py` and a logged crawl):

| | Value |
|---|---|
| Capacitive vs mesh module curvature | correlation 0.97–0.998; scale 0.83–1.07 depending on the module |
| Timing | the strips lead the module curvature by 60–170 ms (the passive margins follow late) |
| Effect on crawling (Rev C strips, 16 s) | 421 mm with capacitive sensing, 522 mm with ideal mesh sensing |

Self-sensing works, but costs about a fifth of the distance, because the strips see only
their own 80 % of the module. `sensing="mesh"` in `HierSim` gives ideal sensing.

### 4.3 L3 Spine: Matsuoka CPG

**What.** Each module has two neurons, extensor and flexor, that inhibit each other and
tire (adaptation), so they take turns firing: a limit cycle with no clock. Module i−1
inhibits module i, which makes the chain lock with a fixed phase lag: a travelling wave.

**Why these choices** (all measured by `tests/cpg_check.py`):

| Choice | Value | Why |
|---|---|---|
| β (adaptation), w (mutual inhibition) | 10, 2.2 | With the textbook 2.5 and 2.0 the chain stops oscillating at u = 0.4 or 0.6, so the FOC range 0.25–0.75 from the deck would quench it. With 10 and 2.2 it oscillates from u = 0.20 to 0.80. |
| τ_a/τ_r | 12 | Standard ratio; τ_r is then scaled to give 0.25 Hz at K_f = 1. |
| Coupling c_s, c_x | 0.24, 0.80 | Gives a 30.0° lag between modules (29.4–30.2°): one wavelength over the 12 modules, λ = L as in Rev C. |
| Output | x_e − x_f (membrane potentials), scaled per module to 8.9 per m | The usual y_e − y_f has sharp corners (peak slope 3.1× a sine, 20 % third harmonic). The slow silicone and the PI loop cannot follow it. x_e − x_f has a peak slope of 1.3× and an 8 % third harmonic. |
| Warm start | state from a settled run | From rest the chain takes two cycles to lock and the head swings at nearly twice the final amplitude. |
| Frequency options | K_f = 1.667, 1.0, 0.625 → 0.150, 0.250, 0.399 Hz | K_f scales both time constants; lag and amplitude do not change (measured). |

**Steering bias.** The tonic drive is complementary, U_e = 2u, U_f = 2(1 − u). Inside the
FOC range the DC curvature is 17.2 (u − 0.5) per m (R² = 0.991), flattening to ±3.9 per m
beyond |u − 0.5| = 0.2. The deck's "linear steering manifold" holds for small biases only.

**The phase gate (a finding).** In SOFA the effect of a bias depends on *when in the gait
cycle* it is switched on. With 2× strips and u = 0.65 switched on at one phase, the snake
travels 46 mm in 12 s; switched on half a cycle later, 234 mm, the exact mirror image of
u = 0.35 switched on at the first phase. On this almost frictionless floor the body
behaves partly like a free body changing shape, so the path it takes depends on the
phase. `MatsuokaCPG.gate` therefore applies a new left bias only at one point in the head
oscillator's cycle and a right bias half a cycle later (`GOOD_GATE`, set at calibration).
The learned brain sees the CPG phase in its observation, so it can learn this timing
itself; the classical brain needs the gate (section 5).

### 4.4 L4 Classical brain: ILOS

Integral line-of-sight guidance follows the straight line from the start to the goal;
the integral term cancels slow sideways drift. A proportional law turns the heading error
into the tonic drive, u = 0.5 − 0.3 × error, clipped to the FOC range. The steering sign
was measured in SOFA (u < 0.5 turns the snake counter-clockwise).

Two things the snake's body forced:

* **Guide the centroid, not the head.** The head swings ±100 mm with the wave.
* **Use the direction of travel, not the body chord.** A bias bends the body into an
  arc, which swings the head-to-tail chord by about κ·L/2 (50° for 3 per m) the *opposite*
  way to the turn. A heading loop on the chord is unstable. `travel_heading()` uses the
  centroid velocity over one cycle, and falls back to the chord when the snake is nearly
  still or sliding backward.

The frequency option is fixed: ILOS cannot slow the gait or change posture when the floor
changes. That is the gap the learned brain is meant to fill.

### 4.5 L4 Learned brain: PPOC in a Gymnasium environment

**Environment** (`env.py`). One step = one brain decision = 0.5 s of SOFA time (2 Hz),
during which the CPG and PI loop run at 200 Hz and SOFA at 500 Hz.

* **Action:** a frequency option (0.15, 0.25 or 0.40 Hz) and a steering value in
  [−1, 1], mapped to u = 0.5 + 0.25 × steer. The whole action range is inside the FOC, so
  the brain cannot stop the wave.
* **Observation (20 numbers):** heading error to the goal (cos, sin), distance, velocity
  along and across the heading, the 12 capacitive curvatures, the head oscillator's phase
  (cos, sin) and the current K_f. Nothing about the floor map is given; the brain has to
  notice a slippery patch from how the body moves.
* **Reward:** progress toward the goal (1 per 50 mm), −0.005 per step, −0.5 × actuation
  energy in joules, +10 at the goal. The progress term is potential-based, so it does not
  change which policy is best.
* **Tasks:** a goal 0.7–1.0 m ahead within ±30°; half the episodes add a polished band
  150–300 mm wide across the path.

**PPOC** (`ppoc.py`). Options are the gait frequencies. Each option has an intra-option
Gaussian steering policy and a termination function; a policy over options picks the next
one. One critic estimates Q(s, option). The update is PPO-style: clipped surrogates for the
intra-option and over-option policies, a termination loss that ends an option when it is
worse than average (plus a small deliberation cost so options last), and a value loss on
GAE targets. Network: two 64-unit layers, shared.

**Line-of-sight prior.** Before training, the steering means are fitted to the ILOS heading
law (no simulation needed). Learning therefore starts from a brain that already points at
the goal, which matters when every simulated second costs about 7 s of computing.

**The rates, fixed.** The deck lists the intra-option policy at 200 Hz. Here the brain
decides at 2 Hz, the spine runs continuously, and the inner loop at 200 Hz. A brain at the
inner loop's rate would undo the "multi-rate" point of the hierarchy and would cost 100×
more simulation per decision.

## 5. Results so far

All with the development configuration (demo floor, 2× strips) unless stated.

| Run | Result |
|---|---|
| CPG checks (`tests/cpg_check.py`) | 0.150 / 0.250 / 0.399 Hz; lag 30.0°; amplitude 8.90 per m; oscillates for u 0.20–0.80 |
| Straight crawl, Rev C strips, 16 s | sine gait + mesh sensing 615 mm; CPG + mesh 522 mm; CPG + capacitive 421 mm |
| ILOS, `goal_left` (0.97 m away) | follows the line for 35 s and gets to 0.41 m from the goal, then stalls; 0.45 m away at 60 s |
| ILOS without the phase gate | does not get going: 0.92 m away at 60 s |
| ILOS, `band_L2` (straight ahead, 1.1 m) | does not get going: 1.03 m from the goal at 60 s, never reaches the band |
| Open loop, 2× strips, constant u, 12 s after a 4 s start | u = 0.5: 508 mm. u = 0.53: 332 mm, and the wave grows to 12–19 per m (command 8.9). u = 0.65: 46 or 234 mm depending on the phase it was switched on (section 4.3) |
| PPOC smoke training (2 workers, 3 updates, 192 s simulated, 2 episodes) | the loop, logging and checkpoints work. On `goal_left` the checkpoint gets to 0.35 m from the goal and ends coiled up, always on the 0.15 Hz option. After 3 updates this is the line-of-sight prior, **not** a trained brain |

Plots: `results/hrl_summary.png` (all of the above), `results/ilos_*.png`, `results/ppoc_*.png`.

**What this says.** The layers below the brain work: the spine makes the wave, the
self-sensing loop tracks it, and the snake crawls straight well (508 mm in 12 s with 2×
strips). Steering is the hard part. On this almost frictionless floor a steering bias
also changes the gait: switched on at the wrong moment, or even small (u = 0.53), it can
slow the snake sharply. The classical brain keeps making small corrections, so it
sometimes stalls itself (`band_L2`) and sometimes makes good progress before stalling
(`goal_left`). The phase gate helps (0.45 m vs 0.92 m from the goal). This is the case for
the learned brain: it sees the CPG phase and the body's curvature, so it can learn when
and how hard to steer, and when to change gait frequency. Whether it does is what the
long training run in section 7 has to show.

## 6. Numerics, and a correction to earlier numbers

The hierarchy uses the direct solver (SparseLDL) at dt = 2 ms. On the demo floor, 16 s:

| Solver, dt | Distance |
|---|---|
| LDL, 0.5 ms | 607 mm |
| LDL, 1 ms | 609 mm |
| LDL, 2 ms | 615 mm |
| LDL, 4 ms | 621 mm |
| LDL, 5 ms | diverges |
| CG (80 iterations), 0.5 ms: the earlier setting | 447 mm |

**The earlier demo figure of 447 mm in 16 s was too low.** The conjugate-gradient solver
stopped at its 80-iteration cap before converging, which acted like extra damping. The
converged answer is about 610 mm (about 235 mm per cycle, 0.10 body lengths per second).
`DEMO` in `../params.py` now uses LDL at 2 ms. The Rev C friction lock is not affected:
re-run with LDL at 0.25 ms, Rev C on its design floor still reaches only 0.46 per m
(0.47 before).

Speed: one SOFA process runs about 7× slower than real time here (2 cores). A 60 s task
takes about 7 minutes.

## 7. Training for real

Budget: PPOC on a 20-number observation typically needs 10⁵–10⁶ decisions. At 2 decisions
per simulated second and about 7 s of computing per simulated second, 10⁵ decisions are
about 100 core-hours. On an 8-core PC with 6 workers, that is roughly a day.

1. `python train.py --workers 6 --hours 12 --name ppoc` (Windows: `8_hrl_train.bat 6 12 ppoc`).
2. Watch `runs/ppoc/log.csv`: `success_rate` and `mean_return` should rise; the
   `opt_share_*` columns show which gait frequencies the brain is choosing.
3. Continue with `--resume runs/ppoc/latest.pt --name ppoc`.
4. Compare with ILOS: `python evaluate.py runs/ppoc/best.pt band_L2` against
   `python run_ilos.py band_L2`.

If that is too slow, the usual fixes are a coarser decision rate (`decision_dt = 1.0`),
shorter episodes, or pre-training in a faster reduced model and fine-tuning in SOFA.

## 8. Limits and next steps

* The 2× strip moment is an assumption; with Rev C's strips the brain cannot steer.
* The floor is the very low-friction demo floor. On Rev C's design floor nothing moves
  (`../GUIDE.md` section 6), whatever the brain does.
* Capacitive sensing is idealised (C = C₀λ², optional noise); real read-out electronics,
  leakage and temperature drift are not modelled.
* ILOS stalls before the goal and stalls itself on the straight task; a dead band on
  small heading errors and a slower gait option near the goal are obvious things to try.
* `band_L4` and `goal_right` are defined but were not run here (each run takes ~7 min).
* The phase gate was fixed from two open-loop runs; a sweep of gate phase against turn
  rate would set it properly.

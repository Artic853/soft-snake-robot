# The full SOFA model: the six realism items

![full model](full_model.png)

Rev D throughout:
- 40 film layers per strip at 450 V, films running the full body length;
- a scaled belly, μ_f 0.01 / η 10;
- a 0.25 Hz gait with Rev C's PI loop.

Runs use the direct solver at dt = 2 ms. Raw numbers are in `full/*.json`. Rerun one with
`python design/full_runs.py run <name>`; `... list` shows the names. Presets:
- `revd_film`: plain films.
- `revd_fiber`: films held in their height direction.
- `revd_full`: everything below together. Open it with `windows\w10_wsl_open_sofa_full.bat`.

---

## 1. The strips as their own film layer, with the electric stress inside it

**Model** (`mesh_build.py`, `snake_controller.film_forces`):
- Each strip is a layer of hexahedra t_a = 0.4 mm thick, bonded to the side face (it shares the
  face nodes). It has the film modulus E_a and its own density, so its stiffness and mass are
  physical, not assumed.
- The Maxwell stress acts inside each electroded film element. At its true field the pressure is
  p₀(λ_x λ_z)², taken from that element's own stretch, and it acts on the element's current
  thickness.
- No lever arm is assumed: the film sits where it is.
- The passive film between electrodes is the same layer with no stress.

**Check against beam theory** (`tests/calibrate_full.py check hex 10 3 3 <layers>`, log in
`tests/film_check.log`). A free 100 mm piece with the left strips held at a fixed voltage; the
strip curvature is divided by beam theory κ = M/EI. The body mesh factor is 0.502 for 121×3×3
hexahedra.

| Film | 10 layers, ¼ / full voltage | 40 layers, ¼ / full voltage |
|---|---|---|
| held in height | 0.95 / 0.97 | 0.88 / 0.90 |
| plain (grows along and up) | 0.55 / 0.61 | 0.52 / 0.62 |

The layer held in height agrees with beam theory to within 3–12 %. The 0.4 mm, 40-layer film is
a thin element on a coarse mesh, which explains the larger error there.

**The key finding is that plain films lose about 40 % of the bending.** A DEA film squeezed
through its thickness grows in *both* in-plane directions: along the body and up its height.
The design equation (blocked force N = p·b·t_a) assumes the film is held in both. Here the body
is 10× softer than the film, so it barely holds the film's height. The film then expands
upward freely, and its axial push drops to about p·b·t_a/2 (the table above shows 0.52–0.62 of
beam theory).

**Does Rev D's gain survive the extra stiffness? Only if the films are held in their height
direction.**

| Rev D strips | 16 s distance | Bend amplitude (command 8.9 1/m) | Roll |
|---|---|---|---|
| springs + face loads (REALISM.md) | 783 mm | 8.6 | 3.3° |
| **plain film layer** | **146 mm** | 5.9 | 4.1° |
| **film held in height** (fibres across the strip, or a height-wise prestretch) | **1307 mm** | 9.3 | 1.6° |

The solid film layer beats the spring model. It tracks the bend better and twists less (roll
1.6° vs 3.3°). This is not because the film widens the footprint: taking the film's bottom edge
off the floor still gives 1303 mm.

**Build rule:** hold each strip in its height direction. Either lay inextensible fibres
(e.g. polyester threads) across the strip, or prestretch the films ~2–3× in height before
laminating so they can only expand lengthwise.

## 2. Rubber material and mesh

**Model.** `body_model = "neohookean"` gives tetrahedra (6 per hexahedron, conforming Kuhn split)
with SOFA's `TetrahedronHyperelasticityFEMForceField`, Neo-Hookean, μ and λ from E and ν. The
mesh is set by `nx, ny, nz`.

**Bending convergence of the bare body** (factor = true EI ÷ mesh EI; 1 = no correction needed):

| Body mesh (cells per module, across × through) | Linear hexahedra | Linear tetrahedra | Neo-Hookean tetrahedra |
|---|---|---|---|
| 10, 3×3 | 0.502 | 0.213 | 0.218 |
| 20, 5×5 | 0.799 | 0.467 | 0.500 |
| 40, 5×5 | | | 0.582 |
| 20, 9×5 | | | 0.628 |

- Linear tetrahedra lock badly in bending at ν = 0.45. Even 9 nodes across the 4.5 mm width only
  recover 63 %. Hexahedra converge much faster.
- Every model therefore keeps a measured mesh factor (`MESH_FACTORS` in `params.py`). The
  bench fits in item 6 absorb what is left.

**Effect on crawling** (8 s runs):

| Model | Distance |
|---|---|
| linear hexahedra, 121×3×3 | 412 mm |
| linear hexahedra, 241×5×5 | 408 mm |
| Neo-Hookean tetrahedra, 121×3×3 | 357 mm |
| Neo-Hookean tetrahedra, 241×5×5 | 337 mm |

- Refining the hexahedral mesh changes the distance by 1 %.
- Refining the tetrahedral mesh changes it by 6 %.
- Neo-Hookean tetrahedra give 13–17 % less than hexahedra, but most of that is the element
  type, not the material. Linear tetrahedra lock in bending, and the mesh factor is fitted to
  a static load, not to dynamic ones.
- The strains are small: at 9 1/m the side faces stretch about 2 %. That is why the rubber
  law matters little once the mesh is calibrated.

**Damping.** Rayleigh stiffness damping in SOFA grows with frequency. It must therefore be
measured near the gait (the pluck test in item 6 rings at 0.5 Hz), not at a high frequency.
Over 0.012–0.048 s it hardly changes the result (4 mm; item 6).

## 3. Terrain through SOFA's own contact

**Model** (`obstacles.py`):
- Rocks (lumpy meshes) and posts are fixed triangle meshes.
- The snake's outer surface (triangles, edges, points) is mapped onto the FEM nodes.
- Collision uses SOFA's `CollisionPipeline` + `LocalMinDistance`, with
  `FrictionContactConstraint` solved by `FreeMotionAnimationLoop` + `GenericConstraintSolver`
  (Lagrangian contact with Coulomb friction μ 0.3; the snake's LDL factorisation gives the
  compliance).
- The floor keeps its own model. SOFA's friction is isotropic, and the belly's whole point is
  that it is not.
- Slopes tilt gravity.

| Terrain | 16 s |
|---|---|
| flat | 1307 mm |
| 5 rocks, 20–30 mm, beside and ahead | 1295 mm |
| 2° uphill, belly with μ_b = μ_f (wheel-like) | **slides back 1569 mm** |
| 5° uphill or downhill, same belly | skids tens of metres |
| 5° cross-slope | turns downhill and skis away (19 m) |
| scale belly μ_b = 5 μ_f, flat | 1313 mm |
| scale belly μ_b = 5 μ_f, 2° uphill | slides back 162 mm (89 mm with a 5× sharper friction law) |
| scale belly μ_b = 10 μ_f, 5° uphill | slides back 325 mm |

**Finding: a low-friction belly is a skate.** With μ_f = 0.01 it cannot hold on slopes
steeper than about 0.6°.
- Scales that grip backward (μ_b ≥ 5 μ_f) stop the free slide but do not yet make it climb.
- About half of the remaining slide-back is the friction law's regularisation, which lets
  any load creep.
- Climbing needs more thrust or a ratchet belly (μ_b ≫ μ_f, as in real snakes).

## 4. Electronics

**Model** (`SnakeController.driver`, `breakdown_check`):
- Each strip is a capacitor C (51 nF) with a leakage resistor (film resistivity ρ).
- It charges from the 450 V rail through a switch limited to I_drive. The converter can supply
  at most P_max.
- Actuation creeps: a fraction creep_beta builds up over creep_tau.
- Breakdown has two parts:
  - a Weibull strength per strip (weakest of 40 layers × 4.8 cm², scaled from 1 cm² samples);
  - field-accelerated ageing (mean life 100 h per strip at the rail, exponent 12).
- With self-clearing electrodes a breakdown burns away 5 % of the active area instead of
  shorting the strip.

| Driver / film | 16 s | Converter power |
|---|---|---|
| ideal | 1307 mm | 78 mW |
| 200 µA, 0.5 W, ρ 10¹² Ω·m, creep 10 % | 1309 mm | 82 mW |
| 100 µA, 0.25 W, ρ 10¹¹ Ω·m, creep 30 % | 1324 mm | 122 mW (40 mW is leakage) |
| good film (120 V/µm at 1 cm², Weibull m 12) | 1309 mm, no breakdown | ageing: 0.06 breakdowns per hour |
| weak film batch (95 V/µm, m 10), electrodes short | **120 mm, 4 strips dead** | |
| weak film batch, self-clearing electrodes | 1288 mm, 6 clearing events, none dead | |

**Findings.**
- At 0.25 Hz the driver's current and power limits are not the bottleneck. Leakage costs
  power, not motion.
- Breakdown statistics are the real electrical risk. With 40 layers × 4.8 cm² per strip, the
  weakest-link rule turns 120 V/µm samples into a 77 V/µm strip. The chance that one of the 24
  strips has a flaw below the 45 V/µm rail is:
  - 3.5 % for a good film (m 12);
  - 93 % for a 95 V/µm, m 10 batch.
- **Self-clearing electrodes (e.g. carbon-nanotube or thin metal) are essential**, or the rail
  must come down.

## 5. On-board parts

`payload` adds mass along a stretch of the body. The parts are drawn on the robot's back in
the SOFA window.
- HV converter (500 V, 0.5 W, 4.5 g) at the head;
- 24 HV switches + microcontroller (2 g);
- 1S LiPo 100 mAh (3 g) at the tail.

Total +9.5 g on 42 g (+23 %).

| | 16 s |
|---|---|
| no payload | 1307 mm |
| + 9.5 g on board | 1160 mm (−11 %) |

- The extra weight raises friction, so the lock ratio falls by the same 23 %.
- At ~85 mW the 0.37 Wh battery lasts about 2.5 h with a 60 %-efficient converter
  (electronics not counted).
- On-board power also removes the tether drag (2 mN cost 63 % of the distance in REALISM.md).

## 6. Parameters that are not measured yet

**Bench tests** (`ident/README.md`). There are six tests, a template CSV for each in
`ident/data/`, and `ident/fit_all.py`, which writes `ident/measured_params.json`. Use it with
`SNAKE_MEASURED=1`, or `windows\w11_wsl_fit_measurements.bat`. The two mechanical tests are fitted
with the same SOFA model on a virtual copy of the bench (a pluck test of a body sample floating
on brine, and a strip-bending test), so the fit also corrects whatever the mesh gets wrong.

**Check of the fitting** (`ident/make_synthetic.py`): measurements from a hidden robot, with noise.

| Value | True | Fitted |
|---|---|---|
| Es | 62 kPa | 61.9 kPa |
| rayleigh_k | 0.035 s | 0.0346 s |
| strip_gain | 0.80 | 0.797 |
| μ_f, μ_b/μ_f, η | 0.012, 1.6, 8 | 0.0119, 1.61, 8.04 |
| I_drive | 150 µA | 149.7 µA |
| film resistivity | 3.0e11 Ω·m | 3.0e11 Ω·m |
| τ, creep β, creep τ | 110 ms, 0.15, 15 s | 110 ms, 0.15, 14 s |
| Weibull m, E_bd0 | 10, 95 V/µm | 8.9, 101 V/µm (20 samples: test more) |

**Which to measure first** (`design/sensitivity.py`, 12 s runs, design value 843 mm):

![sensitivity](sensitivity.png)

| Rank | Parameter | Range tried | Distance | Why |
|---|---|---|---|---|
| 1 | film modulus E_a | 0.3–1 MPa | 3–843 mm | Below ~0.4 MPa the pull-in field (42 V/µm at 0.3 MPa) falls under the 45 V/µm rail and strips fail. Stiffer films bend less. |
| 2 | strip force vs design equation | ×0.7–1.1 | 146–905 mm | |
| 3 | sideways/forward friction η | 6–14 | 164–862 mm | |
| 4 | belly forward friction μ_f | 0.006–0.016 | 285 / 229 mm | Both directions hurt: with η fixed, a lower μ_f also lowers sideways grip. |
| 5 | body density | 1000–1250 kg/m³ | 910–769 mm | |
| 6 | actuator lag τ | 40–160 ms | 870–808 mm | |
| 7 | silicone damping | 0.012–0.048 s | 847–839 mm | |
| 8 | body modulus E_s | 35–70 kPa | 844–840 mm | The 40-layer film carries 86 % of the bending stiffness. |

Measure the **film modulus, the strip force and the belly's friction** first. The silicone
body's own modulus and damping barely matter for Rev D.

---

## Bottom line

With everything modelled:
- strips as a real film layer with the electric stress inside;
- calibrated mesh;
- SOFA contact for rocks;
- driver, leakage, creep and breakdown statistics;
- on-board parts.

**Rev D still works, but only as**:
1. 40-layer films **held in their height direction** and running the full body length. Plain
   films lose ~40 % of their bending and the robot stalls (146 mm).
2. **Self-clearing electrodes.** Otherwise one weak flaw shorts a strip; a weak batch loses 4
   strips in 16 s.
3. A **directional belly with η ≈ 10 and backward grip**. It still only crawls on the flat; it
   slides back on slopes of 2° or more.
4. A film modulus **above ~0.4 MPa**, or a lower rail, to stay clear of pull-in.

On a flat floor with everything on board it covers **1105 mm in 16 s**, about 1.8 body lengths.

The `revd_full` preset (scale belly, three rocks in its path, 0.2 mm bumps, everything) covers
**517 mm**:
- no strip failures;
- 83 mW;
- ageing would cause about 0.09 breakdowns per hour, each cleared by the electrodes.

## Still not modelled

- Fatigue and delamination of the laminate.
- Temperature.
- The belly's scale geometry (it is friction coefficients).
- Wear.
- Viscoelastic creep of the silicone body itself (only the strips' actuation creeps).
- The electrodes' own stiffness.
- The friction law is regularised: it creeps under a static load, which overstates sliding on
  slopes by up to 2×.

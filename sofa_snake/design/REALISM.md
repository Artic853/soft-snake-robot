# Making the SOFA model more like the real robot

> **Next step: `FULL_MODEL.md`.** There the strips become a real FEM film layer with the
> electric stress inside it, the body gets a Neo-Hookean option and a mesh study, rocks go
> through SOFA's own contact, and the driver gains power limits, leakage, creep and
> breakdown statistics. On-board parts and bench-test parameter fitting are added too.
> Held in their height direction, the films take Rev D to 1307 mm in 16 s. Plain films stall
> it at 146 mm.

![realism](realism.png)

Every run: the full 3-D SOFA model, 16 s, 0.25 Hz gait, direct solver (SparseLDL) at dt = 2 ms
(1 ms with pegs or plain silicone). Raw numbers: `realism/*.json` and `realism_table.txt`. Any
run can be repeated with `python design/realism_runs.py run <name>`; `... list` shows the names.

## What was added to the model

All of these are options in `params.py`. The defaults leave the old results unchanged.

| Option | What it models | How |
|---|---|---|
| `laminate="layered"` | The strips as real films bonded to the side faces | Bare silicone in the FEM, plus axial springs on the side-face nodes with the film's stiffness E_a·b·t_a. They are raised by (d/(W/2))² so the bending stiffness is right. Film mass is added (ρ 1100 kg/m³). |
| `film_span` | Where the film is | `"electroded"`: film only under each electrode, leaving 10 mm bare gaps. `"continuous"`: one film along the body, with only the electrodes patterned. |
| `I_drive` | A real high-voltage driver | Each strip charges and discharges at no more than dV/dt = I_drive / C. |
| `rough_amp`, `rough_wl` | A floor that is not flat | Six random plane waves (default wavelength 40 mm). Contact uses the local height and slope, so bumps push sideways. |
| `tether_N` | The wires to the power supply | A constant drag on the tail. |
| `pegs`, `k_peg`, `mu_peg` | Posts or stones to push off | Penalty contact with Coulomb friction on all side-face nodes. |

**Check of the layered strips** (`tests/realism_check.py`): floating body, every left strip at
full voltage, curvature measured inside the strips against beam theory κ = M/EI:

| Layers | Layered (new) | Smeared into the body (old) |
|---|---|---|
| 10 | 14.6 vs 13.6 1/m (×1.07) | 16.3 vs 13.6 1/m (×1.20) |
| 40 | 18.1 vs 19.0 1/m (×0.96) | 21.0 vs 19.0 1/m (×1.11) |

The layered model agrees with beam theory to within 7%. The old smeared model bent the body
11–20% too much. A dt = 1 ms rerun of the layered Rev C gives the same answer (126 mm against 124 mm).

## What changed (forward distance in 16 s; the body is 600 mm long)

**1. Rev C was over-predicted.** On the demo floor, the smeared strips gave 615 mm. Real films
give 124 mm, or 244 mm if the film runs continuously. The actuators are already at full voltage
about half the time, so the 10–20% of bending the old model invented made a large difference to
distance.

**2. The 10 mm gaps between electrodes act as hinges.** Where the film is cut to the electrode
length, the gaps are bare 4.5 mm silicone. Friction kinks the body there instead of letting the
wave pass. This matters most with thick films: Rev D with cut films crawls **44 mm**. With
continuous films it crawls **783 mm**.
**Build rule: laminate each side's films as one long sheet and pattern only the electrodes.**

**3. The old Rev D shortcut was wrong in both directions.**
- It multiplied the strip moment by 4 but ignored that 40 layers of film also make the body
  about 3× stiffer. The real curvature gain is only about 1.4×.
- Because of that, the softer PI gains chosen for the old Rev D (Kp 1, Ki 10) are not needed.
  Rev C's own gains (Kp 4, Ki 51) do better: 783 mm against 563 mm.
- The new `revd` preset therefore uses 40 layers, continuous films and Rev C's PI.

| | old Rev D (shortcut) | **new Rev D (as built)** |
|---|---|---|
| Strips | moment × 4, stiffness and mass ignored | 40 layers per side, continuous film, modelled as springs |
| Controller | PI Kp 1, Ki 10 | Rev C's PI, Kp 4.03, Ki 50.6 |
| Distance in 16 s (μ_f 0.01, η 10) | 531 mm | **783 mm** (286 mm per cycle at steady state) |
| Mass | 35.6 g | 42.0 g |
| Max roll / failed strips | 7.2° / 0 | 3.3° / 0 |
| Actuation power | 14 mW | **63 mW** (4× the film capacitance) |

**4. The environment** (new Rev D, one item at a time):

| Added | Distance | Comment |
|---|---|---|
| nothing | 783 mm | |
| HV driver limited to 200 µA per strip | 780 mm | A slow gait leaves plenty of time to charge 40 layers. |
| floor bumps of 0.2 mm (rms) | 514 mm | Slopes of ~3% push sideways with a third of the belly's sideways grip (μ_n 0.1). |
| floor bumps of 0.5 mm (rms) | 331 mm | Slopes of ~8%, close to the sideways grip; roll rises to 9.5°. |
| tether drag of 2 mN | 293 mm | Half the forward friction (μ_f·m·g = 4 mN). |
| 10 mm pegs every 60 mm | 268 mm | The body swings ±70 mm sideways and snags on the pegs. |
| **mild mix: 200 µA, 0.2 mm, 1 mN** (preset `revd_real`) | **338 mm** | 102 mm per cycle |
| harsh mix: 200 µA, 0.5 mm, 2 mN | 160 mm | |

- **Tether:** the snake pushes with only a few mN, so it must be light, hung from above, or
  replaced by an on-board HV converter.
- **Pegs:** a fixed serpenoid wave does not exploit them. Using pegs needs contact-aware wave
  shaping, which is the job of the four-layer controller (`hrl/`).

**5. A plain silicone belly still does not work.** With μ 0.3 and η 3, even the new Rev D bends to
only 2.6 1/m (the command is 8.9) and moves −1 mm. Among pegs it is pushed back 13 mm. The scaled
belly, or passive wheels, is not optional.

## Bottom line

With the strips, driver, floor and tether modelled as they would be built, the design that
crawls is the **new Rev D**:
- 40 × 10 µm films at 450 V, laminated as one continuous sheet per side with patterned
  electrodes;
- a directional belly (μ_f 0.01, η 10);
- a 0.25 Hz gait with Rev C's PI loop.

On a flat floor it covers 783 mm in 16 s, about 1.3 body lengths. With a realistic driver,
floor and tether it covers 160–340 mm. Rev C as designed (10 layers, plain belly) does not crawl.

## Still not modelled

- Film delamination and fatigue.
- Leakage current and dielectric breakdown statistics. The pull-in check is deterministic.
- Electrode stiffness.
- Temperature.
- The belly scales' geometry (they are represented by friction coefficients).
- Wear.

## Seeing it in SOFA

- `windows\w8_wsl_open_sofa_revd.bat`: the new Rev D on a flat floor.
- `windows\w9_wsl_open_sofa_real.bat`: the `revd_real` preset (bumpy floor, tether,
  current-limited driver). The physics is identical to the numbers above. The floor bumps are
  too small to see at this zoom.

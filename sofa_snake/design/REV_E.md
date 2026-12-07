# Rev E: heavier, fully equipped, faster

> **Update (`IMPROVED.md`).** The belly now uses a stick-slip friction law that really holds
> (the smooth law below let the body creep). The `reve` preset was re-tuned for it (bend
> command 12 1/m, head hold −4 with a rate term). It cruises at **about 125 mm/s** over a 40 s
> run in all three simulators, SOFA, PyElastica and Py-DiSMech (108 / 117 / 119 mm/s in the
> 12 s window, which still includes speeding up), with the camera swinging ±49°. Two new
> presets: `reve_steady` (±39°, −10 % speed) and `reve75` (75-layer films, +3.2 g: 132 mm/s over 40 s in
> SOFA, 124 in PyElastica, and it keeps crawling if the strips turn out 20 % weaker than modelled,
> which the 60-layer design does not). The numbers below are from the smooth-friction runs and
> are kept for the record.

![Rev E](reve.png)

**Rev E carries 81 g (Rev D: 51.5 g) and crawls at 122 mm/s (Rev D: 83 mm/s), +47 %,
with its camera held steady.** All numbers are SOFA full-model runs (`full_runs.py`
machinery, `design/reve.py`), 12 s, speed after the first gait cycle. Open it with
`windows\w12_wsl_open_sofa_reve.bat`, preset `reve`.

## Added weight: all three kinds

| | Rev D (`revd_full`) | **Rev E (`reve`)** |
|---|---|---|
| Body | 12 × 4.5 mm silicone | **16 × 4.5 mm** (33 % taller strips, 47.5 g of silicone) |
| Strip films | 40 layers, continuous, held in height (8.4 g) | **60 layers** (12.6 g) |
| Camera head: camera + IMU + MCU/radio | none | **5.0 g** |
| HV converter, 500 V, 0.5 W | 4.5 g | 4.5 g |
| HV switching | 2 g, one board | **12 boards of 0.35 g**, one per module, so only a 3-wire bus runs along the body (1.2 g) |
| Battery, 1S LiPo | 100 mAh, 3 g | **200 mAh, 5.5 g** |
| Belly | scales, η 10, μ_b = 5 μ_f | scales, **η 15** |
| **Total** | **51.5 g** | **80.6 g** |

Every part's mass sits where it would be on the robot (`payload` in `params.py`). Everything
else from `FULL_MODEL.md` stays switched on:
- films as their own FEM layer;
- the driver at 200 µA and 0.5 W, with leakage and creep;
- breakdown with self-clearing electrodes;
- 0.2 mm floor bumps.

## Making it faster under the weight

1. **The extra weight alone stalls it.** With Rev D's strips and gait the 76 g body crawls at only
   33 mm/s. The 40-layer strips can no longer reach the commanded bend (7.8 of 8.9 1/m), and
   a faster gait makes it worse (17–26 mm/s at 0.5–0.7 Hz).
2. **More layers bring the bend back.** 60 layers reach 89 mm/s. 80 layers are worse
   (77 mm/s): the films then make up most of the stiffness and add weight faster than force.
3. **Tuning the gait for the stronger strips:**
   - 0.30 Hz is the best frequency. Faster than that, the body slips more per cycle than
     it gains in cycles.
   - A bend command of 11 1/m (from 9) gives 109 mm/s. 12 1/m saturates the strips (101 mm/s).
4. **More sideways grip from the belly** (η 15 instead of 10) gives **122 mm/s**.
5. **Power: 193–207 mW** (Rev D: 81 mW). The 200 mAh battery gives about 1.4 h through a
   60 %-efficient converter.

## Physics details that decide the build

**The electronics must be on flex PCB.** An FR4 board glued on top is ~20× stiffer in
sideways bending than the whole body. In the model it is a stiff truss locking the top face
under it; the silicone below can still shear.

| Electronics mount | Speed |
|---|---|
| all on flex PCB | **109 mm/s** |
| rigid 30 mm boards over the strips + rigid head pod and battery | 5 mm/s |
| rigid 10 mm boards only over the joints + rigid pods | 16 mm/s |
| only the head pod (converter + camera, 90 mm) and the battery (60 mm) rigid | 16 mm/s |

Even rigid pods at the two ends stall it: they lock the first two and last module.
- **Rule:** flex PCB everywhere. Any rigid part (battery cell, camera module) goes in a pod
  joined to the body by a compliant neck, outside the 12 active modules.
- The `rigid` flag on any `payload` item tests other layouts.

**Holding the camera steady.** On a serpentine body the head swings ±65° every cycle. That is
useless for a camera. Rev E uses its head IMU the way real snakes use their neck. The head
yaw is compared with the course (the yaw averaged over two cycles), and the first module bends
against the difference (`head_stab`, `SnakeController.stabilise_head`).

| IMU gain | Head swing | Speed |
|---|---|---|
| off | ±65° | 122 mm/s |
| **−8 (Rev E)** | **±39°** | **122 mm/s** |
| −25 | ±22° | 92 mm/s |

Gain −8 is free. Stronger holding costs speed: the first module is then no longer
pushing.

**New look in SOFA** (display only, mapped onto the FEM):
- rounded body with a tapered nose and tail;
- dark camera nose with a lens, and a status LED that blinks green, or red once a strip has
  died;
- the film's fibres across each strip and translucent passive film over the joints;
- dark rings at the module joints and belly scales;
- the green switch boards with their chips, the copper bus, and the gold battery on the back.

## The same robot in PyElastica and Py-DiSMech

`rodsim/` runs these designs as a slender rod in two rod simulators. Both use the same
stiffness, masses, strip moment, controller and belly friction, all taken from `params.py`.
See `rodsim/README.md` and `rodsim/three_simulators.png`.

![three simulators](../../rodsim/three_simulators.png)

| Design (12 s runs, mm/s) | SOFA, 3-D FEM | PyElastica, Cosserat rod | Py-DiSMech, discrete elastic rod |
|---|---|---|---|
| Rev D (51.5 g) | 83 | 72 | 83 |
| Rev E heavier, Rev D's strips and gait (76 g) | 33 | 13 | 72 |
| **Rev E tuned (81 g)** | **123** | **82** | **109** |
| Rev E tuned, belly η 10 | 109 | 58 | 59 |
| Rev E tuned, η 10, rigid boards | 5 | 2 | 2 |
| Computer time for 12 s of motion | 200 s | 26 s | 68 s |

**All three agree on the decisions:**
- tuned Rev E is the fastest design, and it is faster than Rev D;
- rigid boards stall it;
- the grippier belly (η 15) helps.

**They disagree on absolute speed**, most of all for the heavy body with Rev D's weak strips,
which sits right at the edge of locking up. A rod has no width: it cannot roll, its whole
weight rests on one line, and the strips act as an ideal moment instead of a film on the side
face. Py-DiSMech is closest to SOFA (within 0–20 % except that case) and about 3× faster.
PyElastica runs 7× faster than SOFA and is the most conservative.

**Use them together:**
- Py-DiSMech or PyElastica for quick sweeps and learning (gym-style loops);
- SOFA to check a design in 3-D, with the films, roll, rocks and electronics;
- bench measurements (`ident/`) to tell which one the real robot follows.

## Still not modelled

Everything listed in `FULL_MODEL.md`, plus:
- the camera's own image (only the head's direction is tracked);
- the flex PCB's own small stiffness;
- the pods-on-necks layout recommended above.

# Making the snake crawl better: SOFA design study (Rev C → Rev D)

All runs: full 3-D SOFA model, 16 s (Rev D also 32 s), direct solver at dt = 2 ms,
anisotropy η = 10, 0.25 Hz gait. Raw numbers: `all_runs_16s.jsonl`; figure: `design_study.png`;
rerun any point with `python design/study.py run <M> <mu_f> <eta> [freq] [T]`
(`STUDY_KP=1 STUDY_KI=10` for the softer PI loop).

## Why Rev C stalls on a real floor

The body only slides sideways when the strips' bending moment beats sideways friction,
roughly **k²M > μ_n m′g** (lock ratio ≥ ~1). Both sides scale with the body's size, so a
bigger, smaller, wider or taller body does not help. The levers are:

1. **Stronger strips** (more film layers at the same 450 V): raises M.
2. **A belly that slides forward but grips sideways** (directional scales or small passive
   wheels): keeps μ_f low while η stays high.
3. **A slow gait** the soft body can follow (0.25 Hz; the body's bending modes are 0.13–1.2 Hz).
4. **A controller matched to the stronger strips.**

## Results (distance in 16 s)

| Strips | μ_f 0.003 (demo floor) | μ_f 0.01 (3× sideways grip) | μ_f 0.03 (10×) |
|---|---|---|---|
| ×1 (Rev C) | 615 mm | 28 mm | 4 mm |
| ×2 | 189 mm | 257 mm | 11 mm |
| ×4, Rev C PI gains | 248 mm | 377 mm | 44 mm |
| **×4, softer PI (Kp 1, Ki 10) = Rev D** | — | **531 mm** (1009 mm in 32 s) | — |
| ×10 | — | 380 mm | rolls over, 21 strips fail |

Other findings:
* **Feedback is essential.** Feedforward alone bends the body only 1.3 per m (command 8.9):
  friction absorbs the open-loop moment.
* **Stronger strips need softer gains.** With Rev C's PI (Kp 4, Ki 50.6) the ×2 and ×4
  strips overshoot to 2–4× the commanded bending and stick-slip; Kp 1, Ki 10 is the best
  of the four settings tried (Ki 2–3 is too slow: 43–67 mm).
* **η matters as much as μ_f.** Rev C strips on μ_f 0.01 with η 3 have the same lock ratio as
  on the demo floor but move only 28 mm: low sideways grip wastes the wave.
* **There is a ceiling.** ×10 strips on μ_f 0.03 tip the 4.5 × 12 mm body over (W/H = 0.375):
  beyond ×4, a wider, flatter belly is needed as well.

## Rev D, first version (now preset `revd_old`)

> **Superseded — see `REALISM.md`.** With the films modelled as they would be built, this
> version's shortcut (moment × 4, stiffness ignored) turns out to be wrong in both
> directions: 40 layers make the body ~3× stiffer, so bending only grows ~1.4×, which also
> means Rev C's PI gains are right after all; and the films must run continuously along the
> body. The current `revd` preset (40-layer continuous films, Rev C's PI) crawls **783 mm in
> 16 s** on the same floor.

| | Rev C | **Rev D** |
|---|---|---|
| Strip | 10 layers × 10 µm, 450 V | **40 layers** × 10 µm (0.4 mm per side), 450 V |
| Belly | plain silicone | **directional scales / passive wheels**: μ_f 0.01, μ_n 0.1 |
| Gait | 1.0 Hz | **0.25 Hz** |
| Controller | PI Kp 4.03, Ki 50.6 | **PI Kp 1, Ki 10** |
| On the μ_f 0.01 / η 10 floor | 28 mm in 16 s | **1009 mm in 32 s** (138 mm/cycle, 0.057 BL/s) |
| Max roll / failed strips | 1.8° / 0 | 7.6° / 0 |
| Actuation power | 16 mW | 14 mW |

**Limits of this result.** `moment_scale = 4` multiplies the strip moment only: the extra
stiffness and mass of 0.4 mm of film per side are not modelled (they would reduce bending
somewhat). The scaled belly is represented by friction coefficients, not geometry. Rev D
still does not crawl on μ_f 0.03 / η 10, which is closer to plain silicone on a smooth
floor; that needs a flatter body plus even stronger actuation, or wheels.

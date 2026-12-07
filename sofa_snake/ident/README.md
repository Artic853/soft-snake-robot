# Measuring the parameters (item 6)

Friction, damping, strip force and the electrical values in `params.py` come from the
literature and the design equations. Six bench tests replace them with measured values.

1. Do the tests. You only need the ones you can; each is optional.
2. Put the CSVs in `ident/data/`. Templates with the column names are already there.
3. Run `python ident/fit_all.py`. It writes `ident/measured_params.json`.
4. Run the model with `SNAKE_MEASURED=1` set. Every preset then uses the measured values
   (`bash wsl/run.sh sofa_measured`, or `windows\w11_wsl_fit_measurements.bat`, does both steps).

The two mechanical fits run the same SOFA model as the snake on a virtual copy of the bench,
with the same mesh, the same mesh factor and the same damping law. The fitted values
therefore also absorb whatever the mesh gets wrong. This calibrates the model, not just a
material. The direct fits (friction, driver, breakdown, lag) are plain arithmetic.

| File | Test | Gives |
|---|---|---|
| `ringdown.csv` | **Pluck test.** Cast a bar of the body silicone (4.5 × 12 mm section) and clamp one end so 100 mm sticks out. Float it on saturated brine (density 1.2), lying on its 12 mm side, so it can swing sideways with no gravity in the way. Hold the tip 5 mm to the side, let go, and film it from above for 12 s. It rings at about 0.5 Hz, close to the gait. Damping in the model grows with frequency, so it must be measured near the gait frequency. A gravity sag test does not work: this body sags almost its own length sideways. | `Es` from the ring frequency; `rayleigh_k` from the decay |
| `strip.csv` | **Strip bending.** On a 100 mm, two-module piece built like the robot (films, electrodes), lay it on a water bath or hang it on threads so it floats. Hold the left strips at 3 voltages and photograph the bend to read the curvature. | `strip_gain` (real strip moment ÷ design equation) |
| `friction.csv` | **Drag tests.** Pull the robot, or a body section with its belly, along the target floor with a force gauge at a slow constant speed. Do this forward, backward and sideways, with 1–3× its weight in added load. | `mu_f`, `mu_b_ratio`, `eta` |
| `driver.csv` | **Driver step.** Log a strip's voltage with an HV probe while the driver charges it (`charge`). Then disconnect the driver and log the open-circuit decay (`decay`). | `I_drive`, `rho_leak` |
| `breakdown.csv` | **Breakdown.** Ramp single-layer 1 cm² film samples to breakdown and record the breakdown field in V/µm. Use at least 10 samples. | `E_bd0`, `weibull_m` (Weibull fit, scaled to 1 cm²) |
| `dea_lag.csv` | **Step response.** Apply a voltage step to a strip and record its curvature for 60 s. | `tau` (fast lag), `creep_beta`, `creep_tau` |

**Check of the fitting itself.** `python ident/make_synthetic.py` builds a full set of
"measurements" from a hidden robot whose values differ from the design by typical first-build
amounts (`ident/synthetic/truth.json`). Running `python ident/fit_all.py ident/synthetic`
recovers them. The comparison is in `FULL_MODEL.md`.

**Which tests matter most?** The sensitivity study (`design/sensitivity.py`, `FULL_MODEL.md`)
ranks the parameters by how much they change the distance crawled. Do those tests first.

**For Rev E (IMPROVED.md 7.5): `strip.csv` and `friction.csv` first.** Rev E sits about 20 %
above a cliff: strips 20 % weaker than the design equation, or a belly 20 % grippier forward,
and it nearly stops (116 → 17 and → 85 mm/s). The other inputs move the speed by 2 % or less.
Both tests need only a 100 mm two-module piece, the HV supply and a force gauge. If
`strip_gain` comes out below about 0.9, build the 75-layer version (`reve75`).

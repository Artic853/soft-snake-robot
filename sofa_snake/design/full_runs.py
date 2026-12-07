"""
The full model, one item at a time (FULL_MODEL.md).

    python design/full_runs.py run <name> [T]     one configuration -> design/full/<name>.json
    python design/full_runs.py list
    python design/full_runs.py table

Rev D (40 layers, continuous film, scaled belly mu_f 0.01 / eta 10, 0.25 Hz, Rev C PI),
direct solver at dt = 2 ms unless stated.
"""
import os, sys, json, time, dataclasses
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import numpy as np

OUT = os.path.join(HERE, "full"); os.makedirs(OUT, exist_ok=True)

FILM = dict(laminate="film", film_span="continuous")
FIBER = dict(FILM, film_biaxial=False)          # film held in its height direction (fibres / prestretch)
# a realistic on-board set: HV converter + switches at the head, battery at the tail
PAYLOAD = ((0.000, 0.050, 0.0045, "HV converter 500 V 0.5 W"),
           (0.050, 0.100, 0.0020, "24 HV switches + MCU"),
           (0.550, 0.600, 0.0030, "1S LiPo 100 mAh"))
DRIVER = dict(I_drive=200e-6, P_max=0.5, rho_leak=1e12, creep_beta=0.1, creep_tau=10.0)
DRIVER_POOR = dict(I_drive=100e-6, P_max=0.25, rho_leak=1e11, creep_beta=0.3, creep_tau=10.0)
ROCKS = ((0.30, 0.040, 0.012, 0.010, 1), (0.12, -0.045, 0.015, 0.012, 2), (-0.06, 0.010, 0.010, 0.008, 3),
         (-0.20, -0.035, 0.014, 0.010, 4), (-0.30, 0.045, 0.012, 0.009, 5))
ENV = dict(rough_amp=0.2e-3, tether_N=0.0)       # on-board power: no tether

CONFIGS = {
    # item 1: the strips
    "springs":            dict(),                                  # REALISM.md model (film = springs + face loads)
    "film_biaxial":       dict(FILM),
    "film_fiber":         dict(FIBER),
    "fiber_no_film_floor": dict(FIBER, film_ground=False),        # diagnostic: film edge off the floor
    # item 2: material and mesh
    "fiber_neo_coarse":   dict(FIBER, body_model="neohookean"),
    "fiber_neo_fine":     dict(FIBER, body_model="neohookean", nx=241, ny=5, nz=5),
    "fiber_hex_fine":     dict(FIBER, nx=241, ny=5, nz=5),
    # item 3: terrain through SOFA's contact
    "fiber_rocks":        dict(FIBER, rocks=ROCKS),
    "fiber_slope2":       dict(FIBER, slope_deg=2.0),
    "fiber_slope5":       dict(FIBER, slope_deg=5.0),
    "fiber_down5":        dict(FIBER, slope_deg=-5.0),
    "fiber_cross5":       dict(FIBER, cross_slope_deg=5.0),
    # a scale belly that also grips backward (mu_b = 5 mu_f), like a real snake's scales
    "scales_flat":        dict(FIBER, mu_b_ratio=5.0),
    "scales_slope2":      dict(FIBER, mu_b_ratio=5.0, slope_deg=2.0),
    "scales_slope5":      dict(FIBER, mu_b_ratio=10.0, slope_deg=5.0),
    "scales_cross5":      dict(FIBER, mu_b_ratio=5.0, cross_slope_deg=5.0),
    # friction check: the regularised friction (v_eps) cannot hold a static load, it creeps;
    # a 5x sharper friction law shows how much of the slide-back is that artefact
    "scales_slope2_sharp": dict(FIBER, mu_b_ratio=5.0, slope_deg=2.0, v_eps=0.002, dt=1e-3),
    # item 4: electronics
    "fiber_driver":       dict(FIBER, **DRIVER),
    "fiber_driver_poor":  dict(FIBER, **DRIVER_POOR),
    "fiber_breakdown":    dict(FIBER, **DRIVER, breakdown=True),
    "fiber_breakdown_sc": dict(FIBER, **DRIVER, breakdown=True, self_clearing=True),
    # a weaker film batch (95 V/um at 1 cm^2, Weibull m 10): most strips have a flaw below the rail field
    "weakfilm":           dict(FIBER, **DRIVER, breakdown=True, E_bd0=95e6, weibull_m=10.0),
    "weakfilm_sc":        dict(FIBER, **DRIVER, breakdown=True, E_bd0=95e6, weibull_m=10.0, self_clearing=True),
    # item 5: on-board parts
    "fiber_payload":      dict(FIBER, payload=PAYLOAD),
    # everything together
    "fiber_all":          dict(FIBER, **DRIVER, breakdown=True, self_clearing=True, payload=PAYLOAD, **ENV),
    "fiber_all_rocks":    dict(FIBER, **DRIVER, breakdown=True, self_clearing=True, payload=PAYLOAD, **ENV, rocks=ROCKS),
    "biaxial_all":        dict(FILM, **DRIVER, breakdown=True, self_clearing=True, payload=PAYLOAD, **ENV),
}


def params_for(name, extra=None):
    from params import REV_D, PRESETS
    if name in PRESETS:                       # a preset by name, e.g. revd_full (the GUI scene)
        return dataclasses.replace(PRESETS[name], **(extra or {}))
    kw = dict(CONFIGS[name]); kw.update(extra or {})
    return dataclasses.replace(REV_D, **kw)


def run(name, T=16.0, extra=None, out=OUT, tag=None):
    import Sofa, Sofa.Simulation
    from snake_scene import build
    from run_headless import summary
    p = params_for(name, extra)
    root = Sofa.Core.Node("root"); ctrl = build(root, p, visual=False); Sofa.Simulation.init(root)
    t0 = time.time()
    for i in range(int(round(T / p.dt))):
        Sofa.Simulation.animate(root, p.dt)
    r = ctrl.results(); s = summary(p, r)
    yaw = np.unwrap(np.asarray(r["head_yaw"])); tt = np.asarray(r["t"])
    st = tt >= min(1.0 / p.freq, 0.5 * T)
    if st.sum() > 3:                       # swing of the camera about the snake's slowly drifting course
        fit = np.polyfit(tt[st], yaw[st], 1)
        ys = yaw[st] - np.polyval(fit, tt[st])
        head_sway = float(np.degrees(0.5 * (ys.max() - ys.min())))
        turn_rate = float(np.degrees(fit[0]))            # course turn rate [deg/s] (steering)
    else:
        head_sway, turn_rate = 0.0, 0.0
    travel = float(np.hypot(r["cx"][-1] - r["cx"][0], r["cy"][-1] - r["cy"][0]))
    res = dict(name=tag or name, T=T, travel_mm=travel * 1e3, dx_mm=float(r["cx"][0] - r["cx"][-1]) * 1e3,
               advance_mm_cycle=s["advance"] * 1e3, amp=s["amp"], cmd=p.alpha * p.sinc,
               roll_deg=s["roll"], failed=int(r["failed"]), bd_events=int(r.get("bd_events", 0)), bd_per_hour=float(r.get("bd_expected_per_hour", 0.0)),
               power_mW=float(ctrl.energy / T * 1e3), mass_g=p.total_mass * 1e3, head_sway_deg=head_sway, turn_rate_deg_s=turn_rate, wall_s=time.time() - t0,
               config={k: (str(v) if isinstance(v, tuple) else v) for k, v in (CONFIGS.get(name, {"preset": name}) | (extra or {})).items()})
    json.dump(res, open(os.path.join(out, (tag or name) + ".json"), "w"), indent=1)
    np.savez_compressed(os.path.join(out, (tag or name) + ".npz"), cx=r["cx"], cy=r["cy"], t=r["t"])
    print(json.dumps({k: v for k, v in res.items() if k != "config"}), flush=True)
    return res


def table(out=OUT):
    for f in sorted(os.listdir(out)):
        if f.endswith(".json"):
            r = json.load(open(os.path.join(out, f)))
            print(f"{r['name']:22s} travel {r['travel_mm']:6.0f} mm  fwd {r['dx_mm']:6.0f}  amp {r['amp']:5.1f}  roll {r['roll_deg']:5.1f}  "
                  f"failed {r['failed']:2d}  bd {r.get('bd_events',0):3d}  mass {r['mass_g']:4.1f} g  power {r['power_mW']:6.1f} mW  wall {r['wall_s']:5.0f} s")


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 16.0)
    elif sys.argv[1] == "list":
        print("\n".join(CONFIGS))
    else:
        table()

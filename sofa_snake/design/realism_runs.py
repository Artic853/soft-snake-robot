"""
How much does each piece of realism change the answer?  (REALISM.md)

    python design/realism_runs.py run <name>     one configuration -> design/realism/<name>.json
    python design/realism_runs.py list
    python design/realism_runs.py table

All runs: 16 s, direct solver, dt = 2 ms, 0.25 Hz gait.
"""
import os, sys, json, time, dataclasses
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import numpy as np

OUT = os.path.join(HERE, "realism"); os.makedirs(OUT, exist_ok=True)

BASE = dict(freq=0.25, dt=2e-3, v_eps=0.010, linear_solver="ldl")
DEMO_FLOOR = dict(mu_f=0.003, eta=10.0)
SCALED_FLOOR = dict(mu_f=0.01, eta=10.0)          # Rev D's directional belly
DESIGN_FLOOR = dict(mu_f=0.30, eta=3.0)           # Rev C's design floor (plain silicone)
REVD_OLD = dict(moment_scale=4.0, Kp=1.0, Ki=10.0, Kaw=50.0)
REVD_REAL = dict(n_layers=40, laminate="layered", Kp=1.0, Ki=10.0, Kaw=50.0)
REAL_ENV = dict(I_drive=200e-6, rough_amp=0.5e-3, tether_N=0.002)
# a staggered field of 10 mm posts, 60 mm apart, in front of the snake (head starts at x = 0)
PEGS = tuple((x0 + (0.03 if (k % 2) else 0.0), y0, 0.005)
             for k, x0 in enumerate(np.arange(-0.60, 0.70, 0.06)) for y0 in (-0.06, 0.0, 0.06)
             if not (0.0 <= x0 <= 0.62 and abs(y0) < 1e-9))   # keep the line the body starts on clear

REVD_FINAL = dict(n_layers=40, laminate="layered", film_span="continuous")    # Rev D as it would be built

CONFIGS = {
    # --- the strip model
    "revc_demo_homog":       dict(**DEMO_FLOOR),
    "revc_demo_layered":     dict(**DEMO_FLOOR, laminate="layered"),
    "revc_demo_layered_dt1": dict(**DEMO_FLOOR, laminate="layered", dt=1e-3),      # time-step check
    "revc_demo_layered_cont": dict(**DEMO_FLOOR, laminate="layered", film_span="continuous"),
    "revd_real_scaled_cont": dict(**SCALED_FLOOR, **REVD_REAL, film_span="continuous"),
    "revd_real_cont_pi":     dict(**SCALED_FLOOR, n_layers=40, laminate="layered", film_span="continuous"),  # Rev C's PI gains
    "revd_real_cont_all":    dict(**SCALED_FLOOR, **REVD_REAL, film_span="continuous", **REAL_ENV),
    "revdF_driver":          dict(**SCALED_FLOOR, **REVD_FINAL, I_drive=200e-6),
    "revdF_rough02":         dict(**SCALED_FLOOR, **REVD_FINAL, rough_amp=0.2e-3),
    "revdF_rough":           dict(**SCALED_FLOOR, **REVD_FINAL, rough_amp=0.5e-3),
    "revdF_tether":          dict(**SCALED_FLOOR, **REVD_FINAL, tether_N=0.002),
    "revdF_all":             dict(**SCALED_FLOOR, **REVD_FINAL, **REAL_ENV),
    "revdF_all_mild":        dict(**SCALED_FLOOR, **REVD_FINAL, I_drive=200e-6, rough_amp=0.2e-3, tether_N=0.001),
    "revdF_pegs":            dict(**SCALED_FLOOR, **REVD_FINAL, dt=1e-3, pegs=PEGS),
    "revd_old_scaled":      dict(**SCALED_FLOOR, **REVD_OLD),
    "revd_real_scaled":      dict(**SCALED_FLOOR, **REVD_REAL),
    # --- the environment, one item at a time, on Rev D (real strips)
    "revd_real_driver":      dict(**SCALED_FLOOR, **REVD_REAL, I_drive=200e-6),
    "revd_real_rough":       dict(**SCALED_FLOOR, **REVD_REAL, rough_amp=0.5e-3),
    "revd_real_tether":      dict(**SCALED_FLOOR, **REVD_REAL, tether_N=0.002),
    "revd_real_all":         dict(**SCALED_FLOOR, **REVD_REAL, **REAL_ENV),
    "revc_demo_layered_all": dict(**DEMO_FLOOR, laminate="layered", **REAL_ENV),
    # --- pegs on the plain-silicone floor
    "revc_design_floor":     dict(**DESIGN_FLOOR, laminate="layered", dt=1e-3),
    "revc_design_pegs":      dict(**DESIGN_FLOOR, laminate="layered", dt=1e-3, pegs=PEGS),
    "revd_cont_design_floor": dict(**DESIGN_FLOOR, **REVD_REAL, film_span="continuous", dt=1e-3),
    "revd_cont_design_pegs": dict(**DESIGN_FLOOR, **REVD_REAL, film_span="continuous", dt=1e-3, pegs=PEGS),
    "revd_design_pegs":      dict(**DESIGN_FLOOR, **REVD_REAL, dt=1e-3, pegs=PEGS),
}


def run(name, T=16.0):
    import Sofa, Sofa.Simulation
    from params import REV_C
    from snake_scene import build
    from run_headless import summary
    kw = dict(BASE); kw.update(CONFIGS[name])
    p = dataclasses.replace(REV_C, **kw)
    root = Sofa.Core.Node("root"); ctrl = build(root, p, visual=False); Sofa.Simulation.init(root)
    t0 = time.time(); peg = []
    for i in range(int(round(T / p.dt))):
        Sofa.Simulation.animate(root, p.dt)
        if p.pegs and i % 50 == 0:
            peg.append(ctrl.peg_force)
    r = ctrl.results(); s = summary(p, r)
    travel = float(np.hypot(r["cx"][-1] - r["cx"][0], r["cy"][-1] - r["cy"][0]))
    out = dict(name=name, travel_mm=travel * 1e3, dx_mm=float(r["cx"][0] - r["cx"][-1]) * 1e3,
               advance_mm_cycle=s["advance"] * 1e3, amp=s["amp"], cmd=p.alpha * p.sinc,
               roll_deg=s["roll"], failed=int(r["failed"]), power_mW=s["power"] * 1e3,
               mass_g=p.total_mass * 1e3, EI=p.EI, peg_force_mean_mN=float(np.mean(peg)) * 1e3 if peg else 0.0,
               wall_s=time.time() - t0, config={k: (list(v) if isinstance(v, tuple) else v) for k, v in CONFIGS[name].items() if k != "pegs"},
               n_pegs=len(p.pegs))
    json.dump(out, open(os.path.join(OUT, name + ".json"), "w"), indent=1)
    np.savez_compressed(os.path.join(OUT, name + ".npz"), cx=r["cx"], cy=r["cy"], t=r["t"])
    print(json.dumps({k: v for k, v in out.items() if k != "config"}), flush=True)


def table():
    for n in CONFIGS:
        f = os.path.join(OUT, n + ".json")
        if os.path.exists(f):
            r = json.load(open(f))
            print(f"{n:24s} travel {r['travel_mm']:6.0f} mm  forward {r['dx_mm']:6.0f} mm  amp {r['amp']:5.1f}  "
                  f"roll {r['roll_deg']:5.1f}  failed {r['failed']:2d}  mass {r['mass_g']:4.1f} g  power {r['power_mW']:5.1f} mW")


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2], float(sys.argv[3]) if len(sys.argv) > 3 else 16.0)
    elif sys.argv[1] == "list":
        print("\n".join(CONFIGS))
    else:
        table()

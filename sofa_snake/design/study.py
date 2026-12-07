"""
Design study: what has to change for the snake to crawl on more realistic floors?

Physics shortcut (GUIDE.md 6.1): the body slides sideways only if the strips' bending
moment beats sideways friction, roughly  k^2 M > mu_n m' g.  M grows with the active film
thickness (layers) and the field; m' and the friction grow with the body, so making the body
bigger or smaller does not help.  The levers are:  stronger strips (more layers), a belly
that slides forward easily but grips sideways (directional scales or passive wheels: low
mu_f, high eta), and a slow gait the soft body can follow.

    python design/study.py run <M> <mu_f> <eta> [freq] [T]     one SOFA run -> design/runs/*.json
    python design/study.py table                               summary of all runs

Each run: 16 s by default, direct solver at dt = 2 ms (1 ms when mu_n > 0.3).
"""
import os, sys, json, time, dataclasses
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
import numpy as np

OUT = os.path.join(HERE, "runs"); os.makedirs(OUT, exist_ok=True)


def run(M, mu, eta, freq=0.25, T=16.0):
    import Sofa, Sofa.Simulation
    from params import REV_C
    from snake_scene import build
    from run_headless import summary
    mu_n = mu * eta
    dt = 2e-3 if mu_n <= 0.3 else 1e-3
    p = dataclasses.replace(REV_C, mu_f=mu, eta=eta, freq=freq, dt=dt, v_eps=0.010,
                            linear_solver="ldl", moment_scale=M)
    tag = ""
    if os.environ.get("STUDY_FF") == "1":                     # feedforward only
        p = dataclasses.replace(p, feedback=False); tag = "_ff"
    elif os.environ.get("STUDY_KP"):
        kp, ki = float(os.environ["STUDY_KP"]), float(os.environ["STUDY_KI"])
        p = dataclasses.replace(p, Kp=kp, Ki=ki, Kaw=ki / kp * 5); tag = f"_kp{kp:g}_ki{ki:g}"
    root = Sofa.Core.Node("root"); ctrl = build(root, p, visual=False); Sofa.Simulation.init(root)
    t0 = time.time()
    for _ in range(int(round(T / dt))):
        Sofa.Simulation.animate(root, dt)
    r = ctrl.results(); s = summary(p, r)
    travel = float(np.hypot(r["cx"][-1] - r["cx"][0], r["cy"][-1] - r["cy"][0]))
    # lock ratio from the shortcut formula
    k = 2 * np.pi / p.lam
    M0 = p.b * p.t_a * p.d * p.eps * (p.V_max / p.h_layer) ** 2 * M
    lock = k * k * M0 / (mu_n * p.mass / p.L * 9.81)
    out = dict(M=M, mu_f=mu, eta=eta, mu_n=mu_n, freq=freq, T=T, dt=dt, travel_mm=travel * 1e3,
               advance_mm_cycle=s["advance"] * 1e3, speed_BLs=s["speed"], amp=s["amp"],
               cmd=p.alpha * p.sinc, roll_deg=s["roll"], failed=int(np.sum(s["failed"])) if np.ndim(s["failed"]) else int(s["failed"]),
               power_mW=s["power"] * 1e3, lock_ratio=float(lock), wall_s=time.time() - t0)
    out["ctrl"] = tag.strip("_") or "PI default"
    name = f"M{M:g}_mu{mu:g}_eta{eta:g}_f{freq:g}{tag}"
    json.dump(out, open(os.path.join(OUT, name + ".json"), "w"), indent=1)
    print(json.dumps(out), flush=True)


def table():
    rows = [json.load(open(os.path.join(OUT, f))) for f in sorted(os.listdir(OUT)) if f.endswith(".json")]
    rows.sort(key=lambda r: (r["freq"], r["mu_f"], r["eta"], r["M"]))
    print(f"{'M':>3} {'mu_f':>6} {'eta':>4} {'mu_n':>5} {'f':>5} {'lock':>5} {'ctrl':>12} | {'travel':>7} {'adv/cyc':>8} {'BL/s':>6} {'amp':>5} {'roll':>5} {'fail':>4}")
    for r in rows:
        print(f"{r['M']:>3g} {r['mu_f']:>6g} {r['eta']:>4g} {r['mu_n']:>5.2f} {r['freq']:>5g} {r['lock_ratio']:>5.2f} {r.get('ctrl','PI default'):>12} | "
              f"{r['travel_mm']:>6.0f}m {r['advance_mm_cycle']:>7.0f}m {r['speed_BLs']:>6.3f} {r['amp']:>5.1f} {r['roll_deg']:>5.1f} {r['failed']:>4d}")
    return rows


if __name__ == "__main__":
    if sys.argv[1] == "run":
        a = [float(x) for x in sys.argv[2:]]
        run(*a)
    else:
        table()

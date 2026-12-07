"""
Run the SOFA snake without a GUI, print progress, save the log and a plot.

    python run_headless.py                       crawl 8 s on sand (eta 3), feedback on
    python run_headless.py --T 12 --eta 2        another floor
    python run_headless.py --ff                  feedforward only
    python run_headless.py --gain 0.8            actuator 20 % weaker than the controller thinks
    python run_headless.py --preview             dt 0.5 ms, v_eps 10 mm/s: ~2x faster, slightly less accurate

Results go to results/<name>.npz and results/<name>.png.
"""
import os, sys, time, argparse, dataclasses
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import Sofa, Sofa.Simulation  # noqa
from params import REV_C
from snake_scene import build


def crawl(T=8.0, gain=1.0, quiet=False, **over):
    p = dataclasses.replace(REV_C, **over)
    root = Sofa.Core.Node("root")
    ctrl = build(root, p, visual=False)
    if gain != 1.0:
        # the plant's strips are weaker than the controller's model (thicker films, lower eps_r ...)
        ctrl.plant_gain = gain
    Sofa.Simulation.init(root)
    n = int(round(T / p.dt)); t0 = time.time(); every = int(round(1.0 / p.dt))
    for k in range(n):
        Sofa.Simulation.animate(root, p.dt)
        if not quiet and (k + 1) % every == 0:
            r = ctrl.log
            print(f"  t {r['t'][-1]:4.1f} s   centroid ({r['cx'][-1]*1e3:7.1f}, {r['cy'][-1]*1e3:6.1f}) mm   "
                  f"roll {r['roll_max'][-1]:4.1f} deg   lifted {r['lift_frac'][-1]:4.0%}   "
                  f"wall {time.time()-t0:5.0f} s", flush=True)
    return p, ctrl.results()


def advance_per_cycle(p, r, skip=2):
    """signed advance per gait cycle along the direction the head points (+ = forward)"""
    t = r["t"]; i0 = min(np.searchsorted(t, skip / p.freq), len(t) // 2)
    hd = np.array([r["head_x"][i0] - r["cx"][i0], r["head_y"][i0] - r["cy"][i0]])
    hd /= np.linalg.norm(hd)
    d = np.array([r["cx"][-1] - r["cx"][i0], r["cy"][-1] - r["cy"][i0]])
    return float(d @ hd / ((t[-1] - t[i0]) * p.freq))


def summary(p, r):
    adv = advance_per_cycle(p, r)
    m = r["t"] > min(2 / p.freq, r["t"][-1] / 2)
    km = r["kappa"][m]
    amp = float((0.5 * (km.max(0) - km.min(0)))[1:-1].mean())
    rms = float(np.sqrt(np.mean((r["kd"][m] - km) ** 2)))
    tt = r["t"][m]; P = (r["energy"][m][-1] - r["energy"][m][0]) / (tt[-1] - tt[0])
    return dict(advance=adv, speed=adv * p.freq / p.L, amp=amp, rms=rms, power=P,
                roll=float(r["roll_max"].max()), lift=float(r["lift_frac"][m].mean()), failed=r["failed"])


def plot(p, r, s, path):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.2))
    ax[0].plot(r["cx"] * 1e3, r["cy"] * 1e3, color="#2E6DB4"); ax[0].set_aspect("equal")
    ax[0].set_xlabel("x [mm]"); ax[0].set_ylabel("y [mm]"); ax[0].set_title("Centroid path (head starts toward −x)")
    i = 5
    ax[1].plot(r["t"], r["kd"][:, i], color="#8A94A0", label="commanded")
    ax[1].plot(r["t"], r["kappa"][:, i], color="#1E7A42", label="SOFA, module 6")
    ax[1].set_xlabel("t [s]"); ax[1].set_ylabel("curvature [1/m]"); ax[1].legend(); ax[1].set_title("Curvature tracking")
    ax[2].plot(r["t"], r["VL"][:, i], color="#C0392B", label="V_L"); ax[2].plot(r["t"], -r["VR"][:, i], color="#2E6DB4", label="−V_R")
    ax[2].set_xlabel("t [s]"); ax[2].set_ylabel("strip voltage [V]"); ax[2].legend(); ax[2].set_title("Module 6 voltages")
    fig.suptitle(f"SOFA soft snake: {s['advance']*1e3:.0f} mm/cycle = {s['speed']:.2f} BL/s, "
                 f"amplitude {s['amp']:.1f} 1/m, max roll {s['roll']:.1f}°")
    plt.tight_layout(); plt.savefig(path, dpi=130); plt.close(fig)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--T", type=float, default=8.0)
    ap.add_argument("--eta", type=float, default=REV_C.eta)
    ap.add_argument("--mu", type=float, default=REV_C.mu_f, help="forward friction coefficient mu_f")
    ap.add_argument("--alpha", type=float, default=REV_C.alpha)
    ap.add_argument("--freq", type=float, default=REV_C.freq)
    ap.add_argument("--ff", action="store_true", help="feedforward only (no curvature feedback)")
    ap.add_argument("--gain", type=float, default=1.0, help="plant strip gain relative to the controller's model")
    ap.add_argument("--preview", action="store_true")
    ap.add_argument("--demo", action="store_true", help="the configuration that crawls (mu 0.003, eta 10, 0.25 Hz; LDL solver, dt 2 ms)")
    ap.add_argument("--moment", type=float, default=1.0, help="strip moment multiplier (design study)")
    ap.add_argument("--kp", type=float, default=None, help="PI proportional gain (default 4.03)")
    ap.add_argument("--ki", type=float, default=None, help="PI integral gain (default 50.6)")
    ap.add_argument("--name", default=None)
    a = ap.parse_args()
    over = dict(eta=a.eta, mu_f=a.mu, alpha=a.alpha, freq=a.freq, feedback=not a.ff, moment_scale=a.moment)
    if a.kp is not None or a.ki is not None:
        kp, ki = a.kp or REV_C.Kp, a.ki or REV_C.Ki
        over.update(Kp=kp, Ki=ki, Kaw=ki / kp * 5)          # keep the PI zero a factor 5 below crossover
    if a.preview:
        over.update(dt=5e-4, v_eps=0.010)
    if a.demo:
        over.update(mu_f=0.003, eta=10.0, freq=0.25, dt=2e-3, v_eps=0.010, linear_solver="ldl")
        if a.T == 8.0:
            a.T = 16.0
    name = a.name or ("demo" if a.demo else None) or f"crawl_mu{a.mu:g}_eta{a.eta:g}_a{a.alpha:g}_f{a.freq:g}{'_ff' if a.ff else ''}{'_g%g' % a.gain if a.gain != 1 else ''}{'_M%g' % a.moment if a.moment != 1 else ''}"
    p, r = crawl(a.T, gain=a.gain, **over)
    s = summary(p, r)
    print(f"\n  advance {s['advance']*1e3:.1f} mm/cycle = {s['speed']:.2f} BL/s;  module curvature amplitude "
          f"{s['amp']:.2f} 1/m (commanded {p.alpha*p.sinc:.2f});  tracking RMS {s['rms']:.2f} 1/m;\n"
          f"  actuation power {s['power']*1e3:.0f} mW;  max roll {s['roll']:.1f} deg;  bottom nodes lifted {s['lift']:.0%};  "
          f"failed strips {s['failed']}")
    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    np.savez(os.path.join(HERE, "results", name + ".npz"), **r, **{"sum_" + k: v for k, v in s.items()})
    plot(p, r, s, os.path.join(HERE, "results", name + ".png"))
    print("  saved results/" + name + ".npz and .png")

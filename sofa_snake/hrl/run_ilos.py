"""
Classical baseline: CPG (L3) + capacitive PI (L2) + ILOS guidance (L4) in SOFA.

    python run_ilos.py goal_left                 one task (see tasks.py)
    python run_ilos.py band_L2 --Kf 1.667        fixed slower gait option
    python run_ilos.py goal_left --revc          Rev C strips (moment x1) instead of x2

Saves results/ilos_<task>.npz and .png.
"""
import os, sys, time, argparse, math, dataclasses
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import sim as S
from ilos import ILOSBrain
from tasks import TASKS


def plot(task, trace, res, path, title):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.3))
    a = ax[0]
    for x0, x1, y0, y1, _, _ in task["patches"]:
        a.axvspan(x0 * 1e3, x1 * 1e3, color="#B8C2CC", alpha=0.6, lw=0)
    h = np.array([tr["head"] for tr in trace]); c = np.array([tr["c"] for tr in trace])
    a.plot(h[:, 0] * 1e3, h[:, 1] * 1e3, color="#2F6FB5", label="head")
    a.plot(c[:, 0] * 1e3, c[:, 1] * 1e3, color="#8A9BA5", lw=1, label="centroid")
    g = task["goal"]; a.add_patch(plt.Circle((g[0] * 1e3, g[1] * 1e3), 150, fill=False, color="#1E7A42", lw=1.5))
    a.plot([300, g[0] * 1e3], [0, g[1] * 1e3], ":", color="#1E7A42", lw=1)
    if "snap_x" in res and len(res["snap_x"]):
        X = res["snap_x"][-1]; a.plot(X[:, 0] * 1e3, X[:, 1] * 1e3, ".", ms=1, color="#D9482B")
    a.set_aspect("equal", adjustable="datalim"); a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]"); a.legend(fontsize=8)
    a.set_title("Path (grey = polished patch, green = goal)")
    t = [tr["t"] for tr in trace]
    ax[1].plot(t, [tr["u"] for tr in trace], color="#D9482B", label="tonic drive u")
    ax[1].plot(t, [tr["K_f"] / 2 for tr in trace], color="#C8750F", label="K_f / 2")
    ax[1].axhline(0.25, ls=":", color="#8A9BA5"); ax[1].axhline(0.75, ls=":", color="#8A9BA5")
    ax[1].set_xlabel("t [s]"); ax[1].legend(fontsize=8); ax[1].set_title("Brain commands (dotted: FOC limits)")
    if trace[0]["dist"] is not None:
        ax[2].plot(t, [tr["dist"] * 1e3 for tr in trace], color="#1E7A42", label="centroid to goal [mm]")
    ax[2].plot(t, [tr["on_patch"] * 1000 for tr in trace], color="#8A9BA5", label="body on patch [‰]")
    ax[2].set_xlabel("t [s]"); ax[2].legend(fontsize=8); ax[2].set_title("Progress")
    fig.suptitle(title); plt.tight_layout(); plt.savefig(path, dpi=120); plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("task", choices=sorted(TASKS))
    ap.add_argument("--Kf", type=float, default=1.0)
    ap.add_argument("--revc", action="store_true")
    ap.add_argument("--T", type=float, default=None)
    ap.add_argument("--sensing", default="capacitive", choices=("capacitive", "mesh"))
    ap.add_argument("--nogate", action="store_true", help="apply tonic-drive changes at once (no phase gate)")
    a = ap.parse_args()
    task = TASKS[a.task]
    p = S.REVC_STRIPS if a.revc else S.HRL_PARAMS
    brain = ILOSBrain(start=(0.3, 0.0), goal=task["goal"], K_f=a.Kf)
    t0 = time.time()
    trace, res, reached = S.run_brain(brain, a.T or task["T"], goal=task["goal"], quiet=False,
                                      p=p, patches=task["patches"], sensing=a.sensing,
                                      gate=None if a.nogate else S.GATE)
    name = f"ilos_{a.task}" + ("_revc" if a.revc else "") + (f"_Kf{a.Kf:g}" if a.Kf != 1.0 else "") + ("_nogate" if a.nogate else "")
    out = os.path.join(HERE, "results", name)
    E = trace[-1]["energy"]
    msg = (f"{a.task}: " + (f"goal reached at {reached:.1f} s" if reached else
                            f"goal NOT reached in {trace[-1]['t']:.0f} s (centroid {trace[-1]['dist']*1e3:.0f} mm away)")
           + f", energy {E:.2f} J, wall {time.time()-t0:.0f} s")
    print(msg)
    np.savez(out + ".npz", trace_t=[tr["t"] for tr in trace], trace_head=[tr["head"] for tr in trace],
             trace_c=[tr["c"] for tr in trace], trace_u=[tr["u"] for tr in trace], trace_Kf=[tr["K_f"] for tr in trace],
             trace_dist=[tr["dist"] for tr in trace], trace_patch=[tr["on_patch"] for tr in trace],
             reached=reached if reached else -1.0, energy_total=E, **{k: v for k, v in res.items()})
    plot(task, trace, res, out + ".png", "ILOS baseline: " + msg)


if __name__ == "__main__":
    main()

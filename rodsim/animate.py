"""
Animate a rod-simulator run (top and side view) from its saved snapshots.

    python rodsim/animate.py out/elastica_reve.npz [out.gif]
"""
import os, sys
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)


def main(npz, gif=None, preset="reve"):
    from common import load_preset, RodSnake
    d = np.load(npz)
    snaps, ts = d["snap"], d["snap_t"]
    p = load_preset(preset)
    rm = RodSnake(p, snaps.shape[1] - 1)
    name = os.path.basename(npz).split("_")[0]
    sim = {"elastica": "PyElastica (Cosserat rod)", "dismech": "Py-DiSMech (discrete elastic rod)"}.get(name, name)
    xs = snaps[..., 0].ravel(); ys = snaps[..., 1].ravel()
    x0, x1 = xs.min() - 0.05, xs.max() + 0.05
    span = max(0.25, ys.max() - ys.min() + 0.1)
    fig, ax = plt.subplots(figsize=(11, 3.6))
    fig.patch.set_facecolor("#20262E"); ax.set_facecolor("#C9BFA8")
    s_el = rm.s_el
    on = np.zeros(len(s_el), int)
    for m, (a, b) in enumerate(rm.elec):
        on[(s_el > a) & (s_el < b)] = 1
    body, = ax.plot([], [], "-", color="#EDE6D6", lw=7, solid_capstyle="round", zorder=2)
    strips = [ax.plot([], [], "-", lw=3.0, zorder=3)[0] for _ in range(len(s_el))]
    head, = ax.plot([], [], "o", color="#2A2C30", ms=8, zorder=4)
    trail, = ax.plot([], [], "-", color="#6B5F4A", lw=1, zorder=1)
    txt = ax.text(0.01, 0.92, "", transform=ax.transAxes, color="#20262E", fontsize=10)
    for xg in np.arange(np.floor(x0 * 10) / 10, x1, 0.1):
        ax.axvline(xg, color="#B3A98F", lw=0.6, zorder=0)
    ax.set_xlim(x0, x1); ax.set_ylim(-span / 2, span / 2); ax.set_aspect("equal")
    ax.set_xlabel("x [m]  (the snake crawls toward -x; grid 100 mm)", color="w"); ax.tick_params(colors="w")
    ax.set_title(f"Rev E in {sim}", color="w", fontsize=11)
    path = []

    def frame(i):
        P = snaps[i]
        body.set_data(P[:, 0], P[:, 1])
        # colour each electroded element by which side bends it: curvature sign
        d1 = np.diff(P[:, :2], axis=0); th = np.unwrap(np.arctan2(d1[:, 1], d1[:, 0]))
        k = np.gradient(th) / rm.dl
        for e, ln in enumerate(strips):
            if on[e]:
                ln.set_data(P[e:e + 2, 0], P[e:e + 2, 1])
                ln.set_color("#DB3321" if k[e] > 0.5 else ("#2A6BE6" if k[e] < -0.5 else "#8E8A80"))
            else:
                ln.set_data([], [])
        head.set_data([P[0, 0]], [P[0, 1]])
        path.append(P.mean(0)[:2]); a = np.array(path)
        trail.set_data(a[:, 0], a[:, 1])
        txt.set_text(f"t = {ts[i]:4.1f} s    travelled {(snaps[0].mean(0)[0] - P.mean(0)[0]) * 1e3:5.0f} mm")
        return [body, head, trail, txt] + strips

    anim = FuncAnimation(fig, frame, frames=len(ts), blit=False)
    gif = gif or npz.replace(".npz", ".gif")
    anim.save(gif, writer=PillowWriter(fps=10), dpi=80)
    print("wrote", gif)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else None, sys.argv[3] if len(sys.argv) > 3 else "reve")

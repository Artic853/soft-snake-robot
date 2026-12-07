"""
Round-2 summary figure (IMPROVED.md, section 8)  ->  rodsim/round2.png

    python rodsim/round2_figure.py
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(HERE, "out")
SOFA = os.path.join(os.path.dirname(HERE), "sofa_snake", "design", "reve")
COL = {"SOFA": "#2F6FB5", "PyElastica": "#1E7A42", "Py-DiSMech": "#C8750F"}
MK = {"SOFA": "o", "PyElastica": "s", "Py-DiSMech": "^"}      # second cue besides colour
INK, MUTED = "#222222", "#6b6b6b"


def jl(path):
    return json.load(open(path)) if os.path.exists(path) else None


def rod(sim, name):
    return jl(os.path.join(OUT, f"{'elastica' if sim == 'PyElastica' else 'dismech'}_{name}.json"))


def sofa(name):
    return jl(os.path.join(SOFA, name + ".json"))


def cycles(t, x, f=0.30):
    Tc = 1 / f; e = np.arange(Tc, t[-1] + 1e-9, Tc); v = []
    for a, b in zip(e[:-1], e[1:]):
        ia, ib = np.argmin(abs(t - a)), np.argmin(abs(t - b))
        v.append(-(x[ib] - x[ia]) / (t[ib] - t[ia]) * 1e3)
    return np.array(v)


def clean(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.tick_params(colors=MUTED, labelsize=8)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#bbbbbb")
    ax.grid(color="#eeeeee", lw=0.8); ax.set_axisbelow(True)


LABEL = {"hold0": "no hold", "hold4": "hold −4", "hold4_dm1": "hold −4, rate −1", "hold8": "hold −8",
         "taper05": "head 0.5", "taper03": "head 0.3", "hold4_taper05": "head 0.5, hold −4",
         "taper07_hold2_dm1": "head 0.7, hold −2, rate −1", "steady": "head 0.8 (reve_steady)"}


OFFS = {("SOFA", "hold4"): (5, -11), ("SOFA", "hold4_dm1"): (-6, -11), ("SOFA", "hold8"): (5, -9),
        ("SOFA", "steady"): (-6, 3), ("Py-DiSMech", "hold0"): (-6, 4)}


def main():
    import compare
    fig, axs = plt.subplots(2, 3, figsize=(17, 9.5))
    # (a) agreement, 12 s runs
    ax = axs[0, 0]; rows = compare.load()
    y = np.arange(len(rows))[::-1]
    for k, s in enumerate(("SOFA", "PyElastica", "Py-DiSMech")):
        v = [r.get(s, np.nan) for r in rows]
        yy = y + (1 - k) * 0.27
        ax.barh(yy, v, height=0.25, color=COL[s], label=s, edgecolor="white", linewidth=1)
        for a, b in zip(yy, v):
            if b == b:
                ax.text(b + 1.5, a, f"{b:.0f}", va="center", fontsize=7, color=INK)
    ax.set_yticks(y); ax.set_yticklabels([r["label"].split(" (")[0] for r in rows], fontsize=8)
    ax.set_xlabel("speed [mm/s], 12 s runs", fontsize=8, color=MUTED)
    ax.set_title("a  Same designs, three simulators", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8, loc="lower right"); clean(ax)
    # (b) long runs, speed per gait cycle
    ax = axs[0, 1]
    d = os.path.join(SOFA, "r3_reve_long40.npz")
    if os.path.exists(d):
        z = np.load(d); v = cycles(z["t"], z["cx"])
        ax.plot(np.arange(1, len(v) + 1), v, marker=MK["SOFA"], color=COL["SOFA"], lw=2, ms=6, label="SOFA")
    for s, pre in (("PyElastica", "elastica"), ("Py-DiSMech", "dismech")):
        f = os.path.join(OUT, f"{pre}_st_long_reve40.npz")
        if os.path.exists(f):
            z = np.load(f); v = cycles(z["t"], z["cent"][:, 0])
            ax.plot(np.arange(1, len(v) + 1), v, marker=MK[s], color=COL[s], lw=2, ms=6, label=s)
    ax.axvspan(0.5, 2.6, color="#f2f2f2", zorder=0)
    ax.text(1.55, 15, "inside the\n12 s window", ha="center", fontsize=7, color=MUTED)
    ax.set_xlabel("gait cycle (3.3 s each), after the warm-up cycle", fontsize=8, color=MUTED)
    ax.set_ylabel("speed over the cycle [mm/s]", fontsize=8, color=MUTED); ax.set_ylim(0, None)
    ax.set_title("b  Rev E over 40 s", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8, loc="lower right"); clean(ax)
    # (c) camera: speed vs swing
    ax = axs[0, 2]
    pts = []
    import study
    for g in ("camera", "camera2"):
        for r in study.load(g):
            pts.append(("Py-DiSMech", r["tag"], r["speed_mm_s"], r["head_sway_deg"]))
    for tag, n in (("hold4", "b_reve_v1"), ("hold0", "b_a12_nostab"), ("hold4_dm1", "r2_hold4_dm1"),
                   ("taper05", "r2_taper05"), ("hold8", "r2_hold8"), ("taper07_hold2_dm1", "r2_t07_h2_dm1"),
                   ("steady", "r2_t08_h4_dm1")):
        r = sofa(n)
        if r:
            pts.append(("SOFA", tag, r["speed_mm_s"], r.get("head_sway_deg", np.nan)))
    for s in ("SOFA", "Py-DiSMech"):
        P = [p for p in pts if p[0] == s]
        ax.scatter([p[3] for p in P], [p[2] for p in P], marker=MK[s], s=46, color=COL[s], label=s,
                   edgecolor="white", linewidth=1.5, zorder=3)
        for p in P:
            if p[1] not in LABEL:
                continue
            off = OFFS.get((s, p[1]), (5, -3 if s == "SOFA" else 4))
            ax.annotate(LABEL[p[1]], (p[3], p[2]), xytext=off, textcoords="offset points",
                        fontsize=7, color=MUTED, ha="right" if off[0] < 0 else "left")
    ax.set_xlabel("camera swing [± deg]  (smaller is steadier)", fontsize=8, color=MUTED)
    ax.set_ylabel("speed [mm/s], 12 s", fontsize=8, color=MUTED)
    ax.set_title("c  Steadying the camera head", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8, loc="lower right"); clean(ax)
    # (d) steering
    ax = axs[1, 0]
    for s in ("PyElastica", "Py-DiSMech"):
        P = []
        for tag, u in (("turnm4", -4), ("turn0", 0), ("turn2", 2), ("turn4", 4)):
            r = rod(s, f"st_steer_{tag}")
            if r:
                P.append((u, r["turn_rate_deg_s"]))
        if P:
            P.sort(); ax.plot(*zip(*P), marker=MK[s], color=COL[s], lw=2, ms=6, label=s)
    P = [(0, (sofa("b_reve") or {}).get("turn_rate_deg_s", 0.0)), (4, (sofa("r2_turn4") or {}).get("turn_rate_deg_s", np.nan))]
    ax.plot(*zip(*P), marker=MK["SOFA"], color=COL["SOFA"], lw=0, ms=7, label="SOFA")
    ax.axhline(0, color="#cccccc", lw=0.8)
    ax.set_xlabel("steering command: curvature added to every module [1/m]", fontsize=8, color=MUTED)
    ax.set_ylabel("turn rate of the course [deg/s]", fontsize=8, color=MUTED)
    ax.set_title("d  Steering", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8, loc="upper left"); clean(ax)
    # (e) sensitivity
    ax = axs[1, 1]
    rows = study.load("sens")
    nom = next((r["speed_mm_s"] for r in rows if r["tag"] == "nominal"), np.nan)
    names = {"mu_f": "forward grip", "mu_b_ratio": "backward grip", "eta": "sideways grip", "z0_bristle": "scale flex z0",
             "rayleigh_k": "silicone damping", "Es": "silicone stiffness", "strip_gain": "strip force", "tau": "strip lag"}
    eff = []
    for k, lab in names.items():
        lo = next((r["speed_mm_s"] for r in rows if r["tag"] == f"{k}_0.8"), np.nan)
        hi = next((r["speed_mm_s"] for r in rows if r["tag"] == f"{k}_1.2"), np.nan)
        eff.append((lab, (lo / nom - 1) * 100, (hi / nom - 1) * 100))
    eff.sort(key=lambda e: max(abs(e[1]), abs(e[2])) if e[1] == e[1] else 0)
    yy = np.arange(len(eff))
    ax.barh(yy, [e[1] for e in eff], height=0.36, color="#9a9a9a", label="input −20 %", edgecolor="white")
    ax.barh(yy + 0.38, [e[2] for e in eff], height=0.36, color="#444444", label="input +20 %", edgecolor="white")
    for i, e in enumerate(eff):
        for off, val in ((0, e[1]), (0.38, e[2])):
            if val == val and abs(val) >= 3:
                ax.text(val + (0.6 if val >= 0 else -0.6), i + off, f"{val:+.0f}", va="center",
                        ha="left" if val >= 0 else "right", fontsize=7, color=INK)
    ax.set_yticks(yy + 0.19); ax.set_yticklabels([e[0] for e in eff], fontsize=8)
    ax.axvline(0, color="#999999", lw=0.8)
    ax.set_xlabel(f"change in Rev E speed [%]  (Py-DiSMech, nominal {nom:.0f} mm/s; unlabelled bars < 3 %)", fontsize=8, color=MUTED)
    ax.set_title("e  What the unmeasured inputs are worth", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8, loc="lower right"); clean(ax)
    # (f) computer time
    ax = axs[1, 2]
    before = {"SOFA": 201, "PyElastica": 58, "Py-DiSMech": 143}
    # measured with one run per core: SOFA b_reve; PyElastica reve alone (third round); Py-DiSMech 3 s of reve
    # alone (24 s) x 4, after caching the strain gradient for the damping
    after = {"SOFA": 201, "PyElastica": 100, "Py-DiSMech": 96}     # PyElastica: + implicit shear damping
    x = np.arange(3)
    for k, (lab, dd, c) in enumerate((("first round", before, "#c9c9c9"), ("now", after, "#555555"))):
        v = [dd[s] for s in ("SOFA", "PyElastica", "Py-DiSMech")]
        ax.bar(x + (k - 0.5) * 0.36, v, width=0.34, color=c, label=lab, edgecolor="white")
        for xi, vi in zip(x + (k - 0.5) * 0.36, v):
            ax.text(xi, vi + 3, f"{vi:.0f} s", ha="center", fontsize=7, color=INK)
    ax.set_xticks(x); ax.set_xticklabels(["SOFA", "PyElastica", "Py-DiSMech"], fontsize=8)
    ax.set_ylabel("computer time for 12 s of motion [s]", fontsize=8, color=MUTED)
    ax.set_title("f  Run time (one core)", loc="left", fontsize=10, color=INK)
    ax.legend(frameon=False, fontsize=8); clean(ax)
    plt.tight_layout()
    out = os.path.join(HERE, "round2.png"); plt.savefig(out, dpi=130); print("wrote", out)


if __name__ == "__main__":
    main()

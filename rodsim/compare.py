"""
Run the same designs in PyElastica and Py-DiSMech and put them next to the SOFA results.

    python rodsim/compare.py run [elastica|dismech|both] [names...]
    python rodsim/compare.py table
    python rodsim/compare.py figure            -> rodsim/three_simulators.png
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

OUT = os.path.join(HERE, "out")
SOFA = os.path.join(os.path.dirname(HERE), "sofa_snake", "design", "reve")

RIGID_ON_STRIPS = (
    (0.000, 0.040, 0.0050, "camera + IMU + MCU/radio", "rigid"),
    (0.040, 0.090, 0.0045, "HV converter 500 V 0.5 W", "rigid"),
    (0.540, 0.600, 0.0055, "1S LiPo 200 mAh", "rigid"),
) + tuple((0.010 + 0.050 * m, 0.040 + 0.050 * m, 0.00035, f"HV switch board {m + 1}", "rigid") for m in range(12)) + (
    (0.000, 0.600, 0.0012, "3-wire bus (HV, GND, data)", "flex"),)

# name: (label, preset, changes, matching SOFA run in design/reve); all with the stick-slip belly
B = dict(friction_model="bristle")
CASES = {
    "revd":        ("Rev D (51.5 g, 40 layers, 0.25 Hz)", "revd_full", dict(B, rocks=()), "b_revd"),
    "reve_base":   ("Rev E heavier, Rev D gait (76 g)", "reve_base", dict(B), "b_base"),
    "reve":        ("Rev E (81 g: 60 layers, eta 15, head held)", "reve", dict(B), "b_reve"),
    "reve_eta10":  ("Rev E, eta 10, bend 11, no head hold", "reve", dict(B, eta=10.0, head_stab=0.0, alpha=11.0), "b_eta10"),
    "reve_rigid":  ("same, rigid boards", "reve", dict(B, eta=10.0, head_stab=0.0, alpha=11.0, payload=RIGID_ON_STRIPS), "b_rigid"),
}


def run(which, names):
    for n in names:
        label, preset, ch, _ = CASES[n]
        if which in ("elastica", "both"):
            import elastica_snake as E
            E.run(preset, 12.0, tag=n, **ch)
        if which in ("dismech", "both"):
            import dismech_snake as D
            D.run(preset, 12.0, tag=n, **ch)


def load():
    rows = []
    for n, (label, preset, ch, sofa) in CASES.items():
        r = dict(name=n, label=label)
        for sim, pre in (("PyElastica", "elastica"), ("Py-DiSMech", "dismech")):
            f = os.path.join(OUT, f"{pre}_{n}.json")
            if os.path.exists(f):
                d = json.load(open(f)); r[sim] = d["speed_mm_s"]; r[sim + "_wall"] = d["wall_s"]; r[sim + "_amp"] = d["amp"]
        f = os.path.join(SOFA, sofa + ".json")
        if os.path.exists(f):
            d = json.load(open(f)); r["SOFA"] = d["speed_mm_s"]; r["SOFA_wall"] = d["wall_s"]; r["SOFA_amp"] = d["amp"]
        rows.append(r)
    return rows


def table():
    rows = load()
    print(f"{'design':58s} {'SOFA (3-D FEM)':>16s} {'PyElastica':>12s} {'Py-DiSMech':>12s}   mm/s (12 s runs)")
    for r in rows:
        print(f"{r['label']:58s} " + " ".join(f"{r.get(k, float('nan')):>{w}.1f}" for k, w in (("SOFA", 16), ("PyElastica", 12), ("Py-DiSMech", 12))))
    print(f"{'computer time for 12 s of motion [s]':58s} " + " ".join(
        f"{np.nanmean([r.get(k + '_wall', np.nan) for r in rows]):>{w}.0f}" for k, w in (("SOFA", 16), ("PyElastica", 12), ("Py-DiSMech", 12))))
    return rows


def figure():
    import matplotlib
    matplotlib.use("Agg"); import matplotlib.pyplot as plt
    rows = table()
    sims = [("SOFA", "#2F6FB5"), ("PyElastica", "#1E7A42"), ("Py-DiSMech", "#C8750F")]
    fig, ax = plt.subplots(1, 2, figsize=(14, 5.2), gridspec_kw={"width_ratios": [1.6, 1]})
    y = np.arange(len(rows))[::-1]
    for k, (s, col) in enumerate(sims):
        v = [r.get(s, np.nan) for r in rows]
        ax[0].barh(y + (1 - k) * 0.26, v, height=0.25, color=col, label=s)
        for yy, vv in zip(y + (1 - k) * 0.26, v):
            if vv == vv:
                ax[0].text(vv + 1.5, yy, f"{vv:.0f}", va="center", fontsize=8)
    ax[0].set_yticks(y); ax[0].set_yticklabels([r["label"] for r in rows], fontsize=8.5)
    ax[0].set_xlabel("crawling speed [mm/s]  (12 s runs, stick-slip belly, after the first gait cycle)")
    ax[0].legend(frameon=False, loc="lower right"); ax[0].set_title("Same robot, three simulators", fontsize=10)
    for s_ in ("top", "right"):
        ax[0].spines[s_].set_visible(False)
    # trajectories of the tuned Rev E
    for pre, s, col in (("elastica", "PyElastica", "#1E7A42"), ("dismech", "Py-DiSMech", "#C8750F")):
        f = os.path.join(OUT, f"{pre}_reve.npz")
        if os.path.exists(f):
            d = np.load(f)
            ax[1].plot(d["t"], (d["cent"][0, 0] - d["cent"][:, 0]) * 1e3, color=col, label=s, lw=1.8)
    f = os.path.join(SOFA, "b_reve.npz")
    if os.path.exists(f):
        d = np.load(f)
        ax[1].plot(d["t"], (d["cx"][0] - d["cx"]) * 1e3, color="#2F6FB5", label="SOFA", lw=1.8)
    ax[1].set_xlabel("time [s]"); ax[1].set_ylabel("forward travel [mm]"); ax[1].set_title("Rev E: centroid travel", fontsize=10)
    ax[1].legend(frameon=False)
    for s_ in ("top", "right"):
        ax[1].spines[s_].set_visible(False)
    plt.tight_layout(); out = os.path.join(HERE, "three_simulators.png"); plt.savefig(out, dpi=130); print("wrote", out)


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2], sys.argv[3:] or list(CASES))
    elif sys.argv[1] == "figure":
        figure()
    else:
        table()

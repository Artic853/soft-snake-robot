"""Builds results/hrl_summary.png from the saved runs (see HRL_GUIDE.md section 5)."""
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__)); R = os.path.join(HERE, "results")
INK, BLU, RED, GRN, ORG, GRY = "#14262E", "#2F6FB5", "#D9482B", "#1E7A42", "#C8750F", "#8A9BA5"
plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.grid": True, "grid.alpha": .25,
                     "axes.spines.top": False, "axes.spines.right": False})


def load(n):
    f = os.path.join(R, n)
    return np.load(f, allow_pickle=True) if os.path.exists(f) else None


fig = plt.figure(figsize=(15, 8.6)); gs = fig.add_gridspec(2, 3)

# (a) CPG wave
c = load("cpg_check.npz")
a = fig.add_subplot(gs[0, 0])
if c is not None:
    t, rec = c["K1.0_t"], c["K1.0_rec"]
    for i, col in ((0, RED), (5, ORG), (11, BLU)):
        a.plot(t, rec[:, i], color=col, lw=1.2, label=f"module {i+1}")
a.set_xlabel("t [s]"); a.set_ylabel("κ_ref [1/m]"); a.legend(fontsize=8, loc="upper right")
a.set_title("(a) L3 spine: Matsuoka chain, 0.25 Hz, 30° lag per module")

# (b) bias line and FOC
a = fig.add_subplot(gs[0, 1])
if c is not None:
    us, dc, amp = c["us"], c["dc"], c["amp"]
    osc = amp > 1
    a.axvspan(0.25, 0.75, color=GRN, alpha=0.08, lw=0)
    a.plot(us, dc, "o-", color=BLU, ms=3, label="DC curvature (steering)")
    a.plot(us[osc], amp[osc], "s", color=ORG, ms=3, label="wave amplitude (oscillating)")
    a.plot(us[~osc], amp[~osc], "x", color=RED, ms=5, label="wave stopped")
    a.text(0.5, -8.5, "FOC range 0.25–0.75", ha="center", color=GRN, fontsize=8)
a.set_xlabel("tonic drive u"); a.set_ylabel("[1/m]"); a.legend(fontsize=7, loc="lower right")
a.set_title("(b) Steering bias and the FOC range")

# (c) straight crawl: what each layer costs (Rev C strips, 16 s)
a = fig.add_subplot(gs[0, 2])
labels = ["sine gait\nmesh sensing", "CPG\nmesh sensing", "CPG\ncapacitive"]
vals = [615, 522, 421]
a.bar(labels, vals, color=[GRY, ORG, BLU])
for i, v in enumerate(vals):
    a.text(i, v + 10, f"{v} mm", ha="center", fontsize=9)
a.set_ylabel("distance in 16 s [mm]"); a.set_ylim(0, 700)
a.set_title("(c) Straight crawl, demo floor, Rev C strips")

# (d) paths
a = fig.add_subplot(gs[1, 0:2])
g = (-0.60, 0.35)
a.add_patch(plt.Circle((g[0] * 1e3, g[1] * 1e3), 150, fill=False, color=GRN, lw=1.5))
a.plot([300, g[0] * 1e3], [0, g[1] * 1e3], ":", color=GRN, lw=1)
for n, col, lab in (("ilos_goal_left.npz", BLU, "ILOS + phase gate"), ("ilos_goal_left_nogate.npz", GRY, "ILOS, no gate"),
                    ("ppoc_goal_left_smoke.npz", RED, "PPOC after 3 updates (≈ prior)")):
    d = load(n)
    if d is not None:
        cc = np.array(d["trace_c"]); a.plot(cc[:, 0] * 1e3, cc[:, 1] * 1e3, color=col, lw=1.6, label=lab)
a.plot(300, 0, "o", color=INK); a.text(310, -40, "start", fontsize=8)
a.set_aspect("equal", adjustable="datalim"); a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]"); a.legend(fontsize=8)
a.set_title("(d) Centroid paths, task goal_left (2× strips): L4 brains compared")

# (e) distance to goal
a = fig.add_subplot(gs[1, 2])
for n, col, lab in (("ilos_goal_left.npz", BLU, "goal_left, ILOS + gate"), ("ilos_goal_left_nogate.npz", GRY, "goal_left, ILOS no gate"),
                    ("ppoc_goal_left_smoke.npz", RED, "goal_left, PPOC smoke"), ("ilos_band_L2.npz", ORG, "band_L2, ILOS + gate")):
    d = load(n)
    if d is not None:
        a.plot(d["trace_t"], np.array(d["trace_dist"], float) * 1e3, color=col, lw=1.4, label=lab)
a.axhline(150, color=GRN, ls=":", lw=1); a.text(1, 165, "goal radius", fontsize=7, color=GRN)
a.set_xlabel("t [s]"); a.set_ylabel("centroid to goal [mm]"); a.set_ylim(0, 1250); a.legend(fontsize=7)
a.set_title("(e) Progress toward the goal")

fig.suptitle("Four-layer controller in SOFA: CPG spine, capacitive PI loop, ILOS and PPOC brains", fontsize=12)
plt.tight_layout(); out = os.path.join(R, "hrl_summary.png"); plt.savefig(out, dpi=130); print("wrote", out)

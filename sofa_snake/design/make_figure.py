"""design/design_study.png from design/all_runs_16s.jsonl (all 16 s runs)."""
import os, json
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__))
R = [json.loads(l) for l in open(os.path.join(HERE, "all_runs_16s.jsonl"))]
def get(M, mu, eta=10.0, ctrl="PI"):
    for r in R:
        c = r.get("ctrl", "PI default")
        if r["M"] == M and r["mu_f"] == mu and r["eta"] == eta and (c.startswith(ctrl) if ctrl != "PI" else c.startswith("PI")):
            return r
plt.rcParams.update({"font.size": 10, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6), gridspec_kw={"width_ratios": [1.5, 1]})
floors = [(0.003, "μ_f 0.003\n(demo floor)"), (0.01, "μ_f 0.01\n(3× sideways grip)"), (0.03, "μ_f 0.03\n(10× sideways grip)")]
series = [("Rev C strips (×1)", 1, "PI", "#8A9BA5"), ("×2 strips", 2, "PI", "#C8750F"),
          ("×4 strips", 4, "PI", "#D9482B"), ("×4 strips + softer PI = Rev D", 4, "kp1_ki10", "#1E7A42")]
w = 0.2
for j, (lab, M, c, col) in enumerate(series):
    vals = []
    for mu, _ in floors:
        r = get(M, mu, ctrl=c)
        vals.append(r["travel_mm"] if r else np.nan)
    xs = np.arange(len(floors)) + (j - 1.5) * w
    ax[0].bar(xs, vals, w, color=col, label=lab)
    for x, v in zip(xs, vals):
        if np.isfinite(v):
            ax[0].text(x, v + 12, f"{v:.0f}", ha="center", fontsize=8)
ax[0].set_xticks(range(len(floors))); ax[0].set_xticklabels([f[1] for f in floors])
ax[0].set_ylabel("distance crawled in 16 s [mm]"); ax[0].legend(fontsize=8, frameon=False)
ax[0].set_title("SOFA: what makes the snake crawl (η = 10, 0.25 Hz)")
for r in R:
    ok = r["roll_deg"] < 30 and r["failed"] == 0
    col = "#1E7A42" if r.get("ctrl", "").startswith("kp1_ki10") else "#2F6FB5"
    ax[1].scatter(r["lock_ratio"], r["travel_mm"], s=40, c=col if ok else "#D9482B", marker="o" if ok else "x")
ax[1].axvline(1.0, color="#8A9BA5", ls=":"); ax[1].set_xscale("log")
ax[1].text(1.05, 560, "strips beat\nsideways friction →", fontsize=8, color="#5E7380")
ax[1].set_xlabel("lock ratio  k²M / (μ_n m′g)"); ax[1].set_ylabel("distance in 16 s [mm]")
ax[1].set_title(f"All {len(R)} runs: below a lock ratio of ~0.4 nothing moves;\nabove it, the controller and η decide (green = softer PI, red × = rolled over)", fontsize=9)
plt.tight_layout(); out = os.path.join(HERE, "design_study.png"); plt.savefig(out, dpi=130); print("wrote", out)

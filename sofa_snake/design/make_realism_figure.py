"""design/realism.png from design/realism/*.json and *.npz (see REALISM.md)."""
import os, json
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, "realism")
def r(n): return json.load(open(os.path.join(D, n + ".json")))
def tr(n): return np.load(os.path.join(D, n + ".npz"))

GREY, BLUE, GREEN, ORANGE, RED = "#8A9BA5", "#2F6FB5", "#1E7A42", "#C8750F", "#D9482B"
groups = [
    ("Rev C, demo floor (μ_f 0.003, η 10)", [
        ("strips smeared into the body (old model)", "revc_demo_homog", GREY),
        ("real films, cut to electrode length", "revc_demo_layered", RED),
        ("real films, continuous along body", "revc_demo_layered_cont", BLUE)]),
    ("Rev D, 40 layers, scaled belly (μ_f 0.01, η 10)", [
        ("old shortcut: moment × 4, stiffness ignored", "revd_old_scaled", GREY),
        ("real films, cut to electrode length", "revd_real_scaled", RED),
        ("real films, continuous, soft PI (Kp 1, Ki 10)", "revd_real_scaled_cont", BLUE),
        ("real films, continuous, Rev C PI  = new Rev D", "revd_real_cont_pi", GREEN)]),
    ("new Rev D in a real environment", [
        ("+ HV driver limited to 200 µA", "revdF_driver", GREEN),
        ("+ floor bumps 0.2 mm", "revdF_rough02", ORANGE),
        ("+ floor bumps 0.5 mm", "revdF_rough", ORANGE),
        ("+ tether drag 2 mN", "revdF_tether", ORANGE),
        ("+ all, mild (200 µA, 0.2 mm, 1 mN) = revd_real", "revdF_all_mild", BLUE),
        ("+ all, harsh (200 µA, 0.5 mm, 2 mN)", "revdF_all", RED)]),
    ("plain silicone belly (μ 0.3, η 3)", [
        ("new Rev D, flat floor", "revd_cont_design_floor", RED),
        ("new Rev D, among 10 mm pegs", "revd_cont_design_pegs", RED)]),
]
if os.path.exists(os.path.join(D, "revdF_pegs.json")):
    groups[2][1].insert(4, ("+ 10 mm pegs every 60 mm", "revdF_pegs", ORANGE))

plt.rcParams.update({"font.size": 9.5, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(1, 2, figsize=(14, 7.4), gridspec_kw={"width_ratios": [1.55, 1]})
y = 0; yt, yl = [], []
for title, rows in groups:
    ax[0].text(-10, y, title, fontweight="bold", va="center", ha="left", fontsize=9.5)
    y -= 1
    for lab, n, col in rows:
        d = r(n)
        v = d["dx_mm"]
        ax[0].barh(y, max(v, 0), color=col, height=0.72)
        ax[0].text(max(v, 0) + 8, y, f"{v:.0f} mm" + ("  (rolled)" if d["roll_deg"] > 30 else ""), va="center", fontsize=8.5)
        yt.append(y); yl.append(lab); y -= 1
    y -= 0.5
ax[0].set_yticks(yt); ax[0].set_yticklabels(yl, fontsize=8.5)
ax[0].set_xlabel("forward distance in 16 s [mm]  (body length 600 mm)")
ax[0].set_xlim(0, 900)
ax[0].set_title("What the realism changes, one item at a time (SOFA, 0.25 Hz, LDL, dt 2 ms)", fontsize=10)

for n, lab, col in [("revc_demo_homog", "Rev C, old strip model", GREY),
                    ("revc_demo_layered", "Rev C, real films (cut)", RED),
                    ("revd_real_cont_pi", "new Rev D", GREEN),
                    ("revdF_all_mild", "new Rev D, mild real environment", BLUE),
                    ("revdF_all", "new Rev D, harsh real environment", ORANGE)]:
    t = tr(n)
    ax[1].plot(t["t"], (t["cx"][0] - t["cx"]) * 1e3, color=col, lw=1.8, label=lab)
ax[1].set_xlabel("time [s]"); ax[1].set_ylabel("forward travel of the centroid [mm]")
ax[1].legend(frameon=False, fontsize=8.5, loc="upper left")
ax[1].set_title("Centroid travel", fontsize=10)
plt.tight_layout()
out = os.path.join(HERE, "realism.png"); plt.savefig(out, dpi=130); print("wrote", out)

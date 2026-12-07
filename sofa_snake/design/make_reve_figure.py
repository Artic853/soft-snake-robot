"""design/reve.png from design/reve/*.json (REV_E.md)."""
import os, json
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, "reve")


def r(n):
    f = os.path.join(D, n + ".json")
    return json.load(open(f)) if os.path.exists(f) else None


GREY, BLUE, GREEN, ORANGE, RED = "#8A9BA5", "#2F6FB5", "#1E7A42", "#C8750F", "#D9482B"
groups = [
    ("Starting points", [
        ("Rev D (51.5 g)", "revd_full_flat", GREY),
        ("Rev E, heavier (76 g), Rev D's 40 layers and gait", "base", RED)]),
    ("Gait and strips for the extra weight", [
        ("40 layers, 0.35 Hz (0.50 and 0.70 Hz: 17 and 26 mm/s)", "f035", RED),
        ("60 layers, 0.25 Hz", "L60", BLUE),
        ("60 layers, 0.30 Hz", "L60_f030", BLUE),
        ("60 layers, 0.35 Hz", "L60_f035", BLUE),
        ("60 layers, 0.50 Hz", "L60_f050", BLUE),
        ("80 layers, 0.25 Hz", "L80", BLUE),
        ("60 layers, bend 11 1/m, 0.30 Hz", "L60_a11_f030", GREEN),
        ("… + belly η 15", "best_eta15", GREEN),
        ("… + bend 12 1/m instead", "best_a12", BLUE)]),
    ("Where the electronics go (60 layers, 11 1/m, 0.30 Hz, η 10)", [
        ("all boards on flex PCB", "L60_a11_f030", GREEN),
        ("rigid 30 mm boards over the strips + rigid pods", "rigid_on_strips", RED),
        ("rigid 10 mm boards at the joints + rigid pods", "rigid_at_joints", RED),
        ("only head pod and battery rigid", "rigid_pods_only", RED)]),
    ("Camera head held steady (IMU gain)", [
        ("off: head swings ±{sway:.0f}°", "best_eta15", GREEN),
        ("−8: head swings ±{sway:.0f}°", "reve_stab_m8", GREEN),
        ("−25: head swings ±{sway:.0f}°", "reve_stab_m25", ORANGE),
        ("Rev E final preset (12 s): ±{sway:.0f}°", "reve_final", GREEN)]),
]
plt.rcParams.update({"font.size": 9.5, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(figsize=(11.5, 9.8))
y = 0; yt, yl = [], []
for title, rows in groups:
    ax.text(-2, y, title, fontweight="bold", va="center", ha="left")
    y -= 1
    for lab, n, col in rows:
        d = r(n)
        if d is None:
            continue
        v = d.get("speed_mm_s", 0.0)
        ax.barh(y, v, color=col, height=0.72)
        ax.text(v + 1.5, y, f"{v:.0f} mm/s   {d['mass_g']:.0f} g   {d['power_mW']:.0f} mW", va="center", fontsize=8.3)
        yt.append(y); yl.append(lab.format(sway=d.get("head_sway_deg", float("nan")))); y -= 1
    y -= 0.5
ax.set_yticks(yt); ax.set_yticklabels(yl, fontsize=8.5)
ax.set_xlim(0, 175)
ax.set_xlabel("crawling speed [mm/s]  (SOFA full model, 12 s runs, speed after the first cycle; body 600 mm)")
ax.set_title("Rev E: heavier and fully equipped, and faster than Rev D", fontsize=11)
plt.tight_layout(); out = os.path.join(HERE, "reve.png"); plt.savefig(out, dpi=130); print("wrote", out)

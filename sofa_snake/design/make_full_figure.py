"""design/full_model.png from design/full/*.json (FULL_MODEL.md)."""
import os, json
import numpy as np, matplotlib
matplotlib.use("Agg"); import matplotlib.pyplot as plt
HERE = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(HERE, "full")


def r(n):
    f = os.path.join(D, n + ".json")
    return json.load(open(f)) if os.path.exists(f) else None


GREY, BLUE, GREEN, ORANGE, RED = "#8A9BA5", "#2F6FB5", "#1E7A42", "#C8750F", "#D9482B"
groups = [
    ("1  Strips as a real film layer (16 s)", [
        ("film as springs + face loads (REALISM.md)", "springs", GREY),
        ("plain film, grows in length AND height", "film_biaxial", RED),
        ("film held in height (fibres / prestretch)", "film_fiber", GREEN)]),
    ("2  Material and mesh (8 s runs)", [
        ("linear hexahedra, 121×3×3", "film_fiber_8s", GREEN),
        ("Neo-Hookean tetrahedra, 121×3×3", "fiber_neo_coarse_8s", BLUE),
        ("linear hexahedra, 241×5×5", "fiber_hex_fine_8s", BLUE),
        ("Neo-Hookean tetrahedra, 241×5×5", "fiber_neo_fine_8s", BLUE)]),
    ("3  Terrain through SOFA contact (16 s)", [
        ("5 rocks (Lagrangian friction contact)", "fiber_rocks", ORANGE),
        ("5° cross-slope", "fiber_cross5", ORANGE),
        ("2° uphill, smooth belly (μ_b = μ_f)", "fiber_slope2", RED),
        ("scale belly μ_b = 5 μ_f, flat", "scales_flat", GREEN),
        ("scale belly μ_b = 5 μ_f, 2° uphill", "scales_slope2", ORANGE),
        ("… same, 5× sharper friction law", "scales_slope2_sharp", ORANGE),
        ("scale belly μ_b = 10 μ_f, 5° uphill", "scales_slope5", ORANGE)]),
    ("4  Electronics (16 s)", [
        ("200 µA, 0.5 W, leak 1e12 Ω·m, creep 10 %", "fiber_driver", GREEN),
        ("100 µA, 0.25 W, leak 1e11 Ω·m, creep 30 %", "fiber_driver_poor", GREEN),
        ("+ breakdown statistics (good film)", "fiber_breakdown", GREEN),
        ("weak film batch, strips short out", "weakfilm", RED),
        ("weak film batch, self-clearing electrodes", "weakfilm_sc", ORANGE)]),
    ("5  On-board parts (16 s)", [
        ("+ 9.5 g: HV converter, switches, battery", "fiber_payload", ORANGE)]),
    ("All together (16 s)", [
        ("film held in height + everything, flat", "fiber_all", BLUE),
        ("… and 5 rocks", "fiber_all_rocks", BLUE),
        ("plain film + everything", "biaxial_all", RED),
        ("preset revd_full (scale belly, 3 rocks, everything)", "revd_full", GREEN)]),
]

plt.rcParams.update({"font.size": 9.5, "axes.spines.top": False, "axes.spines.right": False})
fig, ax = plt.subplots(figsize=(11.5, 11))
y = 0; yt, yl = [], []
XMAX = 1500
for title, rows in groups:
    ax.text(-10, y, title, fontweight="bold", va="center", ha="left", fontsize=9.5)
    y -= 1
    for lab, n, col in rows:
        d = r(n)
        if d is None:
            continue
        v = d["dx_mm"]
        ax.barh(y, min(max(v, 0), XMAX), color=col, height=0.72)
        txt = f"{v:.0f} mm"
        if v < -5:
            txt = f"slides back {-v:.0f} mm"
        if d["travel_mm"] > 3000:
            txt = f"turns and slides {d['travel_mm']/1000:.0f} m down the slope"
        if v > XMAX:
            txt = f"{v:.0f} mm (off scale)"
        if d.get("failed", 0):
            txt += f"   {d['failed']} strips failed"
        elif d.get("bd_events", 0):
            txt += f"   {d['bd_events']} self-clearing event{'s' if d['bd_events'] > 1 else ''}"
        ax.text(min(max(v, 0), XMAX) + 10, y, txt, va="center", fontsize=8.5)
        yt.append(y); yl.append(lab); y -= 1
    y -= 0.5
ax.set_yticks(yt); ax.set_yticklabels(yl, fontsize=8.5)
ax.set_xlim(0, XMAX + 250)
ax.set_xlabel("forward distance [mm]   (body length 600 mm; Rev D: 40 layers, scaled belly μ_f 0.01 / η 10, 0.25 Hz)")
ax.set_title("Rev D in the full SOFA model, one realism item at a time", fontsize=11)
plt.tight_layout()
out = os.path.join(HERE, "full_model.png"); plt.savefig(out, dpi=130); print("wrote", out)

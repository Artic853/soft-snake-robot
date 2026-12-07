"""
Which unmeasured parameter matters most?  One-at-a-time low / high runs of Rev D (fibre-held
films) over the range each value could plausibly take before it is measured.

    python design/sensitivity.py run [names...]   -> design/sensitivity/*.json
    python design/sensitivity.py table
    python design/sensitivity.py figure           -> design/sensitivity.png

12 s runs (3 gait cycles), direct solver, dt = 2 ms.
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
import numpy as np

OUT = os.path.join(HERE, "sensitivity"); os.makedirs(OUT, exist_ok=True)
T = 12.0
BASE = "film_fiber"
# name: (parameter, low, high, label, where the range comes from)
RANGES = {
    "mu_f":       ("mu_f", 0.006, 0.016, "belly forward friction μ_f", "scale / wheel designs 0.005-0.02"),
    "eta":        ("eta", 6.0, 14.0, "sideways / forward friction η", "directional scales 5-15"),
    "Es":         ("Es", 35e3, 70e3, "body silicone modulus Es", "Ecoflex 00-50 to Dragon Skin 10 mixes"),
    "Ea":         ("Ea", 0.3e6, 1.0e6, "film modulus Ea", "silicone DEA films 0.3-1 MPa"),
    "strip_gain": ("strip_gain", 0.7, 1.1, "strip force vs design equation", "ε_r 2.5-3.3, layer thickness ±5 %"),
    "rayleigh_k": ("rayleigh_k", 0.012, 0.048, "silicone damping (Rayleigh)", "loss tangent 0.07-0.3 at 1 Hz"),
    "tau":        ("tau", 0.04, 0.16, "actuator lag τ", "viscoelastic film lag"),
    "rho":        ("rho", 1000.0, 1250.0, "body density", "silicone with/without fillers"),
}


def run(names):
    from full_runs import run as frun
    base_path = os.path.join(OUT, "base.json")
    if not os.path.exists(base_path):
        frun(BASE, T=T, out=OUT, tag="base")
    for n in names:
        par, lo, hi, _, _ = RANGES[n]
        for tag, v in (("lo", lo), ("hi", hi)):
            if not os.path.exists(os.path.join(OUT, f"{n}_{tag}.json")):
                frun(BASE, T=T, extra={par: v}, out=OUT, tag=f"{n}_{tag}")


def load():
    R = {}
    for f in os.listdir(OUT):
        if f.endswith(".json"):
            R[f[:-5]] = json.load(open(os.path.join(OUT, f)))
    return R


def table():
    R = load()
    b = R["base"]["dx_mm"]
    print(f"base (design values): {b:.0f} mm in {T:.0f} s")
    rows = []
    for n, (par, lo, hi, lab, src) in RANGES.items():
        if f"{n}_lo" in R and f"{n}_hi" in R:
            a, c = R[f"{n}_lo"]["dx_mm"], R[f"{n}_hi"]["dx_mm"]
            rows.append((max(abs(a - b), abs(c - b)), n, lab, lo, hi, a, c))   # largest change from the base
    for sw, n, lab, lo, hi, a, c in sorted(rows, reverse=True):
        print(f"{lab:34s} {lo:>9.4g} -> {a:5.0f} mm   {hi:>9.4g} -> {c:5.0f} mm   largest change {sw:4.0f} mm")
    return b, sorted(rows, reverse=True)


FMT = {"Ea": lambda v: f"{v/1e6:g} MPa", "Es": lambda v: f"{v/1e3:g} kPa", "rho": lambda v: f"{v:g} kg/m³",
       "tau": lambda v: f"{v*1e3:g} ms", "rayleigh_k": lambda v: f"{v:g} s", "strip_gain": lambda v: f"×{v:g}"}


def figure():
    import matplotlib
    matplotlib.use("Agg"); import matplotlib.pyplot as plt
    b, rows = table()
    rows = rows[::-1]
    fig, ax = plt.subplots(figsize=(10, 0.75 * len(rows) + 1.6))
    for i, (sw, n, lab, lo, hi, a, c) in enumerate(rows):
        f = FMT.get(n, lambda v: f"{v:g}")
        for off, val, d, col in ((0.19, lo, a, "#2F6FB5"), (-0.19, hi, c, "#C8750F")):
            ax.barh(i + off, d - b, left=b, color=col, height=0.34)
            x = d + (8 if d >= b else -8)
            ax.text(x, i + off, f"{f(val)}: {d:.0f} mm", ha="left" if d >= b else "right", va="center", fontsize=7.8, color="#333")
    ax.axvline(b, color="#333", lw=1)
    ax.set_yticks(range(len(rows))); ax.set_yticklabels([r[2] for r in rows])
    ax.set_xlim(-180, 1050)
    ax.set_xlabel(f"forward distance in {T:.0f} s [mm]   (design values: {b:.0f} mm; blue = low end of the range, orange = high end)")
    ax.set_title("Rev D: which unmeasured parameter changes the result most (measure the top rows first)", fontsize=10)
    for s_ in ("top", "right"):
        ax.spines[s_].set_visible(False)
    plt.tight_layout(); out = os.path.join(HERE, "sensitivity.png"); plt.savefig(out, dpi=130); print("wrote", out)


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2:] or list(RANGES))
    elif sys.argv[1] == "figure":
        figure()
    else:
        table()

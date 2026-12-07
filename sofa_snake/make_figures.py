"""
Builds results/sofa_findings.png from the runs quoted in GUIDE.md.

    python make_figures.py
Reads logs/*.log (friction sweep, moment sweep) and results/*.npz (paths, snapshots).
"""
import os, re, glob, math
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from params import REV_C as p

HERE = os.path.dirname(os.path.abspath(__file__))
INK, BLU, ORG, GRN, RED, GRY = "#16233A", "#2E6DB4", "#C8750F", "#1E7A42", "#C0392B", "#8A94A0"
plt.rcParams.update({"font.size": 9, "axes.titlesize": 10, "axes.grid": True, "grid.alpha": .25,
                     "axes.spines.top": False, "axes.spines.right": False})


def read_log(path):
    s = open(path).read()
    m = re.search(r"advance (-?[\d.]+) mm/cycle.*?amplitude ([\d.]+) 1/m.*?max roll ([\d.]+) deg", s, re.S)
    return None if m is None else tuple(float(v) for v in m.groups())


def main():
    fig = plt.figure(figsize=(15, 8.4))
    gs = fig.add_gridspec(2, 3)

    # (a) friction sweep
    a = fig.add_subplot(gs[0, 0])
    rows = []
    for f in glob.glob(os.path.join(HERE, "logs", "mu_*.log")):
        mu = float(os.path.basename(f)[3:-4]); r = read_log(f)
        if r and mu > 0:
            rows.append((mu, r[1]))
    rows.sort()
    a.semilogx([m for m, _ in rows], [v for _, v in rows], "o-", color=BLU, label="SOFA, Rev C, 1 Hz")
    a.axhline(p.alpha * p.sinc, color=GRY, ls="--", lw=1); a.text(0.0035, p.alpha * p.sinc + 0.5, "commanded", color=GRY, fontsize=8)
    k = 2 * math.pi / p.lam; mp = p.mass / p.L
    M = p.b * p.t_a * p.d * p.eps * (p.V_max / p.h_layer) ** 2
    mu_lock = k * k * M / (p.eta * mp * 9.81)
    a.axvline(mu_lock, color=RED, ls=":", lw=1.2)
    a.text(mu_lock * 1.1, 5, f"k²M = μ_n m′g\nμ_f = {mu_lock:.4f}", color=RED, fontsize=8)
    a.set_xlabel("forward friction μ_f  (μ_n = 3 μ_f)"); a.set_ylabel("module curvature reached [1/m]")
    a.set_title("(a) Friction locks the body"); a.legend(fontsize=8, loc="center left")

    # (b) moment multiplier: roll
    a = fig.add_subplot(gs[0, 1])
    pts = []
    for tag, scale in (("crawl_mu0.3_eta3_a9_f1", 1), ("M10", 10), ("M30", 30)):
        f = os.path.join(HERE, "logs", ("mu_0.3" if scale == 1 else tag) + ".log")
        r = read_log(f) if os.path.exists(f) else None
        if r:
            pts.append((scale, r[2], r[1]))
    if pts:
        a.bar([str(s) + "×" for s, _, _ in pts], [ro for _, ro, _ in pts], color=[GRY, ORG, RED][:len(pts)])
        for i, (s, ro, am) in enumerate(pts):
            a.text(i, ro + 2, f"{ro:.0f}°", ha="center", fontsize=9)
    a.axhline(90, color=INK, lw=.8, ls="--"); a.text(-0.4, 92, "on its side", fontsize=8)
    a.set_ylim(0, 105); a.set_xlabel("strip moment (× Rev C)"); a.set_ylabel("maximum roll [°]")
    a.set_title(f"(b) Stronger strips roll it over (μ_n = 0.9 > W/H = {p.W/p.H:.3f})")

    # (c) bending-mode frequencies vs gait
    a = fig.add_subplot(gs[0, 2])
    EI = p.EI
    modes = [b * b * math.sqrt(EI / (mp * p.L ** 4)) / (2 * math.pi) for b in (4.730, 7.853, 10.996, 14.137, 17.279)]
    fs = np.linspace(0.05, 1.5, 200)
    Pi_i = M / (mp * (2 * np.pi * fs) ** 2 * 0.0811 / k ** 2)
    a.semilogy(fs, Pi_i, color=BLU, label="strip moment ÷ inertial moment")
    a.axhline(1, color=RED, ls=":", lw=1.2)
    for m_ in modes[:4]:
        a.axvline(m_, color=GRY, lw=.8, ls="--")
    a.text(modes[0] + .01, 30, "free bending\nmodes", fontsize=8, color=GRY)
    a.axvline(p.freq, color=INK, lw=1.2); a.text(p.freq + .02, 0.2, "Rev C gait", fontsize=8)
    a.set_xlabel("gait frequency [Hz]"); a.set_ylabel("ratio")
    a.set_title("(c) The gait outruns the body"); a.legend(fontsize=8)

    # (d) curvature tracking example, (e) path, (f) 3-D snapshot
    ex = None
    for name in ("demo",):
        f = os.path.join(HERE, "results", name + ".npz")
        if os.path.exists(f):
            ex = (name, np.load(f, allow_pickle=True)); break
    if ex:
        name, r = ex
        a = fig.add_subplot(gs[1, 0])
        a.plot(r["t"], r["kd"][:, 5], color=GRY, label="commanded")
        a.plot(r["t"], r["kappa"][:, 5], color=GRN, label="SOFA, module 6")
        a.set_xlabel("t [s]"); a.set_ylabel("curvature [1/m]"); a.legend(fontsize=8)
        a.set_title("(d) A configuration that crawls: μ_f 0.003, η 10, 0.25 Hz")
        a = fig.add_subplot(gs[1, 1])
        a.plot(r["cx"] * 1e3, r["cy"] * 1e3, color=BLU); a.plot(r["cx"][0] * 1e3, r["cy"][0] * 1e3, "o", color=INK)
        a.set_aspect("equal", adjustable="datalim"); a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]")
        a.set_title(f"(e) Its centroid path over {r['t'][-1]:.0f} s (start ●)")
        if "snap_x" in r.files and len(r["snap_x"]):
            a = fig.add_subplot(gs[1, 2])
            idx = np.arange(p.nx * p.ny * p.nz).reshape(p.nz, p.ny, p.nx)
            for ti in np.linspace(0, len(r["snap_x"]) - 1, 4).astype(int):
                X = r["snap_x"][ti]
                for jy, col in ((0, RED), (p.ny - 1, BLU)):
                    line = X[idx[p.nz // 2, jy]]
                    a.plot(line[:, 0] * 1e3, line[:, 1] * 1e3, color=col, lw=1.0, alpha=0.4 + 0.6 * ti / max(1, len(r["snap_x"]) - 1))
                a.text(X[idx[0, 0, 0], 0] * 1e3, X[idx[0, 0, 0], 1] * 1e3 + 12, f"{r['snap_t'][ti]:.0f} s", fontsize=7, ha="center")
            a.set_aspect("equal", adjustable="box"); a.set_xlabel("x [mm]"); a.set_ylabel("y [mm]")
            a.set_title("(f) Body from above (red = left face, blue = right)")
    fig.suptitle("SOFA model of the Rev C soft snake: what stops it crawling, and a configuration that does", fontsize=12)
    plt.tight_layout()
    out = os.path.join(HERE, "results", "sofa_findings.png")
    plt.savefig(out, dpi=140); print("wrote", out)


if __name__ == "__main__":
    main()

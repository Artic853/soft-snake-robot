"""
Fit the model's uncertain parameters to bench measurements (ident/README.md).

    python ident/fit_all.py [data_folder] [--model revd]

Reads whichever of these CSV files exist in the data folder (default ident/data) and
writes ident/measured_params.json, which params.py applies on top of every preset when
the environment variable SNAKE_MEASURED is set (or MEASURED=1 in run.sh):

  ringdown.csv    t_s, tip_mm            body sample pluck test    -> Es, rayleigh_k
  strip.csv       volts, curvature_1pm   strip bending on a piece  -> strip_gain
  friction.csv    direction, normal_N, force_N   drag tests        -> mu_f, mu_b_ratio, eta
  driver.csv      phase, t_s, volts      charge (driver on) and    -> I_drive, rho_leak
                                         open-circuit decay
  breakdown.csv   field_Vpum, area_cm2   breakdown of single films -> E_bd0, weibull_m
  dea_lag.csv     t_s, curvature_1pm     step response of a strip  -> tau, creep_beta, creep_tau
"""
import os, sys, json, csv, dataclasses
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)


def read_csv(path):
    with open(path) as f:
        rows = [r for r in csv.reader(f) if r and not r[0].startswith("#")]
    head, body = rows[0], rows[1:]
    cols = {h.strip(): [] for h in head}
    for r in body:
        for h, v in zip(head, r):
            v = v.strip()
            try:
                cols[h.strip()].append(float(v))
            except ValueError:
                cols[h.strip()].append(v)
    return {k: (np.array(v) if v and not isinstance(v[0], str) else v) for k, v in cols.items()}


# ---------------------------------------------------------------- mechanical (need SOFA)
def fit_ringdown(p, d, log):
    from benches import ringdown, ring_features
    t, y = d["t_s"], d["tip_mm"] * 1e-3
    m = ring_features(t, y)
    log(f"  measured: ring {m['freq']:.3f} Hz, damping ratio {m['zeta']:.4f}")
    Es, rk = p.Es, p.rayleigh_k
    for it in range(4):
        q = dataclasses.replace(p, Es=Es, rayleigh_k=rk)
        ts, ys = ringdown(q, T=float(t[-1]))
        s = ring_features(ts, ys)
        log(f"  iter {it}: Es {Es/1e3:6.2f} kPa, rayleigh_k {rk:.4f} s -> {s['freq']:.3f} Hz, zeta {s['zeta']:.4f}")
        Es *= (m["freq"] / s["freq"]) ** 2           # ring frequency ~ sqrt(E)
        rk *= m["zeta"] / s["zeta"]                  # stiffness damping: zeta = rayleigh_k omega / 2
    return dict(Es=float(Es), rayleigh_k=float(rk))


def fit_strip(p, d, log):
    from benches import strip_bend
    V, k = d["volts"], d["curvature_1pm"]
    g = 1.0
    for it in range(3):
        ks = strip_bend(dataclasses.replace(p, strip_gain=g), V)
        ratio = float(np.sum(ks * k) / np.sum(ks * ks))      # least-squares scale
        log(f"  iter {it}: gain {g:.3f} -> model {np.round(ks, 2)} vs measured {np.round(k, 2)} 1/m")
        g *= ratio
    return dict(strip_gain=float(g))


# ---------------------------------------------------------------- direct (no SOFA)
def fit_friction(p, d, log):
    out = {}
    mu = {}
    for direc in ("forward", "backward", "sideways"):
        sel = [i for i, x in enumerate(d["direction"]) if x == direc]
        if sel:
            N, F = d["normal_N"][sel], d["force_N"][sel]
            mu[direc] = float(np.sum(F * N) / np.sum(N * N))       # F = mu N through the origin
            log(f"  {direc:9s}: mu {mu[direc]:.4f} from {len(sel)} pulls")
    if "forward" in mu:
        out["mu_f"] = mu["forward"]
        if "backward" in mu:
            out["mu_b_ratio"] = mu["backward"] / mu["forward"]
        if "sideways" in mu:
            out["eta"] = mu["sideways"] / mu["forward"]
    return out


def fit_driver(p, d, log):
    ph = np.array(d["phase"]); t, V = d["t_s"], d["volts"]
    C = p.capacitance
    out = {}
    ch = ph == "charge"
    if ch.any():
        tc, vc = t[ch], V[ch]
        lin = vc < 0.7 * vc.max()                             # constant-current part of the ramp
        slope = np.polyfit(tc[lin], vc[lin], 1)[0]
        out["I_drive"] = float(slope * C)
        log(f"  charge ramp {slope:.0f} V/s x C {C*1e9:.1f} nF -> I_drive {out['I_drive']*1e6:.1f} uA")
    dc = ph == "decay"
    if dc.any():
        td, vd = t[dc], V[dc]
        ok = vd > 0.02 * vd.max()                     # drop the noise floor before taking logs
        tau = -1.0 / np.polyfit(td[ok] - td[0], np.log(vd[ok]), 1)[0]
        R = tau / C
        out["rho_leak"] = float(R * p.La * p.b * p.n_layers / p.h_layer)
        log(f"  open-circuit decay tau {tau:.1f} s -> R_leak {R:.2e} ohm -> resistivity {out['rho_leak']:.2e} ohm m")
    return out


def fit_breakdown(p, d, log):
    E = np.sort(d["field_Vpum"]) * 1e6
    A = float(np.mean(d["area_cm2"]))
    n = len(E)
    F = (np.arange(1, n + 1) - 0.3) / (n + 0.4)                   # median ranks
    m, c = np.polyfit(np.log(E), np.log(-np.log(1 - F)), 1)
    scale = np.exp(-c / m)                                         # Weibull scale at the sample area
    E1 = scale * (A / 1.0) ** (1.0 / m)                            # scaled to 1 cm^2
    log(f"  {n} samples of {A:.2f} cm^2: Weibull m {m:.1f}, scale {scale/1e6:.1f} V/um -> {E1/1e6:.1f} V/um at 1 cm^2")
    return dict(weibull_m=float(m), E_bd0=float(E1))


def fit_lag(p, d, log):
    """step response k(t) = k_inf [1 - (1 - b) e^(-t/tau) - b e^(-t/tau_c)], b = beta/(1+beta)"""
    t, k = d["t_s"], d["curvature_1pm"]
    best = None
    kinf = k[-1]
    for tau in np.linspace(0.01, 0.4, 40):
        for tc in np.linspace(2, 60, 30):
            # linear least squares for b at this (tau, tau_c)
            a1 = np.exp(-t / tau); a2 = np.exp(-t / tc)
            y = 1 - k / kinf - a1
            x = a2 - a1
            b = float(np.clip(np.dot(x, y) / max(np.dot(x, x), 1e-12), 0, 0.9))
            err = float(np.sum((y - b * x) ** 2))
            if best is None or err < best[0]:
                best = (err, tau, tc, b)
    _, tau, tc, b = best
    beta = b / (1 - b)
    log(f"  fast lag tau {tau*1e3:.0f} ms, creep {b:.1%} of the final bend with tau_c {tc:.0f} s -> creep_beta {beta:.3f}")
    return dict(tau=float(tau), creep_tau=float(tc), creep_beta=float(beta))


FITS = [("friction.csv", fit_friction, False), ("driver.csv", fit_driver, False),
        ("breakdown.csv", fit_breakdown, False), ("dea_lag.csv", fit_lag, False),
        ("ringdown.csv", fit_ringdown, True), ("strip.csv", fit_strip, True)]


def main(folder, model="revd_fiber", out_path=os.path.join(HERE, "measured_params.json")):
    from params import PRESETS
    p = PRESETS[model]
    found, lines = {}, []
    def log(s):
        print(s, flush=True); lines.append(s)
    for fname, fn, sofa in FITS:
        path = os.path.join(folder, fname)
        if not os.path.exists(path):
            log(f"{fname}: not found, skipped")
            continue
        d = read_csv(path)
        if not any(len(v) for v in d.values()):
            log(f"{fname}: no data rows yet, skipped")
            continue
        log(f"{fname}:")
        r = fn(p, d, log)
        found.update(r)
        p = dataclasses.replace(p, **r)
    json.dump(dict(source=os.path.abspath(folder), model=model, values=found, log=lines), open(out_path, "w"), indent=1)
    log(f"wrote {out_path}: " + ", ".join(f"{k} = {v:.4g}" for k, v in found.items()))
    return found


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    model = "revd_fiber"
    if "--model" in sys.argv:
        model = sys.argv[sys.argv.index("--model") + 1]
        a = [x for x in a if x != model]
    main(a[0] if a else os.path.join(HERE, "data"), model)

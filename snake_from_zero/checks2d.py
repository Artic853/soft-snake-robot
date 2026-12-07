"""
Checks of the from-zero simulator (THEORY.md, section 8).

    python snake_from_zero/checks2d.py

1. length      the centre line stays 600 mm long while crawling (E33)
2. static bend a held strip bends its module to the curvature the formula predicts (E16-E17)
3. energy      with no floor and no strips, kinetic + elastic energy only falls (E13-E15, E32)
4. momentum    floating, with the strips working, the centre of mass does not drift
5. convergence the speed hardly changes with 24 / 48 / 96 links, or with half the time step
6. agreement   speed against SOFA, PyElastica and Py-DiSMech
"""
import os, sys, json, math
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from snake2d import Params, Snake2D, run, OUT

R = {}


def say(name, ok, text):
    R[name] = dict(ok=bool(ok), text=text)
    print(f"[{'PASS' if ok else 'FAIL'}] {name:12s} {text}", flush=True)


def check_length():
    L = np.concatenate([[np.sum(np.hypot(np.diff(x), np.diff(y))) for x, y in np.load(os.path.join(OUT, f))["out"]]
                        for f in ("reve40.npz", "body240.npz")])
    err = np.abs(L - 0.6).max()
    say("length", err < 1e-9, f"over {len(L)} frames (Rev E and Body 2, 40 s each): length {L.min()*1e3:.9f} .. {L.max()*1e3:.9f} mm "
        f"(largest change {err*1e9:.2e} nm)")
    return dict(min_mm=L.min() * 1e3, max_mm=L.max() * 1e3, max_err_nm=err * 1e9)


def check_static():
    p = Params(creep_beta=0.0, friction_on=False)
    sn = Snake2D(p)
    mo = 5                                            # module 6
    sn.s[mo] = p.V_max ** 2                           # right strip held at 450 V
    for _ in range(int(3.0 / p.dt)):
        sn.step()
    kj = sn.curvatures()
    full = sn.Wj[:, mo] > 0.999
    k_sim = kj[full].mean()
    k0 = p.Mcoef * p.V_max ** 2 / p.EI
    k = k0
    for _ in range(50):
        k = k0 * (1 + k * p.d) ** 2                    # (E17) fixed point
    th = sn.q[:p.N]
    arc = math.degrees(th[sn.mod_first[mo]] - th[sn.mod_last[mo]] + 0.0)
    arc_pred = math.degrees(k * p.La)
    ok = abs(k_sim / k - 1) < 0.01
    say("static", ok, f"module 6 at 450 V: curvature {k_sim:.3f} 1/m, formula {k:.3f} 1/m "
        f"(no-stretch value {k0:.2f}); electrode arc {arc_pred:.1f} deg, radius {1e3/k:.0f} mm")
    return dict(k_sim=k_sim, k_formula=k, k0=k0, arc_deg=arc_pred, R_mm=1e3 / k)


def check_energy():
    p = Params(friction_on=False)
    sn = Snake2D(p)
    N = p.N
    s = (np.arange(N) + 0.5) * 2 * sn.l
    kap = 10.0 * np.sin(2 * math.pi * s / 0.6)        # a bent start, at rest
    th = np.concatenate([[0.0], -np.cumsum(kap[:-1] * 2 * sn.l)])
    sn.q[:N] = th - th.mean()
    E = []
    for n in range(int(5.0 / p.dt)):
        E.append(sn.kinetic() + sn.elastic())
        sn.step()
    E = np.array(E)
    rise = np.max(np.diff(E)) / E[0]
    ok = rise <= 1e-9 and E[-1] < E[0]
    say("energy", ok, f"floating, strips off: energy {E[0]*1e3:.3f} mJ -> {E[-1]*1e3:.4f} mJ in 5 s, "
        f"never rises (largest step change {rise:+.1e} of the start)")
    return dict(E0_mJ=E[0] * 1e3, E1_mJ=E[-1] * 1e3, max_rise_rel=rise)


def check_momentum():
    p = Params(friction_on=False, head_P=0.0, head_D=0.0)
    sn = Snake2D(p)
    c0 = sn.centroid()
    dtc = 1 / p.ctrl_rate; every = int(round(dtc / p.dt))
    drift, P = 0.0, 0.0
    for n in range(int(6.0 / p.dt)):
        if n % every == 0:
            sn.control(dtc)
        sn.step()
        if n % 20 == 0:
            drift = max(drift, np.linalg.norm(sn.centroid() - c0))
            Jx, Jy = sn.jacobians(sn.q[:p.N])
            P = max(P, math.hypot(np.sum(sn.m * (Jx @ sn.v)), np.sum(sn.m * (Jy @ sn.v))))
    ok = drift < 1e-3
    say("momentum", ok, f"floating, gait on for 6 s: centre of mass moves at most {drift*1e3:.3f} mm "
        f"(the head swings ~100 mm); largest momentum {P*1e6:.2f} ug m/s")
    return dict(drift_mm=drift * 1e3, P_max=P)


def check_convergence():
    rows = []
    for N, dt in ((24, 0.5e-3), (48, 0.5e-3), (96, 0.5e-3), (48, 0.25e-3)):
        r, _ = run(40.0, tag=f"conv_N{N}_dt{dt*1e3:g}", save=False, verbose=False, N=N, dt=dt)
        rows.append(dict(N=N, dt_ms=dt * 1e3, speed=r["speed_mm_s"], wall=r["wall_s"]))
        print(f"   N {N:3d}  dt {dt*1e3:.2f} ms  speed {r['speed_mm_s']:.1f} mm/s  ({r['wall_s']:.0f} s)", flush=True)
    v = {(x["N"], x["dt_ms"]): x["speed"] for x in rows}
    spread = abs(v[(96, 0.5)] - v[(48, 0.5)]) / v[(96, 0.5)]
    dts = abs(v[(48, 0.25)] - v[(48, 0.5)]) / v[(48, 0.5)]
    say("convergence", spread < 0.03 and dts < 0.02,
        f"40 s speed: 24 links {v[(24,0.5)]:.1f}, 48 links {v[(48,0.5)]:.1f}, 96 links {v[(96,0.5)]:.1f} mm/s; "
        f"half time step {v[(48,0.25)]:.1f} mm/s")
    return rows


def check_agreement():
    a = json.load(open(os.path.join(OUT, "reve40.json")))
    b = json.load(open(os.path.join(OUT, "reve.json")))
    others = {"SOFA": (108, 126.6), "PyElastica": (117, 125.6), "Py-DiSMech": (119, 125.5)}
    mean40 = np.mean([v[1] for v in others.values()])
    dev = a["speed_mm_s"] / mean40 - 1
    say("agreement", abs(dev) < 0.05,
        f"40 s speed {a['speed_mm_s']:.1f} mm/s (SOFA 126.6, PyElastica 125.6, Py-DiSMech 125.5: "
        f"{dev*100:+.1f} % from their mean); 12 s speed {b['speed_mm_s']:.0f} mm/s (108 / 117 / 119)")
    return dict(v40=a["speed_mm_s"], v12=b["speed_mm_s"], others=others)


def body2_runs():
    from snake2d import PRESETS
    rows = {}
    for pre in ("reve", "body2_030", "body2"):
        for sc in (1.0, 0.8):
            r, _ = run(40.0, tag=f"{pre}_s{sc:g}", save=False, verbose=False, strip_scale=sc, **PRESETS[pre])
            rows[f"{pre}_s{sc:g}"] = r
            print(f"   {pre:10s} strips x{sc:g}: {r['speed_mm_s']:.1f} mm/s, {r['power_mW']:.0f} mW, "
                  f"camera +-{r['head_sway_deg']:.0f} deg", flush=True)
    return rows


if __name__ == "__main__":
    from snake2d import PRESETS, animate
    os.makedirs(OUT, exist_ok=True)
    if not os.path.exists(os.path.join(OUT, "reve40.npz")):
        run(40.0, tag="reve40")
    if not os.path.exists(os.path.join(OUT, "reve.json")):
        run(12.0, tag="reve")
    for T, tag in ((12.0, "body2"), (40.0, "body240")):
        if not os.path.exists(os.path.join(OUT, f"{tag}.npz")):
            run(T, tag=tag, **PRESETS["body2"])
    res = dict(length=check_length(), static=check_static(), energy=check_energy(),
               momentum=check_momentum(), convergence=check_convergence(), agreement=check_agreement(),
               body2=body2_runs())
    res["summary"] = R
    json.dump(res, open(os.path.join(OUT, "checks.json"), "w"), indent=1, default=float)
    print("ALL PASS" if all(x["ok"] for x in R.values()) else "SOME CHECKS FAILED")

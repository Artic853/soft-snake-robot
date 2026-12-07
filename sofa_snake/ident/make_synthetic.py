"""
Make a synthetic set of bench measurements from a hidden "true" robot, to check that
ident/fit_all.py gets the true values back.  The true values differ from the design
values by amounts typical of a first build.

    python ident/make_synthetic.py            -> ident/synthetic/*.csv and truth.json
    python ident/fit_all.py ident/synthetic   -> compare with truth.json
"""
import os, sys, json, dataclasses
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)

TRUTH = dict(Es=62e3, rayleigh_k=0.035, strip_gain=0.80, mu_f=0.012, mu_b_ratio=1.6, eta=8.0,
             I_drive=150e-6, rho_leak=3e11, weibull_m=10.0, E_bd0=95e6, tau=0.11, creep_beta=0.15, creep_tau=15.0)


def main(out=os.path.join(HERE, "synthetic")):
    from params import PRESETS
    from benches import ringdown, strip_bend
    os.makedirs(out, exist_ok=True)
    rng = np.random.default_rng(42)
    p0 = PRESETS["revd_fiber"]
    p = dataclasses.replace(p0, **{k: v for k, v in TRUTH.items() if hasattr(p0, k)})

    # 1. pluck test of a 100 mm body sample floating on brine (video from above, +/- 20 um noise)
    t, y = ringdown(p, T=12.0)
    y = y + rng.normal(0, 20e-6, len(y))
    with open(os.path.join(out, "ringdown.csv"), "w") as f:
        f.write("t_s,tip_mm\n" + "".join(f"{a:.3f},{b*1e3:.5f}\n" for a, b in zip(t, y)))

    # 2. strip bending at three voltages (curvature from a photo, +/- 2 %)
    V = np.array([200.0, 300.0, 400.0])
    k = strip_bend(p, V) * (1 + rng.normal(0, 0.02, len(V)))
    with open(os.path.join(out, "strip.csv"), "w") as f:
        f.write("volts,curvature_1pm\n" + "".join(f"{a:.0f},{b:.4f}\n" for a, b in zip(V, k)))

    # 3. drag tests with a force gauge: 5 loads per direction, +/- 3 % noise
    m_g = p.total_mass * 9.81
    with open(os.path.join(out, "friction.csv"), "w") as f:
        f.write("direction,normal_N,force_N\n")
        for direc, mu in (("forward", p.mu_f), ("backward", p.mu_f * p.mu_b_ratio), ("sideways", p.mu_f * p.eta)):
            for load in (1.0, 1.5, 2.0, 2.5, 3.0):
                N = m_g * load
                f.write(f"{direc},{N:.4f},{mu * N * (1 + rng.normal(0, 0.03)):.5f}\n")

    # 4. driver: charge at constant current to 450 V, then open-circuit decay
    C = p.capacitance
    with open(os.path.join(out, "driver.csv"), "w") as f:
        f.write("phase,t_s,volts\n")
        for tt in np.linspace(0, 0.2, 41):
            v = min(p.I_drive * tt / C, p.V_max)
            f.write(f"charge,{tt:.4f},{v + rng.normal(0, 1.0):.2f}\n")
        R = p.R_leak
        for tt in np.linspace(0, 4 * R * C, 25):
            f.write(f"decay,{tt:.1f},{p.V_max * np.exp(-tt / (R * C)) * (1 + rng.normal(0, 0.005)):.2f}\n")

    # 5. breakdown field of 20 single-layer samples of 1 cm^2
    E = TRUTH["E_bd0"] * (-np.log(rng.uniform(size=20))) ** (1 / TRUTH["weibull_m"])
    with open(os.path.join(out, "breakdown.csv"), "w") as f:
        f.write("field_Vpum,area_cm2\n" + "".join(f"{e/1e6:.2f},1.0\n" for e in E))

    # 6. step response of a strip's bending (fast lag + slow creep)
    tt = np.concatenate([np.linspace(0, 1, 51), np.linspace(1.5, 60, 60)])
    b = p.creep_beta / (1 + p.creep_beta)
    kk = 10.0 * (1 - (1 - b) * np.exp(-tt / p.tau) - b * np.exp(-tt / p.creep_tau))
    with open(os.path.join(out, "dea_lag.csv"), "w") as f:
        f.write("t_s,curvature_1pm\n" + "".join(f"{a:.3f},{c * (1 + rng.normal(0, 0.005)):.4f}\n" for a, c in zip(tt, kk)))

    json.dump(TRUTH, open(os.path.join(out, "truth.json"), "w"), indent=1)
    print("wrote", out)


if __name__ == "__main__":
    main()

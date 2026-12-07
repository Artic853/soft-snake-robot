"""
Stiction check in both rod models: Rev E lying still (strips off) on a 2 degree uphill slope,
scale belly mu_b = 5 mu_f = 0.05 > tan 2 deg = 0.035, so real friction must hold it.

    python rodsim/holdtest.py      -> prints the slide in 4 s for both friction laws
"""
import os, sys, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from common import load_preset


def still(ctrl):
    ctrl.update = lambda t, k, pos=None: np.zeros(ctrl.p.N)


def main(T=4.0):
    out = {}
    for law in ("regularised", "bristle"):
        p = load_preset("reve", slope_deg=2.0, mu_b_ratio=5.0, friction_model=law)
        import elastica_snake as E, elastica as ea
        sim, rod, rm, ctrl, log = E.build(p, 60, 1.0, 5e-5)
        still(ctrl); sim.finalize()
        x0 = rod.position_collection[0].mean()
        ea.integrate(ea.PositionVerlet(), sim, T, int(T / 5e-5), progress_bar=False)
        out[("PyElastica", law)] = (rod.position_collection[0].mean() - x0) * 1e3
        import dismech_snake as D
        robot, st, rm, ctrl = D.build(p, 60, 2e-3, T)
        x0 = robot.state.q[0:183:3].mean()
        for i in range(int(T / 2e-3)):
            robot, _, _ = st.step(robot)
        out[("Py-DiSMech", law)] = (robot.state.q[0:183:3].mean() - x0) * 1e3
    for (sim, law), d in out.items():
        print(f"{sim:11s} {law:12s}: slid {d:7.2f} mm back in {T:.0f} s")
    json.dump({f"{a}|{b}": v for (a, b), v in out.items()}, open(os.path.join(HERE, "out", "holdtest.json"), "w"), indent=1)


if __name__ == "__main__":
    main()

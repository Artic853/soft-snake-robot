"""
Static check of the layered strip model: a floating snake (no floor, no gravity) with every
left strip at full voltage.  Strip-region curvature after settling, against beam theory
kappa = M / EI, for 10 and 40 film layers, homogenised vs layered laminate.

    python tests/realism_check.py
"""
import os, sys, dataclasses
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
import Sofa, Sofa.Simulation
from params import REV_C
from snake_scene import build

def bend(n_layers, laminate, T=14.0):
    # T = 14 s: with stiffness damping the floating body creeps to equilibrium in ~10 s
    p = dataclasses.replace(REV_C, n_layers=n_layers, laminate=laminate, dt=2e-3, linear_solver="ldl")
    root = Sofa.Core.Node("root")
    ctrl = build(root, p, gravity=False, ground=False, gait=False, static_u=p.V_max ** 2, visual=False)
    Sofa.Simulation.init(root)
    for _ in range(int(T / p.dt)):
        Sofa.Simulation.animate(root, p.dt)
    x = ctrl.mo.position.array()
    _, _, k_mod, k_strip = ctrl.measure(x)
    Sofa.Simulation.unload(root)
    return float(np.median(np.abs(k_strip[1:-1]))), p.kappa_strip_max, p

if __name__ == "__main__":
    cases = [(int(a.split(":")[0]), a.split(":")[1]) for a in sys.argv[1:]] or \
        [(n, lam) for n in (10, 40) for lam in ("homogenised", "layered")]
    for n, lam in cases:
        if True:
            k, kth, p = bend(n, lam)
            print(f"{n:2d} layers, {lam:11s}: strip curvature {k:6.2f} 1/m   beam theory {kth:6.2f} 1/m   "
                  f"ratio {k/kth:5.3f}   mass {p.total_mass*1e3:5.1f} g   EI {p.EI:.2e}", flush=True)

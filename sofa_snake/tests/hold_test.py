"""
Stiction check in SOFA: Rev E lying still (strips off) on a 2 degree uphill slope, scale belly
mu_b = 5 mu_f = 0.05 > tan 2 deg = 0.035, so real friction must hold it.

    python tests/hold_test.py      -> slide in 4 s for both friction laws
"""
import os, sys, dataclasses, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import numpy as np
import Sofa, Sofa.Simulation
from params import PRESETS
from snake_scene import build

out = {}
for law in ("regularised", "bristle"):
    p = dataclasses.replace(PRESETS["reve"], slope_deg=2.0, mu_b_ratio=5.0, friction_model=law, dt=4e-3,
                            breakdown=False)
    root = Sofa.Core.Node("root")
    c = build(root, p, gait=False, static_u=0.0, visual=False)
    Sofa.Simulation.init(root)
    x0 = c.mo.position.array()[:, 0].mean()
    for i in range(int(4.0 / p.dt)):
        Sofa.Simulation.animate(root, p.dt)
    out[law] = (c.mo.position.array()[:, 0].mean() - x0) * 1e3
    Sofa.Simulation.unload(root)
for law, d in out.items():
    print(f"SOFA        {law:12s}: slid {d:7.2f} mm back in 4 s", flush=True)
json.dump(out, open(os.path.join(HERE, "hold_test.json"), "w"), indent=1)

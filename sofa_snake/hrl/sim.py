"""
Builds and steps a headless SOFA scene with the four-layer controller.  Shared by the
ILOS runner, the tests and the Gymnasium environment.

The brain (layer 4) is called every `brain_dt` seconds of simulated time; between calls
SOFA advances with the CPG (layer 3) and the PI loop (layer 2) running at 200 Hz.

Numerics: the hierarchical runs use the direct solver (SparseLDL) at dt = 2 ms.  On the
demo floor this agrees with dt = 1 ms and 4 ms to within 2 % in distance travelled
(tests/timestep_check.py; see the guide), and it is 7x faster than the original
CG at 0.5 ms.  dt = 5 ms diverges.
"""
import os, sys, dataclasses, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
for p_ in (HERE, ROOT):
    if p_ not in sys.path:
        sys.path.insert(0, p_)

import Sofa, Sofa.Simulation  # noqa: E402
from params import DEMO  # noqa: E402
from snake_scene import build  # noqa: E402
from hier_controller import HierController, FloorMap  # noqa: E402
from cpg import MatsuokaCPG  # noqa: E402

# The configuration the hierarchy is developed on: the low-friction demo floor where Rev C
# crawls (GUIDE.md section 6.4), with the strip moment doubled (moment_scale 2, e.g. 20
# film layers instead of 10).  With Rev C's own strips the brain has almost no steering
# authority even on this floor: a full tonic bias (u = 0.35) turns the snake by 1.5 deg
# in 12 s, because the body barely bends against sideways friction (bending reaches 3-4
# per m in the middle of the body for a command of 6.5).  With 2x moment it turns 30 deg
# in 12 s and tracks both the wave and the bias.  3x makes the PI loop unstable.
# See HRL_GUIDE.md section 4.
HRL_PARAMS = dataclasses.replace(DEMO, dt=2e-3, linear_solver="ldl", moment_scale=2.0)
REVC_STRIPS = dataclasses.replace(HRL_PARAMS, moment_scale=1.0)
OPTIONS_KF = (1.667, 1.0, 0.625)          # frequency options: 0.15, 0.25, 0.40 Hz
TILE = dict(mu_f=None, eta=1.0)           # a polished patch: same forward friction, no sideways grip
GATE = "good"                             # phase gate for tonic-drive changes (guide section 4.3)


_CPG_CACHE = {}


def make_cpg(p):
    key = (p.N, p.freq, round(p.alpha * p.sinc, 6))
    if key not in _CPG_CACHE:
        _CPG_CACHE[key] = MatsuokaCPG(N=p.N, f_base=p.freq, kappa_amp=p.alpha * p.sinc)
    c = _CPG_CACHE[key]
    new = MatsuokaCPG.__new__(MatsuokaCPG)           # copy the calibrated network, fresh state
    new.__dict__.update({k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in c.__dict__.items()})
    new.reset()
    return new


class HierSim:
    def __init__(self, p=HRL_PARAMS, patches=(), sensing="capacitive", cap_noise=0.0,
                 plant_gain=1.0, seed=1, visual=False, gate=GATE):
        self.p = p
        floor = FloorMap(p.mu_f, p.eta, [(x0, x1, y0, y1, p.mu_f if m is None else m, e)
                                         for (x0, x1, y0, y1, m, e) in patches])
        self.root = Sofa.Core.Node("root")
        self.ctrl = build(self.root, p, visual=visual, controller_cls=HierController,
                          controller_kw=dict(cpg=make_cpg(p), floor=floor, sensing=sensing,
                                             cap_noise=cap_noise, seed=seed))
        self.ctrl.plant_gain = plant_gain
        self.ctrl.cpg.gate = self.ctrl.cpg.GOOD_GATE if gate == "good" else gate
        Sofa.Simulation.init(self.root)
        self.t = 0.0

    def command(self, K_f, u):
        self.ctrl.cpg.set_command(K_f=K_f, u=u)

    def advance(self, T):
        n = int(round(T / self.p.dt))
        for _ in range(n):
            Sofa.Simulation.animate(self.root, self.p.dt)
        self.t += n * self.p.dt
        return self.ctrl.pose()

    def energy(self):
        return self.ctrl.energy

    def close(self):
        Sofa.Simulation.unload(self.root)


def run_brain(brain, T, brain_dt=0.5, goal=None, r_goal=0.15, quiet=True, **kw):
    """Run a brain (callable pose, dt -> (K_f, u)) for up to T seconds."""
    sim = HierSim(**kw)
    pose = sim.ctrl.pose()
    trace = []
    reached = None
    while sim.t < T - 1e-9:
        K_f, u = brain(pose, brain_dt) if sim.t > 0 else (brain.K_f if hasattr(brain, "K_f") else 1.0, 0.5)
        sim.command(K_f, u)
        pose = sim.advance(brain_dt)
        d = None if goal is None else float(np.linalg.norm(pose["centroid"] - np.asarray(goal)))
        trace.append(dict(t=sim.t, head=pose["head"].copy(), c=pose["centroid"].copy(), heading=pose["heading"],
                          K_f=K_f, u=float(np.mean(u)), dist=d, on_patch=pose["on_patch"], energy=sim.energy()))
        if not quiet:
            print(f"  t {sim.t:5.1f}  head ({pose['head'][0]*1e3:7.0f},{pose['head'][1]*1e3:6.0f}) mm  "
                  f"heading {math.degrees(pose['heading']):6.1f}  K_f {K_f:.2f}  u {np.mean(u):.2f}"
                  + (f"  goal {d*1e3:5.0f} mm" if d is not None else "") + f"  patch {pose['on_patch']:.0%}", flush=True)
        if d is not None and d < r_goal:
            reached = sim.t
            break
    res = sim.ctrl.results()
    sim.close()
    return trace, res, reached

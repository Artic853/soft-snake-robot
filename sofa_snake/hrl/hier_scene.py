"""
The four-layer controller in the SOFA GUI.

    runSofa -l SofaPython3 hier_scene.py                       ILOS brain, task goal_left
    HRL_TASK=band_L2 runSofa -l SofaPython3 hier_scene.py      another task (see tasks.py)
    HRL_POLICY=runs/ppoc/best.pt runSofa -l SofaPython3 hier_scene.py   a trained PPOC brain

(Windows: `set HRL_TASK=band_L2` first.)  Press Animate.  Grey = polished patch, green
square = goal.  The console prints the brain's commands every 0.5 s.
"""
import os, sys, math
HERE = os.path.dirname(os.path.abspath(__file__))
for p_ in (HERE, os.path.dirname(HERE)):
    if p_ not in sys.path:
        sys.path.insert(0, p_)
import numpy as np
import Sofa
import sim as S
from snake_scene import build, _write_obj
from hier_controller import HierController, FloorMap
from ilos import ILOSBrain
from tasks import TASKS


class BrainDriver(Sofa.Core.Controller):
    """Calls the layer-4 brain every brain_dt seconds of simulated time."""

    def __init__(self, *a, ctrl=None, brain=None, goal=None, brain_dt=0.5, policy=None, **kw):
        Sofa.Core.Controller.__init__(self, *a, **kw)
        self.ctrl, self.brain, self.goal, self.brain_dt = ctrl, brain, np.asarray(goal), brain_dt
        self.policy = policy; self.option = None
        self.next_t = brain_dt

    def onAnimateEndEvent(self, event):
        c = self.ctrl
        if c.t + 1e-9 < self.next_t:
            return
        self.next_t += self.brain_dt
        pose = c.pose()
        if self.policy is not None:
            obs = policy_obs(c, pose, self.goal)
            self.option, steer, _ = self.policy.act(obs, self.option, deterministic=True)
            K_f, u = S.OPTIONS_KF[self.option], 0.5 + 0.25 * steer
        else:
            K_f, u = self.brain(pose, self.brain_dt)
        c.cpg.set_command(K_f=K_f, u=u)
        d = np.linalg.norm(pose["centroid"] - self.goal)
        print(f"[brain] t {c.t:5.1f} s  K_f {K_f:.2f} ({1/K_f*c.p.freq:.2f} Hz)  u {np.mean(u):.2f}  "
              f"goal {d*1e3:4.0f} mm" + ("  REACHED" if d < 0.15 else ""))


def policy_obs(c, pose, goal):
    """same observation as env.SnakeSofaEnv._obs"""
    v = goal - pose["centroid"]; d = float(np.linalg.norm(v))
    err = (math.atan2(v[1], v[0]) - pose["heading"] + math.pi) % (2 * math.pi) - math.pi
    h = pose["heading"]; t = np.array([math.cos(h), math.sin(h)]); n = np.array([-t[1], t[0]])
    cpg = c.cpg; ph = math.atan2(cpg.ve[0] - cpg.vf[0], cpg.xe[0] - cpg.xf[0])
    return np.concatenate([[math.cos(err), math.sin(err), d], [pose["vel"] @ t / 0.05, pose["vel"] @ n / 0.05],
                           np.clip(pose["k_seen"] / 10.0, -3, 3), [math.cos(ph), math.sin(ph), cpg.K_f - 1.0]]).astype(np.float32)


def createScene(root):
    name = os.environ.get("HRL_TASK", "goal_left")
    task = TASKS[name]
    p = S.HRL_PARAMS
    floor = FloorMap(p.mu_f, p.eta, [(x0, x1, y0, y1, p.mu_f if m is None else m, e) for (x0, x1, y0, y1, m, e) in task["patches"]])
    ctrl = build(root, p, visual=True, controller_cls=HierController, floor_box=(-1.0, 0.75, -0.45, 0.45),
                 controller_kw=dict(cpg=S.make_cpg(p), floor=floor, sensing="capacitive"))
    ctrl.cpg.gate = ctrl.cpg.GOOD_GATE
    g = task["goal"]
    gp = os.path.join(os.path.dirname(HERE), "mesh", "goal.obj")
    _write_obj(gp, [(g[0] - 0.03, g[1] - 0.03, 0.0), (g[0] + 0.03, g[1] - 0.03, 0.0), (g[0] + 0.03, g[1] + 0.03, 0.0),
                    (g[0] - 0.03, g[1] + 0.03, 0.0)], [(0, 1, 2, 3)])
    gn = root.addChild("Goal")
    gn.addObject("MeshOBJLoader", name="loader", filename=gp)
    gn.addObject("OglModel", name="ogl", src="@loader", color=[0.12, 0.48, 0.26, 1.0])
    pol = os.environ.get("HRL_POLICY")
    policy = None
    if pol:
        from ppoc import PPOC
        policy = PPOC(); policy.load(pol)
    brain = ILOSBrain(start=(0.3, 0.0), goal=g)
    root.addObject(BrainDriver(name="brain", ctrl=ctrl, brain=brain, goal=g, policy=policy))
    print(f"[hrl] task {name}: goal {g}, patches {task['patches']}, brain {'PPOC ' + pol if pol else 'ILOS'}")
    return root

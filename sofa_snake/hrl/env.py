"""
Phase 1 of the roadmap: the SOFA snake as a Gymnasium environment for the layer-4 brain.

One environment step = one brain decision = `decision_dt` seconds of SOFA time (0.5 s,
2 Hz).  Inside a step the CPG (layer 3) and the capacitive PI loop (layer 2) run at
200 Hz and SOFA integrates the FEM body (layer 1) at dt = 2 ms.

Action (what the brain sets), a dict:
    "option": Discrete(3)  frequency option -> K_f in (1.667, 1.0, 0.625) = 0.15 / 0.25 / 0.40 Hz
    "steer":  Box(-1, 1)   tonic drive, u = 0.5 + 0.25 * steer, so the FOC range [0.25, 0.75]
                           is the whole action range: the brain cannot quench the wave.

Observation (20 numbers, all things the robot could measure on board or from a
goal beacon; nothing about the floor map is given):
    0-1   cos, sin of the heading error to the goal (goal bearing - direction of travel)
    2     distance from centroid to goal / 1 m
    3-4   centroid velocity along / across the heading, / (50 mm/s)
    5-16  module curvature seen by the capacitive sensors / 10 per m
    17-18 cos, sin of the head oscillator's phase (from x_e - x_f and v_e - v_f)
    19    current K_f - 1

Reward (potential-based, so it does not change which policy is optimal):
    r = (d_prev - d) / 50 mm  - 0.005 per step  - 0.5 x energy [J] in the step
        + 10 on reaching the goal (centroid within 150 mm)
Episode ends at the goal, after T_max, or if the centroid gets 0.5 m further from the goal
than it started (lost).

Task sampling (reset): centroid goal 0.7-1.0 m ahead at a bearing within +/-30 deg; with
probability `p_patch` a polished band (eta = 1) 150-300 mm wide lies across the path.
`options={"task": name}` picks a fixed task from tasks.py instead.
"""
import math
import numpy as np
import gymnasium as gym
from gymnasium import spaces

import sim as S
from tasks import TASKS


class SnakeSofaEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, decision_dt=0.5, T_max=45.0, p_patch=0.5, params=None, sensing="capacitive",
                 cap_noise=0.002, seed=None):
        super().__init__()
        self.decision_dt, self.T_max, self.p_patch = decision_dt, T_max, p_patch
        self.params = params or S.HRL_PARAMS
        self.sensing, self.cap_noise = sensing, cap_noise
        self.action_space = spaces.Dict({"option": spaces.Discrete(len(S.OPTIONS_KF)),
                                         "steer": spaces.Box(-1.0, 1.0, (1,), np.float32)})
        self.observation_space = spaces.Box(-10.0, 10.0, (20,), np.float32)
        self.sim = None

    # ------------------------------------------------------------------ helpers
    def _sample_task(self):
        rng = self.np_random
        d = rng.uniform(0.7, 1.0); b = math.radians(rng.uniform(-30, 30))
        goal = (0.3 - d * math.cos(b), d * math.sin(b))     # centroid starts at (0.3, 0), facing -x
        patches = ()
        if rng.random() < self.p_patch:
            w = rng.uniform(0.15, 0.30); x0 = -rng.uniform(0.25, 0.45)
            patches = ((x0 - w, x0, -2.0, 2.0, None, 1.0),)
        return dict(goal=goal, patches=patches, T=self.T_max)

    def _obs(self, pose):
        g = np.asarray(self.task["goal"])
        v = g - pose["centroid"]; d = float(np.linalg.norm(v))
        bearing = math.atan2(v[1], v[0]); err = (bearing - pose["heading"] + math.pi) % (2 * math.pi) - math.pi
        h = pose["heading"]; t = np.array([math.cos(h), math.sin(h)]); n = np.array([-t[1], t[0]])
        vel = pose["vel"]
        cpg = self.sim.ctrl.cpg
        ph = math.atan2(cpg.ve[0] - cpg.vf[0], cpg.xe[0] - cpg.xf[0])
        o = np.concatenate([[math.cos(err), math.sin(err), d],
                            [vel @ t / 0.05, vel @ n / 0.05],
                            np.clip(pose["k_seen"] / 10.0, -3, 3),
                            [math.cos(ph), math.sin(ph), cpg.K_f - 1.0]]).astype(np.float32)
        return o, d, err

    # ------------------------------------------------------------------ gym API
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        if self.sim is not None:
            self.sim.close()
        name = (options or {}).get("task")
        self.task = dict(TASKS[name]) if name else self._sample_task()
        self.sim = S.HierSim(p=self.params, patches=self.task["patches"], sensing=self.sensing,
                             cap_noise=self.cap_noise, seed=int(self.np_random.integers(1 << 30)))
        self.sim.ctrl.cpg.reset(phase=float(self.np_random.random()))
        pose = self.sim.ctrl.pose()
        obs, d, _ = self._obs(pose)
        self.d0 = self.d_prev = d
        self.E_prev = 0.0
        self.steps = 0
        return obs, dict(task=self.task, dist=d)

    def step(self, action):
        k = int(action["option"]); s = float(np.clip(np.asarray(action["steer"]).ravel()[0], -1, 1))
        K_f = S.OPTIONS_KF[k]; u = 0.5 + 0.25 * s
        self.sim.command(K_f, u)
        pose = self.sim.advance(self.decision_dt)
        self.steps += 1
        obs, d, err = self._obs(pose)
        E = self.sim.energy(); dE = E - self.E_prev; self.E_prev = E
        r = (self.d_prev - d) / 0.05 - 0.005 - 0.5 * dE
        self.d_prev = d
        reached = d < 0.15
        if reached:
            r += 10.0
        lost = d > self.d0 + 0.5
        bad = not np.all(np.isfinite(obs))
        if bad:
            obs = np.nan_to_num(obs); r = -10.0
        terminated = bool(reached or lost or bad)
        truncated = bool(self.sim.t >= self.task["T"] - 1e-9)
        info = dict(dist=d, reached=reached, t=self.sim.t, head=pose["head"].copy(), K_f=K_f, u=u,
                    energy=E, on_patch=pose["on_patch"], heading_err=err)
        return obs, float(r), terminated, truncated, info

    def close(self):
        if self.sim is not None:
            self.sim.close(); self.sim = None

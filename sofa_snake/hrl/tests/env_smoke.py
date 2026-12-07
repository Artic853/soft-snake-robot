"""Phase-1 check: the Gymnasium wrapper resets, steps and reports sensible values."""
import os, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
from gymnasium.utils.env_checker import check_env
from env import SnakeSofaEnv

e = SnakeSofaEnv()
obs, info = e.reset(seed=3)
print("task", info["task"], "obs shape", obs.shape, "dist", round(info["dist"], 3))
assert e.observation_space.contains(obs)
t0 = time.time(); R = 0
for k in range(8):
    a = {"option": k % 3, "steer": np.array([0.0], np.float32)}
    obs, r, term, trunc, info = e.step(a)
    R += r
    print(f"step {k}: r {r:+.3f}  dist {info['dist']:.3f}  K_f {info['K_f']:.3f}  u {info['u']:.2f}  t {info['t']:.1f}")
print(f"8 decisions (4 s simulated) in {time.time()-t0:.0f} s wall; return {R:.2f}")
obs, info = e.reset(options={"task": "band_L2"})
print("fixed task reset ok:", info["task"]["goal"], len(info["task"]["patches"]), "patch")
e.close()

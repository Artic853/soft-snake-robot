"""
Run a trained PPOC brain (deterministic) on a benchmark task in SOFA and plot it the same
way as the ILOS baseline.

    python evaluate.py runs/smoke/latest.pt goal_left
    python evaluate.py runs/ppoc/best.pt band_L2 --T 60

Saves results/ppoc_<task>_<run>.npz and .png.
"""
import os, sys, time, argparse
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np
from env import SnakeSofaEnv
from ppoc import PPOC
from tasks import TASKS
from run_ilos import plot


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("policy"); ap.add_argument("task", choices=sorted(TASKS))
    ap.add_argument("--T", type=float, default=None)
    a = ap.parse_args()
    agent = PPOC(); agent.load(a.policy)
    task = dict(TASKS[a.task])
    if a.T:
        task["T"] = a.T
    e = SnakeSofaEnv(T_max=task["T"], cap_noise=0.0)
    obs, info = e.reset(seed=0, options={"task": a.task})
    e.task["T"] = task["T"]
    e.sim.ctrl.cpg.reset()                         # same start as the ILOS runs
    option, trace, t0, R = None, [], time.time(), 0.0
    while True:
        option, steer, _ = agent.act(obs, option, deterministic=True)
        obs, r, term, trunc, inf = e.step({"option": option, "steer": np.array([steer], np.float32)})
        R += r
        pose = e.sim.ctrl.pose()
        trace.append(dict(t=inf["t"], head=pose["head"], c=pose["centroid"], heading=pose["heading"],
                          K_f=inf["K_f"], u=inf["u"], dist=inf["dist"], on_patch=inf["on_patch"], energy=inf["energy"]))
        print(f"  t {inf['t']:5.1f}  option {option} (K_f {inf['K_f']:.2f})  u {inf['u']:.2f}  goal {inf['dist']*1e3:5.0f} mm", flush=True)
        if term or trunc:
            break
    res = e.sim.ctrl.results()
    reached = trace[-1]["t"] if inf["reached"] else None
    run = os.path.basename(os.path.dirname(os.path.abspath(a.policy)))
    msg = (f"{a.task}: " + (f"goal reached at {reached:.1f} s" if reached else
                            f"goal NOT reached in {trace[-1]['t']:.0f} s (centroid {trace[-1]['dist']*1e3:.0f} mm away)")
           + f", return {R:.1f}, energy {trace[-1]['energy']:.2f} J, wall {time.time()-t0:.0f} s")
    print(msg)
    out = os.path.join(HERE, "results", f"ppoc_{a.task}_{run}")
    np.savez(out + ".npz", trace_t=[t["t"] for t in trace], trace_c=[t["c"] for t in trace],
             trace_u=[t["u"] for t in trace], trace_Kf=[t["K_f"] for t in trace], trace_dist=[t["dist"] for t in trace],
             reached=reached or -1.0, ret=R)
    plot(task, trace, res, out + ".png", f"PPOC brain ({run}): " + msg)
    e.close()


if __name__ == "__main__":
    main()

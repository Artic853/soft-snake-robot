"""
Phase 3 of the roadmap: train the PPOC brain in SOFA.

    python train.py --workers 4 --hours 12            train (one SOFA process per worker)
    python train.py --workers 2 --hours 1 --name try  short run
    python train.py --resume runs/<name>/latest.pt    continue a run
    python train.py --no-prior                        start from scratch (no LOS prior)

Each worker is a separate process with its own SOFA scene (SnakeSofaEnv).  Every update
collects `--steps` decisions per worker (64 x 0.5 s = 32 s of simulated time), then runs
PPOC on the batch.  Progress goes to runs/<name>/log.csv; checkpoints to
runs/<name>/latest.pt and best.pt.

Cost: SOFA runs about 7x slower than real time per core here (dt 2 ms, 1089-node FEM),
so one update of 64 decisions per worker takes ~4 min.  Meaningful training needs
hundreds of updates: plan on a multi-core machine overnight (see HRL_GUIDE.md, section 7).
"""
import os, sys, time, csv, argparse
import multiprocessing as mp
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np


def worker(conn, seed, p_patch):
    import env as E
    e = E.SnakeSofaEnv(p_patch=p_patch)
    obs, info = e.reset(seed=seed)
    conn.send((obs, info))
    while True:
        cmd, arg = conn.recv()
        if cmd == "step":
            obs, r, term, trunc, info = e.step(arg)
            info = {k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in info.items()}
            conn.send((obs, r, term, trunc, info))
        elif cmd == "reset":
            obs, info = e.reset(options=arg)
            conn.send((obs, {"task": str(info["task"])}))
        elif cmd == "close":
            e.close(); conn.close(); return


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=2)
    ap.add_argument("--hours", type=float, default=1.0)
    ap.add_argument("--steps", type=int, default=64, help="decisions per worker per update")
    ap.add_argument("--name", default="ppoc")
    ap.add_argument("--resume", default=None)
    ap.add_argument("--no-prior", action="store_true")
    ap.add_argument("--p-patch", type=float, default=0.5)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()

    from ppoc import PPOC
    agent = PPOC(seed=a.seed)
    out = os.path.join(HERE, "runs", a.name); os.makedirs(out, exist_ok=True)
    if a.resume:
        agent.load(a.resume); print("resumed", a.resume)
    elif not a.no_prior:
        print(f"line-of-sight prior: BC loss {agent.bc_init():.4f}")
    agent.save(os.path.join(out, "init.pt"))

    ctx = mp.get_context("spawn")
    conns, procs = [], []
    for i in range(a.workers):
        p_, c_ = ctx.Pipe()
        pr = ctx.Process(target=worker, args=(c_, a.seed * 100 + i, a.p_patch), daemon=True); pr.start()
        conns.append(p_); procs.append(pr)
    obs = [c.recv()[0] for c in conns]
    option = [None] * a.workers
    ep_ret = [0.0] * a.workers; ep_len = [0] * a.workers
    finished = []                     # (return, length, reached, final dist)
    logf = open(os.path.join(out, "log.csv"), "a", newline=""); log = csv.writer(logf)
    if os.path.getsize(os.path.join(out, "log.csv")) == 0:
        log.writerow(["update", "wall_s", "sim_s", "episodes", "mean_return", "success_rate", "mean_final_dist",
                      "opt_share_0.15Hz", "opt_share_0.25Hz", "opt_share_0.40Hz", "l_q", "l_pi", "l_beta", "l_o"])
    t0 = time.time(); upd = 0; best = -1e9; sim_s = 0.0
    while time.time() - t0 < a.hours * 3600:
        buf = {k: [[] for _ in range(a.workers)] for k in
               ("obs", "next_obs", "option", "a", "logp_a", "new", "logp_o", "reward", "done", "trunc")}
        for _ in range(a.steps):
            acts = []
            for i in range(a.workers):
                w, s, bk = agent.act(obs[i], option[i])
                option[i] = w; acts.append((w, s, bk))
                conns[i].send(("step", {"option": w, "steer": np.array([s], np.float32)}))
            for i in range(a.workers):
                nobs, r, term, trunc, info = conns[i].recv()
                w, s, bk = acts[i]
                for k, v in (("obs", obs[i]), ("next_obs", nobs), ("option", w), ("a", bk["a"]), ("logp_a", bk["logp_a"]),
                             ("new", float(bk["new"])), ("logp_o", bk["logp_o"]), ("reward", r),
                             ("done", float(term)), ("trunc", float(trunc))):
                    buf[k][i].append(v)
                ep_ret[i] += r; ep_len[i] += 1; sim_s += 0.5
                if term or trunc:
                    finished.append((ep_ret[i], ep_len[i], bool(info["reached"]), info["dist"]))
                    ep_ret[i], ep_len[i], option[i] = 0.0, 0, None
                    conns[i].send(("reset", None)); nobs = conns[i].recv()[0]
                obs[i] = nobs
            # cut the rollout at the batch boundary: bootstrap from next_obs
        for i in range(a.workers):
            buf["trunc"][i][-1] = 1.0
        batch = {k: np.concatenate([np.asarray(v[i]) for i in range(a.workers)]) for k, v in buf.items()}
        st = agent.update(batch)
        upd += 1
        recent = finished[-20:]
        mr = float(np.mean([f[0] for f in recent])) if recent else float("nan")
        sr = float(np.mean([f[2] for f in recent])) if recent else float("nan")
        fd = float(np.mean([f[3] for f in recent])) if recent else float("nan")
        share = np.bincount(batch["option"].astype(int), minlength=3) / len(batch["option"])
        log.writerow([upd, round(time.time() - t0), sim_s, len(finished), mr, sr, fd, *np.round(share, 3),
                      st["l_q"], st["l_pi"], st["l_beta"], st["l_o"]]); logf.flush()
        print(f"update {upd:4d}  wall {time.time()-t0:6.0f} s  sim {sim_s:7.0f} s  episodes {len(finished):4d}  "
              f"return {mr:7.2f}  success {sr:4.0%}  final dist {fd:5.2f} m  options {np.round(share,2)}", flush=True)
        agent.save(os.path.join(out, "latest.pt"))
        if recent and mr > best:
            best = mr; agent.save(os.path.join(out, "best.pt"))
    for c in conns:
        c.send(("close", None))
    logf.close()


if __name__ == "__main__":
    main()

"""
Re-tune Rev E's gait for the stick-slip belly with the fast rod model (Py-DiSMech), to be
confirmed in SOFA: frequency x bend command, 12 s runs.

    python rodsim/sweep_bristle.py run | table
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
FREQS = (0.25, 0.30, 0.35, 0.40)
ALPHAS = (10.0, 11.0, 12.0, 13.0)


def run():
    import dismech_snake as D
    for f in FREQS:
        for a in ALPHAS:
            tag = f"sw_f{f:.2f}_a{a:.0f}"
            if not os.path.exists(os.path.join(HERE, "out", f"dismech_{tag}.json")):
                D.run("reve", 12.0, tag=tag, friction_model="bristle", freq=f, alpha=a)


def table():
    print("Py-DiSMech, Rev E with the stick-slip belly: speed [mm/s]")
    print("freq \\ bend " + " ".join(f"{a:>7.0f}" for a in ALPHAS))
    best = None
    for f in FREQS:
        row = []
        for a in ALPHAS:
            fn = os.path.join(HERE, "out", f"dismech_sw_f{f:.2f}_a{a:.0f}.json")
            v = json.load(open(fn))["speed_mm_s"] if os.path.exists(fn) else float("nan")
            row.append(v)
            if v == v and (best is None or v > best[0]):
                best = (v, f, a)
        print(f"{f:>6.2f} Hz   " + " ".join(f"{v:>7.1f}" for v in row))
    print("best", best)
    return best


if __name__ == "__main__":
    run() if sys.argv[1] == "run" else table()

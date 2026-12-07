"""
Element-count convergence of both rod models (preset reve, stick-slip belly, 12 s).
30 elements (20 mm) cannot resolve the 10 mm gaps between the strips, so it is not used.

    python rodsim/convergence.py [elastica|dismech|both]   -> out/conv_<sim>_<n>.json
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)

NS = (60, 120)


def main(which="both"):
    for n in NS:
        if which in ("elastica", "both"):
            import elastica_snake as E
            E.run("reve", 12.0, n_el=n, tag=f"conv_{n}")
        if which in ("dismech", "both"):
            import dismech_snake as D
            D.run("reve", 12.0, n_el=n, tag=f"conv_{n}")


def table():
    out = os.path.join(HERE, "out")
    print(f"{'elements':>9} {'PyElastica':>12} {'Py-DiSMech':>12}   mm/s (and computer time for 12 s)")
    for n in NS:
        row = []
        for pre in ("elastica", "dismech"):
            f = os.path.join(out, f"{pre}_conv_{n}.json")
            row.append(json.load(open(f)) if os.path.exists(f) else None)
        print(f"{n:>9} " + " ".join(f"{r['speed_mm_s']:>7.1f} ({r['wall_s']:3.0f}s)" if r else f"{'-':>12}" for r in row))


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "table":
        table()
    else:
        main(sys.argv[1] if len(sys.argv) > 1 else "both")

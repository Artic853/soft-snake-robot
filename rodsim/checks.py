"""
Quick health checks for the rod simulators, to run after any change (wsl/run.sh checks).

    python rodsim/checks.py          -> PASS / FAIL lines, exit code 1 if anything failed

1. stiction: Rev E lying still on a 2 deg slope must not slide (< 0.5 mm in 4 s) with the
   stick-slip belly, in both rod models (holdtest.py);
2. smoke: 4 s of Rev E in both rod models must stay finite and crawl forward;
3. agreement: over those 4 s the two rod models must travel within 35 % of each other.
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)

fails = []


def check(name, ok, detail):
    print(f"{'PASS' if ok else 'FAIL'}  {name:42s} {detail}", flush=True)
    if not ok:
        fails.append(name)


def main():
    import holdtest
    holdtest.main(4.0)
    h = json.load(open(os.path.join(HERE, "out", "holdtest.json")))
    for sim in ("PyElastica", "Py-DiSMech"):
        d = abs(h[f"{sim}|bristle"])
        check(f"{sim}: holds still on a 2 deg slope", d < 0.5, f"slid {d:.2f} mm in 4 s")
    import elastica_snake as E, dismech_snake as D
    dx = {}
    for sim, M in (("PyElastica", E), ("Py-DiSMech", D)):
        r = M.run("reve", 4.0, tag="check")
        dx[sim] = r["dx_mm"]
        check(f"{sim}: 4 s of Rev E is finite", math.isfinite(r["dx_mm"]), f"{r['wall_s']:.0f} s computer time")
        check(f"{sim}: crawls forward", r["dx_mm"] > 5.0, f"{r['dx_mm']:.1f} mm in 4 s")
    a, b = dx["PyElastica"], dx["Py-DiSMech"]
    rel = abs(a - b) / max(abs(a), abs(b), 1e-9)
    check("rod models agree on Rev E", rel < 0.35, f"{a:.1f} vs {b:.1f} mm ({rel:.0%} apart)")
    print("ALL PASSED" if not fails else f"{len(fails)} FAILED: " + ", ".join(fails))
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())

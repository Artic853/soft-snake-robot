"""
Studies run in the rod models (IMPROVED.md, round 2):

    python rodsim/study.py run <group> [part/parts]   -> out/st_<group>_<tag>_<sim>.json
    python rodsim/study.py table <group>

groups
  camera  how to steady the camera head: head-hold gain, its rate term, a quieter head module
  camera2 a second round around the best of the first
  steer   steering by a curvature bias on every module: turn rate and radius
  sens    +-20 % on every uncertain input (belly grip, scale flex, damping, stiffness,
          strip force): how much the speed moves
  margin  weaker strips / grippier belly with a smaller bend command: how much is recovered
  r75     the 75-layer Rev E (preset reve75): 40 s and steering
  long    Rev E for 40 s: the speed of each gait cycle, to see how steady it is
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import numpy as np

OUT = os.path.join(HERE, "out")
B = dict(friction_model="bristle")


def _sens():
    from common import load_preset
    p = load_preset("reve")
    cases = [("dismech", "nominal", {})]
    for k, lab in (("mu_f", "forward grip"), ("mu_b_ratio", "backward grip"), ("eta", "sideways grip"),
                   ("z0_bristle", "scale flex z0"), ("rayleigh_k", "silicone damping"), ("Es", "silicone stiffness"),
                   ("strip_gain", "strip force"), ("tau", "strip lag")):
        for f in (0.8, 1.2):
            cases.append(("dismech", f"{k}_{f:.1f}", {k: getattr(p, k) * f}))
    return cases


GROUPS = {
    "camera": [(s, tag, ch) for s in ("dismech",) for tag, ch in (
        ("hold0", dict(head_stab=0.0)),
        ("hold4", {}),                                    # the reve preset (head_stab -4)
        ("hold8", dict(head_stab=-8.0)),
        ("taper05", dict(head_stab=0.0, head_taper=0.5)),
        ("taper03", dict(head_stab=0.0, head_taper=0.3)),
        ("hold4_taper05", dict(head_taper=0.5)),
        ("hold4_dm1", dict(head_stab_d=-1.0)),
        ("hold4_dp1", dict(head_stab_d=1.0)),
    )],
    "camera2": [(s, tag, ch) for s in ("dismech",) for tag, ch in (
        ("hold4_dm2", dict(head_stab_d=-2.0)),
        ("hold4_dm3", dict(head_stab_d=-3.0)),
        ("hold8_dm2", dict(head_stab=-8.0, head_stab_d=-2.0)),
        ("taper06", dict(head_stab=0.0, head_taper=0.6)),
        ("taper07_hold2_dm1", dict(head_stab=-2.0, head_taper=0.7, head_stab_d=-1.0)),
        ("taper06_hold2", dict(head_stab=-2.0, head_taper=0.6)),
    )],
    "margin": [("dismech", tag, ch) for tag, ch in (
        ("sg08_a11", None), ("sg08_a10", None), ("muf12_a11", None), ("sg08_a9", None))],
    "steer": [(s, tag, ch) for s in ("dismech", "elastica") for tag, ch in (
        ("turn0", {}), ("turn2", dict(turn=2.0)), ("turn4", dict(turn=4.0)), ("turnm4", dict(turn=-4.0)))],
    "sens": None,
    "long": [(s, "reve40", dict(T=40.0)) for s in ("dismech", "elastica")],
    "r75": [("dismech", "long40", dict(preset="reve75", T=40.0)), ("dismech", "turn4", dict(preset="reve75", turn=4.0)),
            ("elastica", "long40", dict(preset="reve75", T=40.0))],
}


def _margin():
    from common import load_preset
    p = load_preset("reve")
    return [("dismech", "sg08_a11", dict(strip_gain=p.strip_gain * 0.8, alpha=11.0)),
            ("dismech", "sg08_a10", dict(strip_gain=p.strip_gain * 0.8, alpha=10.0)),
            ("dismech", "sg08_a9", dict(strip_gain=p.strip_gain * 0.8, alpha=9.0)),
            ("dismech", "muf12_a11", dict(mu_f=p.mu_f * 1.2, alpha=11.0)),
            ("dismech", "L75", dict(n_layers=75)),
            ("dismech", "L75_sg08", dict(n_layers=75, strip_gain=p.strip_gain * 0.8)),
            ("dismech", "L75_muf12", dict(n_layers=75, mu_f=p.mu_f * 1.2))]


def cases(group):
    return _sens() if group == "sens" else _margin() if group == "margin" else GROUPS[group]


def run(group, part=None):
    cs = cases(group)
    if part:
        i, n = map(int, part.split("/"))
        cs = cs[i::n]
    for sim, tag, ch in cs:
        ch = dict(B, **ch)
        T = ch.pop("T", 12.0)
        preset = ch.pop("preset", "reve")
        name = f"st_{group}_{tag}"
        if sim == "elastica":
            import elastica_snake as M
        else:
            import dismech_snake as M
        r = M.run(preset, T, tag=name, **ch)
        print("RESULT", sim, name, round(r["speed_mm_s"], 1), "sway", round(r["head_sway_deg"], 1),
              "turn", round(r["turn_rate_deg_s"], 2), flush=True)


def load(group):
    rows = []
    for sim, tag, ch in cases(group):
        pre = "dismech" if sim == "dismech" else "elastica"
        f = os.path.join(OUT, f"{pre}_st_{group}_{tag}.json")
        if os.path.exists(f):
            d = json.load(open(f)); d["tag"] = tag; d["simname"] = sim; d["changes"] = {k: v for k, v in ch.items()}
            rows.append(d)
    return rows


def cycle_speeds(pre, name, freq=0.30):
    d = np.load(os.path.join(OUT, f"{pre}_{name}.npz"))
    t, c = d["t"], d["cent"]
    Tc = 1.0 / freq
    edges = np.arange(Tc, t[-1] + 1e-9, Tc)
    v = []
    for a, b in zip(edges[:-1], edges[1:]):
        ia, ib = np.argmin(abs(t - a)), np.argmin(abs(t - b))
        v.append(-(c[ib, 0] - c[ia, 0]) / (t[ib] - t[ia]) * 1e3)
    return np.array(v)


def table(group):
    rows = load(group)
    if group == "long":
        for r in rows:
            pre = "dismech" if r["simname"] == "dismech" else "elastica"
            v = cycle_speeds(pre, r["name"])
            print(f"{r['sim']:11s} 40 s: {r['speed_mm_s']:6.1f} mm/s overall; per gait cycle "
                  f"{v.mean():.1f} +- {v.std():.1f} (min {v.min():.1f}, max {v.max():.1f}, {len(v)} cycles); "
                  f"12 s window {cycle_speeds(pre, r['name'])[:3].mean():.1f}")
        return rows
    if group == "sens":
        nom = next((r for r in rows if r["tag"] == "nominal"), None)
        v0 = nom["speed_mm_s"] if nom else float("nan")
        print(f"nominal {v0:.1f} mm/s")
        for r in rows:
            if r["tag"] != "nominal":
                print(f"{r['tag']:18s} {r['speed_mm_s']:6.1f} mm/s  ({(r['speed_mm_s'] / v0 - 1) * 100:+5.1f} %)  sway {r['head_sway_deg']:5.1f}")
        return rows
    for r in rows:
        print(f"{r['sim']:11s} {r['tag']:16s} speed {r['speed_mm_s']:6.1f} (path {r['path_speed_mm_s']:6.1f}) mm/s  "
              f"camera +-{r['head_sway_deg']:5.1f} deg  turn {r['turn_rate_deg_s']:+6.2f} deg/s  "
              f"radius {r['turn_radius_mm']:7.0f} mm  power {r['power_mW']:5.0f} mW")
    return rows


if __name__ == "__main__":
    if sys.argv[1] == "run":
        run(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    else:
        table(sys.argv[2])

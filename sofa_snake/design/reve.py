"""
Rev E design runs: the heavier, fully equipped snake (REV_E.md).

    python design/reve.py run <name> [T]      -> design/reve/<name>.json
    python design/reve.py list | table

Every run starts from the preset reve_base (76 g: 16 mm tall body, 40-layer films held in
height, scale belly, real driver, self-clearing electrodes, 0.2 mm bumps, camera head,
converter, 200 mAh battery, one switch board per module, 3-wire bus).
Speed is measured over the steady part (after the first gait cycle).
"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT); sys.path.insert(0, HERE)
import numpy as np

OUT = os.path.join(HERE, "reve"); os.makedirs(OUT, exist_ok=True)

CONFIGS = {
    # reference points
    "revd_full_flat": ("revd_full", dict(rocks=())),          # Rev D as it was (51.5 g)
    "base":           ("reve_base", {}),                       # heavier, gait unchanged
    # gait frequency
    "f035":           ("reve_base", dict(freq=0.35)),
    "f050":           ("reve_base", dict(freq=0.50)),
    "f070":           ("reve_base", dict(freq=0.70)),
    # stronger strips for the extra weight
    "L60":            ("reve_base", dict(n_layers=60)),
    "L60_f035":       ("reve_base", dict(n_layers=60, freq=0.35)),
    "L60_f050":       ("reve_base", dict(n_layers=60, freq=0.50)),
    # bigger bend command
    "a12_f035":       ("reve_base", dict(alpha=12.0, freq=0.35)),
    "L60_a12_f050":   ("reve_base", dict(n_layers=60, alpha=12.0, freq=0.50)),
}

# where the electronics go: rigid FR4 boards lock the body under them
def _payload(boards="flex", head="flex", batt="flex"):
    out = [(0.000, 0.040, 0.0050, "camera + IMU + MCU/radio", head),
           (0.040, 0.090, 0.0045, "HV converter 500 V 0.5 W", head),
           (0.540, 0.600, 0.0055, "1S LiPo 200 mAh", batt)]
    if boards == "joints":      # 10 mm boards over the passive gaps between electrodes
        out += [(0.050 * m - 0.005, 0.050 * m + 0.005, 0.00035, f"HV switch board {m}", "rigid") for m in range(1, 12)]
        out += [(0.590, 0.600, 0.00035, "HV switch board 12", "rigid")]
    else:                       # 30 mm boards over the strips
        out += [(0.010 + 0.050 * m, 0.040 + 0.050 * m, 0.00035, f"HV switch board {m + 1}", boards) for m in range(12)]
    out.append((0.000, 0.600, 0.0012, "3-wire bus (HV, GND, data)", "flex"))
    return tuple(out)


CONFIGS.update({
    # round 2: around the best of round 1 (60 layers, 0.25-0.35 Hz)
    "L60_f030":       ("reve_base", dict(n_layers=60, freq=0.30)),
    "L60_a11":        ("reve_base", dict(n_layers=60, alpha=11.0)),
    "L60_a11_f030":   ("reve_base", dict(n_layers=60, alpha=11.0, freq=0.30)),
    "L80":            ("reve_base", dict(n_layers=80)),
    "L80_f030":       ("reve_base", dict(n_layers=80, freq=0.30)),
    "L80_a11_f030":   ("reve_base", dict(n_layers=80, alpha=11.0, freq=0.30)),
    "L60_eta15":      ("reve_base", dict(n_layers=60, eta=15.0)),
    "L60_lam045_f035": ("reve_base", dict(n_layers=60, lam=0.45, freq=0.35)),
})

BEST = dict(n_layers=60, alpha=11.0, freq=0.30)
CONFIGS.update({
    # round 3: combine the winners
    "best_eta15":       ("reve_base", dict(BEST, eta=15.0)),
    "best_a12":         ("reve_base", dict(BEST, alpha=12.0)),
    "best_eta15_a12":   ("reve_base", dict(BEST, eta=15.0, alpha=12.0)),
    # where the electronics can go (on the round-2 best)
    "rigid_on_strips":  ("reve_base", dict(BEST, payload=_payload("rigid", "rigid", "rigid"))),
    "rigid_at_joints":  ("reve_base", dict(BEST, payload=_payload("joints", "rigid", "rigid"))),
    "rigid_pods_only":  ("reve_base", dict(BEST, payload=_payload("flex", "rigid", "rigid"))),
    # camera head stabilisation (sign check, then gain)
    "best_stab_p15":    ("reve_base", dict(BEST, head_stab=15.0)),
    "best_stab_m15":    ("reve_base", dict(BEST, head_stab=-15.0)),
    "reve_stab_m8":     ("reve", dict(head_stab=-8.0)),
    "reve_stab_m25":    ("reve", dict(head_stab=-25.0)),
    # the final preset (head_stab -8 included), 16 s, and with 3 rocks in its path
    "reve_final":       ("reve", {}),
    # IMPROVED.md: stick-slip belly friction and a 4 ms step
    "imp_reg_dt4":      ("reve", dict(dt=4e-3)),
    "imp_bristle_dt2":  ("reve", dict(friction_model="bristle")),
    "imp_bristle_dt4":  ("reve", dict(friction_model="bristle", dt=4e-3)),
    "imp_bristle_dt1":  ("reve", dict(friction_model="bristle", dt=1e-3)),
    # every comparison design again with the stick-slip belly (IMPROVED.md)
    "b_revd":           ("revd_full", dict(rocks=(), friction_model="bristle")),
    "b_base":           ("reve_base", dict(friction_model="bristle")),
    "b_eta10":          ("reve_base", dict(BEST, friction_model="bristle")),
    "b_eta15_nostab":   ("reve", dict(friction_model="bristle", head_stab=0.0)),
    "b_eta10_stab":     ("reve", dict(friction_model="bristle", eta=10.0)),
    "b_stab_m4":        ("reve", dict(friction_model="bristle", head_stab=-4.0)),
    "b_a12_nostab":     ("reve", dict(friction_model="bristle", head_stab=0.0, alpha=12.0)),
    "b_a12_stab_m4":    ("reve", dict(friction_model="bristle", head_stab=-4.0, alpha=12.0)),
    "b_reve":           ("reve", {}),        # the final preset (= b_a12_stab_m4)
    "b_rigid":          ("reve_base", dict(BEST, friction_model="bristle", payload=_payload("rigid", "rigid", "rigid"))),
    "imp_slope2_reg":   ("reve", dict(slope_deg=2.0, mu_b_ratio=5.0, dt=4e-3)),
    "imp_slope2_bristle": ("reve", dict(slope_deg=2.0, mu_b_ratio=5.0, friction_model="bristle", dt=4e-3)),
    "imp_slope5_bristle": ("reve", dict(slope_deg=5.0, mu_b_ratio=10.0, friction_model="bristle", dt=4e-3)),
    # round 2 (IMPROVED.md): long run, steering, camera
    "r2_long40":        ("reve", {}),                               # run with T=40
    "r2_turn4":         ("reve", dict(turn=4.0)),
    "r2_hold8":         ("reve", dict(head_stab=-8.0)),
    "r2_taper05":       ("reve", dict(head_stab=0.0, head_taper=0.5)),
    "r2_hold4_dm1":     ("reve", dict(head_stab_d=-1.0)),
    "r2_t07_h2_dm1":    ("reve", dict(head_taper=0.7, head_stab=-2.0, head_stab_d=-1.0)),
    "r2_t08_h4_dm1":    ("reve", dict(head_taper=0.8, head_stab_d=-1.0)),
    "r2_sg08":          ("reve", dict(strip_gain=0.8)),               # strips 20 % weaker than modelled
    "r2_L75":           ("reve", dict(n_layers=75)),
    "r2_L75_sg08":      ("reve", dict(n_layers=75, strip_gain=0.8)),
    "r3_reve75_long40": ("reve75", {}),                             # run with T=40
    "r3_reve75_turn4":  ("reve75", dict(turn=4.0)),
    "r3_reve_long40":   ("reve", {}),                               # run with T=40 (preset with the rate term)
    "reve_rocks":       ("reve", dict(rocks=((-0.06, 0.010, 0.010, 0.008, 3), (-0.20, -0.035, 0.014, 0.010, 4),
                                             (-0.30, 0.045, 0.012, 0.009, 5)))),
})


def run(name, T=12.0):
    from full_runs import run as frun
    preset, extra = CONFIGS[name]
    r = frun(preset, T=T, extra=extra, out=OUT, tag=name)
    d = np.load(os.path.join(OUT, name + ".npz"))
    t, cx = d["t"], d["cx"]
    from params import PRESETS
    f = extra.get("freq", PRESETS[preset].freq)       # (was 0.25 for every run: see respeed())
    sel = t >= 1.0 / f
    v = float(-(cx[-1] - cx[sel][0]) / (t[-1] - t[sel][0]))      # forward = -x
    r["speed_mm_s"] = v * 1e3
    r["freq"] = f
    json.dump(r, open(os.path.join(OUT, name + ".json"), "w"), indent=1)
    print(f"{name}: {v*1e3:.1f} mm/s", flush=True)


def respeed():
    """recompute the speed of every saved run over t >= one gait cycle of its own frequency
    (runs made before this fix measured from t = 4 s whatever the frequency)"""
    from params import PRESETS
    for name, (preset, extra) in CONFIGS.items():
        fj, fn = os.path.join(OUT, name + ".json"), os.path.join(OUT, name + ".npz")
        if not (os.path.exists(fj) and os.path.exists(fn)):
            continue
        d = np.load(fn); t, cx = d["t"], d["cx"]
        f = extra.get("freq", PRESETS[preset].freq)
        sel = t >= 1.0 / f
        r = json.load(open(fj))
        r["speed_mm_s_t4"] = r.get("speed_mm_s_t4", r["speed_mm_s"])
        r["speed_mm_s"] = float(-(cx[-1] - cx[sel][0]) / (t[-1] - t[sel][0])) * 1e3
        r["freq"] = f
        json.dump(r, open(fj, "w"), indent=1)
        print(f"{name:20s} {r['speed_mm_s_t4']:6.1f} -> {r['speed_mm_s']:6.1f} mm/s")


def table():
    rows = [json.load(open(os.path.join(OUT, f))) for f in sorted(os.listdir(OUT)) if f.endswith(".json")]
    for r in sorted(rows, key=lambda r: -r.get("speed_mm_s", 0)):
        print(f"{r['name']:16s} speed {r.get('speed_mm_s', 0):6.1f} mm/s  ({r.get('speed_mm_s', 0)/600:5.3f} BL/s)  "
              f"dist {r['dx_mm']:6.0f} mm in {r['T']:.0f} s  amp {r['amp']:5.1f}/{r['cmd']:4.1f}  roll {r['roll_deg']:4.1f}  "
              f"failed {r['failed']}  mass {r['mass_g']:5.1f} g  power {r['power_mW']:6.1f} mW")


if __name__ == "__main__":
    if sys.argv[1] == "run":
        T = 12.0
        names = []
        for a in sys.argv[2:]:
            if a.startswith("T="):
                T = float(a[2:])
            else:
                names.append(a)
        for n in names:
            run(n, T)
    elif sys.argv[1] == "respeed":
        respeed()
    elif sys.argv[1] == "list":
        print("\n".join(CONFIGS))
    else:
        table()

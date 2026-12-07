"""Open-loop checks in SOFA: straight crawl (u = 0.5) and constant bias (u = 0.65, 0.35).
Reports heading change, which fixes the steering sign used by ILOS, and compares
capacitive curvature with mesh curvature."""
import os, sys, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
from sim import HierSim

def trial(u, T=16.0):
    sim = HierSim()
    sim.command(1.0, u)
    h0 = None; kc = []; km = []
    while sim.t < T - 1e-9:
        pose = sim.advance(0.5)
        if sim.t >= 4.0 and h0 is None:
            h0 = (sim.t, pose["heading"], pose["centroid"].copy())
        if sim.t >= 4.0:
            kc.append(sim.ctrl.k_cap.copy()); km.append(sim.ctrl.k_mesh.copy())
    c0 = h0[2]; c1 = pose["centroid"]
    dpsi = math.degrees((pose["heading"] - h0[1] + math.pi) % (2 * math.pi) - math.pi)
    kc, km = np.array(kc), np.array(km)
    err = float(np.sqrt(np.mean((kc - km) ** 2)))
    res = sim.ctrl.results(); sim.close()
    return dict(u=u, dpsi=dpsi, rate=dpsi / (T - h0[0]), dist=float(np.linalg.norm(c1 - c0)),
                cap_rms=err, cap_scale=float(np.sum(kc * km) / np.sum(km * km)), res=res)

if __name__ == "__main__":
    us = [float(a) for a in sys.argv[1:]] or [0.5, 0.65, 0.35]
    for u in us:
        r = trial(u)
        print(f"u {r['u']:.2f}: heading change {r['dpsi']:6.1f} deg over 12 s ({r['rate']:5.2f} deg/s), "
              f"centroid moved {r['dist']*1e3:5.0f} mm; capacitive vs mesh curvature: RMS {r['cap_rms']:.2f} 1/m, "
              f"scale {r['cap_scale']:.3f}", flush=True)
        np.savez(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "results", f"openloop_u{u:.2f}.npz"),
                 **{k: v for k, v in r["res"].items()})

"""Layer-3 checks: frequency vs K_f, phase lag, amplitude, steering bias vs u, FOC range."""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import numpy as np
from cpg import MatsuokaCPG

def main(plot=None):
    c = MatsuokaCPG()
    print(f"tau_r {c.tau_r:.3f} s, tau_a {c.tau_r*c.ratio:.3f} s; per-module output gains {np.round(c.gain,2)}")
    out = {}
    for K in (0.625, 1.0, 1.667):
        c.set_command(K_f=K, u=0.5); m = c.measure()
        print(f"K_f {K:5.3f}: f {m['f']:.3f} Hz, lag {m['lag'].mean():5.1f} deg ({m['lag'].min():.1f}..{m['lag'].max():.1f}), "
              f"amplitude {m['amp'].mean():.2f} 1/m (spread {m['amp'].std():.2f})")
        out[f"K{K}"] = m
    us = np.linspace(0.05, 0.95, 19); dc = []; amp = []
    for u in us:
        c.foc_c = 1.0; c.set_command(K_f=1.0, u=u); m = c.measure()
        dc.append(m["dc"].mean()); amp.append(m["amp"].mean())
    c.foc_c = 0.75
    dc, amp = np.array(dc), np.array(amp)
    sel = (us >= 0.25) & (us <= 0.75)
    fit = np.polyfit(us[sel], dc[sel], 1); res = dc[sel] - np.polyval(fit, us[sel])
    print(f"bias: DC curvature = {fit[0]:.2f} (u - {-fit[1]/fit[0]:.3f}) 1/m inside the FOC range, "
          f"max deviation from the line {np.abs(res).max():.2f} 1/m (R^2 {1-res.var()/dc[sel].var():.4f})")
    for u, d, a in zip(us, dc, amp):
        print(f"   u {u:4.2f}: DC {d:6.2f}  amplitude {a:5.2f}  {'oscillates' if a > 1 else 'QUENCHED'}")
    np.savez(plot or "cpg_check.npz", us=us, dc=dc, amp=amp, **{k + "_rec": v["rec"] for k, v in out.items()},
             **{k + "_t": v["t"] for k, v in out.items()})

if __name__ == "__main__":
    main(sys.argv[1] if len(sys.argv) > 1 else None)

"""
Virtual bench tests: the same SOFA model as the snake, set up like the lab tests in
ident/README.md, so that fitting them to measurements calibrates the model end to end
(the fitted values include whatever the mesh gets wrong).

  ringdown(p)      100 mm piece of bare body floating on brine, clamped at one end, plucked
                   sideways and released: tip motion vs time -> silicone modulus Es (ring
                   frequency) and Rayleigh damping rayleigh_k (decay)
  strip_bend(p, V) 100 mm piece with its films, floating, left strips held at V: strip
                   curvature -> the strips' force gain (strip_gain)
"""
import os, sys, dataclasses
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)


def _piece(p, **kw):
    return dataclasses.replace(p, L=0.100, N=2, nx=2 * round(p.ell / (p.L / (p.nx - 1))) + 1,
                               linear_solver="ldl", **kw)


def ringdown(p, T=12.0, dt=2e-3, every=0.02, hold=3.0, defl=5e-3):
    """In-plane pluck test of a 100 mm bare-body sample floating on brine (no gravity in the
    bending plane), clamped at one end: the tip is held 5 mm to the side, then released.
    Returns t (from release) and the tip's sideways position [m].  The sample rings at
    about 0.5 Hz, close to the gait, which matters because stiffness-proportional damping
    grows with frequency."""
    import Sofa, Sofa.Simulation
    from snake_scene import build
    # bare silicone sample, meshed exactly like the model being identified (same body model,
    # same cells, same mesh factor), with no strips
    q = _piece(p, laminate="homogenised", Ea=1e-9, fem_E_factor=p.E_factor, dt=dt, payload=())
    root = Sofa.Core.Node("root")
    ctrl = build(root, q, gravity=False, ground=False, gait=False, static_u=0.0, visual=False)
    root.addObject("RequiredPlugin", name="Sofa.Component.Constraint.Projective")
    idx = ctrl.idx
    S = root.Snake
    S.addObject("FixedProjectiveConstraint", indices=[int(i) for i in idx[:, :, 0].ravel()])
    tip = idx[:, :, -1].ravel()
    # tip force that gives about defl of static deflection (cantilever: F = 3 EI d / L^3)
    F = 3 * q.Es * q.I_section * defl / q.L ** 3
    pl = S.addObject("ConstantForceField", name="pluck", indices=[int(i) for i in tip],
                     forces=[[0.0, F / len(tip), 0.0]] * len(tip), showArrowSize=0.0)
    Sofa.Simulation.init(root)
    S.ode.rayleighMass.value = 3.0                    # settle quickly while held
    for _ in range(int(hold / dt)):
        Sofa.Simulation.animate(root, dt)
    S.ode.rayleighMass.value = 0.0
    with pl.forces.writeableArray() as fa:
        fa[:] = 0.0
    ts, ys = [], []
    nxt = 0.0
    for i in range(int(T / dt)):
        Sofa.Simulation.animate(root, dt)
        t = (i + 1) * dt
        if t >= nxt - 1e-12:
            nxt += every
            ts.append(t); ys.append(float(S.dofs.position.array()[tip, 1].mean()))
    Sofa.Simulation.unload(root)
    return np.array(ts), np.array(ys)


def strip_bend(p, volts, T=4.0, dt=2e-3):
    """strip curvature [1/m] of a floating 100 mm piece with its left strips at each voltage"""
    import Sofa, Sofa.Simulation
    from snake_scene import build
    out = []
    for V in volts:
        q = _piece(p, tau=0.02, dt=dt, payload=(), I_drive=0.0, P_max=0.0, breakdown=False, creep_beta=0.0)
        root = Sofa.Core.Node("root")
        ctrl = build(root, q, gravity=False, ground=False, gait=False, static_u=[V * V, V * V], visual=False)
        root.Snake.ode.rayleighMass.value = 10.0
        Sofa.Simulation.init(root)
        for _ in range(int(T / dt)):
            Sofa.Simulation.animate(root, dt)
        _, _, _, k_strip = ctrl.measure(root.Snake.dofs.position.array())
        out.append(float(np.mean(np.abs(k_strip))))
        Sofa.Simulation.unload(root)
    return np.array(out)


def ring_features(t, y):
    """final sag, ring frequency and damping ratio of a ring-down record"""
    n = len(t)
    sag = float(np.mean(y[int(0.85 * n):])) if n > 20 else 0.0
    z = y - sag
    # light smoothing, then: period from zero crossings, one peak per half-cycle between
    # crossings, logarithmic decrement from the peak envelope
    k = 5
    zs = np.convolve(z, np.ones(k) / k, mode="same")
    zc = np.where(np.diff(np.sign(zs)) != 0)[0]
    zc = zc[(zc > k) & (zc < n - k)]
    if len(zc) < 4:
        return dict(sag=sag, freq=np.nan, zeta=np.nan)
    tz = t[zc]
    period = 2 * float(np.median(np.diff(tz)))
    amps = np.array([np.abs(zs[a:b]).max() for a, b in zip(zc[:-1], zc[1:])])
    noise = np.std((z - zs)[k:-k])                      # high-frequency part = measurement noise
    amps = amps[amps > 10 * noise + 1e-12]
    if len(amps) >= 3:
        dlog = np.polyfit(np.arange(len(amps)), np.log(amps), 1)[0]   # per half period
        delta = -2 * dlog
        zeta = delta / np.sqrt(4 * np.pi ** 2 + delta ** 2)
    else:
        zeta = np.nan
    return dict(sag=sag, freq=1.0 / period, zeta=float(zeta))

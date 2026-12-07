"""
Mesh calibration: how stiff is the FEM body under the load it actually carries?

Linear hexahedra lock in bending, so a coarse mesh is stiffer than the real body.
The actuator loads the body with strip end forces (a moment plus an axial force),
so the calibration uses exactly that load: every strip on the left side is held at
u = 0.25 V_max^2 (small deflection), gravity and
the floor are off, and a free 100 mm piece of the body is relaxed to equilibrium.

    factor = (curvature measured in the strips with fem_E_factor = 1) / (beam theory G u)

Put that number in params.py as fem_E_factor for the mesh.  The check at the end
re-runs with the factor and at full voltage.

    python tests/calibrate.py            # default mesh
    python tests/calibrate.py 5 4        # another cross-section mesh (ny nz); 5 mm cells along x
"""
import os, sys, time, dataclasses
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import Sofa, Sofa.Simulation  # noqa
from params import REV_C
from snake_scene import build


def relax_bend(frac=0.25, factor=1.0, soft_c=0.0, T=3.0, ny=None, nz=None):
    """A free 100 mm piece of the body (two modules, same cross-section and mesh
    density) with both left strips held at u.  A short free piece settles in about
    a second; the full 600 mm body's slowest bending mode has a 10 s period."""
    mesh = {k: v for k, v in (("ny", ny), ("nz", nz)) if v}
    p = dataclasses.replace(REV_C, L=0.100, N=2, nx=21, tau=0.02, soft_c=soft_c, dt=2e-3,
                            fem_E_factor=factor, linear_solver="ldl", **mesh)
    u = frac * p.V_max ** 2
    root = Sofa.Core.Node("root")
    ctrl = build(root, p, gravity=False, ground=False, gait=False, static_u=u, visual=False)
    root.Snake.ode.rayleighMass.value = 10.0       # near-critical damping of the piece's first mode
    Sofa.Simulation.init(root)
    for _ in range(int(T / p.dt)):
        Sofa.Simulation.animate(root, p.dt)
    _, _, k_mod, k_strip = ctrl.measure(root.Snake.dofs.position.array())
    r = 2 * p.soft_c * p.b * p.t_a * p.d ** 2 * p.eps / (p.h_layer ** 2 * p.EI)
    beam = p.G * u / (1 - r * u)
    return float(np.mean(k_strip)), float(np.mean(k_mod)), beam, p


if __name__ == "__main__":
    mesh = {}
    if len(sys.argv) == 3:
        mesh = dict(ny=int(sys.argv[1]), nz=int(sys.argv[2]))
    t0 = time.time()
    ks, km, beam, p = relax_bend(0.25, 1.0, **mesh)
    f = ks / beam
    print(f"cross-section {p.ny} x {p.nz} nodes, 5 mm cells: uncalibrated strip curvature {ks:.3f} vs beam {beam:.3f} 1/m "
          f"-> fem_E_factor = {f:.3f}   ({time.time()-t0:.0f} s)", flush=True)
    for frac, c in ((0.25, 0.0), (1.0, 0.0), (1.0, 0.5)):
        ks, km, beam, p = relax_bend(frac, f, soft_c=c, **mesh)
        print(f"  check u/umax {frac:4.2f} c {c:3.1f}: strip {ks:6.3f} vs beam {beam:6.3f} ({ks/beam:5.3f});"
              f"  module {km:6.3f} vs {p.coverage:.1f} x beam {p.coverage*beam:6.3f} ({km/p.coverage/beam:5.3f})", flush=True)

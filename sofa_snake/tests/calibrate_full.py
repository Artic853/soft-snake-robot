"""
Full model: check the film layer against beam theory and calibrate the body mesh.

A free 100 mm piece of the body (two modules) with both left strips held at a fixed voltage,
no gravity, no floor, relaxed to equilibrium.  The film is a real FEM layer (laminate =
"film"), so its stiffness, mass and lever arm come from the mesh; only the BODY mesh may need
a correction (linear elements lock in bending).  The body correction is found from

    EI_measured = M / kappa,     EI_body_mesh = EI_measured - EI_film,     factor = EI_body / EI_body_mesh

    python tests/calibrate_full.py hex 10 3 3        body model, cells per module, ny, nz
    python tests/calibrate_full.py neohookean 20 5 5
    python tests/calibrate_full.py check neohookean 20 5 5 [layers]   beam-theory check with the stored factor
"""
import os, sys, time, dataclasses
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE))
import Sofa, Sofa.Simulation  # noqa
from params import REV_C
from snake_scene import build


def piece(model, cells, ny, nz, factor, layers=10, frac=0.25, T=3.0, biaxial=False):
    nx = 2 * cells + 1
    H = float(os.environ.get("CAL_H", REV_C.H)); W = float(os.environ.get("CAL_W", REV_C.W))
    p = dataclasses.replace(REV_C, L=0.100, N=2, nx=nx, ny=ny, nz=nz, tau=0.02, dt=2e-3, H=H, W=W,
                            fem_E_factor=factor, linear_solver="ldl", laminate="film", film_span="continuous",
                            body_model=model, n_layers=layers, film_biaxial=biaxial)
    u = frac * p.V_max ** 2
    root = Sofa.Core.Node("root")
    ctrl = build(root, p, gravity=False, ground=False, gait=False, static_u=[u, u], visual=False)
    root.Snake.ode.rayleighMass.value = 10.0
    Sofa.Simulation.init(root)
    t0 = time.time()
    for _ in range(int(T / p.dt)):
        Sofa.Simulation.animate(root, p.dt)
    x = root.Snake.dofs.position.array()
    _, _, k_mod, k_strip = ctrl.measure(x)
    lxz = ctrl.film_kinematics(x)["lxz"].mean()
    Sim = time.time() - t0
    Sofa.Simulation.unload(root)
    # beam theory with the moment the film actually carries (true field at its stretch)
    M = p.b * p.t_a * p.d * p.eps * u / p.h_layer ** 2
    return float(np.mean(np.abs(k_strip))), M, p, Sim


if __name__ == "__main__":
    a = sys.argv[1:]
    if a and a[0] == "check":
        model, cells, ny, nz = a[1], int(a[2]), int(a[3]), int(a[4])
        layers = int(a[5]) if len(a) > 5 else 10
        p0 = dataclasses.replace(REV_C, L=0.6, nx=12 * cells + 1, ny=ny, nz=nz, body_model=model, laminate="film")
        f = p0.E_factor
        for biax in (False, True):
            for frac in (0.25, 1.0):
                k, M, p, t = piece(model, cells, ny, nz, f, layers, frac, T=4.0, biaxial=biax)
                print(f"{model} {cells} cells/module {ny}x{nz}, {layers} layers, {'plain film' if biax else 'held in height'}, "
                      f"u/umax {frac}: strip curvature {k:.3f} vs beam {M/p.EI:.3f} 1/m  ratio {k/(M/p.EI):.3f}   ({t:.0f} s)", flush=True)
    else:
        model, cells, ny, nz = a[0], int(a[1]), int(a[2]), int(a[3])
        k, M, p, t = piece(model, cells, ny, nz, 1.0)
        EI_m = M / k
        EI_body_mesh = EI_m - p.EI_act
        f = p.EI_body / EI_body_mesh
        print(f"{model} {cells} cells/module, {ny}x{nz}: curvature {k:.3f} vs beam {M/p.EI:.3f} 1/m with factor 1; "
              f"body EI from mesh {EI_body_mesh:.3e} vs {p.EI_body:.3e} -> factor {f:.3f}   ({t:.0f} s)", flush=True)

"""
Soft snake robot (Rev C) in SOFA.

Open in the GUI:     runSofa -l SofaPython3 snake_scene.py      (press Animate)
                     SNAKE_PRESET=revc runSofa -l SofaPython3 snake_scene.py   (Rev C as designed)
Run without a GUI:   python run_headless.py crawl               (see GUIDE.md)

Scene tree
----------
root                                   gravity -z, dt 0.25 ms
 ├─ DefaultAnimationLoop
 ├─ VisualStyle
 └─ Snake
     ├─ EulerImplicitSolver            implicit time integration (stable for the stiff FEM)
     ├─ SparseLDLSolver                direct sparse solve of the implicit system
     ├─ RegularGridTopology "grid"     600 x 4.5 x 12 mm box, 121 x 5 x 4 nodes, 5 mm cells
     ├─ MechanicalObject "dofs"        node positions and velocities
     ├─ UniformMass                    35.6 g
     ├─ HexahedronFEMForceField        corotational linear elasticity, homogenised
     │                                 modulus (body + strips) x mesh-locking factor
     ├─ ConstantForceField "actuation" strip end forces (force couples), set every step
     ├─ ConstantForceField "ground"    floor contact + anisotropic friction, set every step
     ├─ SnakeController                gait, sensing, control, actuator model, ground
     └─ Visual                         body and 24 strip surfaces, BarycentricMapping
"""
import os
import sys
import math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

import Sofa  # noqa: E402
from params import REV_C, DEMO, PRESETS, SnakeParams  # noqa: E402
from snake_controller import SnakeController, grid_layout, actuation_nodes, obstacle_nodes  # noqa: E402

PLUGINS = [
    "Sofa.Component.AnimationLoop",
    "Sofa.Component.ODESolver.Backward",
    "Sofa.Component.LinearSolver.Direct",
    "Sofa.Component.LinearSolver.Iterative",
    "Sofa.Component.Topology.Container.Grid",
    "Sofa.Component.StateContainer",
    "Sofa.Component.Mass",
    "Sofa.Component.SolidMechanics.FEM.Elastic",
    "Sofa.Component.MechanicalLoad",
    "Sofa.Component.Visual",
    "Sofa.Component.SolidMechanics.Spring",
    "Sofa.Component.SolidMechanics.FEM.HyperElastic",
    "Sofa.Component.Topology.Container.Constant",
    "Sofa.Component.Topology.Container.Dynamic",
]
GL_PLUGINS = [
    "Sofa.Component.Mapping.Linear",
    "Sofa.GL.Component.Rendering3D",
    "Sofa.Component.IO.Mesh",
    "Sofa.Component.Setting",
]


def FEM_HEX(p):
    """hexahedral FEM component.  (SOFA's ParallelHexahedronFEMForceField from the
    MultiThreading plugin segfaults with this explicit, child-node mesh in v24.06.)"""
    return "HexahedronFEMForceField"


# ---------------------------------------------------------------------------- visual meshes
def _write_obj(path, verts, faces):
    with open(path, "w") as f:
        for v in verts:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for q in faces:
            f.write("f " + " ".join(str(i + 1) for i in q) + "\n")


def _box_surface(x0, x1, y0, y1, z0, z1, nseg):
    """closed box surface, subdivided along x so it bends smoothly"""
    xs = np.linspace(x0, x1, nseg + 1)
    ring = [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]
    verts, faces = [], []
    for x in xs:
        for y, z in ring:
            verts.append((x, y, z))
    for s in range(nseg):
        for r in range(4):
            a, b = s * 4 + r, s * 4 + (r + 1) % 4
            c, d = (s + 1) * 4 + (r + 1) % 4, (s + 1) * 4 + r
            faces.append((a, d, c, b))
    faces.append((0, 1, 2, 3))
    n = nseg * 4
    faces.append((n + 3, n + 2, n + 1, n))
    return verts, faces


def _rounded_ring(hw, z0, z1, r, n=4):
    """cross-section of a rounded rectangle: half-width hw, from z0 to z1, corner radius r"""
    r = min(r, hw * 0.95, (z1 - z0) / 2 * 0.95)
    pts = []
    for cy, cz, a0 in ((hw - r, z0 + r, -90), (hw - r, z1 - r, 0), (-hw + r, z1 - r, 90), (-hw + r, z0 + r, 180)):
        for a in np.linspace(a0, a0 + 90, n + 1):
            pts.append((cy + r * math.cos(math.radians(a)), cz + r * math.sin(math.radians(a))))
    return pts


def _tube(xs, sections):
    """closed tube through the given x stations, sections[i] = list of (y, z) (same count)"""
    k = len(sections[0])
    V, F = [], []
    for x, sec in zip(xs, sections):
        V += [(x, y, z) for y, z in sec]
    for s in range(len(xs) - 1):
        for r in range(k):
            a, b = s * k + r, s * k + (r + 1) % k
            F.append((a, b, b + k, a + k))
    c0 = len(V); V.append((xs[0], *np.mean(sections[0], axis=0)))
    c1 = len(V); V.append((xs[-1], *np.mean(sections[-1], axis=0)))
    n = (len(xs) - 1) * k
    for r in range(k):
        F.append((c0, (r + 1) % k, r))
        F.append((c1, n + r, n + (r + 1) % k))
    return V, F


def _merge(parts):
    V, F = [], []
    for v, f in parts:
        o = len(V); V += list(v); F += [tuple(i + o for i in q) for q in f]
    return V, F


def make_detail_meshes(p: SnakeParams, folder):
    """Detailed look (display only, mapped onto the FEM like everything else):
    rounded body with a tapered nose and tail, module rings, belly scales, film fibres,
    passive film between electrodes, camera head, and the parts on the robot's back."""
    os.makedirs(folder, exist_ok=True)
    hw, H = p.W / 2, p.H
    r = 0.30 * min(p.W, H)
    out = {}
    # body: rounded section, nose 8 mm ahead of x = 0, tail tapering over 25 mm past x = L
    xs = list(np.linspace(-8e-3, 0, 5)) + list(np.linspace(0, p.L, 241))[1:] + list(np.linspace(p.L, p.L + 25e-3, 7))[1:]
    secs = []
    for x in xs:
        if x < 0:
            sc = 0.55 + 0.45 * (1 - (x / -8e-3) ** 2)
        elif x > p.L:
            sc = 1.0 - 0.72 * ((x - p.L) / 25e-3) ** 1.3
        else:
            sc = 1.0
        zc = H / 2 if x <= p.L else H * (0.5 - 0.15 * (x - p.L) / 25e-3)
        secs.append(_rounded_ring(hw * sc, zc - H / 2 * sc, zc + H / 2 * sc, r * sc))
    out["body"] = _tube(xs, secs)
    # dark nose cap over the first 8 mm of body and the nose
    nx_ = [x for x in xs if x <= 8e-3]
    nx_[0] -= 0.3e-3                                     # just ahead of the body's own end cap
    out["nose"] = _tube(nx_, [[(y * 1.0 + np.sign(y) * 0.3e-3, (z - H / 2) * 1.0 + np.sign(z - H / 2) * 0.3e-3 + H / 2)
                                for y, z in sec] for x, sec in zip(xs, secs) if x <= 8e-3])
    # module rings (dark bands at module joints)
    rings = []
    for m in range(1, p.N):
        x = m * p.ell
        sec = _rounded_ring(hw + 0.35e-3, -0.05e-3, H + 0.35e-3, r + 0.3e-3)
        rings.append(_tube([x - 0.9e-3, x + 0.9e-3], [sec, sec]))
    out["rings"] = _merge(rings)
    # belly scales: overlapping plates along the lower edge of each side, pointing backward (+x)
    sc_parts = []
    for x in np.arange(2e-3, p.L - 3e-3, 6e-3):
        for sgn in (-1, 1):
            y_in, y_out = sgn * (hw + 0.05e-3), sgn * (hw + 0.55e-3)
            ya, yb = min(y_in, y_out), max(y_in, y_out)
            v, f = _box_surface(x, x + 6.8e-3, ya, yb, 0.0, 0.22 * H, 1)
            v = [(vx, vy + (sgn * 0.25e-3 if vx > x + 3e-3 else 0.0), vz) for vx, vy, vz in v]   # trailing edge flares out
            sc_parts.append((v, f))
    out["scales"] = _merge(sc_parts)
    # film: passive film in the gaps between electrodes, and fibres across the strips
    from snake_controller import grid_layout
    margin = (p.ell - p.La) / 2
    film, fib = [], []
    t = 0.5e-3
    if p.laminate == "film" or p.film_span == "continuous":
        for m in range(p.N - 1):
            xa, xb = m * p.ell + margin + p.La, (m + 1) * p.ell + margin
            for sgn in (-1, 1):
                y0, y1 = sorted((sgn * hw, sgn * (hw + 0.35e-3)))
                film.append(_box_surface(xa, xb, y0, y1, 0.15 * H, 0.85 * H, 2))
    if p.laminate == "film" and not p.film_biaxial:
        for m in range(p.N):
            for x in np.arange(m * p.ell + margin + 2e-3, m * p.ell + margin + p.La, 4e-3):
                for sgn in (-1, 1):
                    y0, y1 = sorted((sgn * (hw + t), sgn * (hw + t + 0.12e-3)))
                    fib.append(_box_surface(x, x + 0.35e-3, y0, y1, 0.13 * H, 0.87 * H, 1))
    out["film"] = _merge(film) if film else None
    out["fibres"] = _merge(fib) if fib else None
    # camera head: lens on the nose, status LED on top
    lens = _tube([-9.0e-3, -7.9e-3], [[(0.0 + 1.3e-3 * math.cos(a), 0.55 * H + 1.3e-3 * math.sin(a))
                                         for a in np.linspace(0, 2 * math.pi, 17)[:-1]]] * 2)
    glass = _tube([-9.3e-3, -9.0e-3], [[(0.0 + 0.8e-3 * math.cos(a), 0.55 * H + 0.8e-3 * math.sin(a))
                                          for a in np.linspace(0, 2 * math.pi, 17)[:-1]]] * 2)
    out["lens"], out["glass"] = lens, glass
    out["led"] = _box_surface(4e-3, 6e-3, -0.6e-3, 0.6e-3, H + 2.0e-3, H + 2.6e-3, 1)
    # parts on the back
    boards, chips, batt, bus = [], [], [], []
    for item in p.payload:
        x0, x1, label = item[0], item[1], (item[3] if len(item) > 3 else "")
        if "bus" in label:
            bus.append(_box_surface(x0 + 6e-3, min(x1, p.L) - 4e-3, -0.9e-3, 0.9e-3, H, H + 0.4e-3, 120))
        elif "LiPo" in label:
            batt.append(_box_surface(x0 + 3e-3, x1 - 3e-3, -hw - 0.6e-3, hw + 0.6e-3, H + 0.3e-3, H + 3.6e-3, 6))
        else:
            hgt = 0.9e-3 if "switch" in label else 1.6e-3
            boards.append(_box_surface(x0 + 1.5e-3, x1 - 1.5e-3, -hw, hw, H + 0.4e-3, H + 0.4e-3 + hgt, 4))
            xm = 0.5 * (x0 + x1); half = 0.25 * (x1 - x0)
            chips.append(_box_surface(xm - half, xm + half, -0.6 * hw, 0.6 * hw, H + 0.4e-3 + hgt, H + 0.9e-3 + hgt, 1))
    out["boards"] = _merge(boards) if boards else None
    out["chips"] = _merge(chips) if chips else None
    out["battery"] = _merge(batt) if batt else None
    out["bus"] = _merge(bus) if bus else None
    paths = {}
    for k, vf in out.items():
        if vf is None:
            continue
        path = os.path.join(folder, f"detail_{k}.obj")
        _write_obj(path, *vf)
        paths[k] = path
    return paths


DETAIL_LOOK = {          # name: (colour, glow, alpha)
    "nose":    ((0.16, 0.17, 0.19), 0.0, 1.0),
    "rings":   ((0.20, 0.21, 0.23), 0.0, 1.0),
    "scales":  ((0.36, 0.30, 0.24), 0.0, 1.0),
    "film":    ((0.80, 0.86, 0.90), 0.0, 0.45),
    "fibres":  ((0.95, 0.95, 0.92), 0.1, 1.0),
    "lens":    ((0.10, 0.10, 0.12), 0.0, 1.0),
    "glass":   ((0.25, 0.55, 0.95), 0.6, 1.0),
    "led":     ((0.20, 0.95, 0.35), 0.9, 1.0),
    "boards":  ((0.08, 0.36, 0.20), 0.0, 1.0),
    "chips":   ((0.08, 0.08, 0.09), 0.0, 1.0),
    "battery": ((0.80, 0.66, 0.20), 0.0, 1.0),
    "bus":     ((0.78, 0.47, 0.20), 0.1, 1.0),
}


def make_visual_meshes(p: SnakeParams, folder):
    os.makedirs(folder, exist_ok=True)
    body = os.path.join(folder, "body.obj")
    v, f = _box_surface(0, p.L, -p.W / 2, p.W / 2, 0, p.H, 240)
    _write_obj(body, v, f)
    paths = {"left": [], "right": []}
    margin = (p.ell - p.La) / 2
    t = 0.5e-3                                  # drawn strip thickness (real 0.1 mm), thicker to be visible
    for m in range(p.N):
        xa, xb = m * p.ell + margin, m * p.ell + margin + p.La
        for side, y in (("left", -p.W / 2), ("right", p.W / 2)):
            ya, yb = (y - t, y) if side == "left" else (y, y + t)
            v, f = _box_surface(xa, xb, ya, yb, 0.15 * p.H, 0.85 * p.H, 16)
            path = os.path.join(folder, f"strip_{side}_{m:02d}.obj")
            _write_obj(path, v, f)
            paths[side].append(path)
    # head cap (dark) and two eyes, so the head end is obvious; mapped to the body like the strips
    head = os.path.join(folder, "head.obj")
    g = 0.4e-3
    v, f = _box_surface(-0.6e-3, 10e-3, -p.W / 2 - g, p.W / 2 + g, -0.1e-3, p.H + g, 4)
    _write_obj(head, v, f)
    eyes = []
    for k, y in enumerate((-p.W / 2 - g - 0.3e-3, p.W / 2 + g)):
        e = os.path.join(folder, f"eye_{k}.obj")
        v, f = _box_surface(3e-3, 6e-3, y, y + 0.3e-3, 0.62 * p.H, 0.86 * p.H, 1)
        _write_obj(e, v, f)
        eyes.append(e)
    paths["head"] = head
    paths["eyes"] = eyes
    return body, paths


# ---------------------------------------------------------------------------- scene
def build(root, p: SnakeParams = REV_C, gravity=True, ground=True, gait=True,
          static_u=None, visual=True, controller_cls=SnakeController, controller_kw=None,
          floor_box=(-0.9, 0.75, -0.2, 0.2)):
    for name in PLUGINS + (GL_PLUGINS if visual else []):
        root.addObject("RequiredPlugin", name=name)
    root.dt = p.dt
    root.gravity = [0, 0, -9.81] if gravity else [0, 0, 0]
    if p.rocks or p.sofa_posts:
        # rocks and posts go through SOFA's Lagrangian contact (obstacles.py)
        root.addObject("RequiredPlugin", name="Sofa.Component.Constraint.Lagrangian.Solver")
        root.addObject("FreeMotionAnimationLoop")
        root.addObject("GenericConstraintSolver", name="constraints", maxIterations=300, tolerance=1e-7,
                       computeConstraintForces=True)
    else:
        root.addObject("DefaultAnimationLoop")
    root.addObject("VisualStyle", displayFlags="showVisualModels")   # force arrows off (View tab to show)
    if visual:
        root.addObject("BackgroundSetting", color=[0.13, 0.16, 0.20, 1.0])
    if visual:
        # oblique view from the robot's right side; the head starts at x = 0 and crawls toward -x
        # (runSofa's Qt viewer takes its starting view from snake_scene.py.view, written alongside)
        root.addObject("InteractiveCamera", name="camera", position=[0.12, -0.28, 0.16],
                       lookAt=[0.22, 0.0, 0.0], zNear=0.01, zFar=10.0, fieldOfView=40)

    s = root.addChild("Snake")
    s.addObject("EulerImplicitSolver", name="ode", rayleighStiffness=p.rayleigh_k, rayleighMass=0.0)
    if p.linear_solver == "cg":
        # at dt = 0.25 ms the system matrix is dominated by M/dt^2, so conjugate gradient
        # converges in a few tens of iterations and is 3-5x faster than a factorisation
        s.addObject("CGLinearSolver", name="linear", iterations=80, tolerance=1e-12, threshold=1e-15,
                    template="CompressedRowSparseMatrixMat3x3d")
    else:
        s.addObject("SparseLDLSolver", name="linear", template="CompressedRowSparseMatrixMat3x3d")
    full = p.laminate == "film" or p.body_model != "hex" or bool(p.payload)
    M = None
    if not full:
        s.addObject("RegularGridTopology", name="grid", nx=p.nx, ny=p.ny, nz=p.nz,
                    min=[0.0, -p.W / 2, 0.0], max=[p.L, p.W / 2, p.H])
        mo = s.addObject("MechanicalObject", name="dofs", template="Vec3d")
        s.addObject("UniformMass", totalMass=p.total_mass)
        s.addObject(FEM_HEX(p), name="fem", youngModulus=p.E_fem,
                    poissonRatio=p.nu, method="large")
    else:
        # full model (FULL_MODEL.md): explicit mesh, body and film as separate FEM layers
        # sharing the face nodes, per-node mass (body + film + payload)
        from mesh_build import build_full_mesh
        M = build_full_mesh(p)
        allhex = M["body_hexa"] if M["film"] is None else np.vstack([M["body_hexa"], M["film"]["hexa"]])
        s.addObject("MeshTopology", name="grid", position=M["pos"].tolist(), hexahedra=allhex.tolist())
        mo = s.addObject("MechanicalObject", name="dofs", template="Vec3d", position=M["pos"].tolist())
        s.addObject("DiagonalMass", name="mass", vertexMass=M["vertex_mass"].tolist())
        body = s.addChild("Body")
        if p.body_model == "hex":
            body.addObject("MeshTopology", name="topo", hexahedra=M["body_hexa"].tolist())
            body.addObject(FEM_HEX(p), name="fem", youngModulus=p.E_fem,
                           poissonRatio=p.nu, method="large")
        elif p.body_model == "tet":
            body.addObject("MeshTopology", name="topo", tetrahedra=M["body_tetra"].tolist())
            body.addObject("TetrahedronFEMForceField", name="fem", youngModulus=p.E_fem,
                           poissonRatio=p.nu, method="large")
        elif p.body_model == "neohookean":
            E = p.E_fem
            mu = E / (2 * (1 + p.nu)); lam = E * p.nu / ((1 + p.nu) * (1 - 2 * p.nu))
            body.addObject("TetrahedronSetTopologyContainer", name="topo", tetrahedra=M["body_tetra"].tolist())
            body.addObject("TetrahedronSetTopologyModifier")
            body.addObject("TetrahedronHyperelasticityFEMForceField", name="fem", materialName="NeoHookean",
                           ParameterSet=f"{mu} {lam}")
        else:
            raise ValueError(p.body_model)
        if M["film"] is not None:
            fn = s.addChild("Film")
            fn.addObject("MeshTopology", name="topo", hexahedra=M["film"]["hexa"].tolist())
            fn.addObject(FEM_HEX(p), name="fem", youngModulus=p.Ea,
                         poissonRatio=p.nu_film, method="large")
    if p.laminate == "layered":
        # each strip as a stiff film bonded to its face: axial springs between consecutive
        # face nodes over the electroded length, one chain per node row (REALISM.md)
        idx_, _, _, _, s0, s1 = grid_layout(p)
        i1, i2 = [], []
        spans = [(s0[0], s1[-1])] if p.film_span == "continuous" else list(zip(s0, s1))
        for j in (0, p.ny - 1):
            for a0, a1 in spans:
                for k in range(p.nz):
                    for i in range(a0, a1):
                        i1.append(int(idx_[k, j, i])); i2.append(int(idx_[k, j, i + 1]))
        dx = p.L / (p.nx - 1)
        ks = p.k_strip_spring
        s.addObject("StiffSpringForceField", name="strips_passive", indices1=i1, indices2=i2,
                    stiffness=[ks] * len(i1), damping=[0.0] * len(i1), lengths=[dx] * len(i1))
    # rigid on-board parts (payload items marked "rigid"): a glued-on circuit board is far
    # stiffer in sideways bending than the whole body, so it locks the TOP face under it;
    # modelled as a stiff truss joining every pair of top-face nodes under the board (the
    # soft silicone below can still shear)
    rig = [it for it in p.payload if len(it) > 4 and it[4] == "rigid"]
    if rig:
        idx_r = grid_layout(p)[0]
        if M is not None:
            P0 = M["pos"]
        else:
            from mesh_build import grid_positions
            P0 = grid_positions(p)[0]
        r1, r2, rl = [], [], []
        for it in rig:
            top = [int(idx_r[p.nz - 1, j, i]) for i in range(p.nx) for j in range(p.ny)
                   if it[0] - 1e-9 <= i * p.L / (p.nx - 1) <= it[1] + 1e-9]
            for a_ in range(len(top)):
                for b_ in range(a_ + 1, len(top)):
                    r1.append(top[a_]); r2.append(top[b_])
                    rl.append(float(np.linalg.norm(P0[top[a_]] - P0[top[b_]])))
        s.addObject("StiffSpringForceField", name="payload_rigid", indices1=r1, indices2=r2,
                    stiffness=[p.k_board] * len(r1), damping=[0.0] * len(r1), lengths=rl)
    film = M["film"] if M is not None else None
    idx = grid_layout(p)[0]
    bottom = idx[0].ravel()
    bottom_col = np.tile(np.arange(p.nx), p.ny)
    if film is None:
        a_ind = actuation_nodes(p)[0]
    else:
        # electric stress acts inside the electroded film elements: load all their nodes
        a_ind = np.unique(film["hexa"][film["module"] >= 0].ravel())
        if p.film_ground:
            bottom = np.concatenate([bottom, film["bottom"]])
            bottom_col = np.concatenate([bottom_col, film["bcol"]])
    act = s.addObject("ConstantForceField", name="actuation", indices=a_ind.tolist(),
                      forces=np.zeros((len(a_ind), 3)).tolist(), showArrowSize=0.0)
    gnd = s.addObject("ConstantForceField", name="ground", indices=bottom.tolist(),
                      forces=np.zeros((len(bottom), 3)).tolist(), showArrowSize=0.0)
    if p.slope_deg or p.cross_slope_deg:
        # a tilted floor = the floor's own frame with gravity tilted: uphill toward -x
        th_, ph_ = math.radians(p.slope_deg), math.radians(p.cross_slope_deg)
        root.gravity = [9.81 * math.sin(th_) * math.cos(ph_), -9.81 * math.sin(ph_),
                        -9.81 * math.cos(th_) * math.cos(ph_)] if gravity else [0, 0, 0]
    obs = None
    if p.pegs:
        on = obstacle_nodes(p)
        if film is not None:
            on = np.concatenate([on, np.arange(M["nbody"], len(M["pos"]))])
        obs = s.addObject("ConstantForceField", name="pegs", indices=on.tolist(),
                          forces=np.zeros((len(on), 3)).tolist(), showArrowSize=0.0)
    ckw = dict(controller_kw or {})
    ckw.update(film=film, act_nodes=a_ind, bottom=bottom, bottom_col=bottom_col,
               obstacle_idx=(obs.indices.value.copy() if obs is not None else None))
    ctrl = s.addObject(controller_cls(name="controller", p=p, mo=mo, actuation=act, ground=gnd, obstacles=obs,
                                      enable_ground=ground, enable_gait=gait, static_u=static_u, **ckw))
    if p.rocks or p.sofa_posts:
        from obstacles import add_sofa_obstacles
        add_sofa_obstacles(root, s, p, M, visual)

    if visual:
        body_obj, strips = make_visual_meshes(p, os.path.join(HERE, "mesh"))
        detail = make_detail_meshes(p, os.path.join(HERE, "mesh"))
        body_obj = detail["body"]                       # rounded body with nose and tail
        vis = s.addChild("Visual")
        vis.addObject("MeshOBJLoader", name="body_loader", filename=body_obj)
        from look import Look, material
        vis.addObject("OglModel", name="body", src="@body_loader", material=material((0.93, 0.90, 0.83)))
        vis.addObject("BarycentricMapping", input="@..", output="@body")
        led = None
        for k, path in detail.items():
            if k == "body":
                continue
            rgb, glow, alpha = DETAIL_LOOK[k]
            n = vis.addChild(f"detail_{k}")
            n.addObject("MeshOBJLoader", name="loader", filename=path)
            o = n.addObject("OglModel", name="ogl", src="@loader", material=material(rgb, glow, alpha))
            n.addObject("BarycentricMapping", input="@../..", output="@ogl")
            if k == "led":
                led = o
        oglm = {"left": [], "right": []}
        for side, rgb in (("left", Look.LEFT), ("right", Look.RIGHT)):
            for m, path in enumerate(strips[side]):
                n = vis.addChild(f"strip_{side}_{m:02d}")
                n.addObject("MeshOBJLoader", name="loader", filename=path)
                oglm[side].append(n.addObject("OglModel", name="ogl", src="@loader",
                                              material=material(tuple(0.3 * c for c in rgb))))
                n.addObject("BarycentricMapping", input="@../..", output="@ogl")
        floor = root.addChild("Floor")
        patches = getattr(getattr(ctrl, "floor", None), "patches", [])
        for n_, (x0, x1, y0, y1, _, _) in enumerate(patches):        # slippery patches, drawn grey
            pp = os.path.join(HERE, "mesh", f"patch_{n_}.obj")
            zp = -0.2e-3
            _write_obj(pp, [(x0, max(y0, -0.6), zp), (x1, max(y0, -0.6), zp), (x1, min(y1, 0.6), zp), (x0, min(y1, 0.6), zp)], [(0, 1, 2, 3)])
            pn = root.addChild(f"Patch{n_}")
            pn.addObject("MeshOBJLoader", name="loader", filename=pp)
            pn.addObject("OglModel", name="ogl", src="@loader", color=[0.70, 0.74, 0.78, 1.0])
        fpath = os.path.join(HERE, "mesh", "floor.obj")
        z = -0.3e-3                                   # just below the body, so it never hides it
        X0, X1, Y0, Y1 = floor_box          # runSofa frames the whole floor, so keep it compact
        _write_obj(fpath, [(X0, Y0, z), (X1, Y0, z), (X1, Y1, z), (X0, Y1, z)], [(0, 1, 2, 3)])
        floor.addObject("MeshOBJLoader", name="loader", filename=fpath)
        floor.addObject("OglModel", name="ogl", src="@loader", material=material((0.80, 0.74, 0.62)))
        # 100 mm grid so distance travelled can be read off the floor
        gv, gf, w = [], [], 0.6e-3
        zg = -0.25e-3
        for xg in np.arange(np.ceil(X0 * 10) / 10, X1 + 1e-4, 0.1):
            i = len(gv); gv += [(xg - w, Y0, zg), (xg + w, Y0, zg), (xg + w, Y1, zg), (xg - w, Y1, zg)]; gf.append((i, i + 1, i + 2, i + 3))
        for yg in np.arange(np.ceil(Y0 * 10) / 10, Y1 + 1e-4, 0.1):
            i = len(gv); gv += [(X0, yg - w, zg), (X1, yg - w, zg), (X1, yg + w, zg), (X0, yg + w, zg)]; gf.append((i, i + 1, i + 2, i + 3))
        gpath = os.path.join(HERE, "mesh", "grid.obj")
        _write_obj(gpath, gv, gf)
        gn = root.addChild("Grid")
        gn.addObject("MeshOBJLoader", name="loader", filename=gpath)
        gn.addObject("OglModel", name="ogl", src="@loader", material=material((0.55, 0.50, 0.42)))
        for n_, (px, py, pr) in enumerate(p.pegs):                     # pegs: grey posts 15 mm tall
            ring = [(px + pr * math.cos(a_), py + pr * math.sin(a_)) for a_ in np.linspace(0, 2 * math.pi, 17)[:-1]]
            pv = [(x_, y_, 0.0) for x_, y_ in ring] + [(x_, y_, 0.015) for x_, y_ in ring]
            pf = [(q, (q + 1) % 16, 16 + (q + 1) % 16, 16 + q) for q in range(16)] + [tuple(range(16 + 15, 15, -1))]
            pp_ = os.path.join(HERE, "mesh", f"peg_{n_}.obj")
            _write_obj(pp_, pv, pf)
            pn = root.addChild(f"Peg{n_}")
            pn.addObject("MeshOBJLoader", name="loader", filename=pp_)
            pn.addObject("OglModel", name="ogl", src="@loader", material=material((0.45, 0.47, 0.50)))
        cam = root.getObject("camera")
        root.addObject(Look(name="look", ctrl=ctrl, left=oglm["left"], right=oglm["right"], camera=cam, led=led))
    return ctrl


def createScene(rootNode):
    """Entry point used by runSofa.

    The preset comes from the SNAKE_PRESET environment variable:
      demo  (default)  the configuration that crawls: low-friction floor, 0.25 Hz
      revc             Rev C exactly as designed: it stays locked by friction (GUIDE.md 6.1)
      revd             Rev D: 40-layer continuous films, scaled belly, 0.25 Hz (design/REALISM.md)
      revd_real        Rev D with a current-limited driver, a bumpy floor and a tether
      revd_old         the earlier Rev D shortcut (moment x 4, extra stiffness ignored)
      revd_film        full model: strips as their own FEM film layer (plain films)
      revd_fiber       full model: films held in their height direction (the one that works)
      revd_full        full model with everything: driver, breakdown, on-board parts, rocks
      reve             Rev E: heavier (81 g), camera head, flex electronics, 60 layers, faster
                       gait, head stabilisation (design/REV_E.md)
    SNAKE_MEASURED=1 applies the bench-fitted values in ident/measured_params.json.
    """
    name = os.environ.get("SNAKE_PRESET", "demo").lower()
    from params import with_measured
    p = with_measured(PRESETS.get(name, DEMO))
    print(f"[snake] preset '{name}': mu_f {p.mu_f}, eta {p.eta}, gait {p.freq} Hz, dt {p.dt*1e3:.2f} ms")
    build(rootNode, p, visual=True)
    return rootNode

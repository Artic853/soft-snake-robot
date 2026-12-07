"""
Rocks and posts handled by SOFA's own collision pipeline (FULL_MODEL.md, item 3).

The floor keeps its own contact model in the controller.  SOFA's friction is isotropic,
and the belly's whole point is anisotropic friction: forward 0.01, sideways 0.1.
Everything standing ON the floor goes through SOFA:

  root:  FreeMotionAnimationLoop + GenericConstraintSolver     (Lagrangian contact)
         CollisionPipeline, BruteForceBroadPhase, BVHNarrowPhase,
         LocalMinDistance (proximity), CollisionResponse = FrictionContactConstraint (mu)
  snake: LinearSolverConstraintCorrection (uses the snake's own LDL factorisation)
         Collision child: the snake's outer surface (triangles, edges, points),
         mapped to the FEM nodes with a SubsetMapping
  each obstacle: a fixed triangle mesh (rock: a lumpy squashed icosphere; post: a cylinder)

The contact is solved as a constraint (Signorini + Coulomb), not a penalty, so the snake
cannot sink into a rock and slides along it with friction mu_peg.
"""
import os
import math
import numpy as np

COLLISION_PLUGINS = [
    "Sofa.Component.Collision.Detection.Algorithm",
    "Sofa.Component.Collision.Detection.Intersection",
    "Sofa.Component.Collision.Geometry",
    "Sofa.Component.Collision.Response.Contact",
    "Sofa.Component.Constraint.Lagrangian.Correction",
    "Sofa.Component.Constraint.Lagrangian.Solver",
    "Sofa.Component.Mapping.Linear",
]


def icosphere(level=2):
    t = (1 + 5 ** 0.5) / 2
    V = [(-1, t, 0), (1, t, 0), (-1, -t, 0), (1, -t, 0), (0, -1, t), (0, 1, t), (0, -1, -t), (0, 1, -t),
         (t, 0, -1), (t, 0, 1), (-t, 0, -1), (-t, 0, 1)]
    V = [np.array(v, float) / np.linalg.norm(v) for v in V]
    F = [(0, 11, 5), (0, 5, 1), (0, 1, 7), (0, 7, 10), (0, 10, 11), (1, 5, 9), (5, 11, 4), (11, 10, 2), (10, 7, 6),
         (7, 1, 8), (3, 9, 4), (3, 4, 2), (3, 2, 6), (3, 6, 8), (3, 8, 9), (4, 9, 5), (2, 4, 11), (6, 2, 10),
         (8, 6, 7), (9, 8, 1)]
    for _ in range(level):
        cache, F2 = {}, []
        def mid(a, b):
            key = (min(a, b), max(a, b))
            if key not in cache:
                m = V[a] + V[b]; V.append(m / np.linalg.norm(m)); cache[key] = len(V) - 1
            return cache[key]
        for a, b, c in F:
            ab, bc, ca = mid(a, b), mid(b, c), mid(c, a)
            F2 += [(a, ab, ca), (b, bc, ab), (c, ca, bc), (ab, bc, ca)]
        F = F2
    return np.array(V), np.array(F)


def rock_mesh(x, y, r, h, seed):
    """a lumpy rock: icosphere with random radial bumps, squashed to height h, sunk to z = 0"""
    V, F = icosphere(2)
    rng = np.random.default_rng(seed)
    # smooth random bumps: a few random spherical harmonics-like lobes
    dirs = rng.normal(size=(5, 3)); dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    amp = rng.uniform(0.08, 0.22, 5)
    rad = 1.0 + (np.maximum(V @ dirs.T, 0) ** 3 * amp).sum(1) - 0.1
    V = V * rad[:, None]
    V[:, 0] *= r; V[:, 1] *= r * rng.uniform(0.7, 1.0); V[:, 2] *= h
    ang = rng.uniform(0, 2 * math.pi)
    c, s = math.cos(ang), math.sin(ang)
    V[:, :2] = V[:, :2] @ np.array([[c, -s], [s, c]]).T
    V[:, 0] += x; V[:, 1] += y; V[:, 2] += h * 0.35          # partly buried
    return V, F


def post_mesh(x, y, r, h=0.02, n=16):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.stack([x + r * np.cos(a), y + r * np.sin(a)], 1)
    V = np.vstack([np.c_[ring, np.zeros(n)], np.c_[ring, np.full(n, h)], [[x, y, h]]])
    F = []
    for q in range(n):
        q1 = (q + 1) % n
        F += [(q, q1, n + q1), (q, n + q1, n + q)]
        F.append((n + q, n + q1, 2 * n))
    return V, np.array(F)


def boundary_quads(hexa):
    """faces of the hexahedral mesh that belong to one element only (outer surface)"""
    faces = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7))
    seen = {}
    for h in hexa:
        for f in faces:
            q = tuple(int(h[i]) for i in f)
            key = tuple(sorted(q))
            seen.setdefault(key, []).append(q)
    return [v[0] for v in seen.values() if len(v) == 1]


def snake_surface(p, M):
    if M is not None:
        hexa = M["body_hexa"] if M["film"] is None else np.vstack([M["body_hexa"], M["film"]["hexa"]])
    else:
        from mesh_build import grid_positions, hexa_of_grid
        hexa = hexa_of_grid(grid_positions(p)[1])
    quads = boundary_quads(hexa)
    nodes = np.unique(np.array(quads).ravel())
    remap = {int(n): i for i, n in enumerate(nodes)}
    tris = []
    for a, b, c, d in quads:
        tris += [(remap[a], remap[b], remap[c]), (remap[a], remap[c], remap[d])]
    return nodes, np.array(tris)


def _write_obj(path, V, F):
    with open(path, "w") as f:
        for v in V:
            f.write(f"v {v[0]:.6f} {v[1]:.6f} {v[2]:.6f}\n")
        for t in F:
            f.write("f " + " ".join(str(i + 1) for i in t) + "\n")


def add_sofa_obstacles(root, s, p, M, visual):
    for pl in COLLISION_PLUGINS:
        root.addObject("RequiredPlugin", name=pl)
    root.addObject("CollisionPipeline", name="pipeline", depth=6, verbose=False)
    root.addObject("BruteForceBroadPhase")
    root.addObject("BVHNarrowPhase")
    root.addObject("LocalMinDistance", name="proximity", alarmDistance=1.5e-3, contactDistance=0.3e-3,
                   angleCone=0.0)
    root.addObject("CollisionResponse", name="response", response="FrictionContactConstraint",
                   responseParams=f"mu={p.mu_peg}")
    # snake surface
    nodes, tris = snake_surface(p, M)
    s.addObject("LinearSolverConstraintCorrection", linearSolver="@linear")
    c = s.addChild("Collision")
    if M is not None:
        pos0 = M["pos"]
    else:
        from mesh_build import grid_positions
        pos0 = grid_positions(p)[0]
    c.addObject("MeshTopology", name="topo", position=pos0[nodes].tolist(), triangles=tris.tolist())
    c.addObject("MechanicalObject", name="cdofs", template="Vec3d", position=pos0[nodes].tolist())
    c.addObject("TriangleCollisionModel", group=1)
    c.addObject("LineCollisionModel", group=1)
    c.addObject("PointCollisionModel", group=1)
    c.addObject("SubsetMapping", input="@..", output="@.", indices=[int(n) for n in nodes])
    # obstacles
    meshdir = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mesh")
    os.makedirs(meshdir, exist_ok=True)
    items = [("rock", rock_mesh(*r)) for r in p.rocks] + [("post", post_mesh(*q)) for q in p.sofa_posts]
    from look import material
    for n_, (kind, (V, F)) in enumerate(items):
        o = root.addChild(f"{kind}{n_}")
        o.addObject("MeshTopology", name="topo", position=V.tolist(), triangles=F.tolist())
        o.addObject("MechanicalObject", name="odofs", template="Vec3d")
        o.addObject("TriangleCollisionModel", moving=False, simulated=False, group=2)
        o.addObject("LineCollisionModel", moving=False, simulated=False, group=2)
        o.addObject("PointCollisionModel", moving=False, simulated=False, group=2)
        if visual:
            path = os.path.join(meshdir, f"{kind}_{n_}.obj")
            _write_obj(path, V, F)
            v = o.addChild("Visual")
            v.addObject("MeshOBJLoader", name="loader", filename=path)
            col = (0.52, 0.50, 0.47) if kind == "rock" else (0.45, 0.47, 0.50)
            v.addObject("OglModel", name="ogl", src="@loader", material=material(col))

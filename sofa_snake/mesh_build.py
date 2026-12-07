"""
Explicit meshes for the "full" model (FULL_MODEL.md).

The original scene uses a RegularGridTopology.  The full model needs more than that:
  * the strip films as their own hexahedral layer, bonded to the side faces (they share
    the face nodes), with their own modulus and mass,
  * a tetrahedral body for the Neo-Hookean material,
  * a per-node mass (body + film + payload).

Node numbering keeps the grid's: node (i, j, k) of the body is i + nx (j + ny k), exactly
as RegularGridTopology numbers it, so every index helper in snake_controller.py still
works.  Film nodes come after the body nodes.
"""
import math
import numpy as np


def grid_positions(p):
    nx, ny, nz = p.nx, p.ny, p.nz
    xs = np.linspace(0.0, p.L, nx)
    ys = np.linspace(-p.W / 2, p.W / 2, ny)
    zs = np.linspace(0.0, p.H, nz)
    pos = np.zeros((nx * ny * nz, 3))
    idx = np.arange(nx * ny * nz).reshape(nz, ny, nx)
    for k in range(nz):
        for j in range(ny):
            pos[idx[k, j, :], 0] = xs
            pos[idx[k, j, :], 1] = ys[j]
            pos[idx[k, j, :], 2] = zs[k]
    return pos, idx


def hexa_of_grid(idx):
    """SOFA hexahedron ordering: (x0y0z0, x1y0z0, x1y1z0, x0y1z0, then the same at z1)"""
    nz, ny, nx = idx.shape
    H = []
    for k in range(nz - 1):
        for j in range(ny - 1):
            for i in range(nx - 1):
                H.append([idx[k, j, i], idx[k, j, i + 1], idx[k, j + 1, i + 1], idx[k, j + 1, i],
                          idx[k + 1, j, i], idx[k + 1, j, i + 1], idx[k + 1, j + 1, i + 1], idx[k + 1, j + 1, i]])
    return np.array(H, dtype=np.int64)


# Kuhn (Freudenthal) split of a hexahedron into 6 tetrahedra around its 0-6 diagonal.
# Every cell uses the same diagonal direction, so neighbouring cells' faces match.
_KUHN = ((0, 1, 2, 6), (0, 2, 3, 6), (0, 3, 7, 6), (0, 7, 4, 6), (0, 4, 5, 6), (0, 5, 1, 6))


def tetra_of_hexa(hexa, pos):
    T = np.array([[h[a] for a in t] for h in hexa for t in _KUHN], dtype=np.int64)
    # positive orientation (some hyperelastic code paths assume it)
    v = np.einsum("ij,ij->i", np.cross(pos[T[:, 1]] - pos[T[:, 0]], pos[T[:, 2]] - pos[T[:, 0]]),
                  pos[T[:, 3]] - pos[T[:, 0]])
    neg = v < 0
    T[neg, 1], T[neg, 2] = T[neg, 2].copy(), T[neg, 1].copy()
    return T


def film_mesh(p, idx, n0):
    """Film layer on both side faces.

    Returns dict with
      pos     (m, 3)  film outer-node positions (numbered from n0)
      hexa    (e, 8)  film hexahedra (face nodes + outer nodes)
      side    (e,)    0 = robot-left (-y face), 1 = robot-right (+y face)
      module  (e,)    module whose electrode covers the element, -1 = passive film
      col     (e,)    x-column of the element's first node
      bottom  (b,)    film outer nodes on the floor (k = 0), and their columns bcol
    """
    from snake_controller import grid_layout
    _, dx, _, _, s0, s1 = grid_layout(p)
    nz, ny, nx = idx.shape
    t = p.t_a
    if p.film_span == "continuous":
        spans = [(int(s0[0]), int(s1[-1]))]
    else:
        spans = [(int(a), int(b)) for a, b in zip(s0, s1)]
    elec = np.full(nx - 1, -1)
    for m in range(p.N):
        elec[s0[m]:s1[m]] = m                     # element i spans columns i..i+1
    P, Hx, side, mod, col, bot, bcol = [], [], [], [], [], [], []
    nid = n0
    for sd, j, y_out in ((0, 0, -p.W / 2 - t), (1, ny - 1, p.W / 2 + t)):
        for a0, a1 in spans:
            outer = np.zeros((nz, a1 - a0 + 1), dtype=np.int64)
            for k in range(nz):
                for i in range(a0, a1 + 1):
                    outer[k, i - a0] = nid
                    P.append((i * dx, y_out, k * p.H / (nz - 1)))
                    if k == 0:
                        bot.append(nid); bcol.append(i)
                    nid += 1
            for k in range(nz - 1):
                for i in range(a0, a1):
                    f00, f10 = idx[k, j, i], idx[k, j, i + 1]
                    f01, f11 = idx[k + 1, j, i], idx[k + 1, j, i + 1]
                    o00, o10 = outer[k, i - a0], outer[k, i + 1 - a0]
                    o01, o11 = outer[k + 1, i - a0], outer[k + 1, i + 1 - a0]
                    if sd == 0:      # outer face has the smaller y
                        h = [o00, o10, f10, f00, o01, o11, f11, f01]
                    else:
                        h = [f00, f10, o10, o00, f01, f11, o11, o01]
                    Hx.append(h); side.append(sd); mod.append(int(elec[i])); col.append(i)
    return dict(pos=np.array(P), hexa=np.array(Hx, dtype=np.int64), side=np.array(side),
                module=np.array(mod), col=np.array(col), bottom=np.array(bot, dtype=np.int64),
                bcol=np.array(bcol, dtype=np.int64))


def lumped_mass(pos, hexa, rho):
    """lumped (diagonal) mass: each hexahedron's mass split equally over its 8 nodes"""
    m = np.zeros(len(pos))
    a, b, c = pos[hexa[:, 1]] - pos[hexa[:, 0]], pos[hexa[:, 3]] - pos[hexa[:, 0]], pos[hexa[:, 4]] - pos[hexa[:, 0]]
    vol = np.abs(np.einsum("ij,ij->i", np.cross(a, b), c))
    np.add.at(m, hexa.ravel(), np.repeat(rho * vol / 8.0, 8))
    return m


def payload_mass(p, pos, nbody):
    """extra mass of on-board parts, spread over the body nodes of their x-span"""
    m = np.zeros(len(pos))
    for item in p.payload:
        x0, x1, mass = item[0], item[1], item[2]
        sel = np.where((pos[:nbody, 0] >= x0 - 1e-9) & (pos[:nbody, 0] <= x1 + 1e-9))[0]
        m[sel] += mass / len(sel)
    return m


def build_full_mesh(p):
    pos, idx = grid_positions(p)
    nbody = len(pos)
    body_hexa = hexa_of_grid(idx)
    out = dict(idx=idx, nbody=nbody, body_hexa=body_hexa)
    film = None
    if p.laminate == "film":
        film = film_mesh(p, idx, nbody)
        pos = np.vstack([pos, film["pos"]])
    out["pos"] = pos
    out["film"] = film
    out["body_tetra"] = tetra_of_hexa(body_hexa, pos) if p.body_model in ("tet", "neohookean") else None
    m = lumped_mass(pos, body_hexa, p.rho)
    if film is not None:
        m += lumped_mass(pos, film["hexa"], p.rho_film)
    m += payload_mass(p, pos, nbody)
    out["vertex_mass"] = m
    return out

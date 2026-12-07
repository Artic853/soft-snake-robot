"""
3-D animation of a rod-simulator run: the real body (16 x 4.5 mm section swept along the rod),
strips lit by their actual voltage, the parts on the back, the camera nose, a floor grid and
the path, with the view following the snake.

    python rodsim/render3d.py out/elastica_reve.npz [out.gif] [preset]
"""
import os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
os.environ.setdefault("PYVISTA_OFF_SCREEN", "true")
import pyvista as pv

LEFT, RIGHT = np.array([0.86, 0.20, 0.13]), np.array([0.16, 0.42, 0.90])
BODY = np.array([0.93, 0.90, 0.83])


def frames_of(P, W, H, hgt=0.0):
    """corner frame of the rectangular section at every node: centre, sideways n, up z"""
    t = np.gradient(P[:, :2], axis=0)
    t /= np.linalg.norm(t, axis=1)[:, None]
    n = np.stack([-t[:, 1], t[:, 0], np.zeros(len(t))], 1)
    z = np.array([0.0, 0.0, 1.0])
    c = P.copy(); c[:, 2] = P[:, 2] - H / 2 + hgt
    return c, n, z


def swept_box(c, n, z, y0, y1, z0, z1, idx):
    """quad surface of a box swept along nodes idx: corners at y0..y1 (along n), z0..z1"""
    ring = [(y0, z0), (y1, z0), (y1, z1), (y0, z1)]
    pts = np.array([c[i] + yy * n[i] + zz * z for i in idx for yy, zz in ring])
    faces = []
    m = len(idx)
    for s in range(m - 1):
        for r in range(4):
            a, b = s * 4 + r, s * 4 + (r + 1) % 4
            faces += [4, a, b, b + 4, a + 4]
    faces += [4, 0, 1, 2, 3, 4, (m - 1) * 4 + 3, (m - 1) * 4 + 2, (m - 1) * 4 + 1, (m - 1) * 4]
    return pts, np.array(faces)


def main(npz, gif=None, preset="reve"):
    from common import load_preset, RodSnake
    d = np.load(npz)
    snaps, ts = d["snap"], d["snap_t"]
    tk, U = d["tk"], d["u"] if "u" in d else None
    p = load_preset(preset)
    rm = RodSnake(p, snaps.shape[1] - 1)
    W, H, Vm = p.W, p.H, p.V_max
    name = os.path.basename(npz).split("_")[0]
    title = {"elastica": "PyElastica  (Cosserat rod)", "dismech": "Py-DiSMech  (discrete elastic rod)"}.get(name, name)
    s = rm.s_nodes
    # node ranges of each strip, and of the parts on the back
    strips = [np.where((s >= a - 1e-9) & (s <= b + 1e-9))[0] for a, b in rm.elec]
    parts = []
    for it in p.payload:
        lab = it[3] if len(it) > 3 else ""
        if "bus" in lab:
            continue
        idx = np.where((s >= it[0] - 1e-9) & (s <= it[1] + 1e-9))[0]
        if len(idx) < 2:
            j = int(np.argmin(np.abs(s - 0.5 * (it[0] + it[1])))); idx = np.array([max(j - 1, 0), min(j + 1, len(s) - 1)])
        col = (0.80, 0.66, 0.20) if "LiPo" in lab else (0.10, 0.10, 0.11) if "camera" in lab else (0.08, 0.36, 0.20)
        hh = 3.3e-3 if "LiPo" in lab else 1.2e-3 if "switch" in lab else 1.8e-3
        parts.append((idx, col, hh))
    pl = pv.Plotter(off_screen=True, window_size=(1280, 640))
    pl.set_background((0.13, 0.16, 0.20))
    xs = snaps[..., 0]
    fx0, fx1 = xs.min() - 0.15, xs.max() + 0.15
    floor = pv.Plane(center=(0.5 * (fx0 + fx1), 0, -0.0004), direction=(0, 0, 1), i_size=fx1 - fx0, j_size=0.5)
    pl.add_mesh(floor, color=(0.80, 0.74, 0.62))
    grid = []
    for xg in np.arange(np.floor(fx0 * 10) / 10, fx1, 0.1):
        grid.append(pv.Line((xg, -0.25, -0.0002), (xg, 0.25, -0.0002)))
    for yg in np.arange(-0.2, 0.21, 0.1):
        grid.append(pv.Line((fx0, yg, -0.0002), (fx1, yg, -0.0002)))
    for g in grid:
        pl.add_mesh(g, color=(0.55, 0.50, 0.42), line_width=1)
    c, n, z = frames_of(snaps[0], W, H)
    all_idx = np.arange(len(s))
    pts, f = swept_box(c, n, z, -W / 2, W / 2, 0, H, all_idx)
    body = pv.PolyData(pts, f); pl.add_mesh(body, color=BODY, smooth_shading=True, specular=0.3)
    sl, sr = [], []
    for k_, idx in enumerate(strips):
        for side, lst in ((-1, sl), (1, sr)):
            y0, y1 = sorted((side * W / 2, side * (W / 2 + 0.6e-3)))
            pts, f = swept_box(c, n, z, y0, y1, 0.15 * H, 0.85 * H, idx)
            m = pv.PolyData(pts, f)
            a = pl.add_mesh(m, color=tuple(0.3 * (LEFT if side < 0 else RIGHT)))
            lst.append((m, a, idx))
    pm = []
    for idx, col, hh in parts:
        pts, f = swept_box(c, n, z, -W / 2, W / 2, H, H + hh, idx)
        m = pv.PolyData(pts, f); pl.add_mesh(m, color=col); pm.append((m, idx, hh))
    nose_idx = np.arange(0, 3)
    pts, f = swept_box(c, n, z, -W / 2 - 0.3e-3, W / 2 + 0.3e-3, -0.2e-3, H + 0.3e-3, nose_idx)
    nose = pv.PolyData(pts, f); pl.add_mesh(nose, color=(0.16, 0.17, 0.19))
    path = pv.PolyData(np.zeros((2, 3))); pl.add_mesh(path, color=(0.42, 0.37, 0.29), line_width=2)
    txt = pl.add_text("", position="upper_left", font_size=11, color="white")
    pl.add_text(f"Rev E in {title}", position="upper_right", font_size=11, color="white")
    gif = gif or npz.replace(".npz", "_3d.gif")
    pl.open_gif(gif, fps=10)
    trail = []
    for i, tt in enumerate(ts):
        P = snaps[i]
        c, n, z = frames_of(P, W, H)
        body.points = swept_box(c, n, z, -W / 2, W / 2, 0, H, all_idx)[0]
        j = int(np.searchsorted(tk, tt)) if U is not None and len(tk) else 0
        u = U[min(j, len(U) - 1)] if U is not None and len(U) else np.zeros(p.N)
        for side, lst in ((-1, sl), (1, sr)):
            for k_, (m, a, idx) in enumerate(lst):
                y0, y1 = sorted((side * W / 2, side * (W / 2 + 0.6e-3)))
                m.points = swept_box(c, n, z, y0, y1, 0.15 * H, 0.85 * H, idx)[0]
                v = np.sqrt(max(u[k_], 0.0)) if side < 0 else np.sqrt(max(-u[k_], 0.0))
                lev = min(v / Vm, 1.0)
                base = LEFT if side < 0 else RIGHT
                a.prop.color = tuple(np.clip(base * (0.3 + 0.9 * lev), 0, 1))
        for m, idx, hh in pm:
            m.points = swept_box(c, n, z, -W / 2, W / 2, H, H + hh, idx)[0]
        nose.points = swept_box(c, n, z, -W / 2 - 0.3e-3, W / 2 + 0.3e-3, -0.2e-3, H + 0.3e-3, nose_idx)[0]
        cm = P.mean(0); trail.append([cm[0], cm[1], 0.0002])
        if len(trail) > 1:
            tr = np.array(trail)
            path.points = tr
            path.lines = np.concatenate([[len(tr)], np.arange(len(tr))])
        txt.set_text("upper_left", f"t = {tt:4.1f} s    travelled {(snaps[0].mean(0)[0] - cm[0]) * 1e3:5.0f} mm")
        pl.camera_position = [(cm[0] + 0.22, cm[1] - 0.70, 0.40), (cm[0] - 0.01, cm[1], 0.0), (0, 0, 1)]
        pl.write_frame()
    pl.close()
    print("wrote", gif)


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 and sys.argv[2].endswith(".gif") else None,
         sys.argv[3] if len(sys.argv) > 3 else "reve")

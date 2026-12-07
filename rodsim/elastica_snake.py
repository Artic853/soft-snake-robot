"""
The snake in PyElastica (Cosserat rod theory, explicit Position Verlet).

    python rodsim/elastica_snake.py [preset] [T] [--video]     -> rodsim/out/elastica_<preset>.json/.npz

One Cosserat rod (stretch, shear, bend, twist) with the snake's section stiffness and mass
(rodsim/common.py), on Py-DiSMech's smooth floor contact (common.floor_force), with the belly's anisotropic Coulomb
stick-slip friction applied as a forcing (sofa_snake/friction.py, the same law as SOFA and
Py-DiSMech; PyElastica's own RodPlaneContactWithAnisotropicFriction is the option
friction="elastica"), under gravity, with the silicone's Kelvin-Voigt damping of bending
(as in Py-DiSMech) and of shear and stretch, both implicit (KelvinVoigtDamper).  PyElastica's Laplace filter is off by default (laplace=15
or 5 brings it back).  The
strips act by changing the rod's rest curvature (kappa0 = M/EI) every step, from the same
200 Hz controller as the SOFA model.
"""
import os, sys, time, json
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
from common import load_preset, RodSnake, Controller, results, gravity_vector, floor_force
import elastica as ea

OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
K_CONTACT = 100.0          # plane contact stiffness per element [N/m]


class Sim(ea.BaseSystemCollection, ea.Constraints, ea.Forcing, ea.Damping, ea.CallBacks, ea.Contact):
    pass


class StripActuation(ea.NoForces):
    """sets the rod's rest curvature (sideways component) from the controller"""

    def __init__(self, ctrl, rod_model, sign, log):
        super().__init__()
        self.ctrl, self.rm, self.sign, self.log = ctrl, rod_model, sign, log
        self.k0 = np.zeros(len(rod_model.s_vor))

    def apply_torques(self, system, time=np.float64(0.0)):
        t = float(time)
        if t >= self.ctrl.t_next - 1e-12:
            pos = system.position_collection.T
            km = self.rm.module_curvature(pos)
            M = self.ctrl.update(t, km, pos)
            self.k0 = self.sign * self.ctrl.natural_curvature(M)
            system.rest_kappa[0, :] = self.k0


class BellyFriction(ea.NoForces):
    """the floor and the belly friction.  Friction: the law shared with SOFA and Py-DiSMech
    (sofa_snake/friction.py), stick-slip "bristle" or smooth "regularised" per
    p.friction_model.  Floor (floor="dismech", default): Py-DiSMech's own smooth contact force
    (common.floor_force) plus critical damping of the bounce, so both rod models carry their
    weight the same way, and N follows the load as the body rocks and lifts.
    floor="weight": the earlier stand-in, each node's weight fading out over its last 1 mm
    of lift (on PyElastica's plane contact)."""

    def __init__(self, p, node_mass, dt, floor="dismech"):
        super().__init__()
        self.p, self.W, self.dt, self.floor = p, node_mass * -gravity_vector(p)[2], dt, floor
        self.m = node_mass
        self.z = np.zeros((len(node_mass), 2))

    def apply_forces(self, system, time=np.float64(0.0)):
        from friction import bristle, regularised
        p = self.p
        x = system.position_collection; v = system.velocity_collection
        e = np.diff(x[:2], axis=1); e /= np.linalg.norm(e, axis=0)
        t = np.concatenate([e[:, :1], 0.5 * (e[:, :-1] + e[:, 1:]), e[:, -1:]], axis=1)
        t /= np.linalg.norm(t, axis=0)
        if self.floor == "dismech":
            f, k = floor_force(x[2] - p.H / 2)
            c = 2.0 * np.sqrt(np.maximum(-k, 0.0) * self.m)          # critical damping
            N = np.maximum(f - c * v[2] * (f > 0), 0.0)
            system.external_forces[2] += N
        else:
            N = self.W * np.clip((p.H / 2 + 1e-3 - x[2]) / 1e-3, 0.0, 1.0)
        if p.friction_model == "bristle":
            F, self.z, _ = bristle(self.z, v[:2].T * self.dt, t.T, N, self.dt, p.mu_f, p.mu_f * p.mu_b_ratio,
                                   p.mu_f * p.eta, p.z0_bristle)
        else:
            F = regularised(v[:2].T, t.T, N, p.mu_f, p.mu_f * p.mu_b_ratio, p.mu_f * p.eta, p.v_eps)
        system.external_forces[:2] += F.T


class KelvinVoigtDamper(ea.DamperBase):
    """the silicone's own damping (SOFA: Rayleigh stiffness damping rayleigh_k; Py-DiSMech:
    the same Kelvin-Voigt couple rk B dkappa/dt), integrated implicitly so the explicit
    stepper stays stable at its usual step.

    Bending: for each bending axis the couple between neighbouring elements,
    rk B (w_e+1 - w_e) / l_vor, is a Laplacian D on the elements' angular velocities; every
    step w <- (J/dt + D)^-1 (J/dt) w.

    Shear and stretch (shear=True): the strain rate of element e,
        s_e = (v_e+1 - v_e) / l_e - w_e x t_e        (zero for a rigid motion),
    is damped by the force rk S s_e (S = shear stiffness) between its two nodes and the
    matching couple on the element, l_e t_e x (rk S s_e).  Node velocities and element spins
    are solved together, implicitly, as one banded linear system per step (bandwidth 8).
    Without it the ~200 Hz shear wiggles of each 10 mm element ring undamped against the
    stick-slip belly (the real silicone overdamps them: rk w / 2 ~ 16).

    Both conserve linear and angular momentum, overdamp the element-scale wiggles and give the
    gait-scale body modes their ~10 % damping."""

    def __init__(self, rk, dt, axes=(0, 1), shear=True, shear_off=None, **kwargs):
        super().__init__(**kwargs)
        s = self._system
        n = s.n_elems
        self.dt, self.shear, self.n = dt, shear, n
        self.axes, self.M = axes, []
        for a in axes:
            J = s.mass_second_moment_of_inertia[a, a, :].copy()
            c = rk * s.bend_matrix[a, a, :] / s.rest_voronoi_lengths
            A = np.diag(J / dt)
            for v in range(n - 1):
                A[v, v] += c[v]; A[v + 1, v + 1] += c[v]; A[v, v + 1] -= c[v]; A[v + 1, v] -= c[v]
            self.M.append(np.linalg.solve(A, np.diag(J / dt)))
        if shear:
            from scipy.linalg.lapack import dgbsv
            self.gbsv = dgbsv
            self.l = s.rest_lengths.copy()
            self.W = rk * s.shear_matrix[0, 0, :].copy() * self.l          # rk S l  [N s m]
            if shear_off is not None:
                self.W[shear_off] = 0.0
            self.m = s.mass.copy()
            self.Jd = np.stack([s.mass_second_moment_of_inertia[i, i, :] for i in range(3)], 1) / dt   # (n, 3)
            N = 6 * n + 3; u = 8
            # LAPACK band storage for dgbsv: ab[2u + i - j, j] = A[i, j] (u extra rows for pivoting)
            self.N, self.u = N, u
            es = np.arange(n)
            A_, B_ = np.meshgrid(np.arange(9), np.arange(9), indexing="ij")
            # band storage ab[u + i - j, j] = A[i, j]; for element e, i = 6e + a, j = 6e + b
            self.lin_K = ((2 * u + A_ - B_)[None] * N + 6 * es[:, None, None] + B_[None]).ravel()
            vi = np.concatenate([6 * es[:, None] + np.arange(3), [6 * n + np.arange(3)]]).ravel()
            self.vi = vi                                                   # node velocity dofs
            self.lin_m = 2 * u * N + vi
            self.mv = np.repeat(self.m, 3) / dt
            a3, b3 = np.meshgrid(np.arange(3), np.arange(3), indexing="ij")
            self.wi = (6 * es[:, None] + 3 + np.arange(3))                 # spin dofs (n, 3)
            self.lin_J = ((2 * u + a3 - b3)[None] * N + 6 * es[:, None, None] + 3 + b3[None]).ravel()
            self.lin = np.concatenate([self.lin_K, self.lin_m, self.lin_J])
            self.size = (3 * u + 1) * N
            self.I3 = np.eye(3)

    def _shear(self, system):
        n, dt, N = self.n, self.dt, self.N
        Q = system.director_collection                                     # (3, 3, n): rows d1 d2 d3
        t = Q[2].T                                                         # (n, 3) tangents, lab
        Tx = np.zeros((n, 3, 3))                                           # [t]x : y -> t x y
        Tx[:, 0, 1], Tx[:, 0, 2] = -t[:, 2], t[:, 1]
        Tx[:, 1, 0], Tx[:, 1, 2] = t[:, 2], -t[:, 0]
        Tx[:, 2, 0], Tx[:, 2, 1] = -t[:, 1], t[:, 0]
        Il = self.I3[None] / self.l[:, None, None]
        B = np.concatenate([-Il, Tx, Il], axis=2)                          # s_e = B_e [v_e, w_e, v_e+1]
        K = self.W[:, None, None] * (B.transpose(0, 2, 1) @ B)
        Qe = np.transpose(Q, (2, 0, 1))                                    # (n, 3, 3)
        QeT = Qe.transpose(0, 2, 1)
        Jl = QeT @ (self.Jd[:, :, None] * Qe)                              # J / dt in the lab frame
        ab = np.bincount(self.lin, np.concatenate([K.ravel(), self.mv, Jl.ravel()]),
                         minlength=self.size).reshape(3 * self.u + 1, N)
        v = system.velocity_collection; w = system.omega_collection
        rhs = np.empty(N)
        rhs[self.vi] = v.T.ravel() * self.mv
        rhs[self.wi.ravel()] = (QeT @ (self.Jd * w.T)[:, :, None]).ravel()  # J w / dt, lab frame
        _, _, x, info = self.gbsv(self.u, self.u, ab, rhs, overwrite_ab=1, overwrite_b=1)
        v[:] = x[self.vi].reshape(-1, 3).T
        w[:] = (Qe @ x[self.wi][:, :, None])[:, :, 0].T                    # back to material frame

    def dampen_rates(self, system, time=np.float64(0.0)):
        if self.shear:
            self._shear(system)
        w = system.omega_collection
        for a, M in zip(self.axes, self.M):
            w[a] = M @ w[a]


class Recorder(ea.CallBackBaseClass):
    def __init__(self, every, log):
        super().__init__()
        self.every, self.log = every, log

    def make_callback(self, system, time, current_step):
        if current_step % self.every == 0:
            pos = system.position_collection.T.copy()
            self.log["t"].append(float(time)); self.log["cent"].append(pos.mean(0)); self.log["head"].append(pos[0].copy())
            if current_step % (self.every * 10) == 0:
                self.log["snap_t"].append(float(time)); self.log["snap"].append(pos.copy())


def build(p, n_el=60, sign=1.0, dt=5e-5, friction="own", kv_damping=True, laplace=False, floor="dismech", shear_factor=1.0, shear_damping=True):
    laplace_order = int(laplace) if not isinstance(laplace, bool) else 5
    rm = RodSnake(p, n_el)
    sim = Sim()
    W, H = p.W, p.H
    rod = ea.CosseratRod.straight_rod(
        n_el, start=np.array([0.0, 0.0, H / 2]), direction=np.array([1.0, 0.0, 0.0]),
        normal=np.array([0.0, 0.0, 1.0]), base_length=p.L, base_radius=H / 2,
        density=rm.rho_l / (np.pi * (H / 2) ** 2), youngs_modulus=p.Es, shear_modulus=p.Es / (2 * (1 + p.nu)))
    # the snake's own section: d1 = z (normal), d2 = -y, d3 = x (tangent);
    # kappa[0] (about d1 = z) is sideways bending
    rod.bend_matrix[0, 0, :] = rm.EI_lat
    rod.bend_matrix[1, 1, :] = rm.EI_vert
    rod.bend_matrix[2, 2, :] = rm.GJ
    if rm.rigid_vor.any():
        rf = rm.rigid_factors                                         # FR4 board on top (common.py)
        rod.bend_matrix[0, 0, rm.rigid_vor] = rm.EI_lat * rf["lat"]
        rod.bend_matrix[1, 1, rm.rigid_vor] = rm.EI_vert * rf["vert"]
        rod.bend_matrix[2, 2, rm.rigid_vor] = rm.GJ * rf["twist"]
    rod.shear_matrix[0, 0, :] = rod.shear_matrix[1, 1, :] = rm.GA * 2 / 3 * shear_factor
    rod.shear_matrix[2, 2, :] = rm.EA
    rod.mass[:] = rm.node_mass
    me = 0.5 * (rm.node_mass[:-1] + rm.node_mass[1:])              # element mass
    for e in range(n_el):
        J = me[e] / rm.area * np.diag([rm.I_lat, rm.I_vert, rm.I_lat + rm.I_vert])
        rod.mass_second_moment_of_inertia[..., e] = J
        rod.inv_mass_second_moment_of_inertia[..., e] = np.linalg.inv(J)
    sim.append(rod)
    plane = ea.Plane(plane_origin=np.array([0.0, 0.0, 0.0]), plane_normal=np.array([0.0, 0.0, 1.0]))
    sim.append(plane)
    sim.add_forcing_to(rod).using(ea.GravityForces, acc_gravity=gravity_vector(p))
    # belly.  "own" (default): the smooth anisotropic Coulomb law shared with SOFA and Py-DiSMech,
    # on top of a frictionless plane contact.  "elastica": PyElastica's own
    # RodPlaneContactWithAnisotropicFriction (stick/slip switching; very sensitive to its slip
    # tolerance, rodsim/README.md).  "forward" in PyElastica = along +tangent = toward the tail.
    mu_f, mu_b, mu_n = p.mu_f, p.mu_f * p.mu_b_ratio, p.mu_f * p.eta
    if friction == "elastica":
        mus = np.array([mu_b, mu_f, mu_n])
    else:
        mus = np.zeros(3)
        sim.add_forcing_to(rod).using(BellyFriction, p=p, node_mass=rm.node_mass, dt=dt, floor=floor)
    if friction == "elastica" or floor != "dismech":
        sim.detect_contact_between(rod, plane).using(
            ea.RodPlaneContactWithAnisotropicFriction, k=K_CONTACT, nu=0.2, slip_velocity_tol=p.v_eps,
            static_mu_array=mus, kinetic_mu_array=mus)
    ctrl = Controller(p, rm)
    log = {"t": [], "cent": [], "head": [], "snap_t": [], "snap": []}
    act = sim.add_forcing_to(rod).using(StripActuation, ctrl=ctrl, rod_model=rm, sign=sign, log=log)
    if kv_damping:
        # the silicone's Kelvin-Voigt damping, implicit (KelvinVoigtDamper above)
        # (no shear damping under the rigid boards: there it made the run blow up, see
        # IMPROVED.md 8.1; the boards' FR4 does not need the silicone's damping)
        rv = rm.rigid_vor
        board_el = np.zeros(n_el, bool)
        if rv.any():
            board_el[:-1] |= rv; board_el[1:] |= rv
        sim.dampen(rod).using(KelvinVoigtDamper, rk=p.rayleigh_k, dt=dt, shear=shear_damping,
                              shear_off=board_el if board_el.any() else None)
    if laplace:
        # PyElastica's numerical dissipation filter (off by default).  Once the silicone's own
        # damping is in, it is not needed, and it was not harmless: order 5 slowed Rev E by
        # ~40 %, and even order 15 cut the slow "Rev D gait" design from 33 to 9 mm/s
        # (IMPROVED.md).  An int sets the order.
        sim.dampen(rod).using(ea.LaplaceDissipationFilter, filter_order=laplace_order)
    sim.collect_diagnostics(rod).using(Recorder, every=int(round(0.01 / dt)), log=log)
    return sim, rod, rm, ctrl, log


def run(preset="reve", T=12.0, dt=None, n_el=60, sign=1.0, tag=None, friction="own", laplace=False, kv_damping=True, floor="dismech", shear_factor=1.0, shear_damping=True, **changes):
    p = load_preset(preset, **changes)
    if dt is None:
        dt = 5e-5 * (60 / n_el) ** 2           # explicit Position Verlet: scales with element length^2
    sim, rod, rm, ctrl, log = build(p, n_el, sign, dt, friction, kv_damping=kv_damping, laplace=laplace, floor=floor, shear_factor=shear_factor,
                                      shear_damping=shear_damping)
    sim.finalize()
    stepper = ea.PositionVerlet()
    t0 = time.time()
    ea.integrate(stepper, sim, T, int(round(T / dt)), progress_bar=False)
    wall = time.time() - t0
    name = tag or preset
    r = results(name, "PyElastica", p, rm, ctrl, log["t"], log["head"], log["cent"], wall,
                dict(n_el=n_el, dt=dt, friction=friction, floor=floor))
    json.dump(r, open(os.path.join(OUT, f"elastica_{name}.json"), "w"), indent=1)
    np.savez_compressed(os.path.join(OUT, f"elastica_{name}.npz"), t=np.array(log["t"]), cent=np.array(log["cent"]),
                        head=np.array(log["head"]), snap_t=np.array(log["snap_t"]), snap=np.array(log["snap"]),
                        kd=np.array(ctrl.log["kd"]), k=np.array(ctrl.log["k"]), tk=np.array(ctrl.log["t"]),
                        u=np.array(ctrl.log["u"]))
    print(json.dumps(r), flush=True)
    return r


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    run(a[0] if a else "reve", float(a[1]) if len(a) > 1 else 12.0)

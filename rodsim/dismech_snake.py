"""
The snake in Py-DiSMech (discrete elastic rods, implicit Euler with Newton iterations).

    python rodsim/dismech_snake.py [preset] [T]     -> rodsim/out/dismech_<preset>.json/.npz

Needs Py-DiSMech (https://github.com/StructuresComp/dismech-python):
    git clone https://github.com/StructuresComp/dismech-python && pip install -e dismech-python
plus ipython and plotly (imported by its visualiser).

One discrete elastic rod with the snake's section stiffness and mass (rodsim/common.py),
DisMech's gravity and smooth floor contact, and the belly's anisotropic Coulomb friction
added to the implicit solve with its Jacobian (Py-DiSMech's own floor friction is the same in
every direction).  The strips act through the bend springs' natural curvature
(inc_strain = kappa0 x Voronoi length), from the same 200 Hz controller as the SOFA model.
"""
import os, sys, time, json, tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
# Py-DiSMech's Geometry.from_txt draws the rod with plt.show(), which would open a window and
# wait for it to be closed: draw off-screen instead
os.environ.setdefault("MPLBACKEND", "Agg")
from common import load_preset, RodSnake, Controller, results, gravity_vector, FLOOR_STIFFNESS, FLOOR_DELTA
import dismech

OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
LAT = 1          # bend-spring component that is sideways bending (checked: rodsim/README.md)
SIGN = -1.0      # its sign relative to the SOFA convention (+u = left strips = +curvature)


class SnakeStepper(dismech.ImplicitEulerTimeStepper):
    """implicit Euler + the belly friction shared with SOFA and PyElastica
    (sofa_snake/friction.py), with its Jacobian in the Newton solve"""

    def __init__(self, robot, p, node_mass):
        super().__init__(robot)
        self.p = p
        self.N = node_mass * 9.81                     # normal load per node (flat floor)
        self.z = np.zeros((len(node_mass), 2))        # belly-scale deflection (bristle law)
        self.k_prev = None
        # the elastic bending energy already computes the strain gradient at each Newton
        # iterate; keep it (and the state it was built on) for the Kelvin-Voigt damping
        # instead of rebuilding both (27 % of the run time)
        self._gh = None
        bend = self.elastic_energies.get("bend")
        if bend is not None:
            orig = bend.grad_hess_strain

            def cached(state, _orig=orig):
                r = _orig(state)
                self._gh = (state, r)
                return r
            bend.grad_hess_strain = cached
        import inspect
        from dismech.time_steppers import time_stepper as _ts
        src = inspect.getsource(_ts.TimeStepper._compute_forces_and_jacobian)
        self.fix_double_gravity = src.count("compute_gravity_forces(robot)") >= 2

    def _normal_load(self, robot, q):
        """normal force of Py-DiSMech's own smooth floor contact at each node"""
        n = len(self.N)
        env = robot.env
        dist = q[2:3 * n:3] - env.ground_h - env.ground_z
        K1 = 15.0 / env.ground_delta
        v = np.exp(-K1 * np.minimum(dist, 50 * env.ground_delta))
        f = 2 * v * np.log(v + 1) / (K1 * (v + 1)) * env.ground_stiffness
        return np.where(dist <= env.ground_delta, f, 0.0)

    def _damping(self, robot, q):
        """Kelvin-Voigt bending damping (rayleigh_k x bending stiffness), residual and Jacobian"""
        from dismech.state import RobotState
        bend = self.elastic_energies.get("bend")
        if bend is None or self.p.rayleigh_k <= 0:
            return None
        if self._gh is not None and self._gh[0].q.shape == q.shape and np.array_equal(self._gh[0].q, q):
            st, (g, _) = self._gh
        else:
            a1, a2 = robot.compute_time_parallel(robot.state.a1, robot.state.q, q)
            m1, m2 = robot.compute_material_directors(q, a1, a2)
            rt = robot.compute_reference_twist(robot.twist_springs, q, a1, robot.state.ref_twist)
            st = RobotState.init(q, a1, a2, m1, m2, rt, robot.update_pre_comp_shell(q))
            g, _ = bend.grad_hess_strain(st)
        k = bend.get_strain(st)
        if self.k_prev is None:
            self.k_prev = bend.get_strain(robot.state)
        dt = robot.sim_params.dt
        c = self.p.rayleigh_k * bend.K.reshape(-1, 2)
        g = g.reshape(-1, g.shape[1], 2)
        grad = np.sum((c * (k - self.k_prev) / dt)[:, None, :] * g, axis=-1) * bend._sign_grad
        hess = np.einsum("nc,nmkc->nmk", c / dt, np.einsum("nmc,nkc->nmkc", g, g)) * bend._sign_hess
        return grad, hess, bend._springs.ind, k

    def _friction(self, robot, q):
        from friction import bristle, regularised
        p = self.p
        n = len(self.N)
        self.N = self._normal_load(robot, q)
        x = q[:3 * n].reshape(-1, 3)
        dq = (q[:3 * n] - robot.state.q[:3 * n]).reshape(-1, 3)[:, :2]
        e = np.diff(x[:, :2], axis=0)
        e /= np.linalg.norm(e, axis=1)[:, None]
        t = np.vstack([e[:1], 0.5 * (e[:-1] + e[1:]), e[-1:]])          # node tangent (toward the tail)
        t /= np.linalg.norm(t, axis=1)[:, None]
        dt = robot.sim_params.dt
        mu_f, mu_b, mu_n = p.mu_f, p.mu_f * p.mu_b_ratio, p.mu_f * p.eta
        if p.friction_model == "bristle":
            return bristle(self.z, dq, t, self.N, dt, mu_f, mu_b, mu_n, p.z0_bristle)
        # regularised law; Jacobian of the tanh terms
        v = dq / dt
        F = regularised(v, t, self.N, mu_f, mu_b, mu_n, p.v_eps)
        nn = np.stack([-t[:, 1], t[:, 0]], 1)
        vt = np.sum(v * t, 1); vn = np.sum(v * nn, 1)
        mu_t = np.where(vt > 0, mu_b, mu_f)
        ct = self.N * mu_t * (1 - np.tanh(vt / p.v_eps) ** 2) / p.v_eps / dt
        cn = self.N * mu_n * (1 - np.tanh(vn / p.v_eps) ** 2) / p.v_eps / dt
        J = -ct[:, None, None] * np.einsum("ni,nj->nij", t, t) - cn[:, None, None] * np.einsum("ni,nj->nij", nn, nn)
        return F, None, J

    def _compute_forces_and_jacobian(self, forces, jacobian, robot, q, u, first_iter=False):
        forces, jacobian = super()._compute_forces_and_jacobian(forces, jacobian, robot, q, u, first_iter)
        if self.fix_double_gravity:
            # Py-DiSMech (dismech-python, Nov 2026) subtracts the gravity force twice in
            # TimeStepper._compute_forces_and_jacobian (once at the start of the external forces,
            # once at the end), so every rod weighs double; add one copy back
            from dismech.external_forces import compute_gravity_forces
            forces += compute_gravity_forces(robot)
        dmp = self._damping(robot, q)
        if dmp is not None:
            grad, hess, ind, _ = dmp
            np.add.at(forces, ind, grad)
            np.add.at(jacobian, (ind[:, :, None], ind[:, None, :]), hess)
        F, _, J = self._friction(robot, q)
        for i in range(len(self.N)):
            d = 3 * i
            forces[d:d + 2] -= F[i]                  # residual = inertia + internal - external
            jacobian[d:d + 2, d:d + 2] -= J[i]
        return forces, jacobian

    def step(self, robot=None, debug=False):
        robot = robot or self.robot
        q_old = robot.state.q.copy()
        self.k_prev = None                            # curvature at the start of this step (damping)
        out = super().step(robot, debug)
        if self.p.friction_model == "bristle":       # keep the scales' deflection at the converged q
            class _S:                                 # previous state for _friction
                pass
            prev = _S(); prev.state = _S(); prev.state.q = q_old; prev.sim_params = robot.sim_params; prev.env = robot.env
            _, self.z, _ = self._friction(prev, out[0].state.q)
        return out


def build(p, n_el=60, dt=2e-3, T=12.0, lat=LAT):
    rm = RodSnake(p, n_el)
    G = p.Es / (2 * (1 + p.nu))
    f = tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False)
    f.write("*Nodes\n" + "".join(f"{s:.6f},0,{p.H/2:.6f}\n" for s in rm.s_nodes))
    f.write("*Edges\n" + "".join(f"{i+1},{i+2}\n" for i in range(n_el)))
    f.close()
    geo = dismech.Geometry.from_txt(f.name)
    axs = rm.EA / p.Es
    ixs = [rm.EI_vert / p.Es, rm.EI_vert / p.Es]
    ixs[lat] = rm.EI_lat / p.Es
    geom = dismech.GeomParams(rod_r0=p.H / 2, shell_h=0, axs=axs, jxs=rm.GJ / G, ixs1=ixs[0], ixs2=ixs[1])
    mat = dismech.Material(density=rm.rho_l / axs, youngs_rod=p.Es, youngs_shell=0, poisson_rod=p.nu, poisson_shell=0)
    sp = dismech.SimParams(static_sim=False, two_d_sim=False, use_mid_edge=False, use_line_search=False,
                           log_data=False, log_step=1, show_floor=False, dt=dt, max_iter=60, total_time=T,
                           plot_step=10 ** 9, tol=1e-7, ftol=1e-6, dtol=1e-3)
    env = dismech.Environment()
    env.add_force("gravity", g=gravity_vector(p))
    env.add_force("floorContact", ground_z=0.0, stiffness=FLOOR_STIFFNESS, delta=FLOOR_DELTA, h=p.H / 2)
    robot = dismech.SoftRobot(geom, mat, geo, sp, env)
    # on-board parts: scale each node's mass to the snake's distribution
    cur = robot.mass_matrix[0:3 * (n_el + 1):3]
    for i in range(n_el + 1):
        robot.scale_mass_matrix(np.array([i]), rm.node_mass[i] / cur[i])
    if rm.rigid_vor.any():
        rf = rm.rigid_factors                                         # FR4 board on top (common.py)
        EI = robot.bend_springs.EI.copy(); EI[rm.rigid_vor, lat] *= rf["lat"]; EI[rm.rigid_vor, 1 - lat] *= rf["vert"]
        robot.bend_springs.EI = EI
        GJ = robot.twist_springs.GJ.copy(); GJ[rm.rigid_vor] *= rf["twist"]; robot.twist_springs.GJ = GJ
    stepper = SnakeStepper(robot, p, rm.node_mass)
    ctrl = Controller(p, rm)
    os.unlink(f.name)
    return robot, stepper, rm, ctrl


def advance(stepper, robot, depth=0):
    """one step.  If Newton does not converge (stiff rigid boards meeting stick-slip
    switching), the step is retried with Py-DiSMech's line search, then as two half steps,
    down to dt/8"""
    try:
        return stepper.step(robot, debug=False)[0]
    except ValueError:
        pass
    sp = robot.sim_params
    stepper.retries = getattr(stepper, "retries", 0) + 1
    ls = sp.use_line_search
    sp.use_line_search = True
    try:
        return stepper.step(robot, debug=False)[0]
    except ValueError:
        if depth >= 3:
            raise
    finally:
        sp.use_line_search = ls
    dt = sp.dt
    sp.dt = dt / 2
    try:
        robot = advance(stepper, robot, depth + 1)
        robot = advance(stepper, robot, depth + 1)
    finally:
        sp.dt = dt
    return robot


def run(preset="reve", T=12.0, dt=2e-3, n_el=60, sign=SIGN, tag=None, lat=LAT, **changes):
    p = load_preset(preset, **changes)
    robot, stepper, rm, ctrl = build(p, n_el, dt, T, lat)
    vor = robot.bend_springs.voronoi_len if hasattr(robot.bend_springs, "voronoi_len") else np.full(n_el - 1, rm.dl)
    log = {"t": [], "cent": [], "head": [], "snap_t": [], "snap": []}
    n = n_el + 1
    t, i, t0 = 0.0, 0, time.time()
    while t < T - 1e-12:
        pos = robot.state.q[:3 * n].reshape(-1, 3)
        if t >= ctrl.t_next - 1e-12:
            M = ctrl.update(t, rm.module_curvature(pos), pos)
            inc = robot.bend_springs.inc_strain.copy()
            inc[:, lat] = sign * ctrl.natural_curvature(M) * vor
            robot.bend_springs.inc_strain = inc
        if i % max(1, int(round(0.01 / dt))) == 0:
            log["t"].append(t); log["cent"].append(pos.mean(0)); log["head"].append(pos[0].copy())
            if i % max(1, int(round(0.1 / dt))) == 0:
                log["snap_t"].append(t); log["snap"].append(pos.copy())
        robot = advance(stepper, robot)
        t += dt; i += 1
    wall = time.time() - t0
    name = tag or preset
    r = results(name, "Py-DiSMech", p, rm, ctrl, log["t"], log["head"], log["cent"], wall, dict(n_el=n_el, dt=dt))
    json.dump(r, open(os.path.join(OUT, f"dismech_{name}.json"), "w"), indent=1)
    np.savez_compressed(os.path.join(OUT, f"dismech_{name}.npz"), t=np.array(log["t"]), cent=np.array(log["cent"]),
                        head=np.array(log["head"]), snap_t=np.array(log["snap_t"]), snap=np.array(log["snap"]),
                        kd=np.array(ctrl.log["kd"]), k=np.array(ctrl.log["k"]), tk=np.array(ctrl.log["t"]),
                        u=np.array(ctrl.log["u"]))
    print(json.dumps(r), flush=True)
    return r


if __name__ == "__main__":
    a = [x for x in sys.argv[1:] if not x.startswith("--")]
    run(a[0] if a else "reve", float(a[1]) if len(a) > 1 else 12.0)

"""
Python controller for the SOFA soft snake (Rev C).

Runs inside SOFA's animation loop (onAnimateBeginEvent, before every time step)
and does the jobs SOFA has no built-in component for:

  1. Gait        serpenoid curvature wave, sinc-averaged, smooth start
  2. Sensing     module curvature measured from the FEM mesh (+ optional noise)
  3. Control     feedforward (lag + exact true-field inverse) + PI + anti-windup, 200 Hz
  4. Allocation  u = V_L^2 - V_R^2, one strip powered at a time
  5. Actuator    Maxwell pressure at the strip's true field (its measured stretch),
                 first-order viscoelastic lag, pull-in breakdown.  Each strip acts
                 on the body as a FORCE COUPLE: equal and opposite forces at its two
                 bonded ends, along the side face, pushing outward.  This is the
                 shear-lag limit of a thin expanding layer bonded to a soft body.
  6. Ground      penalty floor + regularised anisotropic Coulomb friction
                 (forward / backward / sideways) on the bottom nodes

SOFA does the rest: corotational hexahedral FEM, mass, gravity and implicit
time integration.  Both force sets are written into ConstantForceFields, so
they are applied explicitly each step (they are not stiff enough to need
implicit treatment at dt = 0.25 ms; see the guide, section "Numerics").
"""
import math
import numpy as np
import Sofa


def grid_layout(p):
    """index helpers shared by the scene, the controller and the tests"""
    nx, ny, nz = p.nx, p.ny, p.nz
    idx = np.arange(nx * ny * nz).reshape(nz, ny, nx)      # RegularGridTopology: i + nx*(j + ny*k)
    dx = p.L / (nx - 1)
    per_mod = round(p.ell / dx)
    off = round((p.ell - p.La) / 2 / dx)
    assert abs(per_mod * dx - p.ell) < 1e-9 and abs(2 * off * dx - (p.ell - p.La)) < 1e-9, \
        "mesh spacing must divide the module length and the strip margins"
    mod_i0 = np.arange(p.N) * per_mod
    return idx, dx, per_mod, mod_i0, mod_i0 + off, mod_i0 + per_mod - off


def actuation_nodes(p):
    """Every side-face node that a strip is bonded to.

    Returns (indices, side, module, column, first, last): for each loaded node, its
    side (0 = robot-left = -y face, 1 = robot-right = +y face), module, x-column, and
    whether it is the strip's head-end or tail-end node."""
    idx, _, _, _, s0, s1 = grid_layout(p)
    ind, side, mod, col, first, last = [], [], [], [], [], []
    for sd, j in ((0, 0), (1, p.ny - 1)):
        for m in range(p.N):
            for k in range(p.nz):
                for i in range(s0[m], s1[m] + 1):
                    ind.append(int(idx[k, j, i])); side.append(sd); mod.append(m); col.append(i)
                    first.append(i == s0[m]); last.append(i == s1[m])
    return tuple(np.array(a) for a in (ind, side, mod, col, first, last))


def obstacle_nodes(p):
    """all nodes on the two side faces (they are the ones that can touch a peg)"""
    idx = np.arange(p.nx * p.ny * p.nz).reshape(p.nz, p.ny, p.nx)
    return np.concatenate([idx[:, 0, :].ravel(), idx[:, p.ny - 1, :].ravel()])


class SnakeController(Sofa.Core.Controller):

    def __init__(self, *args, p=None, mo=None, actuation=None, ground=None, obstacles=None,
                 enable_ground=True, enable_gait=True, static_u=None, log_every=0.01, seed=1,
                 film=None, act_nodes=None, bottom=None, bottom_col=None, obstacle_idx=None, **kw):
        Sofa.Core.Controller.__init__(self, *args, **kw)
        self.p, self.mo, self.act, self.gnd, self.obs = p, mo, actuation, ground, obstacles
        self.enable_ground, self.enable_gait = enable_ground, enable_gait
        self.static_u = static_u            # tests: constant u for every module instead of the gait
        self.log_every = log_every
        self.rng = np.random.default_rng(seed)
        self.nx, self.ny, self.nz = p.nx, p.ny, p.nz
        idx, self.dx, self.per_mod, self.mod_i0, self.strip_s, self.strip_e = grid_layout(p)
        self.idx = idx                                               # [k, j, i]
        self.ix_of_node = np.tile(np.arange(p.nx), p.ny * p.nz)      # x-index of each node
        self.left_face = idx[:, 0, :]                                # [k, i]
        self.right_face = idx[:, p.ny - 1, :]
        # nodes that can touch the floor and their x-columns (the full model adds the film's)
        self.bottom = idx[0].ravel() if bottom is None else np.asarray(bottom)
        self.bottom_col = self.ix_of_node[self.bottom] if bottom_col is None else np.asarray(bottom_col)
        (self.a_ind, self.a_side, self.a_mod, self.a_col,
         self.a_first, self.a_last) = actuation_nodes(p)
        self.side_nodes = obstacle_nodes(p) if obstacle_idx is None else np.asarray(obstacle_idx)
        self.tail_b = np.where(self.bottom_col == p.nx - 1)[0]       # tail nodes within `bottom`
        # film FEM layer (laminate = "film"): electroded elements and where their nodes sit
        # in the actuation force field
        self.film = film
        if film is not None:
            act_nodes = np.asarray(act_nodes)
            on = film["module"] >= 0
            self.fe = film["hexa"][on]
            self.fe_side = film["side"][on]
            self.fe_mod = film["module"][on]
            self.fe_slot = np.searchsorted(act_nodes, self.fe)          # (e, 8) rows of the force array
            self.n_act = len(act_nodes)
            self.fdz = p.H / (p.nz - 1)
        # electrical state of each strip (left 0..N-1, right N..2N-1)
        self.gain = np.ones(2 * p.N)                 # active area left after self-clearing events
        self.bd_events = 0
        self.course = None
        self.zb = None                  # belly-scale deflection per floor node (bristle friction)
        self.haz_acc = 0.0
        self.p_slow_L = np.zeros(p.N); self.p_slow_R = np.zeros(p.N)
        self.E_bd = None
        if p.breakdown:
            rb = np.random.default_rng(p.bd_seed)
            # weakest-link Weibull strength of one strip: n_layers layers of La x b in parallel
            area = p.n_layers * p.La * p.b
            scale = p.E_bd0 * (area / 1e-4) ** (-1.0 / p.weibull_m)
            self.E_bd = scale * (-np.log(rb.uniform(size=2 * p.N))) ** (1.0 / p.weibull_m)
            self.rb = rb
        # floor relief: sum of random plane waves, normalised to amplitude rough_amp
        rr = np.random.default_rng(p.rough_seed)
        nw = 6
        kk = 2 * math.pi / p.rough_wl * rr.uniform(0.6, 1.4, nw)
        ang = rr.uniform(0, 2 * math.pi, nw)
        self._rk = np.stack([kk * np.cos(ang), kk * np.sin(ang)], 1)
        self._rph = rr.uniform(0, 2 * math.pi, nw)
        self._ramp = p.rough_amp / math.sqrt(nw / 2)

        # controller model: the mesh measures MODULE curvature, and only the electroded
        # La/ell of each module bends, so the controller's gain is coverage x G
        self.G_ctrl = p.G * p.coverage * p.moment_scale * p.strip_gain
        self.r_ctrl = 2 * p.soft_c * p.b * p.t_a * p.d ** 2 * p.eps / (p.h_layer ** 2 * p.EI) * p.moment_scale

        # state
        self.t = 0.0
        self.step = 0
        self.ctrl_every = max(1, round(1.0 / (p.control_rate * p.dt)))
        self.I = np.zeros(p.N)
        self.u_cmd = np.zeros(p.N)
        self.p_left = np.zeros(p.N)       # lagged Maxwell pressure per strip [Pa]
        self.p_right = np.zeros(p.N)
        self.VL = np.zeros(p.N); self.VR = np.zeros(p.N)
        self.VLa = np.zeros(p.N); self.VRa = np.zeros(p.N)     # actual strip voltages (driver-limited)
        self.V_prev = np.zeros(2 * p.N)
        self.energy = 0.0
        self.failed_L = np.zeros(p.N, bool); self.failed_R = np.zeros(p.N, bool)
        self.kd = np.zeros(p.N)
        self.k_seen = np.zeros(p.N)
        self.bias = 0.0
        self.peg_force = 0.0
        # model-mismatch knobs (the controller does not know about these)
        self.plant_gain = 1.0             # strip force relative to the model, e.g. 0.8 = films 12 % thicker
        self.plant_tau = None             # true viscoelastic lag [s]; None = same as the model
        self.log = {k: [] for k in ("t", "cx", "cy", "heading", "kd", "kappa", "kappa_strip",
                                    "VL", "VR", "roll_max", "lift_frac", "head_x", "head_y", "energy", "head_yaw")}
        self._next_log = 0.0
        self.snaps = []

    # ------------------------------------------------------------------ environment
    def floor_height(self, xy):
        """floor height and its gradient under each point (0 for a flat floor)"""
        if self.p.rough_amp <= 0:
            return np.zeros(len(xy)), np.zeros((len(xy), 2))
        arg = xy @ self._rk.T + self._rph                  # (n, nw)
        h = self._ramp * np.sin(arg).sum(1)
        g = self._ramp * np.cos(arg) @ self._rk             # (n, 2)
        return h, g

    # ------------------------------------------------------------------ geometry
    def centreline(self, x):
        return x[self.idx].mean(axis=(0, 1))                # (nx, 3), mean over k, j

    @staticmethod
    def tangent_angles(c):
        d = np.empty_like(c)
        d[1:-1] = c[2:] - c[:-2]; d[0] = c[1] - c[0]; d[-1] = c[-1] - c[-2]
        return np.unwrap(np.arctan2(d[:, 1], d[:, 0]))

    def measure(self, x):
        """centreline, tangent angles, module curvature, curvature inside each strip"""
        c = self.centreline(x)
        th = self.tangent_angles(c)
        k_mod = (th[self.mod_i0 + self.per_mod] - th[self.mod_i0]) / self.p.ell
        k_strip = (th[self.strip_e - 1] - th[self.strip_s + 1]) / (self.p.La - 2 * self.dx)
        return c, th, k_mod, k_strip

    def strip_stretch(self, x, face):
        s = x[face].mean(axis=0)
        seg = np.linalg.norm(np.diff(s, axis=0), axis=1)
        cum = np.concatenate([[0.0], np.cumsum(seg)])
        return (cum[self.strip_e] - cum[self.strip_s]) / self.p.La

    # ------------------------------------------------------------------ gait
    def gait(self, t):
        p = self.p
        k = 2 * math.pi / p.lam
        w = 2 * math.pi * p.freq
        ph = w * t - k * (np.arange(p.N) + 0.5) * p.ell
        Tr = p.ramp_cycles / p.freq
        s, ds = 1.0, 0.0
        if Tr > 0 and t < Tr:
            xx = t / Tr
            s, ds = xx * xx * (3 - 2 * xx), 6 * xx * (1 - xx) / Tr
        a = p.alpha * p.sinc * np.ones(p.N)
        if p.head_taper != 1.0:              # quieter head module (camera)
            a[0] *= p.head_taper; a[1] *= 0.5 * (1 + p.head_taper)
        return a * s * np.sin(ph) + self.bias + p.turn * s, a * (s * w * np.cos(ph) + ds * np.sin(ph)) + p.turn * ds

    # ------------------------------------------------------------------ hooks
    # The hierarchical controller (hrl/hier_controller.py) overrides these three; the
    # defaults reproduce the original single-layer controller exactly.
    def reference(self, t, dtc):
        """curvature reference and its rate for every module (default: serpenoid gait)"""
        return self.gait(t)

    def sense(self, x, k_mod):
        """curvature the controller sees (default: measured from the mesh, plus noise)"""
        noise = self.rng.normal(0, self.p.sensor_noise, self.p.N) if self.p.sensor_noise > 0 else 0.0
        return k_mod + noise

    def floor_at(self, xy):
        """forward friction and anisotropy under each bottom node (default: uniform floor)"""
        return self.p.mu_f, self.p.eta

    # ------------------------------------------------------------------ control
    def control(self, kd, kdd, k_meas, dtc):
        p = self.p
        e = kd - k_meas
        ks = kd + p.tau * kdd
        if p.feedback:
            ks = ks + p.Kp * e + self.I
        u = ks / (self.G_ctrl + self.r_ctrl * np.abs(ks))   # exact inverse of k = cGu/(1 - r|u|)
        umax = p.V_max ** 2
        us = np.clip(u, -umax, umax)
        if p.feedback:
            self.I += (p.Ki * e + p.Kaw * (us - u) * self.G_ctrl) * dtc
        return us

    # ------------------------------------------------------------------ SOFA hook
    def onAnimateBeginEvent(self, event):
        p = self.p
        dt = p.dt
        x = self.mo.position.array()
        v = self.mo.velocity.array()
        c, th, k_mod, k_strip = self.measure(x)

        # --- gait + control at 200 Hz
        if self.step % self.ctrl_every == 0:
            if self.static_u is not None:
                self.u_cmd = np.asarray(self.static_u, float) * np.ones(p.N)
            elif self.enable_gait:
                kd, kdd = self.reference(self.t, dt * self.ctrl_every)
                if p.head_stab:
                    kd = self.stabilise_head(c, kd, dt * self.ctrl_every)
                self.kd = kd
                self.k_seen = self.sense(x, k_mod)
                self.u_cmd = self.control(kd, kdd, self.k_seen, dt * self.ctrl_every)

        # --- allocation, true field, pull-in, lagged pressure
        VL = np.sqrt(np.maximum(self.u_cmd, 0.0))
        VR = np.sqrt(np.maximum(-self.u_cmd, 0.0))
        if self.film is None:
            lamL = self.strip_stretch(x, self.left_face)
            lamR = self.strip_stretch(x, self.right_face)
            fieldL, fieldR = np.sqrt(np.maximum(lamL, 0)), np.sqrt(np.maximum(lamR, 0))
        else:
            ff = self.film_kinematics(x)
            # true field E = V / h_current, h_current = h / (lam_x lam_z) (incompressible film)
            a_ = ff["lxz"]
            sL = np.bincount(self.fe_mod[self.fe_side == 0], a_[self.fe_side == 0], p.N) / \
                np.maximum(np.bincount(self.fe_mod[self.fe_side == 0], None, p.N), 1)
            sR = np.bincount(self.fe_mod[self.fe_side == 1], a_[self.fe_side == 1], p.N) / \
                np.maximum(np.bincount(self.fe_mod[self.fe_side == 1], None, p.N), 1)
            fieldL, fieldR = sL, sR
        VL, VR = self.driver(VL, VR, dt)
        self.failed_L |= VL * fieldL / p.h_layer > p.E_pullin_free
        self.failed_R |= VR * fieldR / p.h_layer > p.E_pullin_free
        if self.E_bd is not None:
            self.breakdown_check(VL * fieldL / p.h_layer, VR * fieldR / p.h_layer, dt)
        VL[self.failed_L] = 0.0; VR[self.failed_R] = 0.0
        self.VLa[self.failed_L] = 0.0; self.VRa[self.failed_R] = 0.0
        self.V_prev = np.concatenate([VL, VR])
        self.VL, self.VR = VL, VR
        if self.film is None:
            pL = p.eps * (VL / p.h_layer) ** 2 * np.maximum(lamL, 0) ** (2 * p.soft_c)
            pR = p.eps * (VR / p.h_layer) ** 2 * np.maximum(lamR, 0) ** (2 * p.soft_c)
        else:                  # the stretch factor is applied element by element below
            pL = p.eps * (VL / p.h_layer) ** 2
            pR = p.eps * (VR / p.h_layer) ** 2
        pL = pL * self.gain[:p.N]; pR = pR * self.gain[p.N:]
        a = 1.0 - math.exp(-dt / (self.plant_tau or p.tau))
        if p.creep_beta > 0:
            # slow creep of the film under a held voltage: a second, slower lag on top of the first
            ac = 1.0 - math.exp(-dt / p.creep_tau)
            self.p_slow_L += (pL - self.p_slow_L) * ac
            self.p_slow_R += (pR - self.p_slow_R) * ac
        self.p_left += (pL - self.p_left) * a
        self.p_right += (pR - self.p_right) * a
        pLe = self.p_left + p.creep_beta * self.p_slow_L
        pRe = self.p_right + p.creep_beta * self.p_slow_R

        # --- strips -> body.  A strip blocked by the body carries a compressive force
        #     N = p b t_a and pushes on the face it is bonded to like a compressed string:
        #     outward along the tangent at its two ends, and inward (toward the centre of
        #     curvature) along its length.  Node i gets N (t_{i-1/2} - t_{i+1/2}); the ends
        #     get the single outward term.  The loads sum to zero force and zero moment, as
        #     an internal actuator's must.  Tangents come from the smooth centreline, not from
        #     the face nodes, so the mesh cannot wrinkle at element scale.  N is raised by
        #     d/(W/2) because the face is at W/2 while the strip's centroid is at d.
        if self.film is not None:
            self.film_forces(ff, pLe, pRe)
        else:
            pres = np.where(self.a_side == 0, pLe[self.a_mod], pRe[self.a_mod])
            Nk = self.plant_gain * p.strip_gain * p.moment_scale * pres * p.b * p.t_a * p.d / (p.W / 2) / p.nz   # per node row
            th_mid = 0.5 * (th[:-1] + th[1:])                                     # segment i -> i+1
            tm = np.stack([np.cos(th_mid), np.sin(th_mid), np.zeros_like(th_mid)], 1)
            c_ = self.a_col
            t_before = tm[np.maximum(c_ - 1, 0)] * (~self.a_first)[:, None]
            t_after = tm[np.minimum(c_, p.nx - 2)] * (~self.a_last)[:, None]
            with self.act.forces.writeableArray() as fa:
                fa[:] = Nk[:, None] * (t_before - t_after)

        # --- ground: penalty normal + regularised anisotropic Coulomb friction
        if self.enable_ground:
            b = self.bottom
            z, vz = x[b, 2], v[b, 2]
            hf, gf = self.floor_height(x[b, :2])
            pen = np.maximum(hf - z, 0.0)
            vrel = vz - np.sum(gf * v[b, :2], 1)            # velocity into the local surface
            Fn = np.where(pen > 0, np.maximum(p.k_ground * pen - p.c_ground * vrel, 0.0), 0.0)
            ang = th[self.bottom_col]
            tang = np.stack([np.cos(ang), np.sin(ang)], 1)          # head -> tail
            nrm = np.stack([-tang[:, 1], tang[:, 0]], 1)
            vt = np.sum(v[b, :2] * tang, 1)
            vn = np.sum(v[b, :2] * nrm, 1)
            mu_f, eta = self.floor_at(x[b, :2])
            if p.friction_model == "bristle":
                # stick-slip belly scales (friction.py): true stiction, Coulomb sliding
                from friction import bristle
                if self.zb is None:
                    self.zb = np.zeros((len(b), 2))
                Fxy, self.zb, _ = bristle(self.zb, v[b, :2] * dt, tang, Fn, dt, mu_f, mu_f * p.mu_b_ratio,
                                          mu_f * eta, p.z0_bristle)
            else:
                mu_t = np.where(vt > 0, mu_f * p.mu_b_ratio, mu_f)       # vt > 0: sliding tail-first
                ft = -Fn * mu_t * np.tanh(vt / p.v_eps)
                fn = -Fn * mu_f * eta * np.tanh(vn / p.v_eps)
                Fxy = ft[:, None] * tang + fn[:, None] * nrm
            with self.gnd.forces.writeableArray() as ga:
                ga[:, :2] = Fxy - Fn[:, None] * gf                       # slope pushes sideways
                ga[:, 2] = Fn
                if p.tether_N > 0:
                    # tether drag on the tail column, opposing the tail's horizontal motion
                    vt_ = v[b[self.tail_b], :2].mean(0)
                    sp = np.linalg.norm(vt_)
                    ga[self.tail_b, :2] -= p.tether_N / len(self.tail_b) * vt_ / max(sp, p.v_eps)

        # --- pegs: penalty contact + Coulomb friction on the side faces
        if self.obs is not None and p.pegs:
            sn = self.side_nodes
            P, V_ = x[sn], v[sn]
            F = np.zeros((len(sn), 3))
            for (px, py, pr) in p.pegs:
                d = P[:, :2] - np.array([px, py])
                dist = np.linalg.norm(d, axis=1)
                pen_ = pr - dist
                hit = pen_ > 0
                if not np.any(hit):
                    continue
                nrm_ = d[hit] / np.maximum(dist[hit], 1e-9)[:, None]
                tan_ = np.stack([-nrm_[:, 1], nrm_[:, 0]], 1)
                vn_ = np.sum(V_[hit, :2] * nrm_, 1)
                vt2 = np.sum(V_[hit, :2] * tan_, 1)
                Fn_ = np.maximum(p.k_peg * pen_[hit] - 0.2 * p.c_ground * vn_, 0.0)
                Ft_ = -p.mu_peg * Fn_ * np.tanh(vt2 / p.v_eps)
                F[hit, :2] += Fn_[:, None] * nrm_ + Ft_[:, None] * tan_
            self.peg_force = float(np.linalg.norm(F[:, :2], axis=1).sum())
            with self.obs.forces.writeableArray() as oa:
                oa[:] = F

        # --- log
        if self.t >= self._next_log - 1e-12:
            self._next_log += self.log_every
            L = self.log
            L["t"].append(self.t); L["cx"].append(c[:, 0].mean()); L["cy"].append(c[:, 1].mean())
            hv = c[0] - c[-1]
            L["heading"].append(math.atan2(hv[1], hv[0]))
            L["head_x"].append(c[0, 0]); L["head_y"].append(c[0, 1])
            hh = c[0] - c[4]                                         # direction the head (camera) points
            L["head_yaw"].append(math.atan2(hh[1], -hh[0]))          # 0 = straight ahead (-x)
            L["kd"].append(self.kd.copy()); L["kappa"].append(k_mod.copy()); L["kappa_strip"].append(k_strip.copy())
            L["VL"].append(VL.copy()); L["VR"].append(VR.copy()); L["energy"].append(self.energy)
            bl, br = x[self.idx[0, 0, :]], x[self.idx[0, self.ny - 1, :]]
            w = br - bl
            roll = np.degrees(np.arctan2(w[:, 2], np.linalg.norm(w[:, :2], axis=1)))
            L["roll_max"].append(float(np.max(np.abs(roll))))
            L["lift_frac"].append(float(np.mean(x[self.bottom, 2] > 0.5e-3)))
            if len(L["t"]) % 50 == 1:                               # node snapshot every 0.5 s
                self.snaps.append((self.t, x.copy()))

        self.t += dt
        self.step += 1

    def stabilise_head(self, c, kd, dtc):
        """Keep the camera pointing along the course, like a real snake holds its head still.
        The IMU in the head gives its yaw; the course is the yaw low-passed over two gait
        cycles; the first module bends against the difference."""
        p = self.p
        hh = c[0] - c[4]
        yaw = math.atan2(hh[1], -hh[0])
        if self.course is None:
            self.course = yaw
        a = dtc / (2.0 / p.freq)
        d = math.atan2(math.sin(yaw - self.course), math.cos(yaw - self.course))
        self.course += a * d
        kd = kd.copy()
        kd[0] += p.head_stab * d
        if p.head_stab_d:                    # rate of the swing, low-passed at 5 Hz
            d_prev = getattr(self, "_d_prev", d)
            rate = math.atan2(math.sin(d - d_prev), math.cos(d - d_prev)) / dtc
            self._d_rate = getattr(self, "_d_rate", 0.0)
            self._d_rate += (rate - self._d_rate) * (1 - math.exp(-dtc * 2 * math.pi * 5.0))
            self._d_prev = d
            kd[0] += p.head_stab_d * self._d_rate
        return kd

    # ------------------------------------------------------------------ full model pieces
    def driver(self, VL, VR, dt):
        """Strip voltages the HV driver actually delivers, and the converter energy used.

        Ideal (default): the commanded voltage, instantly.  Otherwise each strip is a
        capacitor C with a leakage resistor R_leak, charged from the V_max rail through a
        switch that passes at most I_drive, and the converter can supply at most P_max."""
        p = self.p
        Vc = np.concatenate([VL, VR])
        R = p.R_leak
        if p.I_drive <= 0 and p.P_max <= 0:
            V = Vc
            self.energy += p.capacitance * p.V_max * np.sum(np.maximum(V - self.V_prev, 0.0))
            if R > 0:
                self.energy += p.V_max * np.sum(V / R) * dt
        else:
            V = np.concatenate([self.VLa, self.VRa])
            C = p.capacitance
            Ileak = V / R if R > 0 else 0.0
            I = C * (Vc - V) / dt + Ileak                   # current that would reach the command
            if p.I_drive > 0:
                I = np.clip(I, -p.I_drive, p.I_drive)
            Pc = p.V_max * np.sum(np.maximum(I, 0.0))
            if p.P_max > 0 and Pc > p.P_max:
                I = np.where(I > 0, I * p.P_max / Pc, I)
            V = np.clip(V + (I - Ileak) * dt / C, 0.0, p.V_max)
            self.energy += p.V_max * np.sum(np.maximum(I, 0.0)) * dt
        self.VLa, self.VRa = V[:p.N].copy(), V[p.N:].copy()
        return V[:p.N].copy(), V[p.N:].copy()

    def breakdown_check(self, EL, ER, dt):
        """Weibull strength (manufacturing flaws) + field-accelerated ageing.  A strip whose
        field passes its strength, or whose ageing clock fires, breaks down: it shorts (fails)
        or, with self-clearing electrodes, loses clear_loss of its active area."""
        p = self.p
        E = np.concatenate([EL, ER])
        haz = (np.maximum(E, 0.0) / p.E_rail) ** p.life_n / p.life_ref
        self.haz_acc += float(haz.sum()) * dt          # expected ageing breakdowns so far
        hit = (E > self.E_bd) | (self.rb.uniform(size=E.size) < haz * dt)
        hit &= ~np.concatenate([self.failed_L, self.failed_R])
        for i in np.where(hit)[0]:
            self.bd_events += 1
            if p.self_clearing:
                self.gain[i] *= 1.0 - p.clear_loss
                # the weak spot is burnt away; the next weakest flaw is stronger
                self.E_bd[i] = max(self.E_bd[i], E[i]) * (1.0 + 0.5 * self.rb.uniform())
                if self.gain[i] < 0.5:
                    (self.failed_L if i < p.N else self.failed_R)[i % p.N] = True
            else:
                (self.failed_L if i < p.N else self.failed_R)[i % p.N] = True

    def film_kinematics(self, x):
        """axis, length and stretch of every electroded film element"""
        P = x[self.fe]                                                   # (e, 8, 3)
        ax = P[:, [1, 2, 5, 6]].mean(1) - P[:, [0, 3, 4, 7]].mean(1)
        az = P[:, [4, 5, 6, 7]].mean(1) - P[:, [0, 1, 2, 3]].mean(1)
        lx = np.linalg.norm(ax, axis=1); lz = np.linalg.norm(az, axis=1)
        lam_x, lam_z = lx / self.dx, lz / self.fdz
        return dict(ex=ax / lx[:, None], ez=az / lz[:, None], lx=lx, lz=lz,
                    lam_x=lam_x, lam_z=lam_z, lxz=lam_x * lam_z)

    def film_forces(self, ff, pL, pR):
        """Maxwell stress inside each electroded film element.  At the true field the
        pressure is p0 (lam_x lam_z)^2 and acts on the current film thickness
        t_a / (lam_x lam_z); the element pushes its two x-faces apart with
        F_x = p t lz (and, biaxially, its two z-faces apart with F_z = p t lx).  Where two
        powered elements meet, their face forces cancel, so the net load is at the strip's
        ends and along its curvature: no lever arm is assumed, the film sits where it is."""
        p = self.p
        p0 = np.where(self.fe_side == 0, pL[self.fe_mod], pR[self.fe_mod])
        pe = self.plant_gain * p.strip_gain * p.moment_scale * p0 * ff["lxz"] ** 2
        t = p.t_a / ff["lxz"]
        Fx = pe * t * ff["lz"] / 4.0
        f = np.zeros((len(self.fe), 8, 3))
        fx = Fx[:, None] * ff["ex"]
        f[:, [1, 2, 5, 6]] += fx[:, None, :]
        f[:, [0, 3, 4, 7]] -= fx[:, None, :]
        if p.film_biaxial:
            fz = (pe * t * ff["lx"] / 4.0)[:, None] * ff["ez"]
            f[:, [4, 5, 6, 7]] += fz[:, None, :]
            f[:, [0, 1, 2, 3]] -= fz[:, None, :]
        out = np.zeros((self.n_act, 3))
        np.add.at(out, self.fe_slot.ravel(), f.reshape(-1, 3))
        with self.act.forces.writeableArray() as fa:
            fa[:] = out

    def results(self):
        out = {k: np.array(v) for k, v in self.log.items()}
        out["failed"] = int(self.failed_L.sum() + self.failed_R.sum())
        out["bd_events"] = int(self.bd_events)
        out["bd_expected_per_hour"] = self.haz_acc / max(self.t, 1e-9) * 3600.0
        out["snap_t"] = np.array([t for t, _ in self.snaps])
        out["snap_x"] = np.array([x for _, x in self.snaps])
        return out

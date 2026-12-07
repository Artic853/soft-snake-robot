"""
The same snake as the SOFA model, reduced to a rod (rodsim/README.md).

Everything comes from sofa_snake/params.py, so a preset means the same robot in all three
simulators:
  * section: the 16 x 4.5 mm body plus the two strip films (held in height), as a rod with
    the SAME sideways bending stiffness EI = Es H W^3/12 + 2 Ea b t_a d^2, vertical bending,
    torsion and stretch stiffness;
  * mass per node: silicone, films and every on-board part at its place;
  * actuation: inside each electroded strip the films' Maxwell stress gives a bending
    moment M = b t_a d eps V^2 / h^2 (x strip_gain), applied as a change of the rod's natural
    curvature kappa0 = M / EI over the electroded 80 % of each module;
  * controller: the SOFA controller's serpenoid reference, PI loop (same gains), anti-windup,
    actuator lag tau and current-limited driver, running at 200 Hz;
  * belly: anisotropic Coulomb friction mu_f forward, mu_b backward, eta mu_f sideways.

Conventions: the head is node 0 at x = 0, the body lies along +x, the snake crawls toward -x.
Module curvature = change of the tangent angle across the module / module length (as in SOFA).
"""
import os, sys, math
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SOFA_DIR = os.path.join(os.path.dirname(HERE), "sofa_snake")
if SOFA_DIR not in sys.path:
    sys.path.insert(0, SOFA_DIR)


def load_preset(name="reve", **changes):
    import dataclasses
    import importlib.util
    spec = importlib.util.spec_from_file_location("snake_params", os.path.join(SOFA_DIR, "params.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return dataclasses.replace(mod.PRESETS[name], **changes)


def gravity_vector(p):
    """gravity in the floor's frame: slope_deg > 0 = uphill toward -x (the direction of travel)"""
    th, ph = math.radians(p.slope_deg), math.radians(p.cross_slope_deg)
    return np.array([9.81 * math.sin(th) * math.cos(ph), -9.81 * math.sin(ph), -9.81 * math.cos(th) * math.cos(ph)])


class RodSnake:
    """rod properties of the snake described by a params.SnakeParams"""

    def __init__(self, p, n_el=60):
        self.p = p
        self.n_el = n_el
        self.L = p.L
        self.dl = p.L / n_el
        self.s_nodes = np.linspace(0.0, p.L, n_el + 1)
        self.s_el = 0.5 * (self.s_nodes[:-1] + self.s_nodes[1:])
        self.s_vor = self.s_nodes[1:-1]                       # interior nodes (bend/twist springs)
        W, H, ta = p.W, p.H, p.t_a
        film = p.laminate in ("film", "layered")
        # section stiffness: the strip films are part of the section
        self.EI_lat = p.EI if film else p.EI
        self.EI_vert = p.Es * W * H ** 3 / 12 + (2 * p.Ea * ta * H ** 3 / 12 if film else 0.0)
        G = p.Es / (2 * (1 + p.nu))
        beta = (1 / 3) * (1 - 0.63 * W / H)                   # torsion constant of a W x H rectangle
        self.GJ = G * beta * H * W ** 3
        self.EA = p.Es * W * H + (2 * p.Ea * H * ta if film else 0.0)
        self.GA = G * W * H
        self.area = W * H
        self.I_lat, self.I_vert = H * W ** 3 / 12, W * H ** 3 / 12
        # mass per unit length (body + films) and on-board parts placed along the body
        self.rho_l = p.rho * W * H + (2 * p.rho_film * H * ta if film else 0.0)
        m = np.full(n_el + 1, self.rho_l * self.dl)
        m[0] *= 0.5; m[-1] *= 0.5
        for it in p.payload:
            x0, x1, mass = it[0], it[1], it[2]
            sel = np.where((self.s_nodes >= x0 - 1e-9) & (self.s_nodes <= x1 + 1e-9))[0]
            if len(sel) == 0:
                sel = np.array([np.argmin(np.abs(self.s_nodes - 0.5 * (x0 + x1)))])
            m[sel] += mass / len(sel)
        self.node_mass = m
        self.total_mass = float(m.sum())
        # active moment per volt^2 (films held in height: full blocked force; plain films ~0.55,
        # the ratio the SOFA film model gives, tests/film_check.log)
        self.Mu = p.b * ta * p.d * p.eps / p.h_layer ** 2 * p.strip_gain * (1.0 if not p.film_biaxial or p.laminate != "film" else 0.55)
        # electroded intervals and which interior node (bend spring) belongs to which module
        margin = (p.ell - p.La) / 2
        self.elec = [(m_ * p.ell + margin, m_ * p.ell + margin + p.La) for m_ in range(p.N)]
        # each interior node stands for the rod from s - dl/2 to s + dl/2; it carries the strip
        # moment in proportion to how much of that stretch is electroded, so the active length
        # is exactly La per strip whatever the element count
        self.vor_module = np.full(len(self.s_vor), -1)
        self.vor_frac = np.zeros(len(self.s_vor))
        lo, hi = self.s_vor - self.dl / 2, self.s_vor + self.dl / 2
        for m_, (a, b) in enumerate(self.elec):
            ov = np.clip(np.minimum(hi, b) - np.maximum(lo, a), 0.0, None) / self.dl
            take = ov > self.vor_frac
            self.vor_module[take] = m_
            self.vor_frac[take] = ov[take]
        # under a rigid FR4 board bonded on top.  The board's plane stiffness locks the top
        # face, so the section bends sideways only by shearing the silicone under it (x25,
        # as SOFA's board truss), bends vertically about the top face instead of its centre
        # (W H^3/3 vs W H^3/12: x4), and the board resists twist about as much (x4).  Locking
        # only the sideways bending leaves a section 25 x stiffer one way than the other,
        # which buckles sideways-torsionally and stalls Py-DiSMech's Newton solve.
        self.rigid_factors = dict(lat=25.0, vert=4.0, twist=4.0)
        self.rigid_vor = np.zeros(len(self.s_vor), bool)
        for it in p.payload:
            if len(it) > 4 and it[4] == "rigid":
                self.rigid_vor |= (self.s_vor >= it[0]) & (self.s_vor <= it[1])
        # module boundaries for the curvature measurement
        self.mod_edges = [(m_ * p.ell, (m_ + 1) * p.ell) for m_ in range(p.N)]

    def module_curvature(self, pos):
        """pos: (n_nodes, 3) -> curvature of each module [1/m] from the tangent angles"""
        d = np.diff(pos[:, :2], axis=0)
        th = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))         # element tangent angles
        s = self.s_el
        out = np.empty(self.p.N)
        for m_, (a, b) in enumerate(self.mod_edges):
            ta = np.interp(a, s, th); tb = np.interp(b, s, th)
            out[m_] = (tb - ta) / (b - a)
        return out

    def summary(self):
        return (f"rod: {self.n_el} elements, EI sideways {self.EI_lat:.3e}, vertical {self.EI_vert:.3e}, "
                f"GJ {self.GJ:.3e} N m^2, EA {self.EA:.2f} N, mass {self.total_mass*1e3:.1f} g, "
                f"strip moment {self.Mu*self.p.V_max**2*1e3:.2f} mN m at {self.p.V_max:.0f} V")


# the floor both rod models stand on: Py-DiSMech's smooth log-barrier contact, which starts
# pushing 2 mm before the belly touches (PyElastica uses the same formula, elastica_snake.py)
FLOOR_STIFFNESS = 500.0      # [N/m]
FLOOR_DELTA = 2e-3           # [m]


def floor_force(dist, stiffness=FLOOR_STIFFNESS, delta=FLOOR_DELTA):
    """Py-DiSMech's floor contact force at height dist above the belly's contact height,
    and its derivative d force / d dist"""
    K1 = 15.0 / delta
    v = np.exp(-K1 * np.minimum(dist, 50 * delta))
    f = 2 * v * np.log(v + 1) / (K1 * (v + 1)) * stiffness
    dfdv = 2 * stiffness / K1 * (np.log(v + 1) / (v + 1) ** 2 + v / (v + 1) ** 2)
    on = dist <= delta
    return np.where(on, f, 0.0), np.where(on, -K1 * v * dfdv, 0.0)


class Controller:
    """the SOFA controller (snake_controller.SnakeController) without the FEM: serpenoid
    reference, head hold, PI with anti-windup, and the same strip electrics as SOFA's full
    model: the HV driver (each strip a capacitor with a leakage resistor, charged through a
    current-limited switch from a power-limited converter), pull-in failure, dielectric
    breakdown (Weibull flaws + field-accelerated ageing, self-clearing electrodes), the
    actuator lag and the slow creep of the film"""

    def __init__(self, p, rod: RodSnake):
        self.p, self.rod = p, rod
        self.G_ctrl = p.G * p.coverage * p.moment_scale * p.strip_gain
        self.I = np.zeros(p.N)
        self.u = np.zeros(p.N)
        self.u_lag = np.zeros(p.N)                # lagged V^2 (left positive)
        self.V = np.zeros(2 * p.N)                # strip voltages (driver state)
        self.energy = 0.0
        self.dtc = 1.0 / p.control_rate
        self.t_next = 0.0
        self.course = None
        self.log = {"t": [], "kd": [], "k": [], "u": [], "yaw": []}
        self.d_prev, self.d_rate = None, 0.0
        # strip electrics, as SOFA (snake_controller.driver / breakdown_check)
        self.gain = np.ones(2 * p.N)              # active area left after self-clearing events
        self.failed = np.zeros(2 * p.N, bool)
        self.bd_events = 0
        self.u_slow = np.zeros(p.N)               # creep state
        self.E_bd = None
        if getattr(p, "breakdown", False):
            rb = np.random.default_rng(p.bd_seed)
            area = p.n_layers * p.La * p.b
            scale = p.E_bd0 * (area / 1e-4) ** (-1.0 / p.weibull_m)
            self.E_bd = scale * (-np.log(rb.uniform(size=2 * p.N))) ** (1.0 / p.weibull_m)
            self.rb = rb

    def reference(self, t):
        p = self.p
        k = 2 * math.pi / p.lam
        w = 2 * math.pi * p.freq
        ph = w * t - k * (np.arange(p.N) + 0.5) * p.ell
        Tr = p.ramp_cycles / p.freq
        s, ds = 1.0, 0.0
        if Tr > 0 and t < Tr:
            x = t / Tr
            s, ds = x * x * (3 - 2 * x), 6 * x * (1 - x) / Tr
        a = p.alpha * p.sinc * np.ones(p.N)
        if p.head_taper != 1.0:              # quieter head module (camera), as in SOFA
            a[0] *= p.head_taper; a[1] *= 0.5 * (1 + p.head_taper)
        return (a * s * np.sin(ph) + p.turn * s,
                a * (s * w * np.cos(ph) + ds * np.sin(ph)) + p.turn * ds)

    def update(self, t, k_meas, pos=None):
        """call every step; runs the 200 Hz loop when due; returns the active moment per module"""
        p = self.p
        if t >= self.t_next - 1e-12:
            self.t_next += self.dtc
            kd, kdd = self.reference(t)
            yaw = float("nan")
            if pos is not None:
                # head (camera) direction from the nose to the point 20 mm behind it, as in
                # SOFA (node 4 of its 5 mm grid), whatever the rod's element length
                j = max(1, int(round(0.020 / self.rod.dl)))
                hh = pos[0] - pos[min(j, len(pos) - 1)]
                yaw = math.atan2(hh[1], -hh[0])
            if p.head_stab and pos is not None:
                if self.course is None:
                    self.course = yaw
                dd = math.atan2(math.sin(yaw - self.course), math.cos(yaw - self.course))
                self.course += self.dtc / (2.0 / p.freq) * dd
                kd = kd.copy(); kd[0] += p.head_stab * dd
                if p.head_stab_d:                # rate term, low-passed at 5 Hz (as in SOFA)
                    if self.d_prev is None:
                        self.d_prev = dd
                    rate = math.atan2(math.sin(dd - self.d_prev), math.cos(dd - self.d_prev)) / self.dtc
                    self.d_rate += (rate - self.d_rate) * (1 - math.exp(-self.dtc * 2 * math.pi * 5.0))
                    self.d_prev = dd
                    kd[0] += p.head_stab_d * self.d_rate
            e = kd - k_meas
            ks = kd + p.tau * kdd + p.Kp * e + self.I
            u = ks / self.G_ctrl
            umax = p.V_max ** 2
            us = np.clip(u, -umax, umax)
            self.I += (p.Ki * e + p.Kaw * (us - u) * self.G_ctrl) * self.dtc
            Vc = np.concatenate([np.sqrt(np.maximum(us, 0)), np.sqrt(np.maximum(-us, 0))])
            self.V = self.driver(Vc, self.dtc)
            # field in each strip: V / h, raised by the film's stretch on the convex side
            km = np.asarray(k_meas, float)
            lam = np.concatenate([1.0 + km * p.d, 1.0 - km * p.d])
            E = self.V * np.maximum(lam, 0.0) / p.h_layer
            self.failed |= E > p.E_pullin_free
            if self.E_bd is not None:
                self.breakdown_check(E, self.dtc)
            self.V[self.failed] = 0.0
            V2 = self.gain * self.V ** 2
            self.u = V2[:p.N] - V2[p.N:]
            a = 1.0 - math.exp(-self.dtc / p.tau)
            self.u_lag += (self.u - self.u_lag) * a
            if p.creep_beta > 0:          # slow creep under a held voltage, a second slower lag
                self.u_slow += (self.u - self.u_slow) * (1.0 - math.exp(-self.dtc / p.creep_tau))
            L = self.log
            L["t"].append(t); L["kd"].append(kd.copy()); L["k"].append(np.array(k_meas, float)); L["u"].append(self.u.copy())
            L["yaw"].append(yaw)
        # true field: the active film sits on the convex side and is stretched by 1 + kappa d,
        # so at a given voltage it pushes harder by (1 + kappa d)^2 (SOFA: per film element)
        ue = self.u_lag + p.creep_beta * self.u_slow
        lam = 1.0 + np.sign(ue) * np.asarray(k_meas, float) * p.d
        return self.rod.Mu * ue * np.clip(lam, 0.7, 1.3) ** 2

    def driver(self, Vc, dt):
        """strip voltages the HV driver delivers, and the converter energy (SOFA's driver)"""
        p = self.p
        R = p.R_leak
        if p.I_drive <= 0 and p.P_max <= 0:
            V = Vc
            self.energy += p.capacitance * p.V_max * np.sum(np.maximum(V - self.V, 0.0))
            if R > 0:
                self.energy += p.V_max * np.sum(V / R) * dt
            return V.copy()
        V = self.V.copy()
        C = p.capacitance
        Ileak = V / R if R > 0 else 0.0
        I = C * (Vc - V) / dt + Ileak
        if p.I_drive > 0:
            I = np.clip(I, -p.I_drive, p.I_drive)
        Pc = p.V_max * np.sum(np.maximum(I, 0.0))
        if p.P_max > 0 and Pc > p.P_max:
            I = np.where(I > 0, I * p.P_max / Pc, I)
        V = np.clip(V + (I - Ileak) * dt / C, 0.0, p.V_max)
        self.energy += p.V_max * np.sum(np.maximum(I, 0.0)) * dt
        return V

    def breakdown_check(self, E, dt):
        """Weibull strength + field-accelerated ageing; self-clearing electrodes lose
        clear_loss of their area per event and fail below half (SOFA's breakdown_check)"""
        p = self.p
        haz = (np.maximum(E, 0.0) / p.E_rail) ** p.life_n / p.life_ref
        hit = (E > self.E_bd) | (self.rb.uniform(size=E.size) < haz * dt)
        hit &= ~self.failed
        for i in np.where(hit)[0]:
            self.bd_events += 1
            if p.self_clearing:
                self.gain[i] *= 1.0 - p.clear_loss
                self.E_bd[i] = max(self.E_bd[i], E[i]) * (1.0 + 0.5 * self.rb.uniform())
                if self.gain[i] < 0.5:
                    self.failed[i] = True
            else:
                self.failed[i] = True

    def natural_curvature(self, M_mod):
        """kappa0 at each interior node: M / EI inside the electrodes, 0 elsewhere"""
        k0 = np.zeros(len(self.rod.s_vor))
        on = self.rod.vor_module >= 0
        k0[on] = M_mod[self.rod.vor_module[on]] / self.rod.EI_lat * self.rod.vor_frac[on]
        return k0


def results(name, sim, p, rod, ctrl, t, head, cent, wall, extra=None):
    """common result record (same fields as the SOFA runs)"""
    t = np.asarray(t); cent = np.asarray(cent)
    f = p.freq
    sel = t >= 1.0 / f
    v = float(-(cent[-1, 0] - cent[sel][0, 0]) / (t[-1] - t[sel][0])) if sel.sum() > 2 else float("nan")
    kd = np.array(ctrl.log["kd"]); k = np.array(ctrl.log["k"]); tl = np.array(ctrl.log["t"])
    st = tl >= 1.0 / f
    amp = float(np.sqrt(2) * np.sqrt(np.mean(k[st] ** 2))) if st.any() else float("nan")
    # camera swing about the slowly drifting course, as SOFA (design/full_runs.py), and the
    # turn rate of that course (steering)
    yaw = np.asarray(ctrl.log["yaw"], float)
    sway, turn_rate = float("nan"), float("nan")
    ok = st & np.isfinite(yaw)
    if ok.sum() > 3:
        y = np.unwrap(yaw[ok]); fit = np.polyfit(tl[ok], y, 1)
        ys = y - np.polyval(fit, tl[ok])
        sway, turn_rate = float(np.degrees(0.5 * (ys.max() - ys.min()))), float(fit[0])
    path = np.sum(np.linalg.norm(np.diff(cent[sel][:, :2], axis=0), axis=1)) if sel.sum() > 2 else float("nan")
    path_speed = path / (t[-1] - t[sel][0]) if sel.sum() > 2 else float("nan")
    out = dict(name=name, sim=sim, T=float(t[-1]), dx_mm=float(cent[0, 0] - cent[-1, 0]) * 1e3,
               speed_mm_s=v * 1e3, amp=amp, cmd=p.alpha * p.sinc, mass_g=rod.total_mass * 1e3,
               power_mW=ctrl.energy / t[-1] * 1e3, wall_s=wall, head_sway_deg=sway,
               turn_rate_deg_s=float(np.degrees(turn_rate)), path_speed_mm_s=path_speed * 1e3,
               turn_radius_mm=float(path_speed / abs(turn_rate) * 1e3) if turn_rate == turn_rate and abs(turn_rate) > 1e-4 else float("inf"),
               failed=int(ctrl.failed.sum()), bd_events=int(ctrl.bd_events))
    out.update(extra or {})
    return out

"""
The soft snake robot, simulated from first principles (THEORY.md has every equation).

    python snake_from_zero/snake2d.py [T] [N]        e.g.  python snake_from_zero/snake2d.py 12 48

Everything is written out here with numpy only: no simulation library.  The body is a
chain of N rigid links of length 2l joined by elastic joints, so it bends but can never
stretch: the centre line is always exactly L = 600 mm long (THEORY.md, section 1).

Equation numbers (E1) ... refer to THEORY.md.
"""
import os, sys, json, math, time
from dataclasses import dataclass, field
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")
EPS0 = 8.854e-12       # vacuum permittivity [F/m]
G = 9.81               # gravity [m/s^2]


@dataclass
class Params:
    # ---- body (Rev E) -------------------------------------------------------------
    L: float = 0.600            # body length [m]
    W: float = 0.0045           # body width [m] (sideways)
    H: float = 0.016            # body height [m]
    n_mod: int = 12             # modules
    La: float = 0.040           # electroded length of each 50 mm module [m]
    rho: float = 1100.0         # silicone density [kg/m^3]
    Es: float = 50e3            # body silicone modulus [Pa]
    rk: float = 0.024           # silicone damping (Kelvin-Voigt) time constant [s]
    # ---- strips (dielectric elastomer, one per side face per module) --------------
    Ea: float = 500e3           # film modulus [Pa]
    eps_r: float = 3.0          # film relative permittivity
    h: float = 10e-6            # one film layer [m]
    n_layers: int = 60          # layers per strip
    V_max: float = 450.0        # strip voltage limit [V]
    tau: float = 0.080          # strip lag [s]
    creep_beta: float = 0.10    # slow creep: extra force fraction
    creep_tau: float = 10.0     # creep time constant [s]
    strip_scale: float = 1.0    # real strip force / modelled (0.8 = strips 20 % weaker than designed)
    # ---- electronics --------------------------------------------------------------
    I_drive: float = 0.2e-3     # current limit of each strip switch [A]
    P_max: float = 0.5          # HV converter power limit [W]
    rho_leak: float = 1e12      # film volume resistivity [ohm m]
    payload: tuple = (          # (from s, to s, mass kg, name); s measured from the head
        (0.000, 0.040, 0.0050, "camera + IMU + MCU/radio"),
        (0.040, 0.090, 0.0045, "HV converter"),
        (0.540, 0.600, 0.0055, "LiPo 200 mAh"),
        *((0.010 + 0.05 * m, 0.040 + 0.05 * m, 0.00035, f"switch board {m + 1}") for m in range(12)),
        (0.000, 0.600, 0.0012, "3-wire bus"),
    )
    # ---- belly friction (stick-slip "bristle" law) -------------------------------
    mu_f: float = 0.01          # sliding forward (head first)
    mu_b: float = 0.05          # sliding backward
    mu_n: float = 0.15          # sliding sideways
    z0: float = 0.5e-3          # scale deflection before slip [m]
    zeta: float = 1.0           # bristle damping ratio
    friction_on: bool = True    # False: the body floats (used by the momentum and energy checks)
    # ---- gait and control -----------------------------------------------------------
    alpha: float = 12.0         # curvature amplitude command [1/m]
    lam: float = 0.600          # wavelength [m]
    freq: float = 0.30          # gait frequency [Hz]
    ramp_cycles: float = 1.0    # smooth start
    Kp: float = 4.03            # PI gains on module curvature
    Ki: float = 50.6
    Kaw: float = 62.8           # anti-windup
    ctrl_rate: float = 200.0    # [Hz]
    head_P: float = -4.0        # head hold: curvature per rad of camera swing
    head_D: float = -1.0        #            per rad/s of swing rate
    turn: float = 0.0           # steering: curvature added to every module [1/m]
    # ---- numerics -----------------------------------------------------------------------
    N: int = 48                 # links
    dt: float = 0.5e-3          # time step [s]

    # derived (E12, E16-E17, E19)
    @property
    def t_a(self): return self.n_layers * self.h                       # film thickness per side
    @property
    def d(self): return self.W / 2 + self.t_a / 2                     # lever arm of a film
    @property
    def EI(self): return self.Es * self.H * self.W ** 3 / 12 + 2 * self.Ea * self.H * self.t_a * self.d ** 2
    @property
    def ell(self): return self.L / self.n_mod
    @property
    def C_strip(self): return EPS0 * self.eps_r * self.n_layers * self.La * self.H / self.h
    @property
    def R_leak(self): return self.rho_leak * self.h / (self.La * self.H) / self.n_layers
    @property
    def Mcoef(self): return self.strip_scale * EPS0 * self.eps_r * self.H * self.t_a * self.d / self.h ** 2   # M = Mcoef V^2


class Snake2D:
    def __init__(self, p: Params):
        self.p = p
        N = p.N
        self.l = l = p.L / N / 2                         # half link length (E1)
        s_c = (np.arange(N) + 0.5) * 2 * l              # link centres, distance from head
        # ---- masses (E8): silicone + two films along the whole body + payload -----------
        lin = p.rho * p.W * p.H + 2 * p.rho * p.H * p.t_a
        m = np.full(N, lin * 2 * l)
        for a, b, mass, _ in p.payload:
            ov = np.clip(np.minimum(s_c + l, b) - np.maximum(s_c - l, a), 0, None)
            m += mass * ov / (b - a)
        self.m = m
        self.Jz = m * ((2 * l) ** 2 + p.W ** 2) / 12            # link inertia about vertical
        # ---- kinematic matrix A (E4) ------------------------------------------------------
        A = np.zeros((N, N))
        for i in range(1, N):
            A[i, 0] = 1.0
            A[i, 1:i] = 2.0
            A[i, i] = 1.0
        self.A = A
        # ---- joint difference matrix D (E11) and stiffness (E13-E14) -----------------------
        D = np.zeros((N - 1, N))
        D[np.arange(N - 1), np.arange(N - 1)] = 1.0
        D[np.arange(N - 1), np.arange(1, N)] = -1.0
        self.D = D
        self.k = p.EI / (2 * l)
        K = np.zeros((N + 2, N + 2))
        K[:N, :N] = self.k * D.T @ D
        self.K = K
        # ---- where the strips are (E18): weight of each module's electrode on each joint ----
        s_j = (np.arange(N - 1) + 1) * 2 * l                     # joint positions
        Wj = np.zeros((N - 1, p.n_mod))
        for mo in range(p.n_mod):
            a = mo * p.ell + (p.ell - p.La) / 2; b = a + p.La
            Wj[:, mo] = np.clip(np.minimum(s_j + l, b) - np.maximum(s_j - l, a), 0, None) / (2 * l)
        self.Wj = Wj
        # module curvature measurement (E26): first and last link of each module
        per = N / p.n_mod
        self.mod_first = np.array([int(round(mo * per)) for mo in range(p.n_mod)])
        self.mod_last = np.array([int(round((mo + 1) * per)) - 1 for mo in range(p.n_mod)])
        self.mod_span = (self.mod_last - self.mod_first) * 2 * l
        # head heading: from the nose to 20 mm behind it (as the IMU-based head hold)
        self.head_link = max(0, int(round(0.010 / (2 * l))) - 1)
        # ---- state ----------------------------------------------------------------------------
        self.q = np.zeros(N + 2)                                # [theta_1..theta_N, x_1, y_1] (E2)
        self.v = np.zeros(N + 2)
        self.z = np.zeros((N, 2))                               # bristle deflections (t, n) (E23)
        self.V = np.zeros(2 * p.n_mod)                          # strip voltages [right..., left...]
        self.s = np.zeros(2 * p.n_mod)                          # lagged V^2 (E21)
        self.s_slow = np.zeros(2 * p.n_mod)                     # creep state
        self.I = np.zeros(p.n_mod)                              # PI integrals
        self.energy = 0.0
        self.course = None; self.dprev = None; self.drate = 0.0
        self.t = 0.0
        self.u = np.zeros(p.n_mod)
        # controller plant gain (E28): module curvature per V^2 on one side
        self.Gc = p.Mcoef / p.strip_scale / p.EI * (p.La / p.ell)   # the controller assumes the design strength

    # ----------------------------------------------------------------- kinematics (E3-E7)
    def positions(self, q=None):
        q = self.q if q is None else q
        N, l = self.p.N, self.l
        th = q[:N]
        X = q[N] - l * self.A @ np.cos(th)
        Y = q[N + 1] - l * self.A @ np.sin(th)
        return X, Y

    def jacobians(self, th):
        N, l = self.p.N, self.l
        Jx = np.zeros((N, N + 2)); Jy = np.zeros((N, N + 2))
        Jx[:, :N] = l * self.A * np.sin(th)[None, :]
        Jy[:, :N] = -l * self.A * np.cos(th)[None, :]
        Jx[:, N] = 1.0; Jy[:, N + 1] = 1.0
        return Jx, Jy

    def outline(self, q=None):
        """the joints and both ends: N + 1 points along the centre line"""
        q = self.q if q is None else q
        N, l = self.p.N, self.l
        th = q[:N]; X, Y = self.positions(q)
        px = np.concatenate([[X[0] + l * np.cos(th[0])], X - l * np.cos(th)])
        py = np.concatenate([[Y[0] + l * np.sin(th[0])], Y - l * np.sin(th)])
        return px, py

    def curvatures(self):
        return self.D @ self.q[:self.p.N] / (2 * self.l)        # (E11)

    def module_curvature(self):
        th = self.q[:self.p.N]
        return (th[self.mod_first] - th[self.mod_last]) / self.mod_span   # (E26)

    # ------------------------------------------------------------------ controller (E25-E31)
    def reference(self, t):
        p = self.p
        k = 2 * math.pi / p.lam; w = 2 * math.pi * p.freq
        x = math.pi * p.ell / p.lam; sinc = math.sin(x) / x
        s_mod = (np.arange(p.n_mod) + 0.5) * p.ell
        ph = w * t - k * s_mod
        Tr = p.ramp_cycles / p.freq
        r, dr = 1.0, 0.0
        if t < Tr:
            xx = t / Tr; r, dr = xx * xx * (3 - 2 * xx), 6 * xx * (1 - xx) / Tr
        a = p.alpha * sinc
        kref = a * r * np.sin(ph) + p.turn * r
        kdot = a * (r * w * np.cos(ph) + dr * np.sin(ph)) + p.turn * dr
        return kref, kdot

    def control(self, dtc):
        p = self.p
        kref, kdot = self.reference(self.t)
        if p.head_P or p.head_D:                                 # head hold (E30)
            th = self.q[:p.N]
            yaw = th[self.head_link]
            if self.course is None:
                self.course = yaw
            dev = math.atan2(math.sin(yaw - self.course), math.cos(yaw - self.course))
            self.course += dtc / (2.0 / p.freq) * dev
            if self.dprev is None:
                self.dprev = dev
            rate = (dev - self.dprev) / dtc; self.dprev = dev
            self.drate += (rate - self.drate) * (1 - math.exp(-dtc * 2 * math.pi * 5.0))
            kref = kref.copy(); kref[0] += p.head_P * dev + p.head_D * self.drate
        kmeas = self.module_curvature()
        e = kref - kmeas
        kcmd = kref + p.tau * kdot + p.Kp * e + self.I               # (E27)
        u = kcmd / self.Gc                                          # (E28)
        us = np.clip(u, -p.V_max ** 2, p.V_max ** 2)
        self.I += (p.Ki * e + p.Kaw * (us - u) * self.Gc) * dtc     # (E29)
        self.u = us
        # u > 0: charge the right strip (it lengthens the right side: the body bends left)
        Vc = np.concatenate([np.sqrt(np.maximum(us, 0)), np.sqrt(np.maximum(-us, 0))])
        self.driver(Vc, dtc)
        a = 1 - math.exp(-dtc / p.tau)                              # (E21)
        self.s += (self.V ** 2 - self.s) * a
        self.s_slow += (self.V ** 2 - self.s_slow) * (1 - math.exp(-dtc / p.creep_tau))

    def driver(self, Vc, dt):                                          # (E19-E20)
        p = self.p
        C, R = p.C_strip, p.R_leak
        Ileak = self.V / R
        I = np.clip(C * (Vc - self.V) / dt + Ileak, -p.I_drive, p.I_drive)
        Pc = p.V_max * np.sum(np.maximum(I, 0))
        if Pc > p.P_max:
            I = np.where(I > 0, I * p.P_max / Pc, I)
        self.V = np.clip(self.V + (I - Ileak) * dt / C, 0, p.V_max)
        self.energy += p.V_max * np.sum(np.maximum(I, 0)) * dt

    # ----------------------------------------------------------------- forces (E14-E24)
    def strip_torques(self):
        """net strip moment on every joint, positive = bends left (E16-E18)"""
        p = self.p
        kj = self.curvatures()
        se = self.s + p.creep_beta * self.s_slow                   # lagged V^2 with creep
        sR, sL = se[:p.n_mod], se[p.n_mod:]
        kmod = self.Wj.T @ kj / np.maximum(self.Wj.sum(0), 1e-12)   # curvature under each electrode
        lamR = np.clip(1 + kmod * p.d, 0.7, 1.3); lamL = np.clip(1 - kmod * p.d, 0.7, 1.3)
        Mmod = p.Mcoef * (sR * lamR ** 2 - sL * lamL ** 2)
        return self.Wj @ Mmod

    def friction(self, th, vx, vy):
        """bristle stick-slip friction at each link centre (E22-E24)"""
        p = self.p; dt = p.dt
        if not p.friction_on:
            return np.zeros_like(vx), np.zeros_like(vy)
        c, s = np.cos(th), np.sin(th)
        vt = vx * c + vy * s; vn = -vx * s + vy * c
        Nn = self.m * G
        z = self.z + np.stack([vt, vn], 1) * dt
        cap_t = np.where(z[:, 0] > 0, p.mu_f, p.mu_b) * p.z0
        cap_n = p.mu_n * p.z0
        stick_t = np.abs(z[:, 0]) <= cap_t; stick_n = np.abs(z[:, 1]) <= cap_n
        z[:, 0] = np.clip(z[:, 0], -cap_t, cap_t); z[:, 1] = np.clip(z[:, 1], -cap_n, cap_n)
        self.z = z
        kb = Nn / p.z0; cb = 2 * p.zeta * Nn / np.sqrt(G * p.z0)
        Ft = -kb * z[:, 0] - cb * vt * stick_t
        Fn = -kb * z[:, 1] - cb * vn * stick_n
        return Ft * c - Fn * s, Ft * s + Fn * c

    # ----------------------------------------------------------------- one time step (E32)
    def step(self):
        p = self.p; N = p.N; dt = p.dt
        q, v = self.q, self.v
        th, thd = q[:N], v[:N]
        Jx, Jy = self.jacobians(th)
        # mass matrix (E9)
        M = (Jx.T * self.m) @ Jx + (Jy.T * self.m) @ Jy
        M[np.arange(N), np.arange(N)] += self.Jz
        # velocity-product terms (E7, E10)
        ax = self.l * self.A @ (np.cos(th) * thd ** 2)
        ay = self.l * self.A @ (np.sin(th) * thd ** 2)
        Qc = -(Jx.T @ (self.m * ax) + Jy.T @ (self.m * ay))
        # friction (E24) and strips (E18)
        vx, vy = Jx @ v, Jy @ v
        Fx, Fy = self.friction(th, vx, vy)
        Qf = Jx.T @ Fx + Jy.T @ Fy
        Qs = np.zeros(N + 2); Qs[:N] = self.D.T @ self.strip_torques()
        # implicit Euler for the elastic and damping forces (E32)
        K = self.K
        Amat = M + dt * p.rk * K + dt * dt * K
        b = M @ v + dt * (Qc + Qf + Qs - K @ q)
        v_new = np.linalg.solve(Amat, b)
        # momentum correction (E32b): x_1, y_1 are cyclic, so the total momentum may change only
        # by the floor force.  Shift the translation speed so that this holds exactly.
        P_target = np.array([np.sum(self.m * vx) + dt * Fx.sum(), np.sum(self.m * vy) + dt * Fy.sum()])
        th_new = th + dt * v_new[:N]
        Jx1, Jy1 = self.jacobians(th_new)
        P_new = np.array([np.sum(self.m * (Jx1 @ v_new)), np.sum(self.m * (Jy1 @ v_new))])
        v_new[N:] += (P_target - P_new) / self.m.sum()
        self.v = v_new
        self.q = q + dt * v_new
        self.t += dt

    # ----------------------------------------------------------------- energies (checks)
    def kinetic(self):
        Jx, Jy = self.jacobians(self.q[:self.p.N])
        vx, vy = Jx @ self.v, Jy @ self.v
        return 0.5 * np.sum(self.m * (vx ** 2 + vy ** 2)) + 0.5 * np.sum(self.Jz * self.v[:self.p.N] ** 2)

    def elastic(self):
        return 0.5 * self.q @ self.K @ self.q

    def centroid(self):
        X, Y = self.positions()
        return np.array([np.sum(self.m * X), np.sum(self.m * Y)]) / self.m.sum()


# Body 2: the stronger strips (500 V instead of 450 V, 75 film layers instead of 60, a 1 W
# converter instead of 0.5 W).  Same silicone body, same 600 mm length, same payload.
# The stronger strips let the gait run at 0.40 Hz instead of 0.30 Hz (THEORY.md, section 9).
PRESETS = {
    "reve":       {},
    "body2_030":  dict(V_max=500.0, n_layers=75, P_max=1.0),
    "body2":      dict(V_max=500.0, n_layers=75, P_max=1.0, freq=0.40),
}


def run(T=12.0, tag="reve", save=True, verbose=True, **changes):
    p = Params(**changes)
    sn = Snake2D(p)
    dtc = 1.0 / p.ctrl_rate
    every = int(round(dtc / p.dt))
    rec = {"t": [], "c": [], "head": [], "out": [], "kmod": [], "kref": [], "u": []}
    steps = int(round(T / p.dt))
    t0 = time.time()
    for n in range(steps):
        if n % every == 0:
            sn.control(dtc)
            if n % (every * 4) == 0:                      # 50 Hz record
                rec["t"].append(sn.t); rec["c"].append(sn.centroid())
                rec["head"].append(float(sn.q[sn.head_link]))
                rec["kmod"].append(sn.module_curvature()); rec["kref"].append(sn.reference(sn.t)[0])
                rec["u"].append(sn.u.copy())
                if n % (every * 10) == 0:
                    rec["out"].append(np.stack(sn.outline()))
        sn.step()
    wall = time.time() - t0
    t = np.array(rec["t"]); c = np.array(rec["c"])
    sel = t >= 1.0 / p.freq
    v = float((c[-1, 0] - c[sel][0, 0]) / (t[-1] - t[sel][0]))
    path = np.sum(np.linalg.norm(np.diff(c[sel], axis=0), axis=1)) / (t[-1] - t[sel][0])
    hd = np.unwrap(np.array(rec["head"]))[sel]; ts = t[sel]
    fit = np.polyfit(ts, hd, 1); sway = float(np.degrees(0.5 * np.ptp(hd - np.polyval(fit, ts))))
    km = np.array(rec["kmod"])[sel]
    px, py = sn.outline()
    length = float(np.sum(np.hypot(np.diff(px), np.diff(py))))
    res = dict(name=tag, T=T, N=p.N, dt=p.dt, speed_mm_s=v * 1e3, path_speed_mm_s=path * 1e3,
               amp=float(np.abs(km).max()), cmd=p.alpha * math.sin(math.pi * p.ell / p.lam) / (math.pi * p.ell / p.lam),
               head_sway_deg=sway, turn_rate_deg_s=float(np.degrees(fit[0])), power_mW=sn.energy / T * 1e3,
               mass_g=float(sn.m.sum() * 1e3), body_length_mm=length * 1e3, wall_s=wall)
    if save:
        os.makedirs(OUT, exist_ok=True)
        json.dump(res, open(os.path.join(OUT, f"{tag}.json"), "w"), indent=1)
        np.savez_compressed(os.path.join(OUT, f"{tag}.npz"), t=t, c=c, head=np.array(rec["head"]),
                            out=np.array(rec["out"]), kmod=np.array(rec["kmod"]), kref=np.array(rec["kref"]),
                            u=np.array(rec["u"]))
    if verbose:
        print(json.dumps(res), flush=True)
    return res, sn


def animate(tag="reve", fps=20):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    d = np.load(os.path.join(OUT, f"{tag}.npz"))
    out = d["out"]
    fig, ax = plt.subplots(figsize=(9, 3.2))
    allx, ally = out[:, 0].ravel(), out[:, 1].ravel()
    ax.set_xlim(allx.min() - 0.05, allx.max() + 0.05); ax.set_ylim(ally.min() - 0.05, ally.max() + 0.05)
    ax.set_aspect("equal"); ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
    ax.grid(color="#e5e5e5", lw=0.6)
    trail, = ax.plot([], [], color="#bbbbbb", lw=1)
    body, = ax.plot([], [], color="#3b4a45", lw=4, solid_capstyle="round")
    head, = ax.plot([], [], "o", color="#1e7a42", ms=7)
    txt = ax.text(0.01, 0.92, "", transform=ax.transAxes, fontsize=9)
    hx, hy = [], []

    def upd(i):
        x, y = out[i]
        body.set_data(x, y); head.set_data([x[0]], [y[0]])
        hx.append(x[0]); hy.append(y[0]); trail.set_data(hx, hy)
        txt.set_text(f"t = {i * 0.05:4.1f} s    length = {np.sum(np.hypot(np.diff(x), np.diff(y))) * 1e3:.3f} mm")
        return body, head, trail, txt
    anim = FuncAnimation(fig, upd, frames=len(out), blit=True)
    path = os.path.join(OUT, f"{tag}.gif")
    anim.save(path, writer=PillowWriter(fps=fps)); plt.close(fig)
    print("wrote", path)


if __name__ == "__main__":
    # python snake2d.py [T] [N] [preset]      preset = body2 (default) or reve
    T = float(sys.argv[1]) if len(sys.argv) > 1 else 12.0
    N = int(sys.argv[2]) if len(sys.argv) > 2 else 48
    pre = sys.argv[3] if len(sys.argv) > 3 else "body2"
    tag = pre if N == 48 else f"{pre}_N{N}"
    run(T, tag=tag, N=N, **PRESETS[pre])
    animate(tag)

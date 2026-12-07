"""
Layer 3 - spine: a chain of 12 Matsuoka half-centre oscillators (Matsuoka 1985;
used for a soft snake by Liu, Onal & Fu, IEEE T-RO 2023).

Each module i has an extensor (e) and a flexor (f) neuron with membrane state x,
adaptation state v and firing rate y = max(0, x):

    K_f tau_r dx_e/dt = -x_e - beta v_e - w y_f - (coupling from module i-1) + U_e,i
    K_f tau_a dv_e/dt = -v_e + y_e                       (same for f, with e <-> f)

The two neurons inhibit each other (w) and tire (beta, v), so they take turns firing:
a limit cycle with no clock.  Module i's output is the membrane-potential difference
o_i = x_e,i - x_f,i, scaled to a curvature reference  kappa_ref,i = g_i * o_i  [1/m].
(The firing-rate difference y_e - y_f is the more common choice, but it has sharp
corners: its peak slope is 3.1x that of a sine of the same amplitude and its 3rd
harmonic is 20 %.  The PI loop and the slow silicone cannot follow it, and in SOFA the
snake then crawls about 3x slower.  x_e - x_f has a peak slope of 1.3x and an 8 % 3rd
harmonic.)

Warm start: from rest the chain takes about two cycles to lock (the head oscillator
first swings at nearly twice the final amplitude).  reset() therefore loads a state
taken from a settled run, so the snake starts on the limit cycle.

Parameters: beta = 10, w = 2.2, tau_a / tau_r = 12.  The large adaptation gain beta is
what lets the chain keep oscillating over the whole FOC range below (with the textbook
beta = 2.5, w = 2 it stops at u = 0.4 / 0.6).

Travelling wave: module i-1 inhibits module i through same-side (c_s) and cross
(c_x) synapses.  One-way head-to-tail coupling with c_s = 0.24, c_x = 0.8 phase-locks
the chain with module i lagging module i-1 by 30.0 deg (29.4 to 30.2 deg), i.e. one
wavelength over the 12 modules (lambda = L, as in Rev C).  The lag does not change
with K_f.  Found by a parameter
sweep; tests/cpg_check.py re-measures it.

Commands from the brain (layer 4):
  * K_f   time-constant gain: scales tau_r and tau_a together, so f = f_base / K_f.
          Phase lags and amplitude do not change.
  * u_i   tonic drive, complementary:  U_e = 2 u_i U0,  U_f = 2 (1 - u_i) U0.
          u_i = 0.5 is symmetric; u_i > 0.5 shifts the oscillation toward the extensor,
          a DC curvature bias that steers the snake.
  * FOC   free-response oscillation constraint: u_i is clipped to [1 - c, c]
          (c = 0.75).  tests/cpg_check.py: the chain oscillates at full amplitude for
          u from 0.20 to 0.80 and stops at 0.15 / 0.85, so the FOC keeps a 0.05 margin.
          Outside that range one neuron is driven so hard the other never fires and the
          wave stops.  Inside it the steering bias is nearly linear: DC curvature =
          17.2 (u - 0.5) 1/m (R^2 = 0.991), flattening to +/-3.9 1/m from |u - 0.5| = 0.2.

The class integrates the ODEs with semi-implicit Euler at the controller rate
(200 Hz, dt_cpg = 5 ms, sub-stepped so h <= tau_r / 20), and returns kappa_ref and its
time derivative (for the PI loop's feedforward lag compensation).
"""
import numpy as np


class MatsuokaCPG:
    def __init__(self, N=12, f_base=0.25, kappa_amp=8.9, beta=10.0, w=2.2, ratio=12.0,
                 c_s=0.24, c_x=0.8, U0=1.0, foc_c=0.75, calibrate=True):
        self.N, self.beta, self.w, self.ratio = N, beta, w, ratio
        self.du_max = None             # slew-rate limit on u [1/s]; None = follow commands at once
        # phase gate (see the guide, section 4.3): a new tonic drive is applied only when the
        # head oscillator reaches a set point of its cycle.  self.frac is the fraction of a
        # cycle since the head output last crossed zero going up; gate = (frac for u < 0.5,
        # frac for u > 0.5).  None = apply at once.  GOOD_GATE is set by calibration.
        self.gate = None
        self.frac = 0.0
        self.c_s, self.c_x, self.U0, self.foc_c = c_s, c_x, U0, foc_c
        self.kappa_amp = kappa_amp
        # tau_r chosen so that K_f = 1 gives f_base; the free frequency scales as 1/tau_r
        self._free_freq_cached = self._free_freq(0.1)
        self.tau_r = 0.1 * self._free_freq_cached / f_base
        self.gain = np.ones(N)
        self.K_f = 1.0
        self.u = 0.5 * np.ones(N)
        self.u_target = self.u.copy()
        self.reset()
        if calibrate:
            self._calibrate()

    # ------------------------------------------------------------------ dynamics
    def reset(self, seed=None, phase=0.0, cold=False):
        """Start on the settled limit cycle (warm start), advanced by `phase` cycles
        (0..1) at K_f = 1, u = 0.5.  cold=True starts from rest instead."""
        st = getattr(self, "_settled", None)
        if cold or st is None or len(st[0]) != self.N:
            rng = np.random.default_rng(seed)
            self.xe = np.zeros(self.N); self.xf = np.zeros(self.N)
            self.ve = np.zeros(self.N); self.vf = np.zeros(self.N)
            self.xe[0] = 0.1 + (0.02 * rng.standard_normal() if seed is not None else 0.0)
            self.o_prev = np.zeros(self.N)
            return
        self.xe, self.xf, self.ve, self.vf = (a.copy() for a in st[:4])
        self.frac = st[4]
        self.o_prev = self.xe - self.xf
        if phase > 0:
            K, u, du = self.K_f, self.u.copy(), self.du_max
            self.K_f, self.u, self.du_max = 1.0, 0.5 * np.ones(self.N), None
            f = self.f_base_est()
            for _ in range(int(round(phase / f / 0.005))):
                self.step(0.005)
            self.K_f, self.u, self.du_max = K, u, du

    def set_command(self, K_f=None, u=None):
        """K_f: scalar > 0.  u: scalar or (N,) tonic drive; clipped by the FOC."""
        if K_f is not None:
            self.K_f = float(K_f)
        if u is not None:
            ut = np.clip(np.broadcast_to(np.asarray(u, float), (self.N,)), 1 - self.foc_c, self.foc_c).copy()
            if self.du_max is None and self.gate is None:
                self.u = ut
            self.u_target = ut

    def _rhs(self, tr):
        ye = np.maximum(self.xe, 0.0); yf = np.maximum(self.xf, 0.0)
        ce = np.zeros(self.N); cf = np.zeros(self.N)
        ce[1:] = self.c_s * ye[:-1] + self.c_x * yf[:-1]
        cf[1:] = self.c_s * yf[:-1] + self.c_x * ye[:-1]
        Ue = 2 * self.u * self.U0; Uf = 2 * (1 - self.u) * self.U0
        dxe = (-self.xe - self.beta * self.ve - self.w * yf - ce + Ue) / tr
        dxf = (-self.xf - self.beta * self.vf - self.w * ye - cf + Uf) / tr
        return ye, yf, dxe, dxf

    def step(self, dt):
        """advance dt seconds; returns (kappa_ref, dkappa_ref/dt) per module [1/m, 1/(m s)]"""
        f_now = self.f_base_est() / self.K_f if hasattr(self, "_free_freq_cached") else 0.0
        if self.gate is not None and np.any(np.abs(self.u_target - self.u) > 1e-9):
            sgn = np.sign(np.mean(self.u_target) - 0.5)
            tgt = self.gate[0] if sgn < 0 else self.gate[1]
            if sgn == 0 or (self.frac < tgt <= self.frac + f_now * dt):
                self.u = self.u_target.copy()
        if self.du_max is not None:                         # slew-rate governor on the tonic drive
            self.u = self.u + np.clip(self.u_target - self.u, -self.du_max * dt, self.du_max * dt)
        tr = self.K_f * self.tau_r
        ta = tr * self.ratio
        n = max(1, int(np.ceil(dt / (0.05 * tr))))          # sub-steps: keep h <= tau_r / 20
        h = dt / n
        for _ in range(n):
            ye, yf, dxe, dxf = self._rhs(tr)
            self.xe += h * dxe; self.xf += h * dxf
            ye = np.maximum(self.xe, 0.0); yf = np.maximum(self.xf, 0.0)
            self.ve += h * (-self.ve + ye) / ta              # semi-implicit: uses the new y
            self.vf += h * (-self.vf + yf) / ta
        o = self.xe - self.xf
        k = self.gain * o
        dk = (k - self.gain * self.o_prev) / dt
        if self.o_prev[0] < 0 <= o[0]:
            self.frac = 0.0
        else:
            self.frac += f_now * dt
        self.o_prev = o
        return k, dk

    # ------------------------------------------------------------------ calibration
    def _free_freq(self, tr, T_cycles=12):
        """frequency of a single uncoupled oscillator with tau_r = tr (K_f = 1)"""
        sav = (self.N, getattr(self, "tau_r", None))
        self.N = 1; self.tau_r = tr; self.K_f = 1.0; self.u = np.array([0.5]); self.gain = np.ones(1)
        self.reset()
        dt = tr / 20; t = 0.0; last = None; periods = []; prev = 0.0
        while t < 400 * tr and len(periods) < T_cycles:
            k, _ = self.step(dt); t += dt
            if prev < 0 <= k[0]:
                if last is not None:
                    periods.append(t - last)
                last = t
            prev = k[0]
        self.N, self.tau_r = sav[0], sav[1]
        return 1.0 / np.median(periods[2:])

    def measure(self, T=None, dt=0.005, settle_cycles=4, cycles=4):
        """run the chain with the current command; returns frequency, per-module
        amplitude, DC and phase lag between neighbours [deg]"""
        f_est = self.f_base_est() / self.K_f
        Ts = settle_cycles / f_est; Tm = cycles / f_est
        self.reset()
        for _ in range(int(Ts / dt)):
            self.step(dt)
        rec = []
        for _ in range(int(Tm / dt)):
            k, _ = self.step(dt); rec.append(k.copy())
        rec = np.array(rec); t = np.arange(len(rec)) * dt
        s = rec[:, 0] - rec[:, 0].mean()
        zc = np.where((s[:-1] < 0) & (s[1:] >= 0))[0]
        f = 1.0 / np.mean(np.diff(t[zc])) if len(zc) > 1 else 0.0
        ph = np.angle(np.sum((rec - rec.mean(0)) * np.exp(-2j * np.pi * f * t)[:, None], 0)) if f > 0 else np.zeros(self.N)
        lag = -np.degrees(np.diff(np.unwrap(ph)))
        amp = 0.5 * (rec.max(0) - rec.min(0))
        return dict(f=f, amp=amp, dc=rec.mean(0), lag=lag, rec=rec, t=t)

    def f_base_est(self):
        return 0.1 * self._free_freq_cached / self.tau_r

    def _calibrate(self):
        """scale each module's output so its free amplitude equals kappa_amp at u = 0.5, K_f = 1"""
        K, u = self.K_f, self.u.copy()
        self.K_f, self.u, self.gain = 1.0, 0.5 * np.ones(self.N), np.ones(self.N)
        self.reset(cold=True)
        f = self.f_base_est()
        for _ in range(int(8 / f / 0.005)):                 # 8 cycles from rest: fully locked
            self.step(0.005)
        self._settled = (self.xe.copy(), self.xf.copy(), self.ve.copy(), self.vf.copy(), self.frac)
        # gate points: SOFA shows a steering bias works when it starts at the settled state's
        # phase (u < 0.5) or half a cycle later (u > 0.5); see tests/steer_sign.py and the guide
        self.GOOD_GATE = (self.frac % 1.0, (self.frac + 0.5) % 1.0)
        m = self.measure()
        self.gain = self.kappa_amp / m["amp"]
        self.K_f, self.u = K, u
        self.reset()

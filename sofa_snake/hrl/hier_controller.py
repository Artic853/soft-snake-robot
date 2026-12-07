"""
Layers 1-3 of the four-layer controller, running inside SOFA.

    L4  brain     (outside this file: ilos.py or the RL policy) sets K_f and u_i
    L3  spine     MatsuokaCPG  -> kappa_ref(t) per module          (200 Hz)
    L2  reflex    capacitive self-sensing + PI curvature loop     (200 Hz)
    L1  plant     SOFA FEM body + strips + anisotropic floor with patches

HierController is the original SnakeController (actuator, strips, friction, FEM coupling
unchanged) with three hooks replaced:

  reference()  the curvature reference comes from the CPG instead of the fixed sine gait;
  sense()      the PI loop sees curvature estimated from the strips' capacitance, not
               the mesh: C = C0 lambda^2 (film area grows ~lambda, thickness falls
               ~1/lambda), so lambda = sqrt(C / C0) for each strip and
               kappa_strip = (lambda_R - lambda_L) / W_faces.  The module curvature the
               controller regulates is coverage x kappa_strip (only the electroded 80 %
               of a module bends; the margins are nearly straight).  Optional
               capacitance noise models the read-out electronics;
  floor_at()   friction and anisotropy are looked up per contact node from a floor map,
               so slippery patches (eta = 1, "polished tile") can be laid down.

It also keeps a smoothed heading and the centroid velocity for the brain, and
`observe()` packs what a brain is allowed to see.
"""
import math
import numpy as np
from snake_controller import SnakeController
from cpg import MatsuokaCPG


class FloorMap:
    """Uniform floor plus rectangular patches (x0, x1, y0, y1, mu_f, eta), metres."""

    def __init__(self, mu_f, eta, patches=()):
        self.mu_f, self.eta = mu_f, eta
        self.patches = [tuple(map(float, pt)) for pt in patches]

    def __call__(self, xy):
        mu = np.full(len(xy), self.mu_f); et = np.full(len(xy), self.eta)
        for x0, x1, y0, y1, m, e in self.patches:
            inside = (xy[:, 0] >= x0) & (xy[:, 0] <= x1) & (xy[:, 1] >= y0) & (xy[:, 1] <= y1)
            mu[inside] = m; et[inside] = e
        return mu, et

    def fraction_on_patch(self, xy):
        if not self.patches:
            return 0.0
        hit = np.zeros(len(xy), bool)
        for x0, x1, y0, y1, _, _ in self.patches:
            hit |= (xy[:, 0] >= x0) & (xy[:, 0] <= x1) & (xy[:, 1] >= y0) & (xy[:, 1] <= y1)
        return float(hit.mean())


class HierController(SnakeController):

    def __init__(self, *args, cpg=None, floor=None, sensing="capacitive", cap_noise=0.0, **kw):
        SnakeController.__init__(self, *args, **kw)
        p = self.p
        self.cpg = cpg or MatsuokaCPG(N=p.N, f_base=p.freq, kappa_amp=p.alpha * p.sinc)
        self.floor = floor or FloorMap(p.mu_f, p.eta)
        self.sensing = sensing
        self.cap_noise = cap_noise                 # relative std of each capacitance reading
        self.W_faces = p.W                         # strips sit on the two side faces, W apart
        self.k_cap = np.zeros(p.N)
        self.k_mesh = np.zeros(p.N)
        # brain-facing state
        self.heading_f = None                      # low-passed heading [rad]
        self.cvel = np.zeros(2)
        self._c_prev = None
        self.ramp = 0.0                            # CPG output ramp-in (0 -> 1 over the first cycle)
        self.log.update({k: [] for k in ("heading_f", "K_f", "u_mean", "k_cap", "on_patch")})

    # ------------------------------------------------------------------ L3: CPG reference
    def reference(self, t, dtc):
        k, dk = self.cpg.step(dtc)
        Tr = 1.0 / self.p.freq                     # fade the CPG in over one nominal cycle
        if t < Tr:
            s = t / Tr; s3 = s * s * (3 - 2 * s); ds = 6 * s * (1 - s) / Tr
            return s3 * k, s3 * dk + ds * k
        return k, dk

    # ------------------------------------------------------------------ L2: self-sensing
    def capacitances(self, x):
        lamL = self.strip_stretch(x, self.left_face)
        lamR = self.strip_stretch(x, self.right_face)
        CL, CR = lamL ** 2, lamR ** 2              # in units of C0 (the unstretched capacitance)
        if self.cap_noise > 0:
            CL = CL * (1 + self.rng.normal(0, self.cap_noise, self.p.N))
            CR = CR * (1 + self.rng.normal(0, self.cap_noise, self.p.N))
        return CL, CR

    def sense(self, x, k_mod):
        self.k_mesh = k_mod
        CL, CR = self.capacitances(x)
        lamL, lamR = np.sqrt(np.maximum(CL, 0)), np.sqrt(np.maximum(CR, 0))
        # left face is -y.  Bending toward +y (positive curvature in this code's convention)
        # shortens the +y (right) face, so kappa = (lamL - lamR) / W.
        self.k_cap = self.p.coverage * (lamL - lamR) / self.W_faces
        if self.sensing == "capacitive":
            return self.k_cap
        return SnakeController.sense(self, x, k_mod)

    # ------------------------------------------------------------------ L1: floor patches
    def floor_at(self, xy):
        return self.floor(xy)

    # ------------------------------------------------------------------ brain-facing state
    def onAnimateBeginEvent(self, event):
        SnakeController.onAnimateBeginEvent(self, event)
        if (self.step - 1) % self.ctrl_every == 0:
            x = self.mo.position.array()
            c = self.centreline(x)
            hv = c[0] - c[-1]
            h = math.atan2(hv[1], hv[0])
            dtc = self.p.dt * self.ctrl_every
            if self.heading_f is None:
                self.heading_f = h
            else:
                d = (h - self.heading_f + math.pi) % (2 * math.pi) - math.pi
                a = dtc * self.p.freq                       # time constant: one nominal cycle
                self.heading_f += a * d
            cm = c[:, :2].mean(0)
            if self._c_prev is not None:
                a = dtc * self.p.freq
                self.cvel += a * ((cm - self._c_prev) / dtc - self.cvel)
            self._c_prev = cm
            if len(self.log["t"]) > len(self.log["heading_f"]):
                L = self.log
                L["heading_f"].append(self.heading_f); L["K_f"].append(self.cpg.K_f)
                L["u_mean"].append(float(self.cpg.u.mean())); L["k_cap"].append(self.k_cap.copy())
                L["on_patch"].append(self.floor.fraction_on_patch(x[self.bottom, :2]))

    def travel_heading(self):
        """Direction the snake is actually moving: the centroid velocity, low-passed over
        one gait cycle.  The head-to-tail chord (heading_f) is NOT used for guidance: a
        steering bias bends the body into an arc, which swings the chord by about
        kappa_bias * L / 2 (50 deg for 3 per m) the opposite way to the turn and makes a
        heading loop on the chord unstable.  Falls back to the chord when the snake is
        nearly still (< 3 mm/s) or sliding more than 75 deg away from where its body points
        (e.g. backward in the start-up transient), where the travel direction says nothing
        about where the snake will go next."""
        hc = self.heading_f or 0.0
        if np.linalg.norm(self.cvel) > 0.003:
            ht = math.atan2(self.cvel[1], self.cvel[0])
            if abs((ht - hc + math.pi) % (2 * math.pi) - math.pi) < math.radians(75):
                return ht
        return hc

    def pose(self):
        x = self.mo.position.array()
        c = self.centreline(x)
        return dict(head=c[0, :2].copy(), centroid=c[:, :2].mean(0), heading=self.travel_heading(),
                    chord=self.heading_f or 0.0,
                    vel=self.cvel.copy(), k_seen=self.k_cap.copy(),
                    on_patch=self.floor.fraction_on_patch(x[self.bottom, :2]))

    def results(self):
        out = SnakeController.results(self)
        return out

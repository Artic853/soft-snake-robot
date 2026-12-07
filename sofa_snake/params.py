"""
Rev C design parameters for the SOFA scene.

Every number here matches snake_sim.py (Rev C, model C.1). Units are SI
throughout (m, kg, s, N, V); the SOFA scene works in metres.
"""
from dataclasses import dataclass, field
import dataclasses
import math

EPS0 = 8.854e-12
G_ACC = 9.81


# (ny, nz) -> fem_E_factor, measured with tests/calibrate.py at nu = 0.45 and 5 mm cells along x
MESH_FACTORS = {(3, 3): 0.572, (5, 4): 0.650,
                # bare body (strips as a separate film FEM layer), tests/calibrate_full.py:
                # (body model, cells per 50 mm module, ny, nz) -> factor
                ("hex", 10, 3, 3): 0.502, ("hex", 20, 5, 5): 0.799,
                ("tet", 10, 3, 3): 0.213, ("tet", 20, 5, 5): 0.467,
                ("neohookean", 10, 3, 3): 0.218, ("neohookean", 20, 5, 5): 0.500}


@dataclass
class SnakeParams:
    # ---- body geometry (DRG-01 Rev C) ----
    L: float = 0.600            # length [m], along x
    W: float = 0.0045           # width [m], along y (the bending direction)
    H: float = 0.012            # height [m], along z
    N: int = 12                 # bilateral modules
    La: float = 0.040           # active (electroded) strip length per module [m]
    rho: float = 1100.0         # silicone density [kg/m^3]

    # ---- materials ----
    Es: float = 50e3            # body silicone modulus [Pa]
    Ea: float = 500e3           # dielectric film modulus [Pa]
    eps_r: float = 3.0
    nu: float = 0.45            # Poisson ratio used in the FEM (see guide: 0.49+ locks linear hexes)

    # ---- DEA laminate ----
    n_layers: int = 10
    h_layer: float = 10e-6      # [m]
    E_rail: float = 45e6        # rail field [V/m] -> V_max = 450 V
    tau: float = 0.08           # viscoelastic lag of the silicone [s]
    soft_c: float = 0.5         # true-field coupling exponent: p ~ lambda^(2c)  (c = 1/2: p ~ lambda)
    moment_scale: float = 1.0   # strip moment multiplier for design studies (more layers / area); 1 = Rev C

    # ---- gait ----
    alpha: float = 9.0          # curvature amplitude [1/m]
    lam: float = 0.600          # wavelength [m]
    freq: float = 1.0           # [Hz]
    ramp_cycles: float = 1.0    # smooth start

    # ---- ground ----
    mu_f: float = 0.30          # forward sliding friction
    eta: float = 3.0            # sideways / forward
    mu_b_ratio: float = 1.0     # backward / forward
    v_eps: float = 0.005        # friction regularisation velocity [m/s] (same as snake_sim.py at 1 Hz)
    k_ground: float = 20.0      # penalty stiffness per node [N/m]
    c_ground: float = 0.004     # penalty damping per node [N s/m]

    # ---- control (same gains as snake_sim.py) ----
    Kp: float = 4.03
    Ki: float = 50.6
    Kaw: float = 62.8
    control_rate: float = 200.0     # [Hz]
    feedback: bool = True
    sensor_noise: float = 0.0       # [1/m]; 0.4 in snake_sim.py's observer studies

    # ---- mesh ----
    # Linear hexahedra lock in bending, so a coarse mesh is too stiff.  The FEM modulus is
    # scaled by a factor measured with tests/calibrate.py (strip load on a free piece of
    # body, compared with beam theory).  0 = look it up in MESH_FACTORS below.
    fem_E_factor: float = 0.0
    nx: int = 121               # nodes along the length (5 mm spacing)
    ny: int = 3                 # nodes across the width  (2 cells of 2.25 mm)
    nz: int = 3                 # nodes through the height (2 cells of 6 mm)
    linear_solver: str = "cg"   # "cg" (fast at small dt) or "ldl" (direct; used by the static tests)

    # ---- realism options (REALISM.md).  Defaults reproduce the original model. ----
    # Strips: "homogenised" spreads their stiffness over the whole body as one modulus;
    # "layered" gives the FEM the bare silicone modulus and adds each strip as a stiff layer
    # (axial springs on the side-face nodes it is bonded to, only over the electroded length)
    # plus its own mass.  "layered" is what a real laminate is, and it makes extra film layers
    # cost stiffness and mass, which moment_scale does not.
    laminate: str = "homogenised"
    rho_film: float = 1100.0    # film density [kg/m^3]
    # "electroded": film only where there is electrode, so the 20 % gaps between patches are
    # bare silicone (soft hinges).  "continuous": the film runs the full length of the body
    # section and only the electrodes are patterned, so the gaps keep the film's stiffness.
    film_span: str = "electroded"
    # High-voltage driver: each strip is charged and discharged through a current-limited
    # switch, so dV/dt <= I_drive / C.  0 = ideal (instant).  ~0.1-1 mA is typical of
    # opto-coupled HV switches with a 1-5 W converter.
    I_drive: float = 0.0        # [A] per strip
    # Floor relief: smooth random bumps of this amplitude (0 = perfectly flat)
    rough_amp: float = 0.0      # [m]
    rough_wl: float = 0.04      # bump wavelength [m]
    rough_seed: int = 3
    # Pegs (rigid vertical posts) the body can push against: ((x, y, r), ...) in metres
    pegs: tuple = ()
    k_peg: float = 300.0        # penalty stiffness per contacting node [N/m]
    mu_peg: float = 0.3         # body-peg friction
    # Power tether trailing from the tail: constant drag force opposing the tail's motion
    tether_N: float = 0.0       # [N]

    # ---- full model (FULL_MODEL.md).  Defaults reproduce the earlier models. ----
    # laminate = "film": each strip is its own hexahedral layer t_a thick, bonded to the side
    # face, with modulus Ea, its own mass, and the Maxwell stress acting INSIDE the electroded
    # film elements (computed from each element's own stretch).
    film_biaxial: bool = True   # DEA expands in both in-plane directions (x and z)
    film_ground: bool = True    # the film's bottom edge touches the floor (diagnostic switch)
    nu_film: float = 0.45
    # body material: "hex" corotational linear hexahedra (+ calibration factor),
    # "tet" corotational linear tetrahedra, "neohookean" hyperelastic tetrahedra
    body_model: str = "hex"
    # driver / film electrical model
    P_max: float = 0.0          # HV converter output power limit [W] (0 = unlimited)
    rho_leak: float = 0.0       # film volume resistivity [ohm m] (0 = no leakage)
    creep_beta: float = 0.0     # extra actuation that builds up slowly under constant voltage (fraction)
    creep_tau: float = 20.0     # its time constant [s]
    breakdown: bool = False     # random dielectric breakdown (Weibull strength + field-accelerated ageing)
    E_bd0: float = 120e6        # Weibull scale of the breakdown field for one 1 cm^2 layer [V/m]
    weibull_m: float = 12.0     # Weibull shape (scatter of the breakdown field)
    life_ref: float = 3.6e5     # mean life of one strip at the rail field [s]
    life_n: float = 12.0        # field-acceleration exponent of the life (inverse power law)
    self_clearing: bool = False # breakdown burns a small hole instead of shorting the strip
    clear_loss: float = 0.05    # active area lost per self-clearing event
    bd_seed: int = 7
    # on-board parts: ((x_start, x_end, mass_kg, label[, "rigid" | "flex"]), ...), mass spread
    # over that span; a "rigid" part (an FR4 board) also locks the top face under it
    payload: tuple = ()
    # belly friction law (friction.py): "regularised" (smooth, creeps under load) or "bristle"
    # (stick-slip: true stiction, z0 = pre-sliding displacement of the scales)
    friction_model: str = "regularised"
    z0_bristle: float = 0.5e-3
    head_stab: float = 0.0      # head (camera) stabilisation gain [1/m per rad of head swing]; 0 = off
    head_stab_d: float = 0.0    # its rate term [1/m per rad/s of head swing rate] (phase lead)
    head_taper: float = 1.0     # gait amplitude on the head module (the next one gets the mean with 1)
    turn: float = 0.0           # steering: curvature added to every module's command [1/m]
    k_board: float = 3.0e4      # stiffness of each spring in a rigid part's truss [N/m] (~ an FR4 board)
    # floor tilt: slope_deg > 0 = uphill in the direction of travel (-x); cross_slope_deg tilts y
    slope_deg: float = 0.0
    cross_slope_deg: float = 0.0
    # obstacles handled by SOFA's own collision pipeline (penalty contact):
    # rocks ((x, y, radius, height, seed), ...) and posts ((x, y, radius), ...)
    rocks: tuple = ()
    sofa_posts: tuple = ()
    # strip force relative to the design equation, as measured on a bench (ident/); the
    # controller knows this one (unlike the model-mismatch knob plant_gain in the controller)
    strip_gain: float = 1.0

    # ---- numerics ----
    dt: float = 2.5e-4          # [s]
    rayleigh_k: float = 0.024   # stiffness-proportional damping [s]: loss tangent ~0.15 at 1 Hz (soft silicone)

    # ------------------------------------------------------------------ derived
    @property
    def ell(self): return self.L / self.N
    @property
    def t_a(self): return self.n_layers * self.h_layer
    @property
    def d(self): return self.W / 2 + self.t_a / 2
    @property
    def b(self): return self.H
    @property
    def eps(self): return EPS0 * self.eps_r
    @property
    def V_max(self): return self.E_rail * self.h_layer
    @property
    def mass(self): return self.rho * self.W * self.H * self.L
    @property
    def strip_mass(self):
        """all 2N strips' film mass [kg]"""
        span = self.N * self.ell if self.film_span == "continuous" else self.N * self.La
        return 2 * self.rho_film * span * self.b * self.t_a
    @property
    def payload_mass(self): return sum(it[2] for it in self.payload)
    @property
    def total_mass(self):
        return self.mass + (self.strip_mass if self.laminate in ("layered", "film") else 0.0) + self.payload_mass
    @property
    def k_strip_spring(self):
        """axial stiffness of one strip, per x-segment, per node row [N/m] (layered laminate).
        Springs sit on the face (W/2 from the centreline) but the film's centroid is at d,
        so the stiffness is raised by (d / (W/2))^2 to give the right bending stiffness."""
        dx = self.L / (self.nx - 1)
        return self.Ea * self.b * self.t_a / dx / self.nz * (self.d / (self.W / 2)) ** 2
    @property
    def EI_body(self): return self.Es * self.H * self.W ** 3 / 12
    @property
    def EI_act(self): return 2 * self.Ea * self.b * self.t_a * self.d ** 2
    @property
    def EI(self): return self.EI_body + self.EI_act
    @property
    def I_section(self): return self.H * self.W ** 3 / 12
    @property
    def E_factor(self):
        if self.fem_E_factor:
            return self.fem_E_factor
        cells = round(self.ell / (self.L / (self.nx - 1)))           # cells per 50 mm module
        if self.body_model == "hex" and cells == 10 and self.laminate != "film":
            key = (self.ny, self.nz)                       # body + strips calibrated together (tests/calibrate.py)
        else:
            key = (self.body_model, cells, self.ny, self.nz)   # bare body (tests/calibrate_full.py)
        if key not in MESH_FACTORS:
            raise ValueError(f"no calibration for mesh {key}: run tests/calibrate_full.py")
        return MESH_FACTORS[key]
    @property
    def E_fem(self):
        """Modulus given to the FEM: the homogenised modulus (body + strips, D5 of the report)
        times the mesh calibration factor.  With the layered laminate the FEM gets only the
        bare silicone (the strips are separate springs)."""
        if self.laminate in ("layered", "film"):
            return self.Es * self.E_factor
        return self.E_eff * self.E_factor
    @property
    def E_eff(self):
        """Homogenised modulus that gives the laminate's lateral EI to a plain W x H box."""
        return self.EI / self.I_section
    @property
    def G(self):
        """analytic gain kappa* = G (V_L^2 - V_R^2) inside the strip region [1/(m V^2)]"""
        return self.b * self.t_a * self.d * self.eps / (self.h_layer ** 2 * self.EI)
    @property
    def kappa_strip_max(self): return self.G * self.V_max ** 2
    @property
    def coverage(self): return self.La / self.ell
    @property
    def kappa_module_max(self):
        """module-averaged peak curvature: only the electroded 80 % of each module bends"""
        return self.coverage * self.kappa_strip_max
    @property
    def sinc(self):
        x = math.pi * self.ell / self.lam
        return math.sin(x) / x
    @property
    def demand(self):
        wt = 2 * math.pi * self.freq * self.tau
        return self.alpha * self.sinc * math.sqrt(1 + wt * wt)
    @property
    def capacitance(self):
        """one strip: n layers in parallel [F]"""
        return self.eps * self.La * self.b * self.n_layers / self.h_layer
    @property
    def R_leak(self):
        """leakage resistance of one strip: n layers of h x (La b) in parallel [ohm]; 0 = none"""
        return self.rho_leak * self.h_layer / (self.La * self.b) / self.n_layers if self.rho_leak > 0 else 0.0
    @property
    def E_pullin_free(self):
        mu = self.Ea / 3
        return math.sqrt(4 ** (-1 / 3) - 4 ** (-4 / 3)) * math.sqrt(mu / self.eps)

    def strip_force(self, V, stretch=1.0):
        """Blocked force of one strip [N]: Maxwell pressure x strip cross-section,
        at the strip's true field (p ~ stretch^(2c)).  Applied at the side face
        (W/2 from the centreline) it is scaled by d/(W/2) so the moment is b t_a d p."""
        p = self.eps * (V / self.h_layer) ** 2 * stretch ** (2 * self.soft_c)
        return p * self.b * self.t_a * self.d / (self.W / 2)

    def summary(self):
        return (f"body {self.L*1e3:.0f} x {self.W*1e3:.1f} x {self.H*1e3:.0f} mm, mass {self.mass*1e3:.1f} g\n"
                f"EI {self.EI:.3e} N m^2 (body {self.EI_body/self.EI:.0%}) -> E_eff {self.E_eff/1e3:.1f} kPa\n"
                f"V_max {self.V_max:.0f} V, strip force at V_max {self.strip_force(self.V_max)*1e3:.3f} mN, "
                f"lever d {self.d*1e3:.2f} mm\n"
                f"kappa_max in strip {self.kappa_strip_max:.2f} 1/m, module-averaged {self.kappa_module_max:.2f} 1/m "
                f"(coverage {self.coverage:.0%}); demand {self.demand:.2f} 1/m\n"
                f"mesh {self.nx} x {self.ny} x {self.nz} nodes, FEM modulus {self.E_fem/1e3:.1f} kPa "
                f"(x{self.E_factor:.3f} for locking), dt {self.dt*1e3:.2f} ms")


REV_C = SnakeParams()

# A configuration that does crawl in SOFA (GUIDE.md section 6.4): the same robot on a floor with
# very low forward friction and 10x more sideways grip (e.g. passive wheels with good bearings,
# or a skate-like belly on a smooth surface), driven at a slower 0.25 Hz gait.
# Numerics: direct solver (SparseLDL) at dt = 2 ms with v_eps 10 mm/s.  Distance in 16 s:
# 615 mm at 2 ms, 609 mm at 1 ms, 607 mm at 0.5 ms (all LDL).  The earlier CG setting
# (80 iterations, dt 0.5 ms) stopped short of convergence and gave 447 mm.
DEMO = SnakeParams(mu_f=0.003, eta=10.0, freq=0.25, dt=2e-3, v_eps=0.010, linear_solver="ldl")

# Rev D: the smallest change found in the SOFA design study (design/DESIGN_STUDY.md) that
# crawls on a floor with real sideways grip (mu_n = 0.1, 3x the demo floor):
#   * 4x the strip bending moment: 40 film layers per strip instead of 10 (0.4 mm of DEA
#     each side, same 450 V).  Modelled as moment_scale = 4 (the extra strip stiffness and
#     mass are not modelled).
#   * a belly that slides forward easily and grips sideways (directional scales or small
#     passive wheels): mu_f = 0.01, eta = 10.
#   * a slow 0.25 Hz gait and a softer PI loop (Kp 1, Ki 10): with stronger strips the
#     Rev C gains overshoot and stick-slip.
# Result: 1009 mm in 32 s (138 mm per cycle, 0.057 BL/s), roll 7.6 deg, no strip failures.
# Rev C on the same floor moves 28 mm in 16 s.
REV_D_OLD = SnakeParams(mu_f=0.01, eta=10.0, freq=0.25, dt=2e-3, v_eps=0.010, linear_solver="ldl",
                        moment_scale=4.0, Kp=1.0, Ki=10.0, Kaw=50.0)

# Rev D as it would be built (design/REALISM.md).  The moment_scale shortcut above ignored that
# 40 layers of film also make the body ~3x stiffer, so the real curvature gain is ~1.4x, not 4x.
# Modelled properly (layered laminate: bare-silicone FEM + the films as springs on the side
# faces, with their mass), two things decide whether it crawls:
#   * the film must run CONTINUOUSLY along the body (only the electrodes are patterned).  Films
#     cut to the electrode length leave 10 mm bare-silicone gaps that act as soft hinges:
#     44 mm in 16 s instead of 783 mm.
#   * Rev C's own PI gains work (the strips are not 4x stronger in curvature after all):
#     783 mm in 16 s with Kp 4, Ki 51, against 563 mm with Kp 1, Ki 10.
REV_D = SnakeParams(mu_f=0.01, eta=10.0, freq=0.25, dt=2e-3, v_eps=0.010, linear_solver="ldl",
                    n_layers=40, laminate="layered", film_span="continuous")

# Rev D in a mildly realistic setting: HV driver limited to 200 uA per strip, floor bumps of
# 0.2 mm (random, ~40 mm wavelength) and 1 mN of tether drag on the tail.  338 mm in 16 s.
REV_D_REAL = dataclasses.replace(REV_D, I_drive=200e-6, rough_amp=0.2e-3, tether_N=0.001)

# Rev D in the full model (FULL_MODEL.md): the films are their own FEM layer with the electric
# stress inside them.  "film" = plain films (they also grow in height, which costs bending);
# "fiber" = films held in their height direction (fibres or a height-wise prestretch).
REV_D_FILM = dataclasses.replace(REV_D, laminate="film", film_biaxial=True)
REV_D_FIBER = dataclasses.replace(REV_D, laminate="film", film_biaxial=False)

# Everything in one scene (FULL_MODEL.md): fibre-held films as their own FEM layer, a scale
# belly that also grips backward, a real HV driver (200 uA, 0.5 W, leakage, creep), random
# breakdown with self-clearing electrodes, the converter, switches and battery on board,
# a slightly bumpy floor and three rocks handled by SOFA's contact.
REV_D_FULL = dataclasses.replace(
    REV_D_FIBER, mu_b_ratio=5.0,
    I_drive=200e-6, P_max=0.5, rho_leak=1e12, creep_beta=0.1, creep_tau=10.0,
    breakdown=True, self_clearing=True, rough_amp=0.2e-3,
    payload=((0.000, 0.050, 0.0045, "HV converter 500 V 0.5 W"),
             (0.050, 0.100, 0.0020, "24 HV switches + MCU"),
             (0.550, 0.600, 0.0030, "1S LiPo 100 mAh")),
    rocks=((-0.06, 0.010, 0.010, 0.008, 3), (-0.20, -0.035, 0.014, 0.010, 4), (-0.30, 0.045, 0.012, 0.009, 5)))

# ---- Rev E: heavier and fully equipped (REV_E.md) ----
# Every part the robot would carry, with realistic masses, placed where it would sit:
# a camera head, the HV converter, a bigger battery, one HV switch board per module (so only
# a 3-wire bus runs along the body instead of 24 HV wires) and the bus itself.
REV_E_PAYLOAD = (
    (0.000, 0.040, 0.0050, "camera + IMU + MCU/radio"),
    (0.040, 0.090, 0.0045, "HV converter 500 V 0.5 W"),
    (0.540, 0.600, 0.0055, "1S LiPo 200 mAh"),
) + tuple((0.010 + 0.050 * m, 0.040 + 0.050 * m, 0.00035, f"HV switch board {m + 1}") for m in range(12)) + (
    (0.000, 0.600, 0.0012, "3-wire bus (HV, GND, data)"),)
# taller body (16 mm instead of 12): 36 % more silicone and 33 % taller strips
REV_E_BASE = dataclasses.replace(REV_D_FULL, H=0.016, fem_E_factor=0.477, payload=REV_E_PAYLOAD, rocks=())

# Rev E as tuned (design/reve.py): 60 layers, bend command 11 1/m, 0.30 Hz, belly eta 15,
# every board on flex PCB (rigid boards stall it: REV_E.md)
# With the stick-slip belly (friction.py, IMPROVED.md) the gait was re-tuned with Py-DiSMech and
# confirmed in SOFA: bend command 12 1/m, and a gentler head hold (-4: swing +/-69 -> +/-52 deg)
# because holding the head now costs speed.  114 mm/s in SOFA.
REV_E = dataclasses.replace(REV_E_BASE, n_layers=60, alpha=12.0, freq=0.30, eta=15.0, head_stab=-4.0,
                            head_stab_d=-1.0, friction_model="bristle")
# the steadier camera (IMPROVED.md, round 2): a quieter head module costs ~10 % speed in SOFA
# for a fifth less swing (+-39 vs +-49 deg), a better trade than a stronger head hold
REV_E_STEADY = dataclasses.replace(REV_E, head_taper=0.8)
# margin (IMPROVED.md 7.5): Rev E is ~20 % above a cliff in strip force; 75-layer films (+3.2 g)
# keep it crawling with strips 20 % weaker than modelled, and are faster too (SOFA 127 mm/s)
REV_E75 = dataclasses.replace(REV_E, n_layers=75)

PRESETS = {"revc": REV_C, "demo": DEMO, "revd": REV_D, "revd_real": REV_D_REAL, "revd_old": REV_D_OLD,
           "revd_film": REV_D_FILM, "revd_fiber": REV_D_FIBER, "revd_full": REV_D_FULL,
           "reve_base": REV_E_BASE, "reve": REV_E, "reve_steady": REV_E_STEADY, "reve75": REV_E75}


def with_measured(p, path=None):
    """Apply bench-measured values (ident/fit_all.py -> ident/measured_params.json).
    Used when SNAKE_MEASURED is set: "1" for the default file, or a path."""
    import os, json
    path = path or os.environ.get("SNAKE_MEASURED", "")
    if not path:
        return p
    if path == "1":
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "ident", "measured_params.json")
    vals = json.load(open(path))["values"]
    return dataclasses.replace(p, **{k: v for k, v in vals.items() if hasattr(p, k)})

if __name__ == "__main__":
    print(REV_C.summary())

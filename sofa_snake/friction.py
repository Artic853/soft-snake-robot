"""
Belly friction shared by all three simulators (SOFA, PyElastica, Py-DiSMech).

"regularised" (the earlier law): F = -N [mu_t tanh(v_t/v_eps) t + mu_n tanh(v_n/v_eps) n].
    Smooth, but it cannot hold anything still: under any sideways or slope load the body creeps
    at a fraction of v_eps (10 mm/s), which overstates sliding on slopes by up to 2x.

"bristle" (elasto-plastic / Dahl-type stick-slip; IMPROVED.md):
    every contact point carries a small tangential deflection z of the belly scales (2-D,
    world frame).  Each step z grows with the motion (z += v dt); its component along the
    body (t) and across it (n) is capped at mu z0, so the friction force
        F = -(N/z0) z  - c v   (c only while sticking)
    is a true Coulomb force: it holds any load below mu N without creeping (stiction) and
    slides at mu N above it.  z0 is the pre-sliding displacement of the scales (0.5 mm);
    the force along the body is capped by mu_f when the point is pushed head-first and by
    mu_b when pushed tail-first.  c gives the scales critical damping for the point's own
    weight.  The same function returns the Jacobian for implicit solvers (Py-DiSMech).
"""
import numpy as np

G = 9.81


def bristle(z_prev, dq, t, N, dt, mu_f, mu_b, mu_n, z0=0.5e-3, zeta=1.0):
    """
    z_prev (n,2) bristle deflection at the start of the step, dq (n,2) displacement this step,
    t (n,2) unit body tangent pointing head -> tail, N (n,) normal load, dt step.
    mu_f, mu_b may be arrays (n,) (patchy floors) or scalars; mu_n likewise.
    Returns F (n,2) friction force, z (n,2) deflection at the end of the step and
    J (n,2,2) = dF/d(dq) for implicit solvers.
    """
    N = np.maximum(np.asarray(N, float), 0.0)
    k = N / z0
    nrm = np.stack([-t[:, 1], t[:, 0]], 1)
    z = z_prev + dq
    zt = np.sum(z * t, 1); zn = np.sum(z * nrm, 1)
    capt = np.where(zt > 0, mu_b, mu_f) * z0            # zt > 0: pushed tail-first (backward)
    capn = np.broadcast_to(mu_n, zt.shape) * z0
    st = np.abs(zt) <= capt; sn = np.abs(zn) <= capn    # sticking along / across the body
    zt = np.clip(zt, -capt, capt); zn = np.clip(zn, -capn, capn)
    zt = np.where(N > 0, zt, 0.0); zn = np.where(N > 0, zn, 0.0)   # lifted: the scales relax
    c = 2.0 * zeta * N / np.sqrt(G * z0)
    v = dq / dt
    vt = np.sum(v * t, 1); vn = np.sum(v * nrm, 1)
    Ft = -k * zt - c * vt * st
    Fn = -k * zn - c * vn * sn
    F = Ft[:, None] * t + Fn[:, None] * nrm
    kk = k + c / dt
    J = -(kk * st)[:, None, None] * np.einsum("ni,nj->nij", t, t) \
        - (kk * sn)[:, None, None] * np.einsum("ni,nj->nij", nrm, nrm)
    return F, zt[:, None] * t + zn[:, None] * nrm, J


def regularised(v, t, N, mu_f, mu_b, mu_n, v_eps):
    """the earlier smooth law; returns F (n,2)"""
    nrm = np.stack([-t[:, 1], t[:, 0]], 1)
    vt = np.sum(v * t, 1); vn = np.sum(v * nrm, 1)
    mu_t = np.where(vt > 0, mu_b, mu_f)
    return -(N * mu_t * np.tanh(vt / v_eps))[:, None] * t - (N * mu_n * np.tanh(vn / v_eps))[:, None] * nrm

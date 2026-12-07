"""
Layer 4, classical: integral line-of-sight (ILOS) guidance + heading control.

The snake follows the straight line from its start point to the goal.  ILOS (Borhaug,
Pavlov & Pettersen 2008; Kelasidi et al. 2016 for snake robots) turns the cross-track
error e into a desired heading, with an integral term that cancels a steady sideways
drift (for a snake: the slow drift caused by a slightly asymmetric gait or floor):

    psi_d  = gamma_p - atan((e + sigma y_int) / Delta)
    dy_int/dt = Delta e / ((e + sigma y_int)^2 + Delta^2)

A proportional heading law turns the heading error into the CPG's tonic drive:

    u_i = 0.5 + s K_psi wrap(psi_d - psi),  clipped to the FOC range [0.25, 0.75]

Guidance uses the centroid and its direction of travel (HierController.travel_heading):
the head swings +/-100 mm with the wave, and the body chord swings when the body arcs.

(s is the sign that makes a positive heading error, goal to the left, turn the snake
left.  It is measured once in SOFA by tests/steer_sign.py and stored in STEER_SIGN.)  The frequency option is
fixed: ILOS cannot change the gait when the floor changes, which is the gap the learned
brain is meant to fill.
"""
import math
import numpy as np

STEER_SIGN = -1.0     # measured in SOFA (tests/steer_sign.py): u < 0.5 turns the snake left (counter-clockwise)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class ILOSBrain:
    def __init__(self, start, goal, Delta=1.2, sigma=0.25, K_psi=0.3, K_f=1.0, foc_c=0.75, sign=None):
        self.s = np.asarray(start, float); self.g = np.asarray(goal, float)
        d = self.g - self.s
        self.gamma = math.atan2(d[1], d[0])
        self.Delta, self.sigma, self.K_psi, self.K_f, self.c = Delta, sigma, K_psi, K_f, foc_c
        self.sign = STEER_SIGN if sign is None else sign
        self.y_int = 0.0
        self.last = {}

    def __call__(self, pose, dt):
        x, y = pose["centroid"]          # the head swings +/-100 mm with the wave; guide the centroid
        e = -(x - self.s[0]) * math.sin(self.gamma) + (y - self.s[1]) * math.cos(self.gamma)
        q = e + self.sigma * self.y_int
        psi_d = self.gamma - math.atan(q / self.Delta)
        self.y_int += dt * self.Delta * e / (q * q + self.Delta ** 2)
        err = wrap(psi_d - pose["heading"])
        u = float(np.clip(0.5 + self.sign * self.K_psi * err, 1 - self.c, self.c))
        self.last = dict(e=e, psi_d=psi_d, err=err, u=u)
        return self.K_f, u

"""Benchmark tasks shared by the ILOS runner, the RL environment and the evaluation.

Coordinates: the head starts at (0, 0) and the snake points toward -x (its body lies
on 0 < x < 0.6 m, centroid at (0.3, 0)).  Goals are for the centroid, reached within
0.15 m.  A patch is (x0, x1, y0, y1, mu_f, eta)
with mu_f = None meaning "same forward friction as the floor"."""

TASKS = {
    # reach a goal ahead and to the left: tests steering
    "goal_left": dict(goal=(-0.60, 0.35), patches=(), T=60.0),
    # reach a goal ahead and to the right
    "goal_right": dict(goal=(-0.60, -0.35), patches=(), T=60.0),
    # straight ahead across a polished band L/4 = 150 mm wide (eta = 1: no sideways grip)
    "band_L4": dict(goal=(-0.80, 0.0), patches=((-0.40, -0.25, -2.0, 2.0, None, 1.0),), T=60.0),
    # the same with a band L/2 = 300 mm wide: the classical gait is expected to stall
    "band_L2": dict(goal=(-0.80, 0.0), patches=((-0.55, -0.25, -2.0, 2.0, None, 1.0),), T=60.0),
}

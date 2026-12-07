# Snake from zero (work in progress)

A planar simulator of the snake written from first principles with numpy only: no
simulation library. The body is a chain of rigid links joined by elastic joints, so it
bends but can never stretch: the centre line stays exactly 600 mm long.

    python snake_from_zero/snake2d.py [T] [N] [preset]      # preset: body2 (default) or reve
    python snake_from_zero/checks2d.py                      # length, static bend, energy, momentum, convergence

First results (40 s runs):

| Design | Speed | Strips 20 % weaker | Power |
|---|---|---|---|
| Rev E (450 V, 60 layers, 0.30 Hz) | 127 mm/s (SOFA 126.6, PyElastica 125.6, Py-DiSMech 125.5) | 8 mm/s | 165 mW |
| Body 2 (500 V, 75 layers, 1 W converter, 0.30 Hz) | 134 mm/s | 132 mm/s | 367 mW |
| Body 2 at 0.40 Hz | 175 mm/s | 167 mm/s | 573 mW |

Still to do: the written theory (every equation numbered), and finishing the checks.
The Body 2 numbers come from this simulator only.

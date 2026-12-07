"""
Display-only helpers for the SOFA window.  Nothing here changes the physics.

* Strips light up with their voltage: a dim strip is off, a bright glowing strip is
  powered.  You can watch the left (red) and right (blue) strips take turns down the body.
* Optional camera follow (view direction fixed, the view slides with the body's centroid).
  runSofa's Qt viewer does not always pick up camera changes made while running, so this
  is off by default; set LOOK_FOLLOW=1 to try it.  Otherwise zoom with the mouse wheel.
* A dark nose with a camera lens and two eyes shows which end is the head; the status LED
  on top blinks green once a second (red once a strip has failed).
"""
import os
import numpy as np
import Sofa
import Sofa.Core


def material(rgb, glow=0.0, alpha=1.0):
    r, g, b = rgb
    e = [min(1.0, c * glow) for c in rgb]
    return ("Default Diffuse 1 {:.3f} {:.3f} {:.3f} {a} Ambient 1 {:.3f} {:.3f} {:.3f} {a} "
            "Specular 1 0.6 0.6 0.6 {a} Emissive 1 {:.3f} {:.3f} {:.3f} {a} Shininess 1 60").format(
        r, g, b, 0.25 * r, 0.25 * g, 0.25 * b, e[0], e[1], e[2], a=alpha)


class Look(Sofa.Core.Controller):
    LEFT = (0.86, 0.20, 0.13)      # red
    RIGHT = (0.16, 0.42, 0.90)     # blue

    def __init__(self, *a, ctrl=None, left=(), right=(), camera=None, every=5, led=None, **kw):
        Sofa.Core.Controller.__init__(self, *a, **kw)
        self.ctrl, self.left, self.right, self.camera = ctrl, list(left), list(right), camera
        self.led = led                      # status LED on the head: blinks once a second
        self.every = every
        self.k = 0
        self.follow = os.environ.get("LOOK_FOLLOW", "0") == "1" and camera is not None
        self.c0 = None
        self.cf = None
        self.pos0 = self.look0 = None

    def _strip_colour(self, models, rgb, v):
        for m, ogl in enumerate(models):
            s = float(np.clip(v[m], 0.0, 1.0))
            base = tuple(0.30 * c + 0.70 * c * s for c in rgb)          # dim when off
            ogl.material.value = material(base, glow=0.9 * s)

    def onAnimateEndEvent(self, event):
        self.k += 1
        if self.k % self.every:
            return
        c = self.ctrl
        vmax = c.p.V_max
        self._strip_colour(self.left, self.LEFT, c.VL / vmax)
        self._strip_colour(self.right, self.RIGHT, c.VR / vmax)
        if self.led is not None:
            on = (c.t % 1.0) < 0.15
            failed = bool(c.failed_L.any() or c.failed_R.any())
            rgb = (0.95, 0.25, 0.15) if failed else (0.20, 0.95, 0.35)       # red once a strip has died
            self.led.material.value = material(rgb if on else tuple(0.25 * q for q in rgb), glow=0.95 if on else 0.0)
        if self.follow:
            x = c.mo.position.array()
            cm = x.mean(axis=0)
            if self.c0 is None:
                self.c0 = cm.copy(); self.cf = cm.copy()
                self.pos0 = np.array(self.camera.position.value, float)
                self.look0 = np.array(self.camera.lookAt.value, float)
            self.cf += 0.05 * (cm - self.cf)                               # smooth the follow
            d = self.cf - self.c0
            d[2] = 0.0
            self.camera.position.value = (self.pos0 + d).tolist()
            self.camera.lookAt.value = (self.look0 + d).tolist()

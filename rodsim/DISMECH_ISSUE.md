# Draft issue for StructuresComp/dismech-python (not posted)

Checked against commit `3d83a30` (22 Apr 2026). Post it at
https://github.com/StructuresComp/dismech-python/issues if you want to; nothing has been sent.

---

**Title:** Gravity is applied twice in `TimeStepper._compute_forces_and_jacobian`
(and `selfFriction` subtracts a stale Jacobian)

**1. Gravity counted twice.** In `src/dismech/time_steppers/time_stepper.py`,
`_compute_forces_and_jacobian` subtracts the gravity force at the start of the external
forces (line 252–253):

```python
if "gravity" in robot.env.ext_force_list:
    forces -= compute_gravity_forces(robot)
```

and again at the end (line 290–291), with the same code. So every rod with
`env.add_force("gravity", ...)` weighs twice as much as it should.

*How to see it:* a straight rod resting on `floorContact`, no other forces. At rest, the sum
of the floor contact forces (`compute_ground_contact`) is 2·m·g instead of m·g. Equivalently,
a rod on an inclined floor with Coulomb friction slides at half the tilt angle at which it
should.

*Fix:* delete one of the two blocks.

**2. `selfFriction` subtracts a Jacobian it did not compute.** A few lines above (line
286–289):

```python
if "selfFriction" in robot.env.ext_force_list:
    F = self._imc_friction.grad_friction(new_state, robot, forces, first_iter)
    forces -= F
    jacobian -= J
```

`J` here is whatever the previous term left in that variable, for example the floor contact
Jacobian, which is then subtracted a second time. Either `grad_friction` should also return
its Jacobian, or that line should go.

*Context:* found while modelling a soft snake robot on a floor with an anisotropic friction
law. We work around (1) by adding one `compute_gravity_forces(robot)` back in a subclass of
`ImplicitEulerTimeStepper`, detected with `inspect` so it switches off once fixed.

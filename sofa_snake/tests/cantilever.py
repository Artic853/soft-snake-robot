"""Mesh check: cantilever of the bare silicone body (no strips) under a small sideways tip load.
Compares tip deflection with beam theory, delta = P L^3 / (3 E I). Ratio < 1 means the mesh is too stiff (shear locking)."""
import os, sys, numpy as np, dataclasses
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import Sofa, Sofa.Simulation
from params import REV_C

def cantilever(nx, ny, nz, L=0.2, P=1e-4, E=None, nu=None, method="large", solver="static"):
    p = REV_C
    E = E or p.Es; nu = nu if nu is not None else p.nu
    root = Sofa.Core.Node("root")
    for pl in ["Sofa.Component.AnimationLoop","Sofa.Component.ODESolver.Backward","Sofa.Component.LinearSolver.Direct",
               "Sofa.Component.Topology.Container.Grid","Sofa.Component.StateContainer","Sofa.Component.Mass",
               "Sofa.Component.SolidMechanics.FEM.Elastic","Sofa.Component.MechanicalLoad","Sofa.Component.Constraint.Projective"]:
        root.addObject("RequiredPlugin", name=pl)
    root.addObject("DefaultAnimationLoop"); root.gravity=[0,0,0]; root.dt=1.0
    s = root.addChild("b")
    s.addObject("StaticSolver", newton_iterations=10)
    s.addObject("SparseLDLSolver", template="CompressedRowSparseMatrixMat3x3d")
    s.addObject("RegularGridTopology", nx=nx, ny=ny, nz=nz, min=[0,-p.W/2,0], max=[L,p.W/2,p.H])
    mo = s.addObject("MechanicalObject")
    s.addObject("UniformMass", totalMass=0.01)
    s.addObject("HexahedronFEMForceField", youngModulus=E, poissonRatio=nu, method=method)
    idx = np.arange(nx*ny*nz).reshape(nz, ny, nx)
    s.addObject("FixedProjectiveConstraint", indices=idx[:, :, 0].ravel().tolist())
    tip = idx[:, :, -1].ravel()
    s.addObject("ConstantForceField", indices=tip.tolist(), forces=[[0, P/len(tip), 0]]*len(tip))
    Sofa.Simulation.init(root); Sofa.Simulation.animate(root, 1.0)
    x = mo.position.array(); x0 = mo.rest_position.array()
    d = (x[tip, 1] - x0[tip, 1]).mean()
    I = p.H * p.W**3 / 12
    return d / (P * L**3 / (3 * E * I))

if __name__ == "__main__":
    for m in [(41,3,4),(41,5,4),(81,3,4),(81,5,4),(81,9,4),(161,9,4)]:
        print(m, "FEM / beam deflection = %.3f" % cantilever(*m), flush=True)

"""Generate the InlineData rows in StructuralReferenceTests using NumPy and SciPy.
Run from the repository root with python scripts/structures/reference_beam.py.
Independent planar FE model with a clamped root and an optional prop at the right end.
"""
import numpy as np
from scipy.sparse import lil_matrix
from scipy.sparse.linalg import spsolve
from numpy.polynomial.legendre import leggauss

def reference(length, inertia, propped, force):
    count = 12
    h = length / count
    size = 2 * (count + 1)
    # Interpolate arbitrary cubics from end displacements and derivatives.
    coefficients = np.linalg.inv([[1, 0, 0, 0], [0, 1, 0, 0],
                                  [1, h, h*h, h**3], [0, 1, 2*h, 3*h*h]])
    k = np.zeros((4, 4))
    f = np.zeros(4)
    for x, w in zip(*leggauss(5)):
        z = (x + 1) * h / 2
        curvature = [0, 0, 2, 6*z] @ coefficients
        shape = [1, z, z*z, z**3] @ coefficients
        k += w*h/2 * 210e9 * inertia * np.outer(curvature, curvature)
        f -= w*h/2 * 9.81 * 8.0855 * shape
    stiffness = lil_matrix((size, size))
    loads = np.zeros(size)
    for e in range(count):
        ix = slice(2*e, 2*e+4)
        stiffness[ix, ix] += k
        loads[ix] += f
    loads[count] -= force
    free = np.arange(2, size)
    if propped:
        free = free[free != size-2]
    u = np.zeros(size)
    u[free] = spsolve(stiffness.tocsr()[free][:, free], loads[free])
    reactions = stiffness @ u - loads
    return u[count], u[-1], reactions[0], reactions[1]

if __name__ == "__main__":
    for length in (1, 2, 3):
        for strong in (0, 1):
            for prop in (0, 1):
                for load in (0, 250):
                    values = reference(length, (15.9, 171)[strong]*1e-8, prop, load)
                    fields = ", ".join(f"{n:.11g}" for n in values)
                    print(f"    [InlineData({length}, {strong}, {prop}, {load}, {fields})]")

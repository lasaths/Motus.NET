import unittest
import numpy as np
from scipy.integrate import solve_bvp
from corotational import Frame, rotate, norm


def beam(n):
    return Frame([[i/n,0,0] for i in range(n+1)], [[i,i+1] for i in range(n)], [0], 1e5,1,1)


class Checks(unittest.TestCase):
    def test_rigid_motion(self):
        m = beam(3)
        v = np.array([.7,-.4,.8])
        q = np.tile(np.r_[0.,0.,0.,v], (4,1))
        q[:,:3] = m.x@rotate(v).T-m.x+[1,2,3]
        self.assertLess(m.energy(q[m.edges]).max(), 1e-22)

    def test_bending(self):
        # Independent extensible planar elastica with unit dead tip load.
        def ode(s, y):
            a, curvature = y
            return np.array([curvature,-np.cos(a)*(1+np.sin(a)/1e5)])
        x = np.linspace(0,1,101)
        sol = solve_bvp(ode, lambda a,b: [a[0], b[1]], x, np.zeros((2,len(x))),tol=1e-9)
        self.assertTrue(sol.success)
        a = sol.sol(np.linspace(0,1,10001))[0]
        ref = np.trapezoid(np.sin(a)*(1+np.sin(a)/1e5),dx=.0001)
        errors = []
        for n in (4,8,16):
            m = beam(n)
            f = np.zeros_like(m.x.repeat(2,axis=1))
            f[-1,1] = 1
            q,r = m.solve(f)
            self.assertAlmostEqual(r[0,1],-1,places=5)
            self.assertAlmostEqual(r[0,5],-1-q[-1,0],places=5)
            errors.append(abs(q[-1,1]-ref))
            self.assertAlmostEqual(m.solve(f,linear=True)[0][-1,1],1/3,places=5)
        print("Elastica reference and absolute errors",ref,errors)
        self.assertTrue(errors[0]>errors[1]>errors[2])
        self.assertLess(errors[-1],1e-4)

    def test_twist_and_failure(self):
        m = beam(3)
        f = np.zeros((4,6))
        f[-1,3] = .25
        self.assertAlmostEqual(m.solve(f)[0][-1,3],.25,places=5)
        with self.assertRaisesRegex(RuntimeError,"iteration limit"):
            m.solve(f,cap=1)
        f[-1,3] = np.nan
        with self.assertRaises(ValueError):
            m.solve(f)

if __name__ == "__main__":
    unittest.main()

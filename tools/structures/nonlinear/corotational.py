"""Experimental static 3D circular beams. SI units, global rotation vectors."""
import numpy as np
from scipy.spatial.transform import Rotation


def rotate(v):
    return Rotation.from_rotvec(v.reshape(-1, 3)).as_matrix().reshape(*v.shape[:-1], 3, 3)


def norm(x):
    return np.linalg.norm(x, axis=-1)


def unit(x):
    return x / norm(x)[..., None]


class Frame:
    """Rigid joints, fixed nodes, isotropic bending, small local strains."""
    def __init__(self, nodes, edges, fixed, ea, ei, gj, offsets=None):
        self.x = np.asarray(nodes, float)
        self.edges = np.asarray(edges, int)
        self.k = np.array([ea, ei, gj])
        if not np.all(np.isfinite(self.k)) or min(self.k) <= 0 or not np.isfinite(self.x).all():
            raise ValueError("Invalid coordinates or stiffness")
        self.ids = (6*self.edges[..., None]+np.arange(6)).reshape(-1, 12)
        self.free = np.flatnonzero(np.repeat(~np.isin(np.arange(len(nodes)), fixed), 6))
        a, b = self.x[self.edges].transpose(1, 0, 2)
        self.offset = np.zeros((len(edges), 2, 3)) if offsets is None else np.asarray(offsets)
        self.chord = b-a+self.offset[:, 1]-self.offset[:, 0]
        self.length = norm(self.chord)
        if not np.all(self.length > 1e-8):
            raise ValueError("Degenerate member")
        e = unit(self.chord)
        y = unit(np.cross(np.eye(3)[np.argmin(abs(e), axis=1)], e))
        self.axes = np.stack((e, y, np.cross(e, y)), axis=-1)

    def strain(self, q):
        # End sections follow their nodes. The moving frame follows the chord
        # and the mean transverse director, removing common rigid rotation.
        r = rotate(q[..., 3:])
        ends = q[..., :3] + ((r-np.eye(3)) @ self.offset[..., None])[..., 0]
        chord = self.chord + ends[..., 1, :] - ends[..., 0, :]
        sections = r @ self.axes[:, None]
        x = unit(chord)
        z = unit(np.cross(x, sections[..., 1].sum(axis=-2)))
        basis = np.stack((x, np.cross(z, x), z), axis=-1)
        rel = basis.swapaxes(-1, -2)[..., None, :, :] @ sections
        angles = Rotation.from_matrix(rel.reshape(-1, 3, 3)).as_rotvec().reshape(q.shape[:-1]+(3,))
        return norm(chord)-self.length, angles

    def energy(self, q):
        dl, a = self.strain(q)
        ea, ei, gj = self.k
        u, v = a[..., 0, 1:], a[..., 1, 1:]
        twist = a[..., 1, 0]-a[..., 0, 0]
        return (ea*dl**2 + gj*twist**2 + 4*ei*(u*u+u*v+v*v).sum(axis=-1))/(2*self.length)

    def system(self, q, tangent=True):
        # Central differences of element energy. Translational steps scale with length.
        local = q[self.ids].reshape(-1, 2, 6)
        h = np.tile(np.column_stack([self.length]*3+[np.ones_like(self.length)]*3), 2)*2e-6
        step = (np.eye(12)[:, None, :]*h).reshape(12, -1, 2, 6)
        plus, minus = self.energy(local+step), self.energy(local-step)
        g = np.zeros_like(q)
        np.add.at(g, self.ids, (plus-minus).T/(2*h))
        if not tangent:
            return g
        i, j = np.triu_indices(12, 1)
        p, m = step[i]+step[j], step[i]-step[j]
        cross = (self.energy(local+p)+self.energy(local-p)-self.energy(local+m)-self.energy(local-m)).T
        k = np.zeros((len(local), 12, 12))
        k[:, i, j] = k[:, j, i] = cross/(4*h[:, i]*h[:, j])
        k[:, range(12), range(12)] = (plus+minus-2*self.energy(local)).T/h**2
        # Enforce exact translation invariance despite differencing roundoff.
        k[:,6:9,:] = -k[:,:3,:]
        k[:,:,6:9] = -k[:,:,:3]
        K = np.zeros((q.size, q.size))
        np.add.at(K, (self.ids[:, :, None], self.ids[:, None, :]), k)
        return g, K

    def linear_strain(self, q):
        local = q.flatten()[self.ids].reshape(-1, 2, 6)
        plus, minus = self.strain(local*1e-5), self.strain(-local*1e-5)
        return tuple((a-b)/2e-5 for a,b in zip(plus,minus))

    def solve(self, loads, steps=8, cap=30, linear=False, eccentric=None):
        # A force at a rigidly attached offset has potential -F dot R(theta) offset.
        def potential(theta):
            return -(rotate(theta) @ lever) @ force

        if eccentric is not None:
            node, lever, force = eccentric
            idx = np.arange(3)+node*6+3
            if not np.isfinite([lever,force]).all() or not 0 <= node < len(self.x):
                raise ValueError("Invalid eccentric force")
        
        f = np.asarray(loads, float).flatten()
        if f.size != self.x.size*2 or not np.isfinite(f).all() or steps < 1:
            raise ValueError("Invalid nodal loads or increments")
        q = np.zeros_like(f)
        free = self.free
        if eccentric is not None:
            f[node*6:node*6+3] += force
        for level in range(1, steps+1):
            target = f if linear else f*level/steps
            for iteration in range(cap):
                g, K = self.system(q)
                if eccentric is not None:
                    h = 1e-4
                    e = np.eye(3)*h
                    t = q[idx]
                    factor = 1 if linear else level/steps
                    g[idx] += factor*(potential(t+e)-potential(t-e))/(2*h)
                    if not linear:
                        p, m = e[:,None]+e, e[:,None]-e
                        K[np.ix_(idx,idx)] += factor*(potential(t+p)+potential(t-p)
                            -potential(t+m)-potential(t-m))/(4*h*h)
                residual = (target-g)[free]
                try:
                    L = np.linalg.cholesky(K[np.ix_(free, free)])
                except np.linalg.LinAlgError as error:
                    raise RuntimeError(f"Non-positive tangent at increment {level}") from error
                if max(abs(residual)) <= 2e-6 and not linear:
                    break
                dq = np.zeros_like(q)
                dq[free] = np.linalg.solve(L.T, np.linalg.solve(L, residual))
                if linear:
                    return dq.reshape(-1, 6), (K@dq+g-target).reshape(-1, 6)
                initial = self.energy(q[self.ids].reshape(-1, 2, 6)).sum()
                for cut in range(16):
                    delta = dq*2.**(-cut)
                    trial = q+delta
                    change = self.energy(trial[self.ids].reshape(-1, 2, 6)).sum()-initial-target@delta
                    if eccentric is not None:
                        change += factor*(potential(trial[idx])-potential(q[idx]))
                    if change <= -1e-4*residual@delta[free]+1e-13:
                        q = trial
                        break
                else:
                    raise RuntimeError(f"Line search failed at increment {level}")
            else:
                raise RuntimeError(f"Newton iteration limit at increment {level}")
        return q.reshape(-1, 6), (g-f).reshape(-1, 6)

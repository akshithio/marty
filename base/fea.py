"""Two small solvers. Frame is bars and springs for the whole base, Solid is a meshed plate or shaft. Units are mm, N, MPa."""
import contextlib
import os
import tempfile

import cadquery as cq
import gmsh
import numpy as np
import pyamg
import scipy.sparse as sp
import scipy.sparse.linalg as spl
import skfem
from skfem.helpers import ddot, eye, sym_grad, trace
from skfem.models.elasticity import lame_parameters


class Frame:
    """3D bars between named points, rigid arms, and springs, all with six motions per point."""

    def __init__(self):
        self.p, self.K, self.M, self.bars = [], [], [], []

    def node(self, xyz):
        self.p.append(np.asarray(xyz, float))
        return len(self.p) - 1

    def _add(self, dofs, k, store=None):
        (self.K if store is None else store).append((np.asarray(dofs), k))

    @staticmethod
    def axes(d, up=(0, 0, 1)):
        x = d / np.linalg.norm(d)
        u = np.asarray(up, float)
        if abs(x @ u) > 0.99:
            u = np.array([1.0, 0, 0])
        y = np.cross(u, x)
        y /= np.linalg.norm(y)
        return np.array([x, y, np.cross(x, y)])

    def bar(self, a, b, sec, n=1, name=''):
        """sec = dict(E, G, A, Iy, Iz, J, rho). Split into n pieces so the swaying shapes come out right."""
        ids = [a] + [self.node(self.p[a] + (self.p[b] - self.p[a]) * i / n) for i in range(1, n)] + [b]
        for i, j in zip(ids, ids[1:]):
            d = self.p[j] - self.p[i]
            L, R = np.linalg.norm(d), self.axes(d)
            E, G, A, Iy, Iz, J = (sec[k] for k in ('E', 'G', 'A', 'Iy', 'Iz', 'J'))
            k = np.zeros((12, 12))
            for u, v, s in ((0, 6, E * A / L), (3, 9, G * J / L)):
                k[np.ix_([u, v], [u, v])] += s * np.array([[1, -1], [-1, 1]])
            for (w1, r1, w2, r2), I, sg in (((1, 5, 7, 11), Iz, 1), ((2, 4, 8, 10), Iy, -1)):
                s = E * I / L**3
                k[np.ix_([w1, r1, w2, r2], [w1, r1, w2, r2])] += s * np.array(
                    [[12, sg * 6 * L, -12, sg * 6 * L], [sg * 6 * L, 4 * L * L, -sg * 6 * L, 2 * L * L],
                     [-12, -sg * 6 * L, 12, -sg * 6 * L], [sg * 6 * L, 2 * L * L, -sg * 6 * L, 4 * L * L]])
            T = np.kron(np.eye(4), R)
            dofs = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6]
            self._add(dofs, T.T @ k @ T)
            m = sec['rho'] * A * L / 2 / 1000  # tonnes so that N, mm, s agree
            self._add(dofs, np.diag([m, m, m, m * 1e2, m * 1e2, m * 1e2] * 2), self.M)
            self.bars.append((name, i, j, sec, R, T, k, dofs))
        return ids

    def spring(self, a, b, kt, kr, R=None):
        """Six springs between two points at the same place. kt N/mm and kr N mm/rad, each a number or three."""
        R = np.eye(3) if R is None else R
        k = np.diag(np.r_[np.ones(3) * kt, np.ones(3) * kr])
        T = np.kron(np.eye(2), R)
        k = T.T @ k @ T
        # carry the moment of a small gap between the points
        g = self.p[b] - self.p[a]
        X = np.eye(6)
        X[:3, 3:] = -np.array([[0, -g[2], g[1]], [g[2], 0, -g[0]], [-g[1], g[0], 0]])
        B = np.hstack([-X, np.eye(6)])
        self._add(np.r_[6 * a:6 * a + 6, 6 * b:6 * b + 6], B.T @ k @ B)

    def mass(self, a, kg):
        self._add(np.r_[6 * a:6 * a + 6], np.diag([kg / 1000] * 3 + [1e-6] * 3), self.M)

    def _mat(self, store):
        n = 6 * len(self.p)
        r, c, v = [], [], []
        for d, k in store:
            r.append(np.repeat(d, len(d)))
            c.append(np.tile(d, len(d)))
            v.append(k.ravel())
        return sp.csc_matrix((np.concatenate(v), (np.concatenate(r), np.concatenate(c))), (n, n))

    def solve(self, loads, fixed):
        """loads {node: six numbers}, fixed [(node, motions)]. Returns the motion of every point."""
        n = 6 * len(self.p)
        K, f = self._mat(self.K), np.zeros(n)
        for a, v in loads.items():
            f[6 * a:6 * a + 6] += v
        free = np.setdiff1d(np.arange(n), [6 * a + m for a, ms in fixed for m in ms])
        u = np.zeros(n)
        u[free] = spl.spsolve(K[np.ix_(free, free)], f[free])
        self.u, self.R = u, K @ u - f
        return u.reshape(-1, 6)

    def jolt(self, loads, at):
        """A short hit on a base that is free to move: its own weight is what pushes back. Held at one point only to fix where it is."""
        n = 6 * len(self.p)
        K, M, f = self._mat(self.K), self._mat(self.M), np.zeros(n)
        for a, v in loads.items():
            f[6 * a:6 * a + 6] += v
        p = np.array(self.p) - self.p[at]
        R = np.zeros((n, 6))
        for k in range(3):
            R[k::6, k] = R[3 + k::6, 3 + k] = 1.0
            R[:, 3 + k] += np.c_[np.cross(np.eye(3)[k], p), np.zeros((len(p), 3))].ravel()
        f = f - M @ R @ np.linalg.solve(R.T @ (M @ R), R.T @ f)
        free = np.setdiff1d(np.arange(n), np.arange(6 * at, 6 * at + 6))
        u = np.zeros(n)
        u[free] = spl.spsolve(K[np.ix_(free, free)], f[free])
        return u.reshape(-1, 6)

    def stress(self, c=20.0):
        """Highest bending plus axial stress in each named bar, at c mm from its middle."""
        out = {}
        for name, i, j, s, R, T, k, dofs in self.bars:
            q = k @ T @ self.u[dofs]
            for e in (q[:6], q[6:]):
                v = abs(e[0]) / s['A'] + c * (abs(e[4]) / s['Iy'] + abs(e[5]) / s['Iz'])
                out[name] = max(out.get(name, 0), v)
        return out

    def ends(self, name):
        """Forces and moments (N, N mm) in a bar's own axes at both ends of each piece."""
        return [(k @ T @ self.u[dofs]) for nm, i, j, s, R, T, k, dofs in self.bars if nm == name]

    def modes(self, fixed, count=4):
        n = 6 * len(self.p)
        K, M = self._mat(self.K), self._mat(self.M) + 1e-12 * sp.eye(n)
        free = np.setdiff1d(np.arange(n), [6 * a + m for a, ms in fixed for m in ms])
        w, _ = spl.eigsh(K[np.ix_(free, free)], count, M[np.ix_(free, free)].tocsc(), sigma=0)
        return np.sqrt(np.abs(np.sort(w))) / 2 / np.pi


@contextlib.contextmanager
def _quiet():
    gmsh.initialize(interruptible=False)
    gmsh.option.setNumber('General.Terminal', 0)
    try:
        yield
    finally:
        gmsh.finalize()


class Solid:
    """A meshed part. Faces are picked by where they are, then held or pushed."""

    def __init__(self, shape, size, E, nu=0.33, fine=None):
        with tempfile.TemporaryDirectory() as t:
            f = os.path.join(t, 'p.step')
            cq.exporters.export(cq.Workplane(obj=shape) if not isinstance(shape, cq.Workplane) else shape, f)
            with _quiet():
                gmsh.model.occ.importShapes(f)
                gmsh.model.occ.synchronize()
                gmsh.option.setNumber('Mesh.MeshSizeMax', size)
                gmsh.option.setNumber('Mesh.MeshSizeMin', size / 4)
                gmsh.option.setNumber('Mesh.MeshSizeFromCurvature', fine or 9)
                gmsh.model.mesh.generate(3)
                gmsh.model.mesh.optimize('Netgen')
                tag, xyz, _ = gmsh.model.mesh.getNodes()
                et, _, en = gmsh.model.mesh.getElements(3)
                T = en[list(et).index(4)].reshape(-1, 4)
                pos = np.zeros(int(tag.max()) + 1, int)
                pos[tag.astype(int)] = np.arange(len(tag))
                P, T = xyz.reshape(-1, 3), pos[T.astype(int)]
        used = np.unique(T)
        new = np.zeros(len(P), int)
        new[used] = np.arange(len(used))
        self.mesh = skfem.MeshTet(P[used].T.copy(), new[T].T.copy())
        self.basis = skfem.Basis(self.mesh, skfem.ElementVector(skfem.ElementTetP2()), intorder=2)
        lam, mu = lame_parameters(E, nu)
        self.C = lambda e: 2 * mu * e + lam * eye(trace(e), 3)
        self.K = skfem.BilinearForm(lambda u, v, w: ddot(self.C(sym_grad(u)), sym_grad(v))).assemble(self.basis)
        self.f = np.zeros(self.basis.N)
        self.held = []

    def faces(self, where):
        m = self.mesh
        mid = m.p[:, m.facets].mean(1)
        F = m.boundary_facets()
        return F[where(*mid[:, F])]

    def dofs(self, F, motions=(0, 1, 2)):
        v = np.unique(self.mesh.facets[:, F])
        e = np.unique(self.mesh.f2e[:, F])
        return np.concatenate([self.basis.nodal_dofs[i, v] for i in motions] + [self.basis.edge_dofs[i, e] for i in motions])

    def hold(self, where, motions=(0, 1, 2)):
        """Faces that can't move. where takes x, y, z of every face's middle."""
        F = self.faces(where)
        assert len(F), 'nothing held'
        self.held.append(self.dofs(F, motions))

    def push(self, where, force=(0, 0, 0), moment=(0, 0, 0), about=None):
        """A total force and turning force spread over the faces like a rigid pad would. about is the point the force acts at."""
        F = self.faces(where)
        assert len(F), 'nothing pushed'
        fb = skfem.FacetBasis(self.mesh, self.basis.elem, facets=F, intorder=4)
        x, w = fb.default_parameters()['x'].value, fb.dx
        A = w.sum()
        c = (x * w).sum((1, 2)) / A
        r = x - c[:, None, None]
        J = np.einsum('kij,kij,ij->', r, r, w) * np.eye(3) - np.einsum('kij,lij,ij->kl', r, r, w)
        m = np.asarray(moment, float) + (0 if about is None else np.cross(np.asarray(about, float) - c, force))
        a = np.linalg.pinv(J, rcond=1e-6) @ m
        t = np.asarray(force, float)[:, None, None] / A + np.cross(a, r, axisa=0, axisb=0, axisc=0)
        self.f += skfem.LinearForm(lambda v, w: sum(t[i] * v[i] for i in range(3))).assemble(fb)

    def solve(self):
        D = np.unique(np.concatenate(self.held))
        I = np.setdiff1d(np.arange(self.basis.N), D)
        K = self.K[I][:, I].tocsr()
        u = np.zeros(self.basis.N)
        X = self.basis.doflocs
        B = np.zeros((self.basis.N, 6))  # sliding and turning as one piece, which the solver has to know about
        part = np.zeros(self.basis.N, int)
        for i in range(3):
            part[self.basis.nodal_dofs[i]] = i
            part[self.basis.edge_dofs[i]] = i
        c = X - X.mean(1)[:, None]
        for i in range(3):
            B[part == i, i] = 1
        for k, (i, j) in enumerate(((0, 1), (1, 2), (2, 0))):
            B[part == i, 3 + k] = -c[j, part == i]
            B[part == j, 3 + k] = c[i, part == j]
        ml = pyamg.smoothed_aggregation_solver(K, B=B[I], max_coarse=300)
        left = []
        u[I] = ml.solve(self.f[I], tol=1e-8, accel='cg', maxiter=400, residuals=left)
        assert np.linalg.norm(K @ u[I] - self.f[I]) < 1e-5 * np.linalg.norm(self.f[I]), 'did not settle'
        self.u = u
        corners = np.array([[0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1.0]])
        e = sym_grad(skfem.Basis(self.mesh, self.basis.elem, quadrature=(corners, np.full(4, 1 / 24))).interpolate(u))
        s = self.C(e)
        n = np.zeros(self.mesh.p.shape[1])
        S = np.zeros((3, 3, len(n)))  # stress at every corner point, averaged over the pieces that share it
        np.add.at(n, self.mesh.t, 1)
        for i in range(3):
            for j in range(3):
                np.add.at(S[i, j], self.mesh.t, np.asarray(s[i, j]).T)
        S /= n
        d = S - np.eye(3)[:, :, None] * np.trace(S) / 3
        self.vm, self.at = np.sqrt(1.5 * (d * d).sum((0, 1))), self.mesh.p
        return self

    def worst(self, skip=None):
        """Highest stress and where, leaving out the points touching a held edge, where the math blows up."""
        v = self.vm.copy()
        if skip is not None:
            v[skip(*self.at)] = 0
        i = int(np.argmax(v))
        return float(v[i]), self.at[:, i].round(1)

    def moved(self, where):
        v = np.unique(self.mesh.facets[:, self.faces(where)])
        return self.u[self.basis.nodal_dofs[:, v]].mean(1)

    def most(self):
        return float(np.linalg.norm(self.u[self.basis.nodal_dofs], axis=0).max())


def check():
    """Both solvers against sums done by hand."""
    b, h, L, E, F = 20.0, 10.0, 200.0, 69000.0, 100.0
    I = b * h**3 / 12
    want = F * L**3 / 3 / E / I
    s = Solid(cq.Workplane().box(L, b, h, centered=(False, True, True)), 6, E)
    s.hold(lambda x, y, z: x < 1e-6)
    s.push(lambda x, y, z: x > L - 1e-6, (0, 0, -F))
    s.solve()
    got, sm = -s.moved(lambda x, y, z: x > L - 1e-6)[2], s.worst(lambda x, y, z: x < 20)[0]
    print(f'solid bar, end moves {got:.3f} mm, by hand {want:.3f}; stress 20 mm out {sm:.1f} MPa, by hand {F * (L - 20) * h / 2 / I:.1f}')
    sec = dict(E=E, G=E / 2.66, A=b * h, Iy=I, Iz=h * b**3 / 12, J=I, rho=2.7e-6)
    f = Frame()
    a, c = f.node((0, 0, 0)), f.node((L, 0, 0))
    f.bar(a, c, sec, 8)
    u = f.solve({c: [0, 0, -F, 0, 0, 0]}, [(a, range(6))])
    f1 = 3.5156 / 2 / np.pi * np.sqrt(E * I / (2.7e-9 * b * h * L**4))
    print(f'frame bar, end moves {-u[c][2]:.3f} mm, by hand {want:.3f}; first shake {f.modes([(a, range(6))])[0]:.1f} Hz, by hand {f1:.1f}')
    assert abs(got / want - 1) < 0.03 and abs(-u[c][2] / want - 1) < 0.01


if __name__ == '__main__':
    check()

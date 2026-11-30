"""A small solver for meshed parts. Units are mm, N, MPa."""
import contextlib
import os
import tempfile

import cadquery as cq
import gmsh
import numpy as np
import pyamg
import scipy.sparse.linalg as spl
import skfem
from skfem.helpers import ddot, eye, sym_grad, trace
from skfem.models.elasticity import lame_parameters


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
        off = lambda: np.linalg.norm(K @ u[I] - self.f[I]) / np.linalg.norm(self.f[I])
        for _ in range(5):
            u[I] = ml.solve(self.f[I], x0=u[I], tol=1e-8, accel='cg', maxiter=400)
            if off() < 1e-5:
                break
        else:
            u[I] = spl.spsolve(K.tocsc(), self.f[I])
        assert off() < 1e-5, 'did not settle'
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
    """The solver against sums done by hand."""
    b, h, L, E, F = 20.0, 10.0, 200.0, 69000.0, 100.0
    I = b * h**3 / 12
    want = F * L**3 / 3 / E / I
    s = Solid(cq.Workplane().box(L, b, h, centered=(False, True, True)), 6, E)
    s.hold(lambda x, y, z: x < 1e-6)
    s.push(lambda x, y, z: x > L - 1e-6, (0, 0, -F))
    s.solve()
    got, sm = -s.moved(lambda x, y, z: x > L - 1e-6)[2], s.worst(lambda x, y, z: x < 20)[0]
    print(f'solid bar, end moves {got:.3f} mm, by hand {want:.3f}; stress 20 mm out {sm:.1f} MPa, by hand {F * (L - 20) * h / 2 / I:.1f}')
    assert abs(got / want - 1) < 0.03 and abs(sm / (F * (L - 20) * h / 2 / I) - 1) < 0.03


if __name__ == '__main__':
    check()

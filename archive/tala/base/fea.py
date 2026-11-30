"""Three small solvers. Frame is bars and springs, Shells adds flat wooden panels, Solid is a meshed block. Units are mm, N, MPa."""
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


def dkt(x, y, D):
    """Bending of a thin flat triangle (Batoz 1980). Motions per corner: w, turn about x, turn about y."""
    x12, x23, x31 = x[0] - x[1], x[1] - x[2], x[2] - x[0]
    y12, y23, y31 = y[0] - y[1], y[1] - y[2], y[2] - y[0]
    l23, l31, l12 = x23**2 + y23**2, x31**2 + y31**2, x12**2 + y12**2
    A2 = x31 * y12 - x12 * y31
    P4, P5, P6 = -6 * x23 / l23, -6 * x31 / l31, -6 * x12 / l12
    t4, t5, t6 = -6 * y23 / l23, -6 * y31 / l31, -6 * y12 / l12
    q4, q5, q6 = 3 * x23 * y23 / l23, 3 * x31 * y31 / l31, 3 * x12 * y12 / l12
    r4, r5, r6 = 3 * y23**2 / l23, 3 * y31**2 / l31, 3 * y12**2 / l12
    K, Bs = np.zeros((9, 9)), []
    for s, e in ((0.5, 0), (0.5, 0.5), (0, 0.5)):
        Hxs = np.array([P6 * (1 - 2 * s) + (P5 - P6) * e, q6 * (1 - 2 * s) - (q5 + q6) * e, -4 + 6 * (s + e) + r6 * (1 - 2 * s) - e * (r5 + r6),
                        -P6 * (1 - 2 * s) + e * (P4 + P6), q6 * (1 - 2 * s) - e * (q6 - q4), -2 + 6 * s + r6 * (1 - 2 * s) + e * (r4 - r6),
                        -e * (P5 + P4), e * (q4 - q5), -e * (r5 - r4)])
        Hys = np.array([t6 * (1 - 2 * s) + e * (t5 - t6), 1 + r6 * (1 - 2 * s) - e * (r5 + r6), -q6 * (1 - 2 * s) + e * (q5 + q6),
                        -t6 * (1 - 2 * s) + e * (t4 + t6), -1 + r6 * (1 - 2 * s) + e * (r4 - r6), -q6 * (1 - 2 * s) - e * (q4 - q6),
                        -e * (t4 + t5), e * (r4 - r5), -e * (q4 - q5)])
        Hxe = np.array([-P5 * (1 - 2 * e) - s * (P6 - P5), q5 * (1 - 2 * e) - s * (q5 + q6), -4 + 6 * (s + e) + r5 * (1 - 2 * e) - s * (r5 + r6),
                        s * (P4 + P6), s * (q4 - q6), -s * (r6 - r4),
                        P5 * (1 - 2 * e) - s * (P4 + P5), q5 * (1 - 2 * e) + s * (q4 - q5), -2 + 6 * e + r5 * (1 - 2 * e) + s * (r4 - r5)])
        Hye = np.array([-t5 * (1 - 2 * e) - s * (t6 - t5), 1 + r5 * (1 - 2 * e) - s * (r5 + r6), -q5 * (1 - 2 * e) + s * (q5 + q6),
                        s * (t4 + t6), s * (r4 - r6), -s * (q4 - q6),
                        t5 * (1 - 2 * e) - s * (t4 + t5), -1 + r5 * (1 - 2 * e) + s * (r4 - r5), -q5 * (1 - 2 * e) - s * (q4 - q5)])
        B = np.array([y31 * Hxs + y12 * Hxe, -x31 * Hys - x12 * Hye, -x31 * Hxs - x12 * Hxe + y31 * Hys + y12 * Hye]) / A2
        K += B.T @ D @ B * A2 / 6
        Bs.append(B)
    return K, np.mean(Bs, 0)

def opt(x, y, E, h, b0=0.45):
    """In-plane stretching of a flat triangle with corner turning (Felippa 2003). Motions per corner: u, v, turn about z."""
    x12, x23, x31, y12, y23, y31 = x[0] - x[1], x[1] - x[2], x[2] - x[0], y[0] - y[1], y[1] - y[2], y[2] - y[0]
    x21, x32, x13, y21, y32, y13 = -x12, -x23, -x31, -y12, -y23, -y31
    A = (x21 * y31 - x31 * y21) / 2
    L21, L32, L13 = x21**2 + y21**2, x32**2 + y32**2, x13**2 + y13**2
    a = 1.5
    L = h / 2 * np.array([[y23, 0, x32], [0, x32, y23], [a / 6 * y23 * (y13 - y21), a / 6 * x32 * (x31 - x12), a / 3 * (x31 * y13 - x12 * y21)],
                          [y31, 0, x13], [0, x13, y31], [a / 6 * y31 * (y21 - y32), a / 6 * x13 * (x12 - x23), a / 3 * (x12 * y21 - x23 * y32)],
                          [y12, 0, x21], [0, x21, y12], [a / 6 * y12 * (y32 - y13), a / 6 * x21 * (x23 - x31), a / 3 * (x23 * y32 - x31 * y13)]])
    V = A * h
    Kb = L @ E @ L.T / V
    T = np.array([[x32, y32, 4 * A, x13, y13, 0, x21, y21, 0], [x32, y32, 0, x13, y13, 4 * A, x21, y21, 0], [x32, y32, 0, x13, y13, 0, x21, y21, 4 * A]]) / (4 * A)
    Te = np.array([[y23 * y13 * L21, y31 * y21 * L32, y12 * y32 * L13], [x23 * x13 * L21, x31 * x21 * L32, x12 * x32 * L13],
                   [(y23 * x31 + x32 * y13) * L21, (y31 * x12 + x13 * y21) * L32, (y12 * x23 + x21 * y32) * L13]]) / (4 * A * A)
    Q1 = 2 * A / 3 * np.array([[1 / L21, 2 / L21, 1 / L21], [0, 1 / L32, -1 / L32], [-1 / L13, -1 / L13, -2 / L13]])
    Q2 = 2 * A / 3 * np.array([[-2 / L21, -1 / L21, -1 / L21], [1 / L32, 1 / L32, 2 / L32], [-1 / L13, 0, 1 / L13]])
    Q3 = 2 * A / 3 * np.array([[1 / L21, -1 / L21, 0], [-1 / L32, -2 / L32, -1 / L32], [2 / L13, 1 / L13, 1 / L13]])
    Q4, Q5, Q6 = (Q1 + Q2) / 2, (Q2 + Q3) / 2, (Q3 + Q1) / 2
    N = Te.T @ E @ Te
    Kt = h * (Q4.T @ N @ Q4 + Q5.T @ N @ Q5 + Q6.T @ N @ Q6) * A  # averaged over the three edge midpoints by the 3/4 b0 factor
    return Kb + 0.75 * b0 * T.T @ Kt @ T, L.T / V


class Shells(Frame):
    """A frame that also has flat panels in it, each a mesh of thin triangles with their own stiffness along and across the grain."""

    def __init__(self):
        super().__init__()
        self.tris, self.at = [], {}

    @staticmethod
    def sheet(E1, E2, G, nu=0.1):
        d = 1 - nu * nu * E2 / E1
        return np.array([[E1 / d, nu * E2 / d, 0], [nu * E2 / d, E2 / d, 0], [0, 0, G]])

    def near(self, p):
        """The point at a place, shared by everything that meets there."""
        k = tuple(np.round(p, 2))
        if k not in self.at:
            self.at[k] = self.node(p)
        return self.at[k]

    def tri(self, i, j, k, ex, E, t, rho, name=''):
        """A flat triangle of thickness t. ex is the direction the grain runs."""
        p = np.array([self.p[i], self.p[j], self.p[k]])
        n = np.cross(p[1] - p[0], p[2] - p[0])
        A = np.linalg.norm(n) / 2
        n /= 2 * A
        e1 = np.asarray(ex, float)
        e1 = e1 - (e1 @ n) * n
        e1 /= np.linalg.norm(e1)
        R = np.array([e1, np.cross(n, e1), n])
        q = (p - p.mean(0)) @ R.T
        Kb, Bb = dkt(q[:, 0], q[:, 1], E * t**3 / 12)
        Km, Bm = opt(q[:, 0], q[:, 1], E, t)
        K = np.zeros((18, 18))
        ib = [6 * c + m for c in range(3) for m in (2, 3, 4)]
        im = [6 * c + m for c in range(3) for m in (0, 1, 5)]
        K[np.ix_(ib, ib)] += Kb
        K[np.ix_(im, im)] += Km
        T = np.kron(np.eye(6), R)
        d = np.r_[6 * i:6 * i + 6, 6 * j:6 * j + 6, 6 * k:6 * k + 6]
        K = T.T @ K @ T
        self._add(d, K)
        m = rho * A * t / 3 / 1000
        self._add(d, np.diag([m, m, m, m * t * t, m * t * t, m * t * t] * 3), self.M)
        self.tris.append((name, d, T, ib, im, Bb, Bm, E, t, K, (i, j, k)))

    def panel(self, name, us, vs, put, ex, E, t, rho, keep=lambda u, v: True):
        """A panel meshed on the lines us and vs. put turns (u, v) into a place, keep says which cells exist."""
        for a in range(len(us) - 1):
            for b in range(len(vs) - 1):
                if not keep((us[a] + us[a + 1]) / 2, (vs[b] + vs[b + 1]) / 2):
                    continue
                q = [self.near(put(us[i], vs[j])) for i, j in ((a, b), (a + 1, b), (a + 1, b + 1), (a, b + 1))]
                for c in ((0, 1, 2), (0, 2, 3)) if (a + b) % 2 else ((0, 1, 3), (1, 2, 3)):
                    self.tri(*(q[i] for i in c), ex, E, t, rho, name)

    def weight(self):
        """Gravity on everything that has mass, as a load on each point."""
        g = np.zeros(6 * len(self.p))
        g[2::6] = -9810.0
        W = (self._mat(self.M) @ g).reshape(-1, 6)
        return {i: np.r_[W[i][:3], 0, 0, 0] for i in range(len(W)) if np.abs(W[i]).max() > 1e-9}

    def panel_stress(self, u):
        """Highest stress in each panel, stretching plus bending at its surface, averaged over the triangles around each point so that one sharp corner doesn't rule."""
        u, sums = u.ravel(), {}
        for name, d, T, ib, im, Bb, Bm, E, t, K, ids in self.tris:
            v = T @ u[d]
            sm, sb = E @ (Bm @ v[im]), E @ (Bb @ v[ib]) * t / 2
            for n in ids:
                x = sums.setdefault((name, n), [np.zeros(3), np.zeros(3), 0])
                x[0], x[1], x[2] = x[0] + sm, x[1] + sb, x[2] + 1
        out = {}
        for (name, n), (sm, sb, k) in sums.items():
            for s in ((sm + sb) / k, (sm - sb) / k):
                vm = np.sqrt(s[0] ** 2 - s[0] * s[1] + s[1] ** 2 + 3 * s[2] ** 2)
                if vm > out.get(name, (0,))[0]:
                    out[name] = (float(vm), np.round(self.p[n]))
        return out

    def edge(self, u, name, axis, n, where, t, span=80.0):
        """The glued edge of a panel, on the points where(x, y, z) picks, running along axis, with n the direction that pulls it open and t the width of the glue. The hardest span of it: MPa pulling it open, stretching plus prying, and MPa sliding it."""
        u, f = u.ravel(), {}
        for nm, d, T, ib, im, Bb, Bm, E, h, K, ids in self.tris:
            if nm == name and any(where(*self.p[q]) for q in ids):
                r = (K @ u[d]).reshape(3, 6)
                for c, q in enumerate(ids):
                    if where(*self.p[q]):
                        f[q] = f.get(q, np.zeros(6)) + r[c]
        z = np.array([self.p[q][axis] for q in f])
        F = np.array(list(f.values()))
        best = (0.0, 0.0, 0.0)
        for x in sorted(z):
            for lo in (x, x - span):
                k = (z >= lo - 0.01) & (z <= lo + span + 0.01)
                if k.sum() < 2:
                    continue
                L = max(span, np.ptp(z[k])) if np.ptp(z) >= span else np.ptp(z)
                tot = F[k].sum(0)
                open_, slide = abs(tot[n]) / (t * L) + 6 * abs(tot[3 + axis]) / (t * t * L), np.hypot(*np.delete(tot[:3], n)) / (t * L)
                best = (max(best[0], open_), max(best[1], slide), x if open_ > best[0] else best[2])
        return best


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


def check_shells():
    """Panels against sums done by hand: a plate under even pressure, a deep strip on edge, a closed box bent and twisted."""
    E, nu, t, L = 10000.0, 0.3, 10.0, 400.0
    D = np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1 - nu) / 2]]) * E / (1 - nu**2)
    lines = lambda a, b, n: list(np.linspace(a, b, n + 1))
    ok = []

    def say(what, got, want):
        ok.append(abs(got / want - 1) < 0.04)
        print(f'{what} {got:.4g}, by hand {want:.4g}')

    f, n = Shells(), 16
    f.panel('p', lines(0, L, n), lines(0, L, n), lambda x, y: (x, y, 0), (1, 0, 0), D, t, 1e-6)
    load = {i: [0, 0, -0.01 * (L / n) ** 2 * (0.5 if x in (0, L) else 1) * (0.5 if y in (0, L) else 1), 0, 0, 0] for (x, y, z), i in f.at.items()}
    edge = [(i, (2,)) for (x, y, z), i in f.at.items() if x in (0, L) or y in (0, L)]
    u = f.solve(load, edge + [(f.at[(0, 0, 0)], (0, 1, 5)), (f.at[(L, 0, 0)], (1,))])
    say('plate, middle sinks', -u[f.at[(L / 2, L / 2, 0)]][2], 0.00406 * 0.01 * L**4 / (E * t**3 / 12 / (1 - nu**2)))
    f, H, P = Shells(), 50.0, 100.0
    f.panel('p', lines(0, L, 32), lines(0, H, 4), lambda x, y: (x, y, 0), (1, 0, 0), D, t, 1e-6)
    load = {i: [0, -P / 5, 0, 0, 0, 0] for (x, y, z), i in f.at.items() if x == L}
    u = f.solve(load, [(i, range(6)) for (x, y, z), i in f.at.items() if x == 0])
    say('strip on edge, end sinks', -np.mean([u[i][1] for i in load]), P * L**3 / 3 / E / (t * H**3 / 12) + 1.2 * P * L / (E / 2.6 * t * H))
    f, a, b, L, t = Shells(), 200.0, 120.0, 800.0, 6.0
    for k in (0, b):
        f.panel('p', lines(0, a, 10), lines(0, L, 40), lambda x, z: (x, k, z), (0, 0, 1), D, t, 1e-6)
    for k in (0, a):
        f.panel('p', lines(0, b, 6), lines(0, L, 40), lambda y, z: (k, y, z), (0, 0, 1), D, t, 1e-6)
    f.panel('p', lines(0, a, 10), lines(0, b, 6), lambda x, y: (x, y, L), (1, 0, 0), D, 40.0, 1e-6)
    c, fix = f.at[(a / 2, b / 2, L)], [(i, range(6)) for k, i in f.at.items() if k[2] == 0]
    u = f.solve({c: [0, 0, 0, 0, 0, 1e5]}, fix)
    say('box twist', np.mean([u[i][1] for k, i in f.at.items() if k[2] == L - 20 and k[0] == a]) / (a / 2), 1e5 * (L - 20) / (E / 2.6 * 4 * (a * b) ** 2 / (2 * (a + b) / t)))
    u = f.solve({c: [0, 1000, 0, 0, 0, 0]}, fix)
    say('box bend', u[c][1], 1000 * L**3 / 3 / E / (2 * a * t * (b / 2) ** 2 + 2 * t * b**3 / 12) + 1000 * L / (E / 2.6 * 2 * b * t))
    assert all(ok)


if __name__ == '__main__':
    check()
    check_shells()

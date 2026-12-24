"""Find a known robot inside a raw Gaussian splat: its position, scale and orientation, and its joint angles if you do not know them.

A raw splat has no units and no up. The search goes:
  1. find the flat surfaces; the robot stands on one of them
  2. take the things standing on it as candidates, and try the robot against each at many angles and sizes
  3. polish the best guesses with ICP that also moves the robot's joints
  4. score: how much of the robot's surface has splats on it, and how much of what stands there the robot explains
"""
import mujoco
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from .render import quat_to_mat
from .library import load_robot


def _thin(x, cell, *more):
    """One point per cell."""
    k = np.floor((x - x.min(0)) / cell).astype(np.int64)
    d = k.max(0) + 1
    _, i = np.unique((k[:, 0] * d[1] + k[:, 1]) * d[2] + k[:, 2], return_index=True)
    return (x[i],) + tuple(m[i] for m in more)


class Body:
    """The robot's surface as points with normals, posable by joint angles."""

    def __init__(self, robot, spacing=0.008):
        self.cfg, xml, s, link = load_robot(robot, clean_surface=True)
        self.spec = mujoco.MjSpec.from_file(xml)
        self.m = m = self.spec.compile()
        self.d = mujoco.MjData(m)
        body = np.array([m.body(l["body"]).id for l in self.cfg["links"]])[link]
        n = quat_to_mat(s["quat"].astype(float))[np.arange(len(link)), :, np.argmin(s["scale"], 1)]
        keep = []
        for b in np.unique(body):
            i = np.flatnonzero(body == b)
            keep.append(_thin(s["xyz"][i].astype(float), spacing, i)[1])
        keep = np.concatenate(keep)
        self.x, self.n, self.b = s["xyz"][keep].astype(float), n[keep], body[keep]
        self.dense = s["xyz"].astype(float), body
        self.arms = self.cfg.get("arms") or {}
        self.names = [j for a in self.arms.values() for j in a["joints"]]
        self.adr = np.array([m.joint(j).qposadr[0] for j in self.names], int)
        self.jid = np.array([m.joint(j).id for j in self.names], int)
        lim = np.array([m.joint(j).range if m.joint(j).limited[0] else [-np.pi, np.pi] for j in self.names]).reshape(-1, 2)
        self.lo, self.hi = np.maximum(lim.T[0], -np.pi), np.minimum(lim.T[1], np.pi)
        self._seen = None
        self.zoom = 1.0                 # small robots are enlarged while searching, so that one set of tolerances fits all
        self.home = np.clip(np.array(self.cfg.get("home", np.zeros(len(self.names)))), self.lo, self.hi)
        # which joints move which bodies
        up = np.zeros((m.nbody, len(self.names)), bool)
        for b in range(1, m.nbody):
            up[b] = up[m.body_parentid[b]] | (m.jnt_bodyid[self.jid] == b)
        self.moves = up[self.b]
        self.fingers = np.zeros(m.nbody, bool)
        for a in self.arms.values():
            for j in (a.get("gripper") or {}).get("pose", {}):
                self.fingers[m.jnt_bodyid[m.joint(j).id]] = True
        for b in range(1, m.nbody):
            self.fingers[b] |= self.fingers[m.body_parentid[b]]

    def pose(self, q, grip=None):
        self.d.qpos[self.adr] = q
        if grip is not None:
            for a, g in zip(self.arms.values(), np.broadcast_to(grip, (len(self.arms),))):
                for j, t in (a.get("gripper") or {}).get("pose", {}).items():
                    self.d.qpos[self.m.joint(j).qposadr[0]] = np.interp(g, np.linspace(0, 1, len(t)), t)
        mujoco.mj_kinematics(self.m, self.d)
        return self

    def points(self, x=None, b=None):
        x, b = (self.x, self.b) if x is None else (x, b)
        R = self.d.xmat.reshape(-1, 3, 3)
        return (np.einsum("ijk,ik->ij", R[b], x) + self.d.xpos[b]) * self.zoom

    def normals(self):
        return np.einsum("ijk,ik->ij", self.d.xmat.reshape(-1, 3, 3)[self.b], self.n)

    def seen(self):
        """How easily a camera walking around the robot sees each surface point, 0 to 1. Faces hidden inside or behind parts get 0."""
        if self._seen is None:
            rng, keep, zoom, self.zoom = np.random.default_rng(0), self.d.qpos.copy(), self.zoom, 1.0
            share, views = np.zeros(len(self.x)), 0
            for k in range(4):
                X = self.pose(np.clip(self.home + (k > 0) * rng.normal(0, 0.4, len(self.home)), self.lo, self.hi), 1.0).points()
                for e in np.radians([8, 32, 60]):
                    for a in np.arange(12) * np.pi / 6 + e:
                        d = np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])
                        u = np.array([-np.sin(a), np.cos(a), 0])
                        g = np.stack([X @ u, X @ np.cross(d, u)], 1) / 0.014
                        g = (g - g.min(0)).astype(int) + 1
                        z, front = X @ d, np.full(g.max(0) + 2, -np.inf)
                        np.maximum.at(front, (g[:, 0], g[:, 1]), z)
                        share += z > ndimage.maximum_filter(front, 3)[g[:, 0], g[:, 1]] - 0.022
                        views += 1
            self.d.qpos[:], self.zoom = keep, zoom
            mujoco.mj_kinematics(self.m, self.d)
            self._seen = np.clip(share / views / 0.2, 0, 1)
        return self._seen

    def jacobian(self, X, i, use):
        """d(point)/d(joint angle) for points X[i] = model points use[i]: (len(i), joints, 3)."""
        axis, anchor = self.d.xaxis[self.jid], self.d.xanchor[self.jid] * self.zoom
        J = np.cross(axis[None], X[i][:, None] - anchor[None])
        return J * self.moves[use[i]][..., None]


def flat_surfaces(x, n, count=9, seed=0):
    """Largest planes as (normal, offset, inlier mask). x: points, n: their normals."""
    rng = np.random.default_rng(seed)
    size = np.median(np.linalg.norm(x - np.median(x, 0), axis=1))
    eps, left, out = 0.02 * size, np.ones(len(x), bool), []
    for _ in range(count):
        idx = np.flatnonzero(left)
        if len(idx) < 0.04 * len(x):
            break
        sub = rng.choice(idx, min(6000, len(idx)), replace=False)
        seedp = rng.choice(idx, 1200)
        N, D = n[seedp], np.einsum("ij,ij->i", n[seedp], x[seedp])
        votes = ((np.abs(x[sub] @ N.T - D) < eps) & (np.abs(n[sub] @ N.T) > 0.92)).sum(0)
        k = np.argmax(votes)
        normal, off = N[k], D[k]
        for _ in range(4):
            on = left & (np.abs(x @ normal - off) < eps) & (np.abs(n @ normal) > 0.85)
            if on.sum() < 50:
                break
            c = x[on].mean(0)
            normal = np.linalg.svd(x[on] - c, full_matrices=False)[2][2] if on.sum() < 20000 else np.linalg.eigh(np.cov((x[on] - c).T))[1][:, 0]
            off = normal @ c
        on = np.abs(x @ normal - off) < eps
        if all(abs(normal @ a) < 0.985 or abs(abs(off) - abs(b)) > 2 * eps for a, b, _ in out):     # not the same surface again
            out.append((normal, off, on))
        left &= ~(np.abs(x @ normal - off) < 1.8 * eps)
    return out


def _upright(normal):
    z = normal / np.linalg.norm(normal)
    x = np.cross(z, [0, 0, 1.0]) if abs(z[2]) < 0.9 else np.cross(z, [0, 1.0, 0])
    x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z])


def _behind_walls(x, n, normal, on, planes, size):
    """Points on or behind big surfaces that are at right angles to this one, such as a wall next to the table."""
    out = np.zeros(len(x), bool)
    middle = np.median(x[on], 0)
    for w, off, inside in planes:
        if abs(w @ normal) > 0.25:
            continue
        face = inside & (np.abs(n @ w) > 0.85)
        if face.sum() < 300:
            continue
        cell = 0.04 * size
        c = np.floor(x[face] @ _upright(w).T[:, :2] / cell).astype(np.int64)
        c -= c.min(0)
        g = np.zeros(np.minimum(c.max(0) + 1, 2000), np.int32)
        ok = np.all(c < 2000, 1)
        np.add.at(g, tuple(c[ok].T), 1)
        lab, k = ndimage.label(g > 1)
        area = np.bincount(lab.ravel())[1:].max() * cell ** 2 if k else 0
        if area > 0.6 * size ** 2:                      # a wall, not a flat side of the robot
            side = np.sign(middle @ w - off)
            out |= (x @ w - off) * side < 0.05 * size
    return out


def _standing(p, on, size, skip):
    """Groups of points that stand on the plane z = 0. p: points in the plane's frame; on: which of them are the plane.

    Things that nearly touch can merge or fall apart, so this looks at two levels of detail.
    """
    out = []
    for cell, grow in ((0.028 * size, 1), (0.02 * size, 0)):
        base = p[on]
        if len(base) < 30:
            return []
        lo = np.percentile(base[:, :2], 1, 0) - 3 * cell
        hi = np.percentile(base[:, :2], 99, 0) + 3 * cell
        n = np.ceil((hi - lo) / cell).astype(int) + 1
        if n.max() > 900:
            continue
        ground = np.zeros(n, bool)
        g = np.floor((base[:, :2] - lo) / cell).astype(int)
        ok = np.all((g >= 0) & (g < n), 1)
        ground[tuple(g[ok].T)] = True
        ground = ndimage.binary_closing(np.pad(ground, 6), iterations=5)[6:-6, 6:-6]
        # one table at a time: the pieces of ground that hang together
        pieces, k = ndimage.label(ndimage.binary_opening(ground, iterations=2))
        c = np.floor((p[:, :2] - lo) / cell).astype(int)
        inside = np.all((c >= 0) & (c < n), 1)
        for piece in np.argsort(-np.bincount(pieces.ravel())[1:])[:2] + 1 if k else []:
            here = ndimage.binary_dilation(pieces == piece, iterations=2)
            if here.sum() < 60:
                continue
            on_it = inside.copy()
            on_it[inside] = here[tuple(c[inside].T)]
            above = on_it & (p[:, 2] > 0.035 * size) & ~skip
            if above.sum() < 40:
                continue
            nz = min(int(np.ceil(np.percentile(p[above, 2], 99.8) / cell)) + 2, 500)
            i = np.flatnonzero(above & (p[:, 2] < nz * cell))
            v = np.c_[c[i], np.floor(p[i, 2] / cell).astype(int)]
            vox = np.zeros((n[0], n[1], nz), bool)
            vox[tuple(v.T)] = True
            lab, m = ndimage.label(ndimage.binary_dilation(vox, iterations=1) if grow else vox, np.ones((3, 3, 3)))
            got = lab[tuple(v.T)]
            count = np.bincount(got, minlength=m + 1)
            for g in np.argsort(-count[1:])[:7] + 1:
                q = i[got == g]
                if len(q) >= 60 and p[q, 2].min() < 0.14 * size:
                    out.append(q)
    keep = []
    for q in sorted(out, key=lambda q: -len(q)):
        if all(abs(len(q) - len(k)) > 0.04 * len(k) or np.linalg.norm(p[q].mean(0) - p[k].mean(0)) > 0.02 * size for k in keep):
            keep.append(q)
    return keep[:12]


def _similar(s, R, t, x):
    return s * x @ R.T + t


class Fit:
    """splat -> robot frame: y = scale * R x + t. q: joint angles in radians. grip: 0..1 per arm."""

    def __init__(self, scale, R, t, q, grip=None):
        self.scale, self.R, self.t, self.q, self.grip = float(scale), R, t, q, grip
        self.cover = self.explain = self.score = 0.0
        self.table = None

    def matrix(self):
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = self.scale * self.R, self.t
        return T

    def apply(self, x):
        return _similar(self.scale, self.R, self.t, x)


def refine(body, data, fit, free, steps, radius, prior=0.0, fix_scale=False, links=None, upto=None):
    """ICP that moves the splat (scale, rotation, translation) and, if free, the robot's joints. radius: (first, last) in metres."""
    s, R, t, q = fit.scale, fit.R.copy(), fit.t.copy(), fit.q.copy()
    nq = len(q) if free else 0
    use = np.flatnonzero((links >= 0) & (links <= upto)) if links is not None else np.arange(len(body.x))
    for k in range(steps):
        r = radius[0] * (radius[1] / radius[0]) ** (k / max(1, steps - 1))
        body.pose(q, fit.grip)
        X, N = body.points()[use], body.normals()[use]
        Y = _similar(s, R, t, data)
        near = np.all((Y > X.min(0) - 2 * r) & (Y < X.max(0) + 2 * r), 1)
        if near.sum() < 30:
            break
        Yn = Y[near]
        d1, i1 = cKDTree(X).query(Yn, distance_upper_bound=2.2 * r)
        d2, i2 = cKDTree(Yn).query(X, distance_upper_bound=2.2 * r)
        a, b = np.isfinite(d1), np.isfinite(d2)
        if links is not None:                                               # part of the robot: other links' splats must not pull on it
            a &= upto > 90
            a[a] = d1[a] < r
        y = np.r_[Yn[a], Yn[i2[b]]]
        i = np.r_[i1[a], np.flatnonzero(b)]
        if len(i) < 40:
            break
        dist = np.r_[d1[a], d2[b]]
        w = (1 / (1 + (dist / (0.5 * r)) ** 2)) ** 2
        w[:a.sum()] *= len(X) / max(a.sum(), 1) if a.sum() > len(X) else 1
        x, n = X[i], N[i]
        c = X.mean(0)
        e = y - x
        # rows: along the normal, and weakly in every direction
        P = np.concatenate([n[:, None], 0.25 * np.tile(np.eye(3), (len(n), 1, 1))], 1)           # (m, 4, 3)
        yc = y - c
        D = np.zeros((len(i), 7 + nq, 3))
        D[:, 0] = yc
        D[:, 1:4] = np.cross(np.eye(3)[None], yc[:, None])
        D[:, 4:7] = np.eye(3)
        if nq:
            D[:, 7:] = -body.jacobian(X, i, use)
        J = np.einsum("mrk,mpk->mrp", P, D).reshape(-1, 7 + nq)
        res = np.einsum("mrk,mk->mr", P, e).ravel()
        W = np.repeat(w, 4)
        H = J.T @ (J * W[:, None])
        g = J.T @ (W * res)
        lam = np.r_[0.02, np.full(3, 0.02), np.full(3, 0.02), np.full(nq, 0.02)] * W.sum() * 0.05
        lam[0] += 1e12 if fix_scale else 0
        H[np.diag_indices_from(H)] += lam * 0.05
        if nq and prior:
            H[np.arange(7, 7 + nq), np.arange(7, 7 + nq)] += prior * W.sum()
            g[7:] += prior * W.sum() * (q - body.home)
        dz = -np.linalg.solve(H, g)
        dz = np.clip(dz, -0.25, 0.25)
        ds = np.exp(np.clip(dz[0], -0.1, 0.1))
        ds = np.clip(s * ds, 0.8 * fit.scale, 1.25 * fit.scale) / s          # never let the scan shrink into the robot
        ang = np.linalg.norm(dz[1:4])
        dR = np.eye(3)
        if ang > 1e-12:
            u = dz[1:4] / ang
            K = np.array([[0, -u[2], u[1]], [u[2], 0, -u[0]], [-u[1], u[0], 0]])
            dR = np.eye(3) + np.sin(ang) * K + (1 - np.cos(ang)) * K @ K
        t = ds * dR @ (t - c) + c + dz[4:7]
        s, R = s * ds, dR @ R
        if nq:
            q = np.clip(q + dz[7:], body.lo, body.hi)
    return Fit(s, R, t, q, fit.grip)


def score(body, data, stands, fit, tol=0.015):
    """cover: share of the robot's visible surface that has splats on it. explain: share of the standing things that is robot."""
    w = body.seen()
    body.pose(fit.q, fit.grip)
    X = body.points()
    Y = fit.apply(data)
    near = np.all((Y > X.min(0) - 0.05) & (Y < X.max(0) + 0.05), 1)
    if near.sum() < 30:
        return fit
    seen = X[:, 2] > X[:, 2].min() + 0.02
    fit.cover = float(np.average(cKDTree(Y[near]).query(X[seen], distance_upper_bound=tol)[0] < tol, weights=w[seen]))
    S = fit.apply(stands)
    fit.explain = float((cKDTree(X).query(S, distance_upper_bound=1.5 * tol)[0] < 1.5 * tol).mean())
    fit.score = 2 * fit.cover * fit.explain / max(fit.cover + fit.explain, 1e-9)
    return fit


class Chain:
    """One arm as a chain of hinges, posed for many joint guesses at once."""

    def __init__(self, body, name, per_link=70, grip=0.6, seed=0):
        rng = np.random.default_rng(seed)
        a = body.arms[name]
        self.idx = np.array([body.names.index(j) for j in a["joints"]])
        self.lo, self.hi = body.lo[self.idx], body.hi[self.idx]
        body.pose(np.zeros(len(body.names)), grip)
        X = body.points()
        self.axis, self.anchor = body.d.xaxis[body.jid[self.idx]].copy(), body.d.xanchor[body.jid[self.idx]] * body.zoom
        level = body.moves[:, self.idx].sum(1)
        root = body.m.jnt_bodyid[body.jid[self.idx[0]]]
        base = body.m.body_parentid[root]
        self.level = np.where(level > 0, level, np.where((body.b == base) | (base == 0), 0, -1))
        self.points = []
        for k in range(len(self.idx) + 1):
            i = np.flatnonzero(self.level == k)
            self.points.append(X[rng.permutation(i)[:per_link]])
        self.weight = np.array([min(len(np.flatnonzero(self.level == k)), 1500) ** 0.5 for k in range(len(self.idx) + 1)])
        self.foot = np.median(self.points[0][:, :2], 0) if len(self.points[0]) else self.anchor[0][:2]

    def turn(self, j, q):
        """Rigid motions (n,3,4) for joint j at angles q."""
        a, c = self.axis[j], self.anchor[j]
        K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
        R = np.eye(3) + np.sin(q)[:, None, None] * K + (1 - np.cos(q))[:, None, None] * (K @ K)
        return np.concatenate([R, (c - R @ c)[..., None]], 2)


def _then(A, B):
    """Compose rigid motions: every A followed inside by every B. (n,3,4) x (m,3,4) -> (n*m,3,4)."""
    R = np.einsum("nij,mjk->nmik", A[:, :, :3], B[:, :, :3])
    t = np.einsum("nij,mj->nmi", A[:, :, :3], B[:, :, 3]) + A[:, None, :, 3]
    return np.concatenate([R, t[..., None]], 3).reshape(-1, 3, 4)


def _on_splats(tree, chain, k, M, unit, foot, width):
    """How well link k sits on splats, for many guesses. unit: metres per tree unit; foot: robot origin in the tree's frame."""
    P = chain.points[k]
    if not len(P):
        return np.zeros(len(M))
    x = np.einsum("nij,pj->npi", M[:, :, :3], P) + M[:, None, :, 3]
    x = x / unit[:, None, None] + foot[:, None]
    r = width / unit
    d = tree.query(x.reshape(-1, 3), distance_upper_bound=2.2 * r.max(), workers=-1)[0].reshape(len(M), -1)
    return np.exp(-(np.minimum(d, 1e3 * r[:, None]) / r[:, None]) ** 2).mean(1)


def _grow(tree, chain, unit, foot, start=0, q0=None, beam=260, step=6.0, width=0.028, stop=None, band=None):
    """Grow the arm joint by joint. Returns guesses as (score, index of the starting guess, joint angles), best first."""
    n = len(chain.idx)
    stop = n if stop is None else stop
    N = len(unit)
    who = np.arange(N)
    Q = np.zeros((N, n)) if q0 is None else q0.copy()
    M = np.tile(np.eye(4)[:3], (N, 1, 1))
    total = np.zeros(N)
    for j in range(start):
        M = np.einsum("nij,njk->nik", M, np.concatenate([chain.turn(j, Q[:, j]), np.tile([[[0, 0, 0, 1.0]]], (N, 1, 1))], 1))
    for j in range(start, stop):
        deg = step if j < n - 2 else 10.0
        grid = np.arange(chain.lo[j], chain.hi[j] + 1e-6, np.radians(deg))
        M = _then(M, chain.turn(j, grid))
        who = np.repeat(who, len(grid))
        Q = np.repeat(Q, len(grid), 0)
        Q[:, j] = np.tile(grid, len(total))
        total = np.repeat(total, len(grid))
        s = np.empty(len(M))
        for c in range(0, len(M), 20000):
            e = slice(c, c + 20000)
            s[e] = _on_splats(tree, chain, j + 1, M[e], unit[who[e]], foot[who[e]], width)
        total = total + chain.weight[j + 1] * s
        # keep the best, but not many copies of the same guess
        order, got, taken, used = np.argsort(-total), [], {}, {}
        fair = beam // 5
        tip = M[:, :, :3] @ (chain.anchor[min(j + 1, n - 1)] if j + 1 < n else chain.points[n].mean(0)) + M[:, :, 3]
        for i in order[:beam * 40]:
            key = (who[i],) + tuple(np.round(tip[i] / 0.035).astype(int))
            g = None if band is None else band[who[i]]                      # no size of robot may crowd out the others
            if taken.get(key, 0) < 3 and (g is None or used.get(g, 0) < fair):
                taken[key] = taken.get(key, 0) + 1
                used[g] = used.get(g, 0) + 1
                got.append(i)
                if len(got) >= beam:
                    break
        got = np.array(got)
        M, who, Q, total = M[got], who[got], Q[got], total[got]
    top = chain.weight[start + 1:stop + 1].sum()
    return [(t / top, w, q) for t, w, q in zip(total, who, Q)]


def _heights(body, count, rng):
    """The range of heights the robot can have when it stands there in a normal pose."""
    h = []
    while len(h) < count:
        q = np.clip(body.home + rng.normal(0, 0.6, len(body.home)), body.lo, body.hi)
        X = body.pose(q, 1.0).points(body.x[::12], body.b[::12])
        if X[:, 2].min() > -0.03:
            h.append(np.percentile(X[:, 2], 99.5))
    return np.percentile(h, (1, 99))


def _feet(S, top, unit):
    """Places on the surface where something thick starts: candidate robot bases, in the tree's frame."""
    cell = 0.04 / unit
    low = S[(S[:, 2] > 0.02 / unit) & (S[:, 2] < 0.17 / unit)]
    if len(low) < 12:
        return np.zeros((0, 2))
    v = np.floor(low / [cell, cell, 0.03 / unit]).astype(int)
    v = np.unique(v, axis=0)
    xy, tall = np.unique(v[:, :2], axis=0, return_counts=True)
    o = xy.min(0)
    H = np.zeros(xy.max(0) - o + 5)
    H[tuple((xy - o + 2).T)] = tall
    H = ndimage.gaussian_filter(H, 1.0)
    i = np.argwhere((H == ndimage.maximum_filter(H, 3)) & (H > 0.3 * H.max()))
    i = i[np.argsort(-H[tuple(i.T)])][:6]
    return (i + o - 2 + 0.5) * cell


def _search(body, x, n, planes, size, rng, effort, say):
    """Unknown joint angles: grow the arm from its foot on everything that stands on a flat surface, at many scales."""
    h0, h1 = _heights(body, 300, rng)
    scales = np.exp(np.linspace(np.log(h0 * 0.97), np.log(h1 * 1.03), int(np.ceil(np.log(h1 / h0) / 0.05)) + 2))
    chains = {a: Chain(body, a) for a in body.arms}
    first = list(chains.values())[0]
    quick = Chain(body, list(chains)[0], per_link=26)
    pts = rng.permutation(np.flatnonzero(first.level >= 0))[:1000]
    out, todo = [], []
    for normal, off, on in planes:
        for sign in (1, -1):
            B = _upright(sign * normal)
            p = x @ B.T - [0, 0, sign * off]
            for grp in _standing(p, on, size, _behind_walls(x, n, normal, on, planes, size)):
                S = p[grp]
                top = np.percentile(S[:, 2], 99.5)
                wide = np.linalg.norm(S[:, :2] - np.median(S[:, :2], 0), axis=1).max()
                if len(grp) < 250 or top < 0.15 * wide:                     # too flat or too small to be an arm
                    continue
                todo.append((normal, off, sign, B, p, grp, top))
    different = []
    for t in sorted(todo, key=lambda t: -len(t[5])):                        # the same thing can turn up on several surfaces
        if all(len(np.intersect1d(t[5], u[5])) < 0.9 * max(len(t[5]), len(u[5])) or t[3][2] @ u[3][2] < 0.98 for u in different):
            different.append(t)
    todo = different[:int(14 * effort)]
    for normal, off, sign, B, p, grp, top in todo:
        S = p[grp]
        S = S if len(S) < 12000 else S[rng.permutation(len(S))[:12000]]
        tree = cKDTree(S)
        unit, foot = [], []
        for h in scales:
            u = h / top
            for c in _feet(S, top, u):
                for dx, dy in ((0, 0), (0.04, 0), (-0.04, 0), (0, 0.04), (0, -0.04)):
                    unit.append(u)
                    foot.append([c[0] + dx / u, c[1] + dy / u, 0])
        if not unit:
            continue
        unit, foot = np.array(unit), np.array(foot)
        foot[:, :2] -= first.foot / unit[:, None]
        # the foot and the first link barely change with the joints: use them to drop most guesses early
        still = np.tile(np.eye(4)[:3], (len(unit), 1, 1))
        s = _on_splats(tree, first, 0, still, unit, foot, 0.03) + _on_splats(tree, first, 1, still, unit, foot, 0.03)
        i = np.argsort(-s)[:120]
        unit, foot = unit[i], foot[i]
        band = np.floor(np.log(unit) / 0.15).astype(int)
        got = _grow(tree, quick, unit, foot, beam=360, step=9.0, width=0.034, band=band)
        T = S if len(S) < 1200 else S[rng.permutation(len(S))[:1200]]
        Tt, mine = cKDTree(T), []
        for sc, w, q in got[:140]:
            Q = body.home.copy()
            Q[first.idx] = q
            P = body.pose(Q, 0.6).points(body.x[pts], body.b[pts]) / unit[w] + foot[w]
            mine.append((_closeness(Tt, P, T, 0.03 / unit[w]), unit[w], B, foot[w], Q, grp, (sign * normal, sign * off), tree))
        mine.sort(key=lambda g: -g[0])
        few, seen = [], set()
        for m in mine:                                                      # a few different guesses from every object
            key = (round(np.log(m[1]) / 0.08), tuple(np.round(m[4][first.idx[1:4]] / 0.35).astype(int)))
            if key not in seen:
                seen.add(key)
                few.append(m)
        out += few[:int(7 * effort)]
    out.sort(key=lambda g: -g[0])
    out = out[:int(26 * effort)]
    say(f"  {len(todo)} things stand on a surface, {len(out)} ways the robot could be one of them")
    return out, chains


def _finish_arm(body, chain, tree, B, off, f, start, beam=130):
    """Search the joints from `start` on with everything before them fixed."""
    unit = np.array([f.scale])
    # robot frame -> the tree's frame (plane coordinates): undo the fit, then stand upright
    R = B @ f.R.T
    t = B @ (-f.R.T @ f.t) / f.scale - np.array([0, 0, off])
    turned = _Turned(tree, R)
    return _grow(turned, chain, unit, (R.T @ t)[None], start=start, q0=f.q[chain.idx][None], beam=beam)


class _Turned:
    """A KD-tree asked in a rotated frame."""

    def __init__(self, tree, R):
        self.tree, self.R = tree, R

    def query(self, x, **kw):
        return self.tree.query(x @ self.R.T, **kw)


def _closeness(tree, X, S, scale=0.02):
    """Quick two-way match between model points X and standing points S (tree is built on S): low if either has leftovers."""
    far = 4 * scale
    a = np.exp(-(np.minimum(tree.query(X, distance_upper_bound=far)[0], far) / scale) ** 2).mean()
    b = np.exp(-(np.minimum(cKDTree(X).query(S, distance_upper_bound=far)[0], far) / scale) ** 2).mean()
    return 2 * a * b / max(a + b, 1e-9)


def _second_arm(body, x, p, B, plane, size, f, first, second, rng, fine, taken):
    """Two-arm robots: the first arm is in place, the other one stands at a known distance from it."""
    body.pose(f.q, f.grip)
    a0, b0 = first.anchor[0][:2], second.anchor[0][:2]
    gap = b0 - a0
    Y = f.apply(x)
    off = f.R @ plane[0] * plane[1] * f.scale + f.t                         # a point of the surface, in the robot frame
    h = Y[:, 2] - off[2]
    near = np.abs(np.linalg.norm(Y[:, :2] - a0, axis=1) - np.linalg.norm(gap)) < 0.12
    S = Y[near & (h > 0.02) & (h < 0.2)] - [0, 0, off[2]]
    out = []
    for c in _feet(S, 0.2, 1.0) if len(S) > 30 else []:
        v = c - a0
        if abs(np.linalg.norm(v) - np.linalg.norm(gap)) > 0.07 * body.zoom:
            continue
        a = np.arctan2(gap[1], gap[0]) - np.arctan2(v[1], v[0])             # turn the whole robot until the second base is where it should be
        q = f.q.copy()
        j = first.idx[0]
        q[j] = (q[j] + a * np.sign(first.axis[0][2]) + np.pi) % (2 * np.pi) - np.pi
        if not body.lo[j] <= q[j] <= body.hi[j]:
            continue
        C, D = np.cos(a), np.sin(a)
        Rz = np.array([[C, -D, 0], [D, C, 0], [0, 0, 1]])
        o = np.r_[a0, 0]
        g = Fit(f.scale, Rz @ f.R, Rz @ (f.t - o) + o, q, f.grip)
        y = g.apply(x)
        z = y[:, 2] - off[2]
        T = y[(z > 0.02) & (z < 1.3) & (np.linalg.norm(y[:, :2] - b0, axis=1) < 1.1)]
        T = T[rng.permutation(len(T))[:9000]]
        if len(T) < 100:
            continue
        for t, _, qq in _grow(cKDTree(T), second, np.ones(1), np.zeros((1, 3)), beam=150, width=0.03)[:3]:
            Q = q.copy()
            Q[second.idx] = qq
            out.append((t, Fit(g.scale, g.R, g.t, Q, g.grip)))
    return [f for _, f in sorted(out, key=lambda o: -o[0])[:6]]


def _weak_link(body, chain, data, f):
    """The first link of the arm that has clearly fewer splats on it than the links before it."""
    body.pose(f.q, f.grip)
    X = body.points()
    Y = f.apply(data)
    near = np.linalg.norm(Y - X.mean(0), axis=1) < 1.5
    d = cKDTree(Y[near]).query(X, distance_upper_bound=0.015)[0] < 0.015
    cov = [d[chain.level == k].mean() if (chain.level == k).any() else np.nan for k in range(len(chain.idx) + 1)]
    ref = max(0.3, np.nanmax(cov))
    for k in range(1, len(cov)):
        if cov[k] < 0.6 * ref:
            return k
    return None


def _table_ahead(body, flat, f):
    """How much of the robot's workspace has table under it. flat: points of the surface the robot stands on."""
    ws = body.cfg.get("workspace", dict(x=[0.3, 0.6], y=[-0.25, 0.25]))
    y = f.apply(flat)
    c = 0.05
    lo, hi = np.array([ws["x"][0], ws["y"][0]]) * body.zoom, np.array([ws["x"][1], ws["y"][1]]) * body.zoom
    n = np.maximum(((hi - lo) / c).astype(int), 1)
    ij = np.floor((y[:, :2] - lo) / c).astype(int)
    ok = np.all((ij >= 0) & (ij < n), 1)
    return len(np.unique(ij[ok], axis=0)) / n.prod()


def _spin(body, data, stands, f, flat, arm=0):
    """Turning the first joint one way and the whole robot the other way changes only the look of the base.

    Pick the turn whose base matches best. If that is not decisive (a UR5 base is round), prefer the one with table in front
    of the robot, then the one closest to the home pose.
    """
    a0 = list(body.arms.values())[arm]
    j = body.names.index(a0["joints"][0])
    body.pose(f.q, f.grip)
    axis, anchor = body.d.xaxis[body.jid[j]].copy(), body.d.xanchor[body.jid[j]] * body.zoom
    if len(body.arms) != 1 or abs(axis[2]) < 0.99:
        return f
    up = np.sign(axis[2])
    options = []
    for a in np.r_[0, np.linspace(-np.pi, np.pi, 36, endpoint=False), (body.home[j] - f.q[j]) * up]:
        q = f.q.copy()
        q[j] = (q[j] + a * up + np.pi) % (2 * np.pi) - np.pi
        if not body.lo[j] - 1e-6 <= q[j] <= body.hi[j] + 1e-6:
            continue
        C, D = np.cos(a), np.sin(a)
        Rz = np.array([[C, -D, 0], [D, C, 0], [0, 0, 1]])
        g = score(body, data, stands, Fit(f.scale, Rz @ f.R, Rz @ (f.t - anchor) + anchor, q, f.grip))
        options.append((g.score, round(_table_ahead(body, flat, g) * 4), -abs(q[j] - body.home[j]), g))
    if not options:
        return f
    top = max(o[0] for o in options)
    return max((o for o in options if o[0] > top - 0.012), key=lambda o: o[1:3])[3]


def _half_turn(body, data, stands, f, flat):
    """Two equal arms also fit with left and right swapped and the station turned half way round.

    Keep the reading that fits better. If both fit, keep the one with table in front of the robot.
    """
    arms = list(body.arms.values())
    if len(arms) != 2 or len(arms[0]["joints"]) != len(arms[1]["joints"]):
        return f
    I = [[body.names.index(j) for j in a["joints"]] for a in arms]
    body.pose(np.zeros(len(body.names)), f.grip)
    face = []                                                               # which way each arm points when its first joint is at zero
    for i in I:
        b = body.m.jnt_bodyid[body.jid[i[0]]]
        x = body.d.xmat[b].reshape(3, 3)[:, 0]
        if abs(body.d.xaxis[body.jid[i[0]]][2]) < 0.99:
            return f
        face.append((np.arctan2(x[1], x[0]), np.sign(body.d.xaxis[body.jid[i[0]]][2])))
    mid = np.mean([body.d.xanchor[body.jid[i[0]]] for i in I], 0) * body.zoom
    q = f.q.copy()
    for a, b in ((0, 1), (1, 0)):                                           # arm a takes the place and the angles of arm b
        q[I[a]] = f.q[I[b]]
        turn = face[b][0] + face[b][1] * f.q[I[b][0]] + np.pi - face[a][0]
        q[I[a][0]] = (face[a][1] * turn + np.pi) % (2 * np.pi) - np.pi
    half, mid = np.diag([-1.0, -1.0, 1.0]), mid * [1, 1, 0]
    g = Fit(f.scale, half @ f.R, half @ (f.t - mid) + mid, np.clip(q, body.lo, body.hi), np.array(np.broadcast_to(f.grip, (2,)))[::-1].copy())
    g = score(body, data, stands, refine(body, data, g, True, 20, (0.03, 0.008), 0.0))
    f = score(body, data, stands, f)
    a, b = (_table_ahead(body, flat, h) for h in (f, g))
    if g.score > f.score + 0.02 or (g.score > f.score - 0.02 and b > a + 0.1):
        return g
    return f


def find(splat, robot, rad=None, grip=None, say=print, effort=1.0, seed=0):
    """Locate the robot. splat: dict from io.load. robot: built-in name or robot folder. rad: joint angles at capture, or None."""
    rng = np.random.default_rng(seed)
    body = Body(robot)
    good = (splat["alpha"] > 0.35) & np.isfinite(splat["xyz"]).all(1)
    x = splat["xyz"][good].astype(float)
    sc = splat["scale"][good]
    n = quat_to_mat(splat["quat"][good].astype(float))[np.arange(len(x)), :, np.argmin(sc, 1)]
    mid = np.median(x, 0)
    r = np.linalg.norm(x - mid, axis=1)
    size = np.median(r)
    ok = (r < 6 * size) & (sc.max(1) < 0.25 * size)
    x, n = _thin(x[ok], 0.012 * size, n[ok])
    if len(x) < 500:
        raise ValueError("This splat has too few solid Gaussians to find a robot in.")
    planes = flat_surfaces(x, n)
    say(f"  {len(planes)} flat surfaces found")
    fine = _thin(x, 0.01 * size)[0]
    g0 = 1.0 if grip is None else grip
    body.zoom = float(np.clip(0.5 / np.ptp(body.pose(body.home, 1.0).points()[:, 2]), 1, 2.5))
    f, grp, plane = (_known if rad is not None else _unknown)(body, x, n, planes, size, fine, rad, g0, rng, effort, say)
    d = _around(body, fine, x[grp], f, rng)
    if grip is None and body.fingers.any():                                 # the gripper opening whose fingers fit best
        f = _grip(body, d, f)
        f = score(body, d, x[grp], refine(body, d, f, rad is None, 20, (0.02, 0.006), 0.0))
    f = score(body, _thin(x, 0.004 * size)[0], x[grp], f)                     # the verdict uses the full scan
    f.scale, f.t, body.zoom = f.scale / body.zoom, f.t / body.zoom, 1.0
    nrm, off = plane
    m = f.R @ nrm
    c = f.t + f.scale * off * m                                             # a point of the table plane in the robot frame
    f.table = (m / np.linalg.norm(m), float(m @ c))
    f.known = rad is not None
    return f, body


def _around(body, fine, stands, f, rng):
    """The solid points within the robot's reach, thinned evenly."""
    i = np.flatnonzero(np.linalg.norm(f.apply(fine) - f.apply(stands).mean(0), axis=1) < (2.0 if len(body.arms) > 1 else 1.1))
    return fine[i if len(i) < 9000 else rng.permutation(i)[:9000]]


def _known(body, x, n, planes, size, fine, rad, g0, rng, effort, say):
    q = np.asarray(rad, float)
    X = body.pose(q, g0).points()
    X = X[rng.permutation(len(X))[:700]]
    hi = np.percentile(X[:, 2], 99.5)
    up = X[X[:, 2] > 0.35 * hi].mean(0)
    Xt = cKDTree(X)
    guesses = []
    for normal, off, on in planes:
        for sign in (1, -1):
            B = _upright(sign * normal)
            p = x @ B.T - [0, 0, sign * off]
            groups = _standing(p, on, size, _behind_walls(x, n, normal, on, planes, size))
            if len(body.arms) > 1 and len(groups) > 1:
                groups = [np.concatenate([groups[i], groups[j]]) for i in range(min(6, len(groups))) for j in range(i)] + groups[:3]
            for grp in groups:
                S = p[grp]
                S = S[rng.permutation(len(S))[:700]]
                St, top = cKDTree(S), np.percentile(S[:, 2], 99.0)
                for z in (1.0, 0.92, 1.08):
                    k = hi / top * z                                        # metres per splat unit
                    Sk = S * k
                    u = Sk[Sk[:, 2] > 0.35 * hi]
                    if len(u) < 10:
                        continue
                    for a in np.linspace(0, 2 * np.pi, 24, endpoint=False):
                        C, D = np.cos(a), np.sin(a)
                        Rz = np.array([[C, -D, 0], [D, C, 0], [0, 0, 1]])
                        t = np.r_[up[:2] - (Rz @ u.mean(0))[:2], 0]
                        d1 = np.minimum(Xt.query(Sk[:250] @ Rz.T + t, distance_upper_bound=0.1)[0], 0.1).mean()
                        if d1 > 0.075:
                            continue
                        d2 = np.minimum(St.query((X[:250] - t) @ Rz / k, distance_upper_bound=0.1 / k)[0] * k, 0.1).mean()
                        guesses.append((d1 + d2, Fit(k, Rz @ B, t - Rz @ np.r_[0, 0, k * sign * off], q, g0), grp, (sign * normal, sign * off), int(a / (np.pi / 2))))
    if not guesses:
        raise LookupError("Nothing standing on a flat surface looks like this robot in this pose.")
    guesses.sort(key=lambda g: g[0])
    picked, used = [], {}
    for g in guesses:                                                       # a few tries for every thing on the table, facing different ways
        for key, most in ((id(g[2]), 6), ((id(g[2]), g[4]), 2)):
            if used.get(key, 0) >= most:
                break
        else:
            for key in (id(g[2]), (id(g[2]), g[4])):
                used[key] = used.get(key, 0) + 1
            picked.append(g[:4])
        if len(picked) >= 36 * effort:
            break
    tried = []
    for _, f, g, pl in picked:
        d = _around(body, fine, x[g], f, rng)
        tried.append((score(body, d, x[g], refine(body, d, f, False, 14, (0.09, 0.03))), g, pl))
    tried.sort(key=lambda a: -a[0].score)
    say(f"  tried {len(tried)} places and turns, now polishing the best")
    best, full = None, _thin(x, 0.004 * size)[0]
    for f, g, pl in _different(tried, x, 6):
        d = _around(body, fine, x[g], f, rng)
        f = score(body, full, x[g], refine(body, d, f, False, 40, (0.05, 0.008)))
        if best is None or f.score > best[0].score:
            best = f, g, pl
        if best[0].score > 0.9:
            return best
    if len(body.arms) > 1:                                                  # two arms can look alike after half a turn
        f, g, pl = best
        half = np.diag([-1.0, -1.0, 1.0])
        f = Fit(f.scale, half @ f.R, half @ f.t, q, g0)
        d = _around(body, fine, x[g], f, rng)
        f = score(body, full, x[g], refine(body, d, f, False, 50, (0.09, 0.008)))
        if f.score > best[0].score:
            best = f, g, pl
    return best


def _different(tried, x, count):
    """The best fits that are not near copies of a better one."""
    out = []
    mid = x.mean(0)
    for a in tried:
        f = a[0]
        for b in out:
            h = b[0]
            turn = np.degrees(np.arccos(np.clip((np.trace(f.R.T @ h.R) - 1) / 2, -1, 1)))
            if turn < 25 and abs(np.log(f.scale / h.scale)) < 0.10 and np.linalg.norm((f.apply(mid[None]) - h.apply(mid[None]))[0]) < 0.12 * max(1.0, f.scale * np.linalg.norm(x.std(0))):
                break
        else:
            out.append(a)
            if len(out) == count:
                break
    return out


def _unknown(body, x, n, planes, size, fine, rad, g0, rng, effort, say):
    g0 = 0.6 if g0 == 1.0 else g0
    guesses, chains = _search(body, x, n, planes, size, rng, effort, say)
    if not guesses:
        raise LookupError("Nothing standing on a flat surface looks like this robot.")
    names = list(chains)
    first = chains[names[0]]
    light = Chain(body, names[0], per_link=34)
    two = len(names) > 1
    mine = np.flatnonzero(first.level >= 0)                                 # the points of the first arm
    tried = []
    for sc, k, B, foot, q, grp, plane, tree in guesses:
        f = Fit(k, B, -k * (foot + [0, 0, plane[1]]), q, g0)
        d = _around(body, fine, x[grp], f, rng)
        d = d if len(d) < 3500 else d[rng.permutation(len(d))[:3500]]
        pts = rng.permutation(mine)[:1200]
        S0 = x[grp][rng.permutation(len(grp))[:1200]]
        whole = refine(body, d, f, True, 8, (0.06, 0.03), 0.0, links=first.level if two else None, upto=99)
        S = whole.apply(S0)
        tried.append((_closeness(cKDTree(S), body.pose(whole.q, g0).points(body.x[pts], body.b[pts]), S), whole, grp, plane, tree, B))
        # settle the first three links on their own, then look for the rest of the arm again
        f = refine(body, d, f, True, 9, (0.05, 0.02), 0.0, fix_scale=True, links=first.level, upto=3)
        S = f.apply(S0)
        St = cKDTree(S)
        for t, _, qq in _finish_arm(body, light, tree, B, plane[1], f, min(3, len(first.idx) - 1), 45)[:4]:
            Q = f.q.copy()
            Q[first.idx] = qq
            tried.append((_closeness(St, body.pose(Q, g0).points(body.x[pts], body.b[pts]), S), Fit(f.scale, f.R, f.t, Q, g0), grp, plane, tree, B))
    tried.sort(key=lambda a: -a[0])
    if two:
        both = []
        for _, f, grp, plane, tree, B in tried[:8]:
            f = refine(body, _around(body, fine, x[grp], f, rng), f, True, 14, (0.05, 0.015), 0.0, fix_scale=False, links=first.level, upto=99)
            for g in _second_arm(body, x, None, B, plane, size, f, first, chains[names[1]], rng, fine, grp):
                y = g.apply(x)
                body.pose(g.q, g.grip)
                P = body.points()
                extra = np.flatnonzero((cKDTree(P).query(y, distance_upper_bound=0.05)[0] < 0.05) & (y[:, 2] > P[:, 2].min() + 0.03))
                both.append((0, g, np.union1d(grp, extra), plane, tree, B))
        if not both:
            raise LookupError("One arm was found, but not the second one next to it.")
        tried = both
    pol = []
    for _, f, grp, plane, tree, B in tried[:int(24 if two else 14 * effort)]:
        d = _around(body, fine, x[grp], f, rng)
        pol.append((score(body, d, x[grp], refine(body, d, f, True, 16, (0.05, 0.015), 0.0)), grp, plane, tree, B))
    pol.sort(key=lambda a: -a[0].score)
    say(f"  {len(pol)} guesses for the whole robot, now polishing the best")
    best = None
    for f, grp, plane, tree, B in pol[:4]:
        d = _around(body, fine, x[grp], f, rng)
        flat = x[np.abs(x @ plane[0] - plane[1]) < 0.02 * size]
        f = _spin(body, d, x[grp], f, flat)
        for turn in range(5 * len(names)):                                  # redo each arm from its first bad link
            chain = chains[names[turn % len(names)]]
            k = _weak_link(body, chain, d, f)
            if k is None:
                if two:
                    continue
                break
            better = f
            here = tree
            if two:
                y = x[(np.linalg.norm(f.apply(x) - body.points().mean(0), axis=1) < 1.5)] @ B.T - [0, 0, plane[1]]
                here = cKDTree(y[y[:, 2] > 0.02 / f.scale])
            for s0 in {max(0, k - 1), max(0, k - 2)}:
                for _, _, qq in _finish_arm(body, chain, here, B, plane[1], f, s0)[:4]:
                    Q = f.q.copy()
                    Q[chain.idx] = qq
                    g = score(body, d, x[grp], refine(body, d, Fit(f.scale, f.R, f.t, Q, f.grip), True, 16, (0.04, 0.012), 0.0))
                    if g.score > better.score + 0.003:
                        better = g
            if better is f and not two:
                break
            f = better
        f = score(body, d, x[grp], refine(body, d, f, True, 40, (0.03, 0.008), 0.0))
        f = _spin(body, d, x[grp], f, flat)
        f = score(body, d, x[grp], refine(body, d, f, True, 8, (0.012, 0.008), 0.0))
        f = _half_turn(body, d, x[grp], f, flat)
        if best is None or f.score > best[0].score:
            best = f, grp, plane
        if best[0].score > 0.6:
            break
    say("  redone the links that did not fit")
    return best


def _grip(body, data, f):
    arms, best = list(body.arms), []
    Y = f.apply(data)
    tree = cKDTree(Y)
    grip = np.ones(len(arms))
    which = [np.array([_under(body.m, b, body.m.jnt_bodyid[body.m.joint(body.arms[a]["joints"][-1]).id]) for b in range(body.m.nbody)]) for a in arms]
    for i, a in enumerate(arms):
        mask = body.fingers[body.b] & which[i][body.b]
        if not mask.any():
            continue
        costs = []
        for v in np.linspace(0, 1, 21):
            grip[i] = v
            X = body.pose(f.q, grip).points()[mask]
            costs.append(np.minimum(tree.query(X, distance_upper_bound=0.03)[0], 0.03).mean())
        grip[i] = np.linspace(0, 1, 21)[int(np.argmin(costs))]
        best.append(min(costs))
    f.grip = grip.copy()
    return f


def _under(m, b, root):
    while b:
        if b == root:
            return True
        b = m.body_parentid[b]
    return False


def refit(splat, robot, start, rad=None, grip=None):
    """Polish an alignment you already have. start: 4x4 matrix from splat to robot frame, metres."""
    body = Body(robot)
    T = np.asarray(start, float).reshape(4, 4)
    s = np.cbrt(np.linalg.det(T[:3, :3]))
    if not s > 0:
        raise ValueError("The alignment matrix mirrors the splat (negative determinant). Check its rows.")
    good = splat["alpha"] > 0.35
    x = splat["xyz"][good].astype(float)
    x = _thin(x, 0.006 / s)[0]
    q = body.home if rad is None else np.asarray(rad, float)
    f = Fit(s, T[:3, :3] / s, T[:3, 3], q, 1.0 if grip is None else grip)
    f = refine(body, x, f, rad is None, 40, (0.04, 0.008))
    X = body.pose(f.q, f.grip).points()
    Y = f.apply(x)
    near = np.all((Y > X.min(0) - 0.03) & (Y < X.max(0) + 0.03), 1) & (Y[:, 2] > 0.02)
    if grip is None and body.fingers.any():
        f = _grip(body, x, f)
    f = score(body, x, x[near], f)
    n = quat_to_mat(splat["quat"][good].astype(float))
    del n
    f.table = None
    f.known = rad is not None
    return f, body


def from_pairs(splat_points, robot_points):
    """4x4 similarity from at least three matching points (Umeyama)."""
    a, b = np.asarray(splat_points, float), np.asarray(robot_points, float)
    if len(a) < 3 or a.shape != b.shape or a.shape[1] != 3:
        raise ValueError("Give at least three pairs of points, each with x, y, z.")
    ca, cb = a.mean(0), b.mean(0)
    U, S, Vt = np.linalg.svd((b - cb).T @ (a - ca) / len(a))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    R = U @ D @ Vt
    s = np.trace(np.diag(S) @ D) / ((a - ca) ** 2).sum(1).mean()
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = s * R, cb - s * R @ ca
    return T

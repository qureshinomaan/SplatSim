"""Small files for the live view on the web: every cube, robot, room and thing in few, well chosen splats.

    python dev/pack.py                 # everything
    python dev/pack.py cubes yam       # only some of it: cubes, robots, labs, things, each with names if you like

Reads the full versions in web/robots (export_web.py, cubes.py) and writes web/live. How a scan gets small:
  1. leave out what nobody can see from where the camera may go,
  2. smooth surfaces (robots made from meshes, the plate): evenly spaced round splats; scans: merge neighbours that look alike,
  3. solve for the colours with which the few splats give the same pictures as the many,
  4. round places, sizes, directions and colours to steps finer than a pixel, sort along a space-filling curve, zip.
The page (splats.js in the website's repository) unpacks a file in a few milliseconds.
Needs a C compiler, and: pip install scipy pillow zopfli"""
import base64
import ctypes
import json
import os
import subprocess
import sys
import tempfile
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import io  # noqa: E402

FROM, TO = os.path.join(ROOT, "web", "robots"), os.path.join(ROOT, "web", "live")
PX = 1 / 464                       # a pixel in cube edges, where the cubes are largest: one cube on a phone
CUT = 8 ** 0.5
F, Long = ctypes.c_float, ctypes.c_long
at_ = lambda a: None if a is None else a.ctypes.data_as(ctypes.c_void_p)


def library():
    so = os.path.join(tempfile.gettempdir(), "splatsim_pack.so")
    src = os.path.join(ROOT, "dev", "pack.c")
    if not os.path.exists(so) or os.path.getmtime(so) < os.path.getmtime(src):
        subprocess.check_call(["cc", "-O3", "-march=native", "-ffast-math", "-shared", "-fPIC", "-o", so, src, "-lm"])
    lib = ctypes.CDLL(so)
    lib.splat.restype = Long
    return lib


C = library()


# ---------- geometry ----------
def mat(q):
    w, x, y, z = np.moveaxis(np.asarray(q, float), -1, 0)
    s = 2 / (w * w + x * x + y * y + z * z)
    return np.stack([1 - s * (y * y + z * z), s * (x * y - w * z), s * (x * z + w * y), s * (x * y + w * z), 1 - s * (x * x + z * z), s * (y * z - w * x),
                     s * (x * z - w * y), s * (y * z + w * x), 1 - s * (x * x + y * y)], -1).reshape(*np.shape(q)[:-1], 3, 3)


def rz(deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


six = lambda M: np.ascontiguousarray(M[:, [0, 0, 0, 1, 1, 2], [0, 1, 2, 1, 2, 2]].astype(np.float32))
tight = lambda a: np.ascontiguousarray(np.asarray(a, np.float32))


class Part:
    """Splats that ride on bodies: body[i] says on which."""
    def __init__(self, x, c, rgb, a, body=None, s=None):
        self.x, self.c, self.rgb, self.a, self.s, self.n = tight(x), tight(c), tight(rgb), tight(a), s, len(a)
        self.body = np.zeros(self.n, int) if body is None else np.asarray(body, int)

    @staticmethod
    def of(s, body=None):
        M = mat(s["quat"]) * s["scale"][:, None, :]
        return Part(s["xyz"], M @ M.transpose(0, 2, 1), s["rgb"], s["alpha"], body, s)

    def place(self, R, t):
        A = np.asarray(R, np.float32)[self.body]
        return np.einsum("nij,nj->ni", A, self.x) + np.asarray(t, np.float32)[self.body], A @ self.c @ A.transpose(0, 2, 1)

    def pick(self, k):
        return Part(self.x[k], self.c[k], self.rgb[k], self.a[k], self.body[k], None if self.s is None else io.pick(self.s, k))


def fk(spec, q):
    """Where every body is: shifts and rotations. The same sums as in the page."""
    P, Q, J = [], [], [[] for _ in spec["bodies"]]
    for i, j in enumerate(spec["joints"]):
        J[j["body"]].append((i, j))
    for i, b in enumerate(spec["bodies"]):
        M, t = mat(b["quat"]), np.array(b["pos"], float)
        if b["parent"] >= 0:
            t, M = Q[b["parent"]] @ t + P[b["parent"]], Q[b["parent"]] @ M
        for k, j in J[i]:
            axis, pivot = np.array(j["axis"], float), np.array(j["pos"], float)
            if j["slide"]:
                t = t + M @ axis * q[k]
            else:
                a, h = M @ pivot + t, q[k] / 2
                M = M @ mat([np.cos(h), *(np.sin(h) * axis / np.linalg.norm(axis))])
                t = a - M @ pivot
        P.append(t)
        Q.append(M)
    return np.array(Q), np.array(P)


def camera(eye, at, f, W, H):
    z = np.subtract(at, eye).astype(float)
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    V = np.stack([x, np.cross(z, x), z])
    return V.astype(np.float32), (-V @ np.asarray(eye, float)).astype(np.float32), f, W, H


def ring(at, r, a, e):
    return np.asarray(at, float) + r * np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])


def paint(parts, cam, back=(0.5, 0.5, 0.5), base=None, z=None):
    """parts: (part, x, c) in the world. Returns the picture, what shines through, and each splat's largest share."""
    V, t, f, W, H = cam
    x, c = tight(np.concatenate([x @ V.T + t for _, x, _ in parts])), six(np.concatenate([V @ c @ V.T for *_, c in parts]))
    rgb, a = tight(np.concatenate([p.rgb for p, *_ in parts])), tight(np.concatenate([p.a for p, *_ in parts]))
    img, T, hit = np.zeros((H * W, 3), np.float32), np.ones(H * W, np.float32), np.zeros(len(a), np.float32)
    C.splat(len(a), at_(x), at_(c), at_(rgb), at_(a), F(f), F(W / 2), F(H / 2), W, H, at_(z), F(CUT), at_(img), at_(T), at_(hit), None, None, None, Long(0))
    base = np.tile(np.array(back, np.float32), (H * W, 1)) if base is None else base
    return (img + T[:, None] * base).reshape(H, W, 3), T.reshape(H, W), hit


# ---------- fewer splats ----------
def upright(n):
    """Rotations whose third axis is n (or -n, which is the same for a flat splat)."""
    n = np.where(n[:, 2:] < 0, -n, n)
    q = np.stack([1 + n[:, 2], -n[:, 1], n[:, 0], np.zeros(len(n))], 1)
    return (q / np.linalg.norm(q, axis=1, keepdims=True)).astype(np.float32)


def discs(p, d, size=0.76, thick=0.18, relax=3):
    """Round, flat splats about d apart, on the surface that part p samples finely."""
    s, g = p.s, p.body
    n = mat(s["quat"])[np.arange(p.n), :, np.argmin(s["scale"], 1)]
    x, order, k = tight(s["xyz"]), np.random.default_rng(0).permutation(p.n).astype(np.int32), np.zeros(p.n, np.int32)
    gi = np.ascontiguousarray(g.astype(np.int32))
    k = k[:C.spread(p.n, at_(x), at_(gi), at_(order), F(d * 0.86), at_(k))]
    c, own, m = x[k].astype(float), g[k], len(k)
    far = 10 * (1 + np.abs(x).max())
    apart = lambda x, g: np.concatenate([x, g[:, None] * far], 1)            # links never mix
    for it in range(relax + 1):
        _, i = cKDTree(apart(c, own)).query(apart(x, g))
        cnt = np.bincount(i, minlength=m)[:, None]
        mean = lambda v: np.stack([np.bincount(i, v[:, j], minlength=m) for j in range(3)], 1) / np.maximum(cnt, 1)
        if it < relax:
            c = np.where(cnt > 0, mean(x), c)
    side = np.sign((n * n[k][i]).sum(1))[:, None]
    nn = mean(n * side)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True) + 1e-9
    o = np.argsort(own, kind="stable")
    out = io.make(c, upright(nn), np.tile([size * d, size * d, thick * d], (m, 1)), np.clip(mean(s["rgb"]), 0, 1), np.full(m, 0.995))
    return Part.of(io.pick(out, o), own[o])


def turned(cov):
    """Covariances as rotations and sizes."""
    w, v = np.linalg.eigh(cov)
    v = v * np.where(np.linalg.det(v) < 0, -1, 1)[:, None, None]
    (a, b, c), (d, e, f), (g, h, i) = [[v[:, r, s] for s in range(3)] for r in range(3)]
    K = np.zeros((len(v), 4, 4))
    for (r, s), k in {(0, 0): a + e + i, (0, 1): h - f, (0, 2): c - g, (0, 3): d - b, (1, 1): a - e - i, (1, 2): b + d, (1, 3): c + g, (2, 2): e - a - i, (2, 3): f + h, (3, 3): i - a - e}.items():
        K[:, r, s] = K[:, s, r] = k
    return np.linalg.eigh(K)[1][:, :, -1], np.sqrt(np.maximum(w, 1e-14))


def fewer(p, target, eps, seen=None, colour=6.0):
    """About `target` splats instead of p.n. eps: the size of detail that does not matter. seen: how much each one counts."""
    if target >= p.n:
        return p
    x, c = p.x.astype(np.float64).copy(), np.ascontiguousarray(p.c[:, [0, 0, 0, 1, 1, 2], [0, 1, 2, 1, 2, 2]].astype(np.float64))
    rgb, a, g, w = p.rgb.copy(), p.a.copy(), np.ascontiguousarray(p.body.astype(np.int32)), np.ones(p.n, np.float32) if seen is None else tight(seen)
    y = np.concatenate([x, g[:, None] * 1e3 * (1 + np.abs(x).max())], 1)
    near = np.ascontiguousarray(cKDTree(y).query(y, k=min(13, p.n))[1][:, 1:].astype(np.int32))
    k = np.zeros(p.n, np.int32)
    k = k[:C.reduce(p.n, at_(x), at_(c), at_(rgb), at_(a), at_(g), at_(w), at_(near), near.shape[1], int(target), ctypes.c_double(eps), ctypes.c_double(colour), at_(k))]
    k = k[np.argsort(g[k], kind="stable")]
    q, s = turned(c[k][:, [0, 1, 2, 1, 3, 4, 2, 4, 5]].reshape(-1, 3, 3))
    return Part.of(io.make(x[k], q, s, np.clip(rgb[k], 0, 1), np.clip(a[k], 0.01, 0.997)), g[k])


def recolour(full, p, shots, keep=0.1, steps=14):
    """The colours for p that give the pictures of `full` best. shots: (R, t, camera). A linear problem, solved by conjugate gradients."""
    cap, n, A, B = 40_000_000, p.n, [], []
    px, ident, wt = np.zeros(cap, np.int32), np.zeros(cap, np.int32), np.zeros(cap, np.float32)
    for R, t, cam in shots:
        V, s, f, W, H = cam
        img, T, _ = paint([(full, *full.place(R, t))], cam, back=(0, 0, 0))
        x, c = p.place(R, t)
        T2 = np.ones(H * W, np.float32)
        N = C.splat(n, at_(tight(x @ V.T + s)), at_(six(V @ c @ V.T)), at_(p.rgb), at_(p.a), F(f), F(W / 2), F(H / 2), W, H, None, F(CUT), None, at_(T2), None, at_(px), at_(ident), at_(wt), Long(cap))
        assert N < cap
        A.append((px[:N].copy(), ident[:N].copy(), wt[:N].copy()))
        own, ref = 1 - T2[:, None], 1 - T.reshape(-1, 1)
        B.append(tight(np.where(own > 0.05, img.reshape(-1, 3) * (own / np.maximum(ref, 0.05)).clip(0, 1.5), 0)))
    run = lambda fn, a, v, o: fn(Long(len(a[0])), *map(at_, a), at_(tight(v)), at_(o))

    def back(images):
        g = np.zeros((n, 3), np.float32)
        for a, im in zip(A, images):
            run(C.to_splats, a, im, g)
        return g

    def forth(c):
        for a, b in zip(A, B):
            im = np.zeros_like(b)
            run(C.to_pixels, a, c, im)
            yield im
    weight = back(np.ones_like(b) for b in B)[:, :1]
    hold = keep * np.maximum(weight, 1.0)
    x = p.rgb.copy()
    r = back(B) + hold * x - (back(forth(x)) + hold * x)
    M = 1 / (0.5 * weight + hold)
    z = M * r
    d, e = z.copy(), (r * z).sum(0)
    for _ in range(steps):
        Ad = back(forth(d)) + hold * d
        k = e / ((d * Ad).sum(0) + 1e-20)
        x, r = x + k * d, r - k * Ad
        z = M * r
        e, old = (r * z).sum(0), e
        d = z + e / (old + 1e-20) * d
    return Part(p.x, p.c, np.clip(x, 0, 1), p.a, p.body, None if p.s is None else dict(p.s, rgb=np.clip(x, 0, 1).astype(np.float32)))


# ---------- few bytes ----------
class Bits:
    def __init__(self):
        self.v, self.n = [], []

    def put(self, v, n):
        self.v.append(np.asarray(v, np.uint64))
        self.n.append(np.asarray(n, np.int64))

    def bytes(self):
        v, n = np.concatenate(self.v), np.concatenate(self.n)
        at, out = np.concatenate([[0], np.cumsum(n)[:-1]]), np.zeros((int(n.sum()) + 7) // 8 * 8, np.uint8)
        for b in range(int(n.max())):
            m = n > b
            out[at[m] + b] = (v[m] >> np.uint64(b)) & np.uint64(1)
        return np.packbits(out, bitorder="little").tobytes()


def curve(q):
    """Places along a curve that fills space: 11, 11 and 10 bits, woven together."""
    q, r = q.astype(np.uint64), np.zeros(len(q), np.uint64)
    for b in range(11):
        for a in range(3 if b < 10 else 2):
            r |= ((q[:, a] >> np.uint64(b)) & np.uint64(1)) << np.uint64(3 * b + a)
    return r


def boxes(q, body, most=6000):
    """Groups of splats on the same body that fit into 11, 11 and 10 bits and are not too many."""
    for b in np.unique(body):
        todo = [np.flatnonzero(body == b)]
        while todo:
            i = todo.pop()
            lo, hi = q[i].min(0), q[i].max(0)
            big = (hi - lo) / np.array([2047, 2047, 1023.0])
            if big.max() <= 1 and len(i) <= most:
                yield int(b), i, lo
                continue
            a = int(np.argmax(big)) if big.max() > 1 else int(np.argmax(hi - lo))
            s = q[i][:, a] <= np.median(q[i][:, a])
            s = s if 0 < s.sum() < len(i) else q[i][:, a] < (lo[a] + hi[a]) / 2
            todo += [i[~s], i[s]]


def encode(p, d, flat=False, face=6, turn=5, size=2, thin=4, light=7, tone=6, clear=5):
    """-> what the page must know, columns of bytes, and the part as the page will see it. d: the step for places."""
    q, runs, order, gaps = np.round(p.x / d).astype(np.int64), [], [], []
    for b, i, lo in boxes(q, p.body):
        c = curve(q[i] - lo)
        o = np.argsort(c, kind="stable")
        order.append(i[o])
        gaps.append(np.diff(np.concatenate([[np.uint64(0)], c[o]])))
        runs.append([b, len(i), *map(int, lo)])
    o, g = np.concatenate(order), np.concatenate(gaps).astype(np.int64) + 1
    n, B, cols = len(o), Bits(), {}
    big = np.floor(np.log2(g + 0.5)).astype(np.int64)                      # how many bits a gap has; the first two of them zip well, the others do not
    low = np.maximum(big - 1, 0)
    B.put(g & ((1 << low) - 1), low)
    cols["gap"], cols["low"] = (2 * big + np.where(big > 0, (g >> low) & 1, 0)).astype(np.uint8), B.bytes()
    step = lambda v, m: (np.diff(np.concatenate([[0], v])) % m).astype(np.uint8)
    # which way it faces: the thin axis, on an octahedron unfolded into a square
    w, v = np.linalg.eigh(p.c[o].astype(np.float64))
    s, u, nn = np.sqrt(np.maximum(w[:, ::-1], 1e-14)), v[:, :, 2], v[:, :, 0]
    nn = np.where(nn[:, 2:] < 0, -nn, nn)
    e = nn[:, :2] / np.abs(nn).sum(1, keepdims=True)
    K = (1 << face) - 1
    e = np.round((np.stack([e[:, 0] + e[:, 1], e[:, 0] - e[:, 1]], 1) + 1) / 2 * K).astype(np.int64)
    cols["na"], cols["nb"] = step(e[:, 0], K + 1), step(e[:, 1], K + 1)
    f = e / K * 2 - 1
    f = np.stack([f[:, 0] + f[:, 1], f[:, 0] - f[:, 1]], 1) / 2
    nn = np.concatenate([f, 1 - np.abs(f).sum(1, keepdims=True)], 1)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True)
    a, b = -1 / (1 + nn[:, 2]), -nn[:, 0] * nn[:, 1] / (1 + nn[:, 2])
    t1, t2 = np.stack([1 + nn[:, 0] ** 2 * a, b, -nn[:, 0]], 1), np.stack([b, 1 + nn[:, 1] ** 2 * a, -nn[:, 1]], 1)
    code = lambda s, k: np.clip(np.round((np.log2(np.maximum(s, 1e-9) / d) + 6) * 8 / k), 0, 127 // k).astype(np.int64)
    head = dict(n=n, d=float("%.6g" % d), runs=runs, face=face, col=[light, tone])
    if flat:                                                               # all the same size
        c1, c3 = int(code(np.median(s[:, 0]), 1)), int(code(np.median(s[:, 2]), 1))
        S, th, al = np.tile([c1, c1, c3], (n, 1)), np.zeros(n), np.full(n, round(float(np.median(p.a)) * 255) / 255)
        head["flat"] = [c1, c3, round(float(np.median(p.a)) * 255)]
    else:
        c1, c2, c3 = code(s[:, 0], size), code(s[:, 1], size), np.maximum(code(s[:, 2], thin), code(0.4 * d, thin))
        th = np.arctan2((u * t2).sum(1), (u * t1).sum(1)) % np.pi
        th = np.where(c1 == c2, 0, np.round(th / np.pi * (1 << turn))).astype(np.int64) % (1 << turn)
        al = np.round(p.a[o] * ((1 << clear) - 1)).astype(np.int64).clip(1)
        cols.update(s1=c1.astype(np.uint8), s2=(c1 - c2).astype(np.uint8), s3=c3.astype(np.uint8), t=th.astype(np.uint8), a=al.astype(np.uint8))
        S, th, al = np.stack([c1 * size, c2 * size, c3 * thin], 1), th * np.pi / (1 << turn), al / ((1 << clear) - 1)
        head.update(turn=turn, size=[size, thin], clear=clear)
    r, g_, b_ = p.rgb[o].T.astype(float)
    top, h = (1 << light) - 1, (1 << tone - 1) - 1
    y, co, cg = np.round((r + 2 * g_ + b_) / 4 * top).astype(np.int64), np.round((r - b_) * h).astype(np.int64), np.round((g_ - (r + b_) / 2) * h).astype(np.int64)
    cols.update(y=step(y, 1 << light), co=step(co, 1 << tone), cg=step(cg, 1 << tone))
    y, co, cg = y / top, co / h, cg / h
    rgb = np.clip(np.stack([y - cg / 2 + co / 2, y + cg / 2, y - cg / 2 - co / 2], 1), 0, 1)
    X = np.cos(th)[:, None] * t1 + np.sin(th)[:, None] * t2
    M = np.stack([X, np.cross(nn, X), nn], 2) * (d * 2.0 ** (S / 8 - 6))[:, None, :]
    return head, cols, Part(q[o] * d, M @ M.transpose(0, 2, 1), rgb, al, np.concatenate([[b] * k for b, k, *_ in runs]))


def motion(v, bits=13):
    """Recorded motion: steps from frame to frame, low bytes first, then high ones."""
    top = max(1e-6, float(np.abs(v).max()))
    a = np.round(v / top * ((1 << bits - 1) - 1)).astype(np.int64)
    s = (np.diff(np.concatenate([np.zeros((1, a.shape[1]), np.int64), a]), axis=0) % 65536).T.ravel()
    return dict(frames=len(a), width=a.shape[1], k=float("%.8g" % (top / ((1 << bits - 1) - 1)))), np.concatenate([s & 255, s >> 8]).astype(np.uint8)


def write(name, head, cols):
    """One file: the length of the description, the description, the columns. Zipped."""
    import zopfli.gzip
    at, blob = {}, b""
    for k, v in cols.items():
        v = v if isinstance(v, bytes) else v.tobytes()
        at[k] = [len(blob), len(v)]
        blob += v
    j = json.dumps(dict(head, at=at), separators=(",", ":")).encode()
    out = zopfli.gzip.compress(len(j).to_bytes(4, "little") + j + blob, numiterations=25)
    os.makedirs(TO, exist_ok=True)
    with open(os.path.join(TO, name + ".bin"), "wb") as f:
        f.write(out)
    return len(out)


def bundle(parts):
    """{name: (part, step, options)} -> heads, columns, and what the page will see"""
    heads, cols, back = {}, {}, {}
    for k, (p, d, how) in parts.items():
        heads[k], c, back[k] = encode(p, d, **how)
        cols.update({f"{k}.{m}": v for m, v in c.items()})
    return heads, cols, back


# ---------- what there is ----------
read = lambda f: json.load(open(os.path.join(FROM, f)))
unpack = lambda p: np.frombuffer(base64.b64decode(p["data"]), "<i2").reshape(p["frames"], p["width"]) * p["top"] / 32767
load = lambda n, body=None: Part.of(io.load_spz(os.path.join(FROM, n + ".spz")), body)
psnr = lambda a, b, m: float(-10 * np.log10(np.mean((np.clip(a, 0, 1) - np.clip(b, 0, 1))[m] ** 2) + 1e-12))
THINGS = dict(apple=False, banana=False, block=True, plate=True)            # made from a surface?


class Bot:
    """A robot in the lab, seen the way the page first shows it."""
    def __init__(self, name):
        self.name, self.spec = name, read(name + ".json")
        s = self.spec
        self.full = load(name, np.repeat([b for b, _ in s["links"]], [k for _, k in s["links"]]))
        self.scan = name == "ur5"                                          # from the real robot, not from a mesh
        self.demos = [(unpack(d["joints"]), unpack(d["poses"]), d) for d in s["demos"]]
        self.home, k = np.zeros(len(s["joints"])), 0
        for a in s["arms"]:
            for j in a["joints"]:
                self.home[j], k = np.radians(s["home"][k]), k + 1
            for j, t in a["grip"]:
                self.home[j] = t[-1]

    def poses(self):
        return [self.home] + [J[k] for J, *_ in self.demos[:3] for k in np.linspace(0, len(J) - 1, 5).astype(int)[1:-1]]

    def frame(self, W=780, H=922):
        """The same framing as in the page: (at, distance, turn, height, focal length in pixels)."""
        s = self.spec
        c, w = s["cameras"][s["default_camera"]], s["workspace"]
        eye, d = np.array(c["pos"], float), mat(c["quat"]) @ [0, 0, 1.0]
        Q, P = fk(s, self.home)
        k = np.arange(0, self.full.n, max(1, self.full.n // 900))
        k = k[self.full.body[k] > 0]
        pts = np.concatenate([np.einsum("nij,nj->ni", Q[self.full.body[k]], self.full.x[k]) + P[self.full.body[k]], [[x, y, 0] for x in w["x"] for y in w["y"]]])
        r = np.cross(d, [0, 0, 1.0])
        r /= np.linalg.norm(r)
        u, l = np.cross(r, d), pts - eye
        z = l @ d
        a, b = l @ r / z, l @ u / z
        look = d + r * (a.min() + a.max()) / 2 + u * (b.min() + b.max()) / 2
        at = eye + look * ((np.array([(w["x"][0] + w["x"][1]) / 2, 0, 0.1]) - eye) @ d)
        e = eye - at
        R = np.linalg.norm(e)
        half = max((b.max() - b.min()) / 2 * 1.24, (a.max() - a.min()) / 2 * 1.16 / (W / H)) / np.linalg.norm(look)
        return at, R, np.arctan2(e[1], e[0]), np.arcsin(e[2] / R), H / 2 / half

    def around(self, q, a, e, W=780, H=922):
        """The robot in the middle of the picture, from any side."""
        at, R, *_, f = self.frame(W, H)
        Q, P = fk(self.spec, q)
        mid = (P[1:].min(0) + P[1:].max(0)) / 2
        return camera(ring(mid, R, a, e), mid, f, W, H)

    def seen(self):
        """How much of every splat can be seen from anywhere, in some poses."""
        keep = os.path.join(tempfile.gettempdir(), f"splatsim_seen_{self.name}.npy")
        if os.path.exists(keep) and os.path.getmtime(keep) > os.path.getmtime(os.path.join(FROM, self.name + ".spz")):
            return np.load(keep)
        hit = np.zeros(self.full.n, np.float32)
        for i, q in enumerate(self.poses()):
            place = self.full.place(*fk(self.spec, q))
            for a in np.arange(10) * 2 * np.pi / 10 + 0.21 * i:
                for e in (0.05, 0.5, 1.2):
                    hit = np.maximum(hit, paint([(self.full, *place)], self.around(q, a, e, 900, 900))[2])
        np.save(keep, hit)
        return hit

    def shots(self, n=4):
        rng = np.random.default_rng(0)
        return [(*fk(self.spec, q), self.around(q, rng.uniform(0, 2 * np.pi), rng.choice([0.1, 0.5, 1.1]))) for q in self.poses() for _ in range(n)]


class Cube:
    """A cube the way the page shows it."""
    def __init__(self, name):
        self.name, self.c = name, next(c for c in read("cubes.json")["cubes"] if c["name"] == name)
        cast = read("lineup.json")["cast"]
        self.m, self.longest = next(m for m in cast if m["name"] == name), max(m["joints"]["frames"] for m in cast)
        self.bot, c = Bot(name), self.c
        self.Q, self.O = unpack(self.m["joints"]), unpack(self.m["poses"])
        self.R0, self.R = rz(45), rz(45) @ rz(c["turn"]) * c["scale"]
        self.t = self.R0 @ np.array(c["at"], float)
        self.things = {o: load(o) for o in self.m["objects"]}
        self.stuff = load("cubes/" + name) if c["stuff"] else None
        self.sheet = Image.open(os.path.join(FROM, "cubes", name + ".webp")).convert("RGB")
        f = np.array(c["faces"], float).reshape(-1, 21)
        h = f[:, 20].astype(int)
        self.faces = (f[:, :12] / 1e4).reshape(-1, 4, 3), tight(f[:, 12:20] / 1e4), tight(np.stack([h >> 16, h >> 8 & 255, h & 255], 1) / 255)

    def robot(self, frame):
        Q, P = fk(self.bot.spec, self.Q[frame])
        return self.R @ Q, P @ self.R.T + self.t

    def thing(self, o, frame):
        w = self.O[frame, 7 * self.m["objects"].index(o):][:7]
        return [self.R @ mat(w[3:]) * self.m["scale"]], [self.R @ w[:3] + self.t]

    def view(self, a=0.0, e=0.42, W=780, H=920, half=0.99):
        return camera(ring((0, 0.354, 0.28), 12.4, a, e), (0, 0.354, 0.28), H / 2 / half * 12.4, W, H)

    def scene(self, frame, robot, things, stuff):
        out = [(robot, *robot.place(*self.robot(frame)))] + [(p, *p.place(*self.thing(o, frame))) for o, p in things.items()]
        return out + ([(stuff, *stuff.place([self.R0], [np.zeros(3)]))] if stuff else [])

    def walls(self, cam, sheet=None):
        V, t, f, W, H = cam
        z, base = np.full(H * W, 1e9, np.float32), np.full((H * W, 3), 0.5, np.float32)
        v, tex = tight(self.faces[0] @ self.R0.T @ V.T + t), np.ascontiguousarray(np.asarray(sheet or self.sheet))
        C.faces(len(v), at_(v), at_(self.faces[1]), at_(self.faces[2]), at_(tex), tex.shape[1], tex.shape[0], F(f), F(W / 2), F(H / 2), W, H, F(0.0005), at_(base), at_(z))
        return dict(base=base, z=z)


def turntable(p, r=0.6, f=900, size=420):
    """Views of one thing from all around."""
    at = (p.x.min(0) + p.x.max(0)) / 2
    return [(np.eye(3)[None], np.zeros((1, 3)), camera(ring(at, r, a, e), at, f, size, size)) for a in np.arange(8) * np.pi / 4 for e in (0.25, 0.9)]


def outside(p):
    """The part of a finely sampled surface that can be seen at all."""
    return p.pick(np.flatnonzero(np.max([paint([(p, *p.place(R, t))], cam)[2] for R, t, cam in turntable(p)], 0) > 0.13))


def cube(name):
    """One cube: robot, things, furniture, how they move, and the walls as a picture."""
    c = Cube(name)
    k, bot, n = c.c["scale"], c.bot, len(c.Q)
    e = PX / k                                                             # a pixel in the robot's own metres
    e_ = e / c.m["scale"]                                                  # and in those of the things
    start = bot.full if bot.scan else discs(bot.full.pick(np.flatnonzero(bot.seen() > 0.13)), 1.8 * e)
    objs = {o: discs(outside(p), 1.8 * e_) if THINGS[o] else p for o, p in c.things.items()}
    # what can be seen: from everywhere a visitor can turn to, through the whole motion, and from where the lab view starts
    hit = None
    for i, fr in enumerate(np.linspace(0, n - 1, 14).astype(int)):
        S = c.scene(fr, start, objs, c.stuff)
        for a in (-0.72, -0.36, 0, 0.36, 0.72):
            for up in (0.13, 0.42, 1.0):
                cam = c.view(a, up, 660, 660, 0.87)
                h = paint(S, cam, z=c.walls(cam)["z"])[2]
                hit = h if hit is None else np.maximum(hit, h)
    cuts, see = np.cumsum([p.n for p, *_ in S]), {}
    for key, h in zip(["robot", *c.things, "stuff"], np.split(hit, cuts)):
        see[key] = h
    at, R, a0, e0, f = bot.frame()
    for q in (bot.home, *[J[len(J) // 2] for J, *_ in bot.demos[:3]]):
        for a in (a0 - 0.3, a0, a0 + 0.3):
            see["robot"] = np.maximum(see["robot"], paint([(start, *start.place(*fk(bot.spec, q)))], camera(ring(at, R, a, e0), at, f, 780, 922))[2])
    shots = [(fr, c.view(a, up, 700, 700, 0.75)) for i, fr in enumerate(np.linspace(0, n - 1, 9).astype(int)) for j, (a, up) in enumerate([(a, up) for a in (-0.6, 0, 0.6) for up in (0.2, 0.42, 0.9)]) if (i + j) % 3 == 0]
    r = start.pick(np.flatnonzero(see["robot"] > (0.02 if bot.scan else 0.05)))
    r = recolour(bot.full, fewer(r, 15000, 0.4 * e) if bot.scan else r, [(*c.robot(fr), cam) for fr, cam in shots])
    parts = dict(robot=(r, 0.3 * e, {} if bot.scan else dict(flat=True, face=5)))
    for o, p in c.things.items():
        q = objs[o].pick(np.flatnonzero(see[o] > 0.02))
        q = q if THINGS[o] else fewer(q, dict(apple=450, banana=650)[o], 0.4 * e_)
        q = recolour(p, q, [(*c.thing(o, fr), cam) for fr, cam in shots])
        parts[o] = (q, 0.3 * e_, dict(flat=True, face=5) if THINGS[o] else {})
    if c.stuff:
        q = c.stuff.pick(np.flatnonzero(see["stuff"] > 0.02))
        q = recolour(c.stuff, fewer(q, 0.6 * q.n, 0.4 * PX), [([c.R0], [np.zeros(3)], cam) for _, cam in shots])
        parts["stuff"] = (q, 0.3 * PX, {})
    heads, cols, back = bundle(parts)
    # the picture of the walls, as large as it is ever shown
    w, h = c.sheet.size
    sheet = c.sheet.resize((round(w * 0.8), round(h * 0.8)), Image.LANCZOS)
    os.makedirs(TO, exist_ok=True)
    sheet.save(os.path.join(TO, name + ".webp"), quality=76, method=6)
    seen_sheet = Image.open(os.path.join(TO, name + ".webp")).convert("RGB")
    s = bot.spec
    spec = {q: s[q] for q in ("title", "bodies", "joints", "arms", "home", "cameras", "default_camera", "workspace", "object_scale", "room")}
    spec["bodies"] = [{q: v for q, v in b.items() if q != "name"} for b in s["bodies"]]
    spec["turned"] = s.get("turned")
    spec["tasks"] = [dict(task=d["task"], objects=d["objects"], message=d["message"], fps=d["fps"], frames=len(J), first=np.round(O[0], 4).tolist()) for J, O, d in bot.demos]
    q, cols["show.q"] = motion(c.Q)
    o, cols["show.o"] = motion(c.O)
    head = {**{v: c.c[v] for v in ("name", "label", "scale", "table", "turn", "faces")}, "seat": c.c["at"], "spec": spec, "parts": heads,
            "show": dict(objects=c.m["objects"], fps=c.m["fps"], scale=c.m["scale"], longest=c.longest, q=q, o=o)}
    size = write(name + ".cube", head, cols)
    good = []
    for fr in (5, n // 3, 2 * n // 3):
        cam = c.view()
        a, b = paint(c.scene(fr, bot.full, c.things, c.stuff), cam, **c.walls(cam))[0], paint(c.scene(fr, back["robot"], {o: back[o] for o in c.things}, back.get("stuff")), cam, **c.walls(cam, seen_sheet))[0]
        good.append(psnr(a, b, np.abs(a - 0.5).max(2) > 0.004))
    print(name, "cube:", {q: f"{p.n}" for q, (p, *_) in parts.items()}, size // 1024, "KB, walls", os.path.getsize(os.path.join(TO, name + ".webp")) // 1024, "KB, %.1f dB against the full version" % np.mean(good), flush=True)
    return a, b


def robot(name):
    """A robot for close-ups, and its recorded demonstrations."""
    b = Bot(name)
    at, R, *_, f = b.frame()
    hit = b.seen()
    if b.scan:
        d, p = 0.002, fewer(b.full.pick(np.flatnonzero(hit > 0.02)), 32000, 0.0006)
    else:
        d = float(np.clip(1.8 * R / f, 0.0014, 0.0036))
        p = discs(b.full.pick(np.flatnonzero(hit > 0.13)), d)
    p = recolour(b.full, p, b.shots())
    heads, cols, back = bundle(dict(robot=(p, 0.17 * d, {} if b.scan else dict(flat=True, face=5))))
    demos = []
    for i, (J, O, _) in enumerate(b.demos):
        q, cols[f"d{i}.q"] = motion(J, 14)
        o, cols[f"d{i}.o"] = motion(O, 14)
        demos.append(dict(q=q, o=o))
    size, good = write(name, dict(name=name, parts=heads, demos=demos), cols), []
    for q, cam in ((b.home, camera(ring(at, R, *b.frame()[2:4]), at, f, 780, 922)), (b.poses()[2], b.around(b.poses()[2], 2, 0.5)), (b.poses()[4], b.around(b.poses()[4], -1.5, 0.3))):
        x, T, _ = paint([(b.full, *b.full.place(*fk(b.spec, q)))], cam)
        y = paint([(back["robot"], *back["robot"].place(*fk(b.spec, q)))], cam)[0]
        good.append(psnr(x, y, T < 0.9))
    print(name, f"{b.full.n} -> {p.n} splats {d * 1000:.1f} mm apart,", size // 1024, "KB, %.1f dB" % np.mean(good), flush=True)
    return x, y


def lab(key):
    """The room, twice: a quick version that is there at once, and a finer one. The table top is a picture."""
    names = ["ur5"] if key == "room.ur5" else ["franka", "yam", "aloha", "so101"]
    room, bots = load(key), [Bot(n) for n in names]
    hit, near = np.zeros(room.n, np.float32), np.zeros(room.n, np.float32)

    def place(p, b):
        n = b.spec.get("turned")
        return p.place([np.eye(3) if n is None else np.diag([-1.0, -1, 1])], [np.zeros(3) if n is None else np.array([n, 0, 0])])
    for b in bots:
        at, R, a0, e0, f = b.frame(640, 640)
        cams = [camera(ring(at, R, a0 + a, e), at, f, 640, 640) for a in np.arange(12) * np.pi / 6 for e in (e0, 0.9)]
        Q, P = fk(b.spec, b.home)
        for c in b.spec["cameras"].values():
            M = Q[c["body"]] @ mat(c["quat"])
            eye = Q[c["body"]] @ np.array(c["pos"]) + P[c["body"]]
            cams.append((M.T.astype(np.float32), (-M.T @ eye).astype(np.float32), 320 / np.tan(np.radians(c["fov"]) / 2), 640, 640))
        x = place(room, b)
        for i, cam in enumerate(cams):
            h = paint([(room, *x)], cam)[2]
            z = (x[0] @ cam[0].T + cam[1])[:, 2]
            hit, near = np.maximum(hit, h), np.maximum(near, np.where(h > 0.01, cam[2] / np.maximum(z, 0.1) * (1 if i == 0 or i >= 24 else 0.6), 0))
    keep = np.flatnonzero(hit > 0.01)
    out = {"room": "lab", "room.ur5": "lab.ur5"}[key]
    box = read("rooms.json")[key]
    im = Image.open(os.path.join(FROM, key + ".jpg")).convert("RGB")
    im.resize((im.width * 3 // 4, im.height * 3 // 4), Image.LANCZOS).save(os.path.join(TO, out + ".webp"), quality=74, method=6)
    for end, target in ((".quick", 11000), ("", 48000)):
        p = fewer(room.pick(keep), target, 0.001, seen=((near / 400) ** 2)[keep])
        heads, cols, back = bundle(dict(room=(p, 0.001, dict(light=7, tone=6))))
        size, good = write(out + end, dict(parts=heads, board=box), cols), []
        for b in bots:
            at, R, a0, e0, f = b.frame()
            for a in (0, 0.6):
                cam = camera(ring(at, R, a0 + a, e0), at, f, 780, 922)
                x, T, _ = paint([(room, *place(room, b))], cam)
                good.append(psnr(x, paint([(back["room"], *place(back["room"], b))], cam)[0], T < 2))
        print(out + end, f"{room.n} -> {p.n} splats,", size // 1024, "KB, %.1f dB" % np.mean(good), "| table", os.path.getsize(os.path.join(TO, out + ".webp")) // 1024, "KB", flush=True)


def things():
    """Apple, banana, block and plate for close-ups."""
    parts = {}
    for o, flat in THINGS.items():
        p = q = load(o)
        if flat:
            q = recolour(p, discs(outside(p), dict(plate=0.0018, block=0.0013)[o]), turntable(p, r=0.5, f=1100, size=560), keep=1.0)
        parts[o] = (q, 0.0003, dict(flat=True, face=5) if flat else {})
    heads, cols, _ = bundle(parts)
    print("things", {k: p.n for k, (p, *_) in parts.items()}, write("things", dict(parts=heads), cols) // 1024, "KB", flush=True)


if __name__ == "__main__":
    what, which = (sys.argv[1:2] or ["all"])[0], sys.argv[2:]
    every = ["aloha", "franka", "yam", "ur5", "so101"]
    if what in ("all", "cubes"):
        for n in which or every:
            cube(n)
    if what in ("all", "robots"):
        for n in which or every:
            robot(n)
    if what in ("all", "labs"):
        for n in which or ["room", "room.ur5"]:
            lab(n)
    if what in ("all", "things"):
        things()

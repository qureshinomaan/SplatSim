"""A small 3D Gaussian Splatting renderer that runs on any CPU (no GPU, no PyTorch)."""
import numpy as np
from numba import njit, prange

TILE = 16
EXP = np.exp(-0.5 * (np.arange(1100) + 0.5) / 113.0).astype(np.float32)      # exp(-m / 2) for m up to 9.7


def quat_to_mat(q):
    """(N,4) quaternions w,x,y,z -> (N,3,3)."""
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                     2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                     2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], 1).reshape(-1, 3, 3)


def covariances(quat, scale):
    """Six unique terms of each Gaussian's covariance: xx, xy, xz, yy, yz, zz."""
    M = quat_to_mat(quat) * scale[:, None, :]
    S = M @ M.transpose(0, 2, 1)
    return S[:, [0, 0, 0, 1, 1, 2], [0, 1, 2, 1, 2, 2]].astype(np.float32)


@njit(parallel=True, cache=True, fastmath=True)
def _move(xyz, cov, body, R, t, out_x, out_c):
    for i in prange(len(xyz)):
        b = body[i]
        for r in range(3):
            out_x[i, r] = R[b, r, 0] * xyz[i, 0] + R[b, r, 1] * xyz[i, 1] + R[b, r, 2] * xyz[i, 2] + t[b, r]
        a, c, d, e, f, g = cov[i]
        k = 0
        for r in range(3):
            u0 = R[b, r, 0] * a + R[b, r, 1] * c + R[b, r, 2] * d
            u1 = R[b, r, 0] * c + R[b, r, 1] * e + R[b, r, 2] * f
            u2 = R[b, r, 0] * d + R[b, r, 1] * f + R[b, r, 2] * g
            for s in range(r, 3):
                out_c[i, k] = u0 * R[b, s, 0] + u1 * R[b, s, 1] + u2 * R[b, s, 2]
                k += 1


def move(xyz, cov, body, R, t):
    """Carry every splat along with its body: mean -> R mean + t, covariance -> R cov R^T."""
    ox, oc = np.empty_like(xyz), np.empty_like(cov)
    _move(xyz, cov, body, R.astype(np.float32), t.astype(np.float32), ox, oc)
    return ox, oc


@njit(parallel=True, cache=True, fastmath=True)
def _project(xyz, cov, alpha, V, fx, fy, cx, cy, W, H, near, out):
    n = len(xyz)
    for i in prange(n):
        out[i, 0] = -1.0
        x = V[0, 0] * xyz[i, 0] + V[0, 1] * xyz[i, 1] + V[0, 2] * xyz[i, 2] + V[0, 3]
        y = V[1, 0] * xyz[i, 0] + V[1, 1] * xyz[i, 1] + V[1, 2] * xyz[i, 2] + V[1, 3]
        z = V[2, 0] * xyz[i, 0] + V[2, 1] * xyz[i, 1] + V[2, 2] * xyz[i, 2] + V[2, 3]
        if z < near or alpha[i] < 0.004:
            continue
        iz = 1.0 / z
        u = fx * x * iz + cx
        v = fy * y * iz + cy
        if u < -0.6 * W or u > 1.6 * W or v < -0.6 * H or v > 1.6 * H:
            continue
        # J * V[:3,:3], two rows
        a0 = fx * iz * (V[0, 0] - x * iz * V[2, 0]); a1 = fx * iz * (V[0, 1] - x * iz * V[2, 1]); a2 = fx * iz * (V[0, 2] - x * iz * V[2, 2])
        b0 = fy * iz * (V[1, 0] - y * iz * V[2, 0]); b1 = fy * iz * (V[1, 1] - y * iz * V[2, 1]); b2 = fy * iz * (V[1, 2] - y * iz * V[2, 2])
        c = cov[i]
        p0 = a0 * c[0] + a1 * c[1] + a2 * c[2]; p1 = a0 * c[1] + a1 * c[3] + a2 * c[4]; p2 = a0 * c[2] + a1 * c[4] + a2 * c[5]
        q0 = b0 * c[0] + b1 * c[1] + b2 * c[2]; q1 = b0 * c[1] + b1 * c[3] + b2 * c[4]; q2 = b0 * c[2] + b1 * c[4] + b2 * c[5]
        sxx = p0 * a0 + p1 * a1 + p2 * a2 + 0.25
        sxy = p0 * b0 + p1 * b1 + p2 * b2
        syy = q0 * b0 + q1 * b1 + q2 * b2 + 0.25
        det = sxx * syy - sxy * sxy
        if det <= 0:
            continue
        rx = 3.0 * np.sqrt(sxx); ry = 3.0 * np.sqrt(syy)
        if u + rx < 0 or u - rx > W or v + ry < 0 or v - ry > H or max(rx, ry) > 2.0 * W:
            continue
        out[i, 0] = z; out[i, 1] = u; out[i, 2] = v
        out[i, 3] = syy / det; out[i, 4] = -sxy / det; out[i, 5] = sxx / det
        out[i, 6] = rx; out[i, 7] = ry


@njit(cache=True)
def _bin(P, order, W, H, TX, TY):
    count = np.zeros(TX * TY + 1, np.int64)
    for i in order:
        x0 = max(0, int((P[i, 1] - P[i, 6]) // TILE)); x1 = min(TX - 1, int((P[i, 1] + P[i, 6]) // TILE))
        y0 = max(0, int((P[i, 2] - P[i, 7]) // TILE)); y1 = min(TY - 1, int((P[i, 2] + P[i, 7]) // TILE))
        for ty in range(y0, y1 + 1):
            for tx in range(x0, x1 + 1):
                count[ty * TX + tx + 1] += 1
    start = np.cumsum(count)
    fill = start.copy()
    ids = np.empty(start[-1], np.int32)
    for i in order:
        x0 = max(0, int((P[i, 1] - P[i, 6]) // TILE)); x1 = min(TX - 1, int((P[i, 1] + P[i, 6]) // TILE))
        y0 = max(0, int((P[i, 2] - P[i, 7]) // TILE)); y1 = min(TY - 1, int((P[i, 2] + P[i, 7]) // TILE))
        for ty in range(y0, y1 + 1):
            for tx in range(x0, x1 + 1):
                k = ty * TX + tx
                ids[fill[k]] = i
                fill[k] += 1
    return start, ids


@njit(parallel=True, cache=True, fastmath=True)
def _raster(P, rgb, alpha, body, start, ids, W, H, TX, TY, zmax, img, T, depth, seg, cut):
    for k in prange(TX * TY):
        X0 = (k % TX) * TILE; Y0 = (k // TX) * TILE
        X1 = min(W, X0 + TILE); Y1 = min(H, Y0 + TILE)
        left = (X1 - X0) * (Y1 - Y0)
        for e in range(start[k], start[k + 1]):
            if left <= 0:
                break
            i = ids[e]
            z = P[i, 0]; u = P[i, 1]; v = P[i, 2]; A = P[i, 3]; B = P[i, 4]; C = P[i, 5]; rx = P[i, 6]; ry = P[i, 7]
            al = alpha[i]; r0 = rgb[i, 0]; r1 = rgb[i, 1]; r2 = rgb[i, 2]; bi = body[i]
            iA = 1.0 / A
            for y in range(max(Y0, int(v - ry)), min(Y1, int(v + ry) + 1)):
                dy = y + 0.5 - v
                h = B * dy
                q = h * h - A * (C * dy * dy - 9.0)          # where this row enters and leaves the 3-sigma ellipse
                if q <= 0:
                    continue
                q = np.sqrt(q)
                x0 = max(X0, int(np.ceil(u - 0.5 + (-h - q) * iA)))
                x1 = min(X1 - 1, int(np.floor(u - 0.5 + (-h + q) * iA)))
                k0 = C * dy * dy; k1 = 2 * h
                for x in range(x0, x1 + 1):
                    t = T[y, x]
                    if t < 0.004 or z > zmax[y, x]:
                        continue
                    dx = x + 0.5 - u
                    a = al * EXP[int(((A * dx + k1) * dx + k0) * 113.0)]
                    w = a * t
                    img[y, x, 0] += w * r0; img[y, x, 1] += w * r1; img[y, x, 2] += w * r2
                    nt = t * (1 - a)
                    if t >= cut and nt < cut:   # the surface: where enough of the light is used up
                        depth[y, x] = z
                        seg[y, x] = bi
                    T[y, x] = nt
                    if nt < 0.004:
                        left -= 1


def rasterize(xyz, cov, rgb, alpha, body, view, K, size, zmax=None, near=0.03, cut=0.5):
    """Splat to image. Returns premultiplied colour, transmittance, depth and body id per pixel.

    view: 4x4 world -> camera, OpenCV axes (x right, y down, z forward). K: fx, fy, cx, cy. size: (width, height).
    """
    W, H = size
    fx, fy, cx, cy = K
    P = np.empty((len(xyz), 8), np.float32)
    _project(xyz, cov, alpha, view.astype(np.float32), fx, fy, cx, cy, W, H, near, P)
    keep = np.flatnonzero(P[:, 0] > 0)
    order = keep[np.argsort(P[keep, 0], kind="stable")].astype(np.int64)
    TX, TY = (W + TILE - 1) // TILE, (H + TILE - 1) // TILE
    start, ids = _bin(P, order, W, H, TX, TY)
    img = np.zeros((H, W, 3), np.float32); T = np.ones((H, W), np.float32)
    depth = np.full((H, W), np.inf, np.float32); seg = np.full((H, W), -1, np.int32)
    if zmax is None:
        zmax = np.full((H, W), np.inf, np.float32)
    _raster(P, rgb, alpha, body, start, ids, W, H, TX, TY, zmax, img, T, depth, seg, np.float32(cut))
    return img, T, depth, seg


@njit(parallel=True, cache=True, fastmath=True)
def sample(grid, i, j):
    """Read a 2D grid between its cells."""
    out = np.empty(len(i), np.float32)
    n, m = grid.shape
    for k in prange(len(i)):
        a = min(max(i[k], 0.0), n - 1.001)
        b = min(max(j[k], 0.0), m - 1.001)
        p, q = int(a), int(b)
        s, t = a - p, b - q
        out[k] = (grid[p, q] * (1 - t) + grid[p, q + 1] * t) * (1 - s) + (grid[p + 1, q] * (1 - t) + grid[p + 1, q + 1] * t) * s
    return out


@njit(parallel=True, cache=True, fastmath=True)
def compose(img, T, back, dark, out):
    """Put the moving things in front of a background darkened by their shadow, as 8-bit colour."""
    for y in prange(img.shape[0]):
        for x in range(img.shape[1]):
            k = T[y, x] * dark[y, x]
            for c in range(3):
                v = img[y, x, c] + k * back[y, x, c]
                out[y, x, c] = np.uint8(min(max(v, 0.0), 1.0) * 255.0 + 0.5)


@njit(parallel=True, cache=True, fastmath=True)
def enlarge(a, n):
    """Make a grid n times finer, blending between cells."""
    H, W = a.shape
    out = np.empty((H * n, W * n), np.float32)
    for y in prange(H * n):
        v = min(max((y + 0.5) / n - 0.5, 0.0), H - 1.001)
        p = int(v); s = v - p
        for x in range(W * n):
            u = min(max((x + 0.5) / n - 0.5, 0.0), W - 1.001)
            q = int(u); t = u - q
            out[y, x] = (a[p, q] * (1 - t) + a[p, q + 1] * t) * (1 - s) + (a[p + 1, q] * (1 - t) + a[p + 1, q + 1] * t) * s
    return out

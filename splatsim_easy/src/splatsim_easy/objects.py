"""Things to pick up. Apple and banana are real scans from SplatSim; block and plate are made in the simulator."""
import os
import numpy as np
from . import io

HERE = os.path.dirname(os.path.abspath(__file__))

# width: how far the fingers must open. grasp_z: height of the grasp above the table. symmetric: useful gripper angles.
INFO = {
    "apple": dict(width=0.076, height=0.077, grasp_z=0.036, angles="any", radius=0.040),
    "banana": dict(width=0.034, height=0.041, grasp_z=0.018, angles=180, radius=0.055, grasp_xy=(-0.002, -0.0145)),
    "block": dict(width=0.045, height=0.045, grasp_z=0.022, angles=90, radius=0.032),
    "plate": dict(width=0.25, height=0.024, grasp_z=None, angles=None, radius=0.125),
}
PLATE = np.array([[0.0, 0.004], [0.078, 0.004], [0.088, 0.007], [0.116, 0.021], [0.125, 0.0235], [0.125, 0.0205],
                  [0.116, 0.0175], [0.090, 0.003], [0.080, 0.0], [0.0, 0.0]])
BANANA = np.array([[-0.088, 0.013], [-0.070, 0.002], [-0.047, -0.008], [-0.020, -0.014], [0.011, -0.016], [0.035, -0.013], [0.055, -0.008], [0.076, 0.001]])


def names():
    return list(INFO)


def add(spec, name, scale):
    """Add one object as a free body with simple collision shapes."""
    import mujoco
    G = mujoco.mjtGeom
    b = spec.worldbody.add_body(name="object_" + name, pos=[0, 0, 0])
    b.add_freejoint(name="object_" + name)
    kw = dict(condim=6, friction=[1.0, 0.02, 0.004], solref=[0.006, 1], density=250, contype=1, conaffinity=1)
    if name == "apple":
        b.add_geom(type=G.mjGEOM_ELLIPSOID, size=np.array([0.0375, 0.0375, 0.0385]) * scale, pos=[0, 0, 0.0385 * scale], **kw)
    elif name == "banana":
        for a, c in zip(BANANA[:-1], BANANA[1:]):
            p, q = np.r_[a, 0.019] * scale, np.r_[c, 0.019] * scale
            b.add_geom(type=G.mjGEOM_CAPSULE, size=[0.0165 * scale, 0, 0], fromto=np.r_[p, q], **kw)
    elif name == "block":
        b.add_geom(type=G.mjGEOM_BOX, size=[0.0225 * scale] * 3, pos=[0, 0, 0.0225 * scale], **kw)
    elif name == "plate":
        kw["density"] = 900
        b.add_geom(type=G.mjGEOM_CYLINDER, size=[0.088 * scale, 0.002 * scale, 0], pos=[0, 0, 0.002 * scale], **kw)
        n, r, z, half = 24, 0.1065, 0.0135, 0.0205
        tilt = np.arctan2(0.0165, 0.037)
        for k in range(n):
            a = 2 * np.pi * k / n
            qz, qy = np.array([np.cos(a / 2), 0, 0, np.sin(a / 2)]), np.array([np.cos(-tilt / 2), 0, np.sin(-tilt / 2), 0])
            q = np.empty(4)
            mujoco.mju_mulQuat(q, qz, qy)
            b.add_geom(type=G.mjGEOM_BOX, size=np.array([half, r * np.pi / n * 1.12, 0.0017]) * scale,
                       pos=np.array([r * np.cos(a), r * np.sin(a), z]) * scale, quat=q, **kw)


def splats(name, scale):
    """The object's Gaussians in its own frame, standing on z = 0."""
    if name in ("apple", "banana"):
        s = io.load_spz(os.path.join(HERE, "assets", name + ".spz"))
        s = dict(s, rgb=np.clip(s["rgb"] ** 0.86 * 1.12, 0, 1))
        return dict(s, xyz=s["xyz"] * np.float32(scale), scale=s["scale"] * np.float32(scale))
    return _made(name, scale)


def _made(name, scale):
    from .render import quat_to_mat  # noqa: F401  (kept close to where the frames are defined)
    from .from_sim import _frame
    d = 0.0016
    if name == "block":
        h = 0.0225
        g = np.arange(-h + d / 2, h, d)
        u, v = [k.ravel() for k in np.meshgrid(g, g)]
        P, N = [], []
        for ax in range(3):
            for s in (-1, 1):
                p = np.zeros((len(u), 3))
                p[:, ax], p[:, (ax + 1) % 3], p[:, (ax + 2) % 3] = s * h, u, v
                n = np.zeros((len(u), 3)); n[:, ax] = s
                P.append(p); N.append(n)
        P, N = np.vstack(P) + [0, 0, h], np.vstack(N)
        rgb = np.tile([0.13, 0.38, 0.74], (len(P), 1))
        shade = 0.62 + 0.33 * np.clip(N[:, 2], 0, 1) + 0.10 * N[:, 0] + 0.05 * N[:, 1] - 0.18 * np.exp(-P[:, 2] / 0.008)
    else:
        P, N = [], []
        for a, b in zip(PLATE[:-1], PLATE[1:]):
            L = np.linalg.norm(b - a)
            for t in np.arange(d / 2, max(L, d), d) / L:
                r, z = a + (b - a) * t
                k = max(6, int(2 * np.pi * r / d))
                ang = np.arange(k) * 2 * np.pi / k + r * 900
                n = np.array([-(b - a)[1], (b - a)[0]]) / L
                n = n if a[0] <= b[0] and b[0] != a[0] else n
                P.append(np.c_[r * np.cos(ang), r * np.sin(ang), np.full(k, z)])
                N.append(np.c_[n[0] * np.cos(ang), n[0] * np.sin(ang), np.full(k, n[1])])
        P, N = np.vstack(P), np.vstack(N)
        r = np.hypot(P[:, 0], P[:, 1])
        rgb = np.tile([0.93, 0.92, 0.89], (len(P), 1))
        rgb[(r > 0.1175) & (P[:, 2] > 0.02)] = [0.17, 0.27, 0.45]
        L = np.array([0.25, 0.2, 0.95]) / np.linalg.norm([0.25, 0.2, 0.95])
        shade = 0.45 + 0.52 * np.clip(N @ L, 0, 1) - 0.07 * np.exp(-((r - 0.084) / 0.006) ** 2)
        shade = np.where(N[:, 2] < 0, 0.45, shade)
    up = np.where(N[:, 2:] < 0, -N, N)
    n = len(P)
    return io.make(P * scale, _frame(up), np.tile([0.62 * d, 0.62 * d, 0.0003], (n, 1)) * scale, np.clip(rgb * shade[:, None], 0, 1), np.full(n, 0.97))

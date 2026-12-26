"""Pretend scans for the tests: what a camera walk around a simulated robot would see, in random units and orientation.

Hidden surfaces stay missing, depth is noisy, and one percent of the Gaussians float in the air.
"""
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from splatsim_easy import io
from splatsim_easy.align import _thin
from splatsim_easy.from_sim import _frame


def scramble(s, rng):
    """Another scale, orientation and position. Returns the splat and the 4x4 matrix that was applied."""
    k, q = np.exp(rng.uniform(np.log(0.4), np.log(12))), Rotation.random(random_state=int(rng.integers(1e9)))
    t = rng.uniform(-5, 5, 3) * k
    r = Rotation.from_quat(s["quat"][:, [1, 2, 3, 0]])
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = k * q.as_matrix(), t
    return dict(s, xyz=(k * q.apply(s["xyz"]) + t).astype("f4"), quat=(q * r).as_quat()[:, [3, 0, 1, 2]].astype("f4"), scale=(s["scale"] * k).astype("f4")), T


def capture(sim, rng, views=46, noise=0.0025, size=(320, 240)):
    P, C = [], []
    keep, sim.size = sim.size, size
    turned = sim.config.get("turned")
    c = np.array([np.mean(sim.config["workspace"]["x"]) * 0.6, 0, 0.15])
    for _ in range(views):
        a, e, r = rng.uniform(0, 2 * np.pi), np.radians(rng.choice([8, 25, 45, 65]) + rng.uniform(-6, 6)), rng.uniform(0.75, 1.35)
        eye = c + r * np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])
        if (turned is None and eye[0] < -0.38) or (turned is not None and eye[0] > 1.0):
            continue                                                         # no camera inside the wall
        sim.add_camera("walk", eye.tolist(), (c + rng.normal(0, 0.06, 3)).tolist(), fov_deg=58)
        sim._still.pop("walk", None)
        o = sim.render("walk")
        V, K = sim.camera("walk")
        z = o["depth"]
        v, u = np.mgrid[:z.shape[0], :z.shape[1]] + 0.5
        ok = np.isfinite(z) & (z > 0.05) & (z < 3.2)
        ok &= np.abs(np.gradient(np.where(ok, z, 9))).max(0) < 0.03
        z = np.where(ok, z, 0) + rng.normal(0, noise, z.shape) * np.maximum(np.where(ok, z, 0), 0.5)
        p = np.stack([(u - K[2]) / K[0] * z, (v - K[3]) / K[1] * z, z], -1)[ok]
        P.append((p - V[:3, 3]) @ V[:3, :3])
        C.append(o["rgb"][ok] / 255.0)
    sim.size = keep
    sim.config["cameras"].pop("walk")
    sim.cameras = list(sim.config["cameras"])
    P, C = _thin(np.vstack(P), 0.0045, np.vstack(C))
    i = cKDTree(P).query(P, k=9)[1]
    d = P[i] - P[i].mean(1, keepdims=True)
    n = np.linalg.eigh(np.einsum("nki,nkj->nij", d, d))[1][:, :, 0]
    f = len(P) // 100
    s = io.make(P, _frame(np.where(n[:, 2:] < 0, -n, n)), np.tile([0.0042, 0.0042, 0.0018], (len(P), 1)) * rng.lognormal(0, 0.25, (len(P), 1)), C, rng.uniform(0.6, 0.99, len(P)))
    air = io.make(rng.uniform([-1.5, -1.5, -0.8], [1.5, 1.5, 1.5], (f, 3)), Rotation.random(f, random_state=1).as_quat(), rng.lognormal(-3.9, 0.5, (f, 3)), C[rng.integers(0, len(C), f)], rng.uniform(0.05, 0.6, f))
    return io.join(s, air)

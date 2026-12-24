"""The family picture: five robots on one long table, each doing its own task. Used for the README and the web page.

python dev/lineup.py record            run the tasks once and keep the motion (assets for the page and the film)
python dev/lineup.py still out.png     one picture
python dev/lineup.py film out.mp4      the whole loop
"""
import json
import os
import sys
import numpy as np
from scipy.ndimage import gaussian_filter
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import background as bg, io, render  # noqa: E402
from splatsim_easy.data import record, write_video  # noqa: E402
from splatsim_easy.sim import Sim  # noqa: E402

FPS = 24
# name, where it stands along the table (y), how far it is pushed forward (x), task
CAST = [("so101", 2.18, 0.14, "put the apple on the plate", 5), ("ur5", 1.40, 0.0, "put the banana on the plate", 2),
        ("yam", 0.36, 0.04, "put the apple on the plate, then put the banana on the plate", 11), ("franka", -0.72, 0.0, "put the apple on the plate", 4),
        ("aloha", -1.90, 0.31, "put the block on the plate, then put the banana on the plate", 8)]
KEEP = os.path.join(ROOT, "dev", "lineup.npz")
X0, X1, Y0, Y1 = -0.10, 0.80, -2.62, 2.52


def table():
    """One long table top: the clean wood of the real scan, repeated and mirrored along its grain, with a sawn front edge."""
    s = bg.load("clean")
    x = s["xyz"]
    big = s["scale"].max(1)
    ok = (x[:, 0] > X0) & (x[:, 0] < X1 - 0.35 * big) & (np.abs(x[:, 1]) < 0.60) & (np.abs(x[:, 2]) < 0.02) & (big < 0.06) & (s["rgb"][:, 0] - s["rgb"][:, 1] < 0.24)
    w = io.pick(s, ok)
    span, parts = 1.20, []
    for k, y0 in enumerate(np.arange(Y0, Y1, span)):
        f = -1 if k % 2 else 1
        p = dict(w, xyz=w["xyz"] * np.array([1, f, 1], np.float32) + np.array([0, y0 + span / 2, 0], np.float32))
        if f < 0:
            q = w["quat"]
            p["quat"] = np.stack([q[:, 0], -q[:, 1], q[:, 2], -q[:, 3]], 1)
        parts.append(p)
    t = io.join(*parts)
    y = t["xyz"][:, 1]
    t = io.pick(t, (y > Y0) & (y < Y1))
    # the front and side faces: planks 45 mm thick, coloured like the wood next to them
    from scipy.spatial import cKDTree
    d = 0.006
    rng = np.random.default_rng(0)
    yy, zz = [v.ravel() for v in np.meshgrid(np.arange(Y0, Y1, d), np.arange(-0.045, 0.0005, d))]
    front = np.stack([np.full(len(yy), X1 - 0.004), yy, zz], 1)
    xx, z2 = [v.ravel() for v in np.meshgrid(np.arange(X0, X1, d), np.arange(-0.045, 0.0005, d))]
    sides = [np.stack([xx, np.full(len(xx), e), z2], 1) for e in (Y0 + 0.002, Y1 - 0.002)]
    P = np.concatenate([front] + sides)
    plain = t["rgb"].max(1) - t["rgb"].min(1) < 0.30            # leave out the coloured pins
    solid = np.flatnonzero((t["alpha"] > 0.8) & (t["scale"].max(1) < 0.03) & plain)
    near = cKDTree(t["xyz"][solid][:, :2]).query(P[:, :2] - [0.02, 0], k=40)[1]
    c = np.median(t["rgb"][solid][near], 1) * (0.74 + 0.05 * np.sin(P[:, 2:] * 900) + rng.normal(0, 0.012, (len(P), 1))) * (1 - 0.35 * np.clip(-P[:, 2:] / 0.045, 0, 1))
    e = io.make(P, np.tile([1.0, 0, 0, 0], (len(P), 1)), np.full((len(P), 3), 0.62 * d), np.clip(c, 0, 1), np.full(len(P), 0.97))
    return io.join(t, e)


def mount():
    """The blue plate the real UR5 stands on."""
    s = bg.load("ur5")
    x = s["xyz"]
    ok = (np.abs(x[:, 0] - 0.005) < 0.118) & (np.abs(x[:, 1] - 0.005) < 0.122) & (x[:, 2] > 0.002) & (x[:, 2] < 0.032) & (s["scale"].max(1) < 0.03)
    return io.pick(s, ok & (s["rgb"].max(1) < 0.45))


def run_tasks():
    out, meta = {}, []
    for name, y, x, task, seed in CAST:
        from splatsim_easy.demo import objects_in
        for s in range(seed, seed + 30):
            sim = Sim(name, objects=objects_in(task), background=None, seed=s)
            sim.reset(randomize=True)
            res, Q, _, _ = record(sim, task, FPS)
            if res["success"]:
                break
        print(name, s, res, len(Q), flush=True)
        out[name] = Q.astype(np.float32)
        meta.append(dict(name=name, x=x, y=y, task=task, objects=sim.objects, frames=len(Q)))
    np.savez_compressed(KEEP, meta=json.dumps(meta), **out)


class Stage:
    def __init__(self, size=(1600, 560)):
        self.size = size
        z = np.load(KEEP)
        self.meta = json.loads(str(z["meta"]))
        self.sims, self.Q = [], []
        for m in self.meta:
            self.sims.append(Sim(m["name"], objects=m["objects"], background=None))
            self.Q.append(z[m["name"]])
        self.loop = max(len(q) for q in self.Q)
        u = mount()
        i = [m["name"] for m in self.meta].index("ur5")
        u["xyz"] = u["xyz"] + np.array([self.meta[i]["x"], self.meta[i]["y"], 0], np.float32)
        t = io.join(table(), u)
        self.table = t, render.covariances(t["quat"], t["scale"])
        self.rgb = np.concatenate([s.splats["rgb"] for s in self.sims])
        self.alpha = np.concatenate([s.splats["alpha"] for s in self.sims])

    def pose(self, u):
        """u: 0..1 is there, 1..2 is back again (played backwards, which looks like picking up)."""
        import mujoco
        X, C = [], []
        for s, q, m in zip(self.sims, self.Q, self.meta):
            v = u if u <= 1 else 2 - u
            f = np.clip(v * (self.loop + 10) - 5 + (len(q) - self.loop) / 2, 0, len(q) - 1)
            s.data.qpos[:] = q[int(round(f))]
            mujoco.mj_kinematics(s.model, s.data)
            x, c = s._moved()
            X.append(x + np.array([m["x"], m["y"], 0], np.float32))
            C.append(c)
        return np.concatenate(X), np.concatenate(C)

    def camera(self, eye, at, fov):
        z = np.subtract(at, eye).astype(float); z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
        V = np.eye(4)
        V[:3, :3] = np.stack([x, np.cross(z, x), z])
        V[:3, 3] = -V[:3, :3] @ np.asarray(eye, float)
        W, H = self.size
        f = W / 2 / np.tan(np.radians(fov) / 2)
        return V, (f, f, W / 2, H / 2)

    def draw(self, u, eye, at, fov, dark=(0.40, 0.50, 0.485), glow=(0.80, 0.845, 0.80)):
        W, H = self.size
        V, K = self.camera(eye, at, fov)
        X, C = self.pose(u)
        # backdrop: a studio wall with soft light behind the robots
        v, h = np.mgrid[:H, :W].astype(np.float32)
        g = np.exp(-(((h - W / 2) / (0.62 * W)) ** 2 + ((v - 0.50 * H) / (0.62 * H)) ** 2))[..., None]
        back = np.array(dark, np.float32) * (1 - g) + np.array(glow, np.float32) * g
        t, tc = self.table
        im, T, z, _ = render.rasterize(t["xyz"], tc, t["rgb"] ** 1.08 * 0.93, t["alpha"], np.zeros(len(tc), np.int32), V, K, self.size)
        # shadows on the wood
        cell = 0.006
        nx, ny = int((X1 - X0 + 0.4) / cell), int((Y1 - Y0 + 0.4) / cell)
        shade = np.ones((nx, ny), np.float32)
        for lo, hi, blur, k in ((0, 0.03, 0.007, 0.45), (0.03, 0.12, 0.024, 0.34), (0.12, 0.35, 0.06, 0.26), (0.35, 0.95, 0.13, 0.16)):
            m = (X[:, 2] >= lo) & (X[:, 2] < hi)
            i = ((X[m, 0] - 0.10 * X[m, 2] - X0 + 0.2) / cell).astype(int)
            j = ((X[m, 1] - 0.12 * X[m, 2] - Y0 + 0.2) / cell).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < nx) & (j < ny)
            occ = np.zeros((nx, ny), np.float32)
            occ[i[ok], j[ok]] = 1
            shade *= 1 - k * gaussian_filter(occ, blur / cell, truncate=3)
        R = V[:3, :3].astype(np.float32)
        ray = np.stack([(h + 0.5 - K[2]) / K[0], (v + 0.5 - K[3]) / K[1], np.ones_like(h)], -1) @ R
        e = np.asarray(eye, np.float32)
        with np.errstate(divide="ignore", invalid="ignore"):
            zt = -e[2] / ray[..., 2]
        px, py = e[0] + ray[..., 0] * zt, e[1] + ray[..., 1] * zt
        on = (zt > 0) & (px > X0 - 0.01) & (px < X1 + 0.01) & (py > Y0) & (py < Y1)
        d = np.ones((H, W), np.float32)
        d[on] = render.sample(shade, ((px[on] - X0 + 0.2) / cell - 0.5).astype(np.float32), ((py[on] - Y0 + 0.2) / cell - 0.5).astype(np.float32))
        zmax = np.where(on, zt + 0.006, np.where(np.isfinite(z), z + 0.02, np.inf)).astype(np.float32)
        wood = im * d[..., None] + T[..., None] * back
        a, Ta, _, _ = render.rasterize(X, C, self.rgb, self.alpha, np.zeros(len(X), np.int32), V, K, self.size, zmax)
        return (np.clip(a + Ta[..., None] * wood, 0, 1) * 255 + 0.5).astype(np.uint8)

    def view(self, u):
        """A slow sway of the camera, back where it started after a full loop."""
        a = 0.055 * np.sin(np.pi * u)
        return dict(eye=(4.0 * np.cos(a), 4.0 * np.sin(a) - 0.115, 1.40), at=(0.20, -0.115, 0.255), fov=69.5)


if __name__ == "__main__":
    from PIL import Image
    what = sys.argv[1]
    if what == "record":
        run_tasks()
    elif what == "still":
        S = Stage(tuple(int(v) for v in sys.argv[3].split("x")) if len(sys.argv) > 3 else (1600, 560))
        u = float(sys.argv[4]) if len(sys.argv) > 4 else 0.42
        Image.fromarray(S.draw(u, **S.view(u))).save(sys.argv[2])
    elif what == "film":
        S = Stage(tuple(int(v) for v in sys.argv[3].split("x")) if len(sys.argv) > 3 else (1600, 560))
        n = int(sys.argv[4]) if len(sys.argv) > 4 else 288
        write_video(sys.argv[2], [S.draw(u, **S.view(u)) for u in np.arange(n) * 2 / n], FPS, crf=24, gop=96)

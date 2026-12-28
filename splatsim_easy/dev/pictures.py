"""Pictures for the README and the web page.

python dev/pictures.py OUT cards                  every robot in the middle of a task
python dev/pictures.py OUT links                  the UR5 next to itself, coloured by link
python dev/pictures.py OUT raw SCAN.ply           a raw scan, as crooked as it comes
python dev/pictures.py OUT made ROBOT DATASET     what "splatsim auto" made of it
"""
import os
import sys
import numpy as np
from PIL import Image
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import io  # noqa: E402
from splatsim_easy.data import record  # noqa: E402
from splatsim_easy.demo import objects_in  # noqa: E402
from splatsim_easy.render import covariances, rasterize  # noqa: E402
from splatsim_easy.sim import Sim  # noqa: E402

INK = np.array([[0.98, 0.42, 0.36], [0.98, 0.70, 0.28], [0.90, 0.87, 0.36], [0.45, 0.82, 0.48], [0.30, 0.78, 0.78], [0.36, 0.62, 0.98], [0.66, 0.52, 0.98], [0.95, 0.50, 0.80]])
# robot: task, seed, moment (share of the way from grasp to release), eye, target, field of view
CARDS = dict(
    ur5=("put the apple on the plate", 3, 0.35, (1.30, 0.66, 0.60), (0.24, 0.02, 0.27), 42),
    franka=("put the apple on the plate", 3, 0.35, (1.42, 0.72, 0.62), (0.24, 0.00, 0.33), 44),
    yam=("put the banana on the plate", 4, 0.55, (-0.62, 0.28, 0.92), (0.27, -0.02, 0.06), 48),
    aloha=("put the block on the plate, then put the banana on the plate", 4, 0.55, (-0.62, 0.80, 0.78), (0.06, -0.02, 0.10), 56),
    so101=("put the apple on the plate", 3, 0.45, (0.62, 0.36, 0.30), (0.12, 0.00, 0.09), 46))


def save(im, path, size):
    Image.fromarray(im).resize(size, Image.LANCZOS).save(path, quality=88)
    print(path, os.path.getsize(path) // 1024, "KB", flush=True)


def held(sim, Q):
    """The frames in which something is in the air."""
    z = np.max([Q[:, sim.model.joint("object_" + o).qposadr[0] + 2] for o in sim.objects if o != "plate"], 0)
    return np.flatnonzero(z > 0.05)


def cards(out):
    import mujoco
    for name, (task, seed, when, eye, at, fov) in CARDS.items():
        sim = Sim(name, objects=objects_in(task), size=(1200, 750), seed=seed)
        for _ in range(20):
            sim.reset(randomize=True)
            res, Q, _, _ = record(sim, task, 20)
            if res["success"]:
                break
        k = held(sim, Q)
        sim.data.qpos[:] = Q[k[int(when * (len(k) - 1))]]
        mujoco.mj_forward(sim.model, sim.data)
        sim.add_camera("card", eye, at, fov_deg=fov)
        save(sim.image("card"), os.path.join(out, name + ".jpg"), (800, 500))


def paint(sim):
    """One colour per link."""
    body = sim.body
    rgb = sim.splats["rgb"].copy()
    own = [b for b in np.unique(body) if not sim.model.body(int(b)).name.startswith("object_")]
    for i, b in enumerate(own):
        m = body == b
        rgb[m] = np.clip(INK[(i * 3) % len(INK)] * (0.5 + 0.75 * rgb[m] @ np.array([0.3, 0.59, 0.11]))[:, None], 0, 1)
    sim.splats = dict(sim.splats, rgb=rgb.astype(np.float32))


def links(out):
    """The same robot, coloured by the link each Gaussian belongs to."""
    sim = Sim("ur5", objects=["apple", "plate"], size=(1200, 750), seed=3)
    sim.reset(randomize=True)
    sim.set_joints(deg=[25, -75, 80, -95, -90, 25], grip=0.6)
    sim.add_camera("card", (1.30, 0.66, 0.60), (0.24, 0.02, 0.30), fov_deg=42)
    a = sim.image("card")
    paint(sim)
    save(np.hstack([a, sim.image("card")]), os.path.join(out, "links.jpg"), (1600, 500))


def raw(out, scan, turn=-24):
    """A scan as it comes out of 3DGS training: any scale, any orientation."""
    s = io.load(scan)
    c = covariances(s["quat"], s["scale"])
    known = os.path.splitext(scan)[0] + ".npy"                               # 4x4 matrix from the robot's frame to the scan, if you have it
    T = np.load(known) if os.path.exists(known) else np.eye(4)
    k = np.cbrt(np.linalg.det(T[:3, :3]))
    eye, at = np.array([1.75, 0.95, 0.95]), np.array([0.22, 0.02, 0.20])
    z = at - eye
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.0])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    r = np.radians(turn)
    x, y = np.cos(r) * x + np.sin(r) * y, -np.sin(r) * x + np.cos(r) * y
    R = np.stack([x, y, z]) @ (T[:3, :3] / k).T
    V = np.eye(4)
    V[:3, :3], V[:3, 3] = R, -R @ (T[:3, :3] @ eye + T[:3, 3])
    f = 1200 / 2 / np.tan(np.radians(50) / 2)
    im, Tr, _, _ = rasterize(s["xyz"], c, s["rgb"], s["alpha"], np.zeros(len(c), np.int32), V, (f, f, 600, 375), (1200, 750), near=0.03 * k)
    save((np.clip(im + Tr[..., None] * np.array([0.77, 0.755, 0.725]), 0, 1) * 255).astype(np.uint8), os.path.join(out, "raw.jpg"), (800, 500))


def made(out, robot, data):
    """What came out of the scan: the movable robot, coloured by link, and frames of the dataset."""
    import av
    import glob
    sim = Sim(robot, size=(1200, 750))
    sim.set_joints(deg=[-28, -62, 72, -100, -90, 0], grip=0.8)
    sim.add_camera("card", (1.30, 0.66, 0.62), (0.24, 0.0, 0.32), fov_deg=43)
    paint(sim)
    save(sim.image("card"), os.path.join(out, "moving.jpg"), (800, 500))
    shots = []
    for cam in ("front", "wrist", "top"):
        f = sorted(glob.glob(os.path.join(data, "videos", f"*{cam}*", "**", "*.mp4"), recursive=True))[0]
        v = [x.to_ndarray(format="rgb24") for x in av.open(f).decode(video=0)]
        shots.append([v[int(i)] for i in (34, 62, 84)])
    W, H, g = 1600, 1000, 8
    w = (W - 2 * g) // 3
    h = (H - 2 * g) // 3
    page = Image.new("RGB", (W, H), (20, 32, 38))
    for r, row in enumerate(shots):
        for c, im in enumerate(row):
            i = Image.fromarray(im)
            cut = (i.width - round(i.height * w / h)) // 2
            page.paste(i.crop((cut, 0, i.width - cut, i.height)).resize((w, h), Image.LANCZOS), (c * (w + g), r * (h + g)))
    save(np.asarray(page), os.path.join(out, "data.jpg"), (800, 500))


if __name__ == "__main__":
    out = sys.argv[1]
    os.makedirs(out, exist_ok=True)
    what = sys.argv[2] if len(sys.argv) > 2 else "cards"
    globals()[what](out, *sys.argv[3:])

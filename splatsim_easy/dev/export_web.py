"""Export everything the web page needs: robots, objects, room and recorded physics demos. Run: python dev/export_web.py [rooms | lineup | things]"""
import base64
import json
import os
import shutil
import sys
import mujoco
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import background as bg, from_sim, io, objects as obj, render  # noqa: E402
from splatsim_easy.data import record  # noqa: E402
from splatsim_easy.demo import objects_in  # noqa: E402
from splatsim_easy.library import folder, load_robot, names  # noqa: E402
from splatsim_easy.sim import Sim  # noqa: E402

TASKS = ["put the apple on the plate", "put the banana on the plate", "put the block on the plate"]
MORE = dict(yam=["put the apple on the plate, then put the banana on the plate"], aloha=["put the block on the plate, then put the banana on the plate"])
r4 = lambda v: np.round(np.asarray(v, float), 5).tolist()


def pack(Q):
    """Motion as 16-bit numbers."""
    top = max(1e-6, float(np.abs(Q).max()))
    a = np.round(Q / top * 32767).astype("<i2")
    return dict(frames=len(Q), width=Q.shape[1], top=top, data=base64.b64encode(a.tobytes()).decode())


def tree(m, cfg, nq):
    own = [b for b in range(m.nbody) if not m.body(b).name.startswith("object_")]
    J = [j for j in range(m.njnt) if m.jnt_type[j] in (2, 3)]
    at = {j: k for k, j in enumerate(J)}
    out = dict(bodies=[dict(name=m.body(b).name, parent=own.index(m.body_parentid[b]) if b else -1, pos=r4(m.body_pos[b]), quat=r4(m.body_quat[b])) for b in own],
               joints=[dict(name=m.joint(j).name, body=own.index(m.jnt_bodyid[j]), slide=bool(m.jnt_type[j] == 2), axis=r4(m.jnt_axis[j]), pos=r4(m.jnt_pos[j]),
                            range=r4(m.jnt_range[j] if m.jnt_limited[j] else [-6.2832, 6.2832])) for j in J])
    byname = {m.joint(j).name: at[j] for j in J}
    body = {m.body(b).name: i for i, b in enumerate(own)}
    arms = []
    for n, a in cfg["arms"].items():
        s = m.site(a["tcp"]).id
        G = a["gripper"]
        arms.append(dict(name=n, joints=[byname[j] for j in a["joints"]], grip=[[byname[j], r4(t)] for j, t in G["pose"].items()],
                         tcp=dict(body=own.index(m.site_bodyid[s]), pos=r4(m.site_pos[s]), quat=r4(m.site_quat[s]))))
    out.update(arms=arms, links=[[body[l["body"]], l["splats"]] for l in cfg["links"]],
               cameras={k: dict(body=body[c["body"]], pos=r4(c["pos"]), quat=r4(c["quat"]), fov=round(float(np.degrees(2 * np.arctan(c["h"] / 2 / c["fy"]))), 3)) for k, c in cfg["cameras"].items()})
    return out


def lite(name, cfg):
    """Fewer, bigger splats for when all robots are on screen at once."""
    _, _, s, link = load_robot(name)
    if name == "ur5":
        rng = np.random.default_rng(0)
        w = s["scale"].max(1) * s["alpha"]
        keep = rng.random(len(w)) < np.clip(w / np.percentile(w, 55), 0.25, 1)
        k = np.flatnonzero(keep)
        out = io.pick(s, k)
        out["scale"] = out["scale"] * np.float32((len(w) / len(k)) ** 0.25)
        return out, link[k]
    return merge(s, 2.05 * float(np.median(s["scale"].max(1))) / 0.62, link)


def merge(s, cell, link=None):
    """Average position and colour of neighbours that belong together: same link, same side of the surface."""
    link = np.zeros(len(s["alpha"]), np.int64) if link is None else link
    n = render.quat_to_mat(s["quat"].astype(float))[np.arange(len(link)), :, np.argmin(s["scale"], 1)]
    side = np.argmax(np.abs(n), 1)
    c = np.floor(s["xyz"] / cell).astype(np.int64)
    c -= c.min(0)
    d = c.max(0) + 1
    key = ((((link.astype(np.int64) * 3 + side) * 2 + (n[np.arange(len(n)), side] > 0)) * d[0] + c[:, 0]) * d[1] + c[:, 1]) * d[2] + c[:, 2]
    _, inv, cnt = np.unique(key, return_inverse=True, return_counts=True)
    mean = lambda v: np.stack([np.bincount(inv, v[:, i]) for i in range(v.shape[1])], 1) / cnt[:, None]
    xyz, rgb, nn = mean(s["xyz"]), mean(s["rgb"]), mean(n)
    nn /= np.linalg.norm(nn, axis=1, keepdims=True) + 1e-9
    nn = np.where(nn[:, 2:] < 0, -nn, nn)
    L = np.round(np.bincount(inv, link).astype(float) / cnt).astype(int)
    o = np.argsort(L, kind="stable")
    out = io.make(xyz, from_sim._frame(nn), np.tile([0.60 * cell, 0.60 * cell, 0.0004], (len(xyz), 1)), rgb, np.full(len(xyz), 0.97))
    return io.pick(out, o), L[o]


def light_things(out):
    """The plate and the block are finely sampled; next to each other in five small rooms, fewer splats look better."""
    for name, cell in dict(plate=0.0034, block=0.0026).items():
        s, _ = merge(obj.splats(name, 1.0), cell)
        io.save_spz(os.path.join(out, name + ".lite.spz"), s, bits=14)
        print(name, len(s["alpha"]), "lite splats", os.path.getsize(os.path.join(out, name + ".lite.spz")) // 1024, "KB")


def demos(name):
    out = []
    for task in TASKS + MORE.get(name, []):
        for seed in range(3, 40):
            sim = Sim(name, objects=objects_in(task), background=None, seed=seed)
            sim.reset(randomize=True)
            res, Q, _, _ = record(sim, task, 20)
            if res["success"]:
                break
        m = sim.model
        J = [m.jnt_qposadr[j] for j in range(m.njnt) if m.jnt_type[j] in (2, 3)]
        O = [q for o in sim.objects for q in range(m.joint("object_" + o).qposadr[0], m.joint("object_" + o).qposadr[0] + 7)]
        out.append(dict(task=task, objects=sim.objects, fps=20, message=res["message"], joints=pack(Q[:, J]), poses=pack(Q[:, O])))
    return out


def main(out):
    os.makedirs(out, exist_ok=True)
    for n in names():
        cfg, xml, _, _ = load_robot(n)
        m = mujoco.MjModel.from_xml_path(xml)
        T = tree(m, cfg, m.nq)
        s, L = lite(n, cfg)
        ids, cnt = np.unique(L, return_counts=True)
        T.update(name=n, title=cfg["title"], source=cfg["source"], home=r4(np.degrees(cfg["home"])), turned=cfg.get("turned"), room="ur5" if cfg.get("table") == "ur5" else "clean",
                 workspace=cfg["workspace"], object_scale=cfg["object_scale"], default_camera=cfg.get("default_camera", list(cfg["cameras"])[0]), camera_note=cfg["camera_note"],
                 lite=[[T["links"][int(i)][0], int(c)] for i, c in zip(ids, cnt)], demos=demos(n))
        io.save_spz(os.path.join(out, n + ".lite.spz"), s, bits=14)
        shutil.copy(os.path.join(folder(n), "splats.spz"), os.path.join(out, n + ".spz"))
        json.dump(T, open(os.path.join(out, n + ".json"), "w"), separators=(",", ":"))
        print(n, len(L), "lite splats", [os.path.getsize(os.path.join(out, n + e)) // 1024 for e in (".json", ".lite.spz", ".spz")], "KB", flush=True)
    for o in obj.names():
        io.save_spz(os.path.join(out, o + ".spz"), obj.splats(o, 1.0), bits=14)
    light_things(out)
    rooms(out)
    lineup(out)


def rooms(out):
    """The lab, with the table top as a picture on a flat board: things on the table then never sink into it."""
    import cv2
    from PIL import Image
    info = {}
    for name, table in (("room", "clean"), ("room.ur5", "ur5")):
        s = bg.load(table)
        x, (x0, x1), (y0, y1) = s["xyz"], bg.TABLE["x"], bg.TABLE["y"]
        x0, x1, y0, y1 = x0 - 0.0, x1 - 0.022, y0 + 0.022, y1 - 0.022
        low = (x[:, 2] > -0.08) & (x[:, 2] < 0.012)
        near = (x[:, 0] > x0 - 0.08) & (x[:, 0] < x1 + 0.08) & (x[:, 1] > y0 - 0.08) & (x[:, 1] < y1 + 0.08)
        inside = (x[:, 0] > x0) & (x[:, 0] < x1) & (x[:, 1] > y0) & (x[:, 1] < y1)
        t = io.pick(s, low & near)
        H, W = round(1300 * (x1 - x0)), round(1300 * (y1 - y0))
        far = 60.0
        f = W / (y1 - y0) * far
        V = np.eye(4)
        V[:3, :3] = np.array([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]])
        V[:3, 3] = -V[:3, :3] @ np.array([(x0 + x1) / 2, (y0 + y1) / 2, far])
        im, T, _, _ = render.rasterize(t["xyz"], render.covariances(t["quat"], t["scale"]), t["rgb"], t["alpha"], np.zeros(len(t["alpha"]), np.int32), V, (f, f, W / 2, H / 2), (W, H))
        a = np.clip(1 - T, 1e-3, 1)[..., None]
        px = (np.clip(im / a, 0, 1) * 255).astype(np.uint8)
        px = cv2.inpaint(px, (T > 0.6).astype(np.uint8) * 255, 5, cv2.INPAINT_TELEA)
        Image.fromarray(px).save(os.path.join(out, name + ".jpg"), quality=84)
        rest = io.pick(s, ~(low & inside))
        io.save_spz(os.path.join(out, name + ".spz"), rest, bits=12)
        info[name] = dict(x=r4([x0, x1]), y=r4([y0, y1]))
        print(name, len(x), "->", len(rest["xyz"]), "splats", W, H, "board,", [os.path.getsize(os.path.join(out, name + e)) // 1024 for e in (".jpg", ".spz")], "KB", flush=True)
    json.dump(info, open(os.path.join(out, "rooms.json"), "w"))


def lineup(out):
    """The five tasks that run at the same time, and a picture of the wood for their tables (cubes.py cuts it to size)."""
    from PIL import Image
    sys.path.insert(0, os.path.join(ROOT, "dev"))
    import lineup as L
    t = L.table()
    W, H = 2600, round(2600 * (L.X1 - L.X0) / (L.Y1 - L.Y0))
    far, f = 60.0, 2600 / (L.Y1 - L.Y0) * 60.0
    V = np.eye(4)                                      # straight down; image right is +y, image up is -x (the far edge)
    V[:3, :3] = np.array([[0, 1.0, 0], [1.0, 0, 0], [0, 0, -1.0]])
    V[:3, 3] = -V[:3, :3] @ np.array([(L.X0 + L.X1) / 2, (L.Y0 + L.Y1) / 2, far])
    im, T, _, _ = render.rasterize(t["xyz"], render.covariances(t["quat"], t["scale"]), t["rgb"], t["alpha"], np.zeros(len(t["alpha"]), np.int32), V, (f, f, W / 2, H / 2), (W, H))
    im = im + T[..., None] * np.array([0.72, 0.62, 0.50], np.float32)
    Image.fromarray((np.clip(im, 0, 1) * 255).astype(np.uint8)).save(os.path.join(out, "table.jpg"), quality=86)
    cast = []
    for name, task, sim, Q in L.load():
        m = sim.model
        J = [m.jnt_qposadr[j] for j in range(m.njnt) if m.jnt_type[j] in (2, 3)]
        O = [q for o in sim.objects for q in range(m.joint("object_" + o).qposadr[0], m.joint("object_" + o).qposadr[0] + 7)]
        cast.append(dict(name=name, task=task, objects=sim.objects, fps=12, scale=sim.object_scale, joints=pack(Q[::2, J]), poses=pack(Q[::2, O])))
    json.dump(dict(cast=cast), open(os.path.join(out, "lineup.json"), "w"), separators=(",", ":"))


if __name__ == "__main__":
    where = os.path.join(ROOT, "web", "robots")
    dict(rooms=rooms, lineup=lineup, things=light_things).get(sys.argv[1] if len(sys.argv) > 1 else "", main)(where)

"""The five tasks that run in the README picture and on the web page (see cubes.py).

python dev/lineup.py       run the tasks once in physics and keep the motion
"""
import json
import os
import sys
import numpy as np
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import background as bg, io  # noqa: E402
from splatsim_easy.data import record  # noqa: E402
from splatsim_easy.sim import Sim  # noqa: E402

FPS = 24
# name, task, seed to start from
CAST = [("so101", "put the apple on the plate", 5), ("ur5", "put the banana on the plate", 2), ("yam", "put the apple on the plate, then put the banana on the plate", 11),
        ("franka", "put the apple on the plate", 4), ("aloha", "put the block on the plate, then put the banana on the plate", 8)]
KEEP = os.path.join(ROOT, "dev", "lineup.npz")
X0, X1, Y0, Y1 = -0.10, 0.80, -2.62, 2.52                                       # size of the wood picture, metres


def table():
    """The clean wood of the real scan, repeated and mirrored along its grain."""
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
    return t


def run_tasks():
    out, meta = {}, []
    for name, task, seed in CAST:
        from splatsim_easy.demo import objects_in
        for s in range(seed, seed + 30):
            sim = Sim(name, objects=objects_in(task), background=None, seed=s)
            sim.reset(randomize=True)
            res, Q, _, _ = record(sim, task, FPS)
            if res["success"]:
                break
        print(name, s, res, len(Q), flush=True)
        out[name] = Q.astype(np.float32)
        meta.append(dict(name=name, task=task, objects=sim.objects, frames=len(Q)))
    np.savez_compressed(KEEP, meta=json.dumps(meta), **out)


def load():
    """Every robot with the motion that was recorded: [(name, task, sim, qpos per frame)]."""
    z = np.load(KEEP)
    return [(m["name"], m["task"], Sim(m["name"], objects=m["objects"], background=None), z[m["name"]]) for m in json.loads(str(z["meta"]))]


if __name__ == "__main__":
    run_tasks()

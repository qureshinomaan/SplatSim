"""The real lab from the SplatSim paper, as a background for any robot."""
import os
import numpy as np
from . import io

HERE = os.path.dirname(os.path.abspath(__file__))
TABLE = dict(x=(-0.10, 0.80), y=(-0.76, 0.77))        # metres, in the frame of the scanned UR5
BACKDROP = np.array([0.77, 0.755, 0.725], np.float32)
PLANE = np.array([0.00606506, 0.00391417, -0.02566295])


def _level(s):
    """Shift every splat so that the table top is z = 0 everywhere."""
    x = s["xyz"].copy()
    x[:, 2] -= x[:, :2] @ PLANE[:2].astype(np.float32) + np.float32(PLANE[2])
    return dict(s, xyz=x)


def _clean(s):
    """Take the UR5's mounting plate and the tape off the table, and patch the wood from clean parts of the same table."""
    x = s["xyz"]
    big = s["scale"].max(1)
    above = (x[:, 2] > 0.012) & (x[:, 0] > TABLE["x"][0]) & (x[:, 0] < TABLE["x"][1] - 0.04) & (np.abs(x[:, 1]) < 0.55)
    dark = (x[:, 0] > -0.25) & (x[:, 0] <= TABLE["x"][0]) & (np.abs(x[:, 1]) < 0.3) & (x[:, 2] > -0.12) & (x[:, 2] < 0.6)
    s = io.pick(s, ~(above | dark))
    x, big = s["xyz"], s["scale"].max(1)
    flat = np.abs(x[:, 2]) < 0.02
    out, add = np.zeros(len(x), bool), []
    for (x0, x1), (y0, y1), dy in (((-0.13, 0.14), (-0.14, 0.27), -0.40), ((0.14, 0.27), (-0.05, 0.27), -0.33), ((0.27, 0.70), (-0.20, 0.27), -0.47),
                                   ((0.27, 0.42), (0.40, 0.60), -0.80)):
        hole = (x[:, 0] > x0) & (x[:, 0] < x1) & (x[:, 1] > y0) & (x[:, 1] < y1) & (x[:, 2] > -0.035) & (x[:, 2] < 0.05)
        src = (x[:, 0] > x0) & (x[:, 0] < x1) & (x[:, 1] > y0 + dy) & (x[:, 1] < y1 + dy) & flat & (big < 0.06)
        out |= hole
        p = io.pick(s, src)
        add.append(dict(p, xyz=p["xyz"] - np.array([0, dy, 0], np.float32)))
    return io.join(io.pick(s, ~out), *add)


def load(table="clean", turned=None):
    """turned=x0 turns the room half way round, so that a robot looking along +x faces the posters. x0 shifts it."""
    s = _level(io.load_spz(os.path.join(HERE, "assets", "lab.spz")))
    if table != "ur5":
        s = _clean(s)
    if turned is not None:
        x, q = s["xyz"], s["quat"]                     # half a turn about z
        s = dict(s, xyz=np.stack([np.float32(turned) - x[:, 0], -x[:, 1], x[:, 2]], 1), quat=np.stack([-q[:, 3], -q[:, 2], q[:, 1], q[:, 0]], 1))
    return s


def table_box(turned=None):
    (x0, x1), y = TABLE["x"], TABLE["y"]
    return ((turned - x1, turned - x0), (-y[1], -y[0])) if turned is not None else ((x0, x1), y)

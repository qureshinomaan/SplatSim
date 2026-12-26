"""A robot is a folder with three files:

robot.xml    the MuJoCo model (joints, collision shapes, motors), without any visual meshes
splats.spz   the Gaussians, each in the frame of the link it belongs to
robot.json   names: which joints form an arm, how the gripper opens, cameras, home pose, splats per link
"""
import json
import os
import re
import numpy as np
from . import io

HERE = os.path.dirname(os.path.abspath(__file__))
BUILT_IN = os.path.join(HERE, "assets", "robots")


def names():
    return sorted(d for d in os.listdir(BUILT_IN) if os.path.exists(os.path.join(BUILT_IN, d, "robot.json")))


def folder(robot):
    """A built-in name such as "franka", or the path of a robot folder made with rig or from_model."""
    robot = str(robot)
    if robot in names():
        return os.path.join(BUILT_IN, robot)
    if os.path.exists(os.path.join(robot, "robot.json")):
        return robot
    raise ValueError(f'Unknown robot "{robot}". Use one of: {", ".join(names())}, or the path of a robot folder you made.')


def save_robot(path, spec, splats, config):
    """spec: a mujoco.MjSpec, already compiled once. splats["body"]: MuJoCo body ids."""
    os.makedirs(path, exist_ok=True)
    m = spec.compile()
    order = np.argsort(splats["body"], kind="stable")
    s = io.pick(splats, order)
    ids, counts = np.unique(s["body"], return_counts=True)
    config = dict(config, links=[dict(body=m.body(int(i)).name, splats=int(n)) for i, n in zip(ids, counts)])
    io.save_spz(os.path.join(path, "splats.spz"), s, bits=16)
    with open(os.path.join(path, "robot.xml"), "w") as f:
        f.write(re.sub(r' input="\w+"', "", spec.to_xml()))              # a label that MuJoCo before 3.17 does not know
    with open(os.path.join(path, "robot.json"), "w") as f:
        json.dump(config, f, indent=1)


def load_robot(robot, clean_surface=False):
    """Returns (config, path of robot.xml, splats, index into config["links"] per splat).

    clean_surface: for robots that come from a real scan, load the simulator's surface instead. Alignment uses it.
    """
    p = folder(robot)
    cfg = json.load(open(os.path.join(p, "robot.json")))
    ref = os.path.join(p, "surface.spz")
    if clean_surface and os.path.exists(ref):
        cfg = dict(cfg, links=cfg["surface_links"])
    else:
        ref = os.path.join(p, "splats.spz")
    link = np.repeat(np.arange(len(cfg["links"])), [l["splats"] for l in cfg["links"]])
    return cfg, os.path.join(p, "robot.xml"), io.load_spz(ref), link

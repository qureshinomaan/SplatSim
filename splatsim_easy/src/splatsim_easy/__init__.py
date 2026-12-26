"""SplatSim, made easy: photo-like robot simulation with Gaussian splats, on any computer, without a GPU.

    from splatsim_easy import Sim, make_dataset, rig

    Sim("franka").set_joints(deg=[0, -20, 0, -135, 0, 115, 45], grip=1).save("franka.png")
    make_dataset("yam", "put the apple on the plate", episodes=10, out="my_data")
    rig("scan.ply", "ur5", out="my_robot", deg=[0, -90, 90, -90, -90, 0])

Guide for people and agents: https://qureshinomaan.github.io/splatsim/llms.txt
"""
__version__ = "0.1.0"

BIBTEX = """@inproceedings{qureshi2025splatsim,
  title         = {SplatSim: Zero-Shot Sim2Real Transfer of RGB Manipulation Policies Using Gaussian Splatting},
  author        = {Mohammad Nomaan Qureshi and Sparsh Garg and Francisco Yandun and David Held and George Kantor and Abhisesh Silwal},
  booktitle     = {2025 IEEE International Conference on Robotics and Automation (ICRA)},
  year          = {2025},
  pages         = {6502-6509},
  doi           = {10.1109/ICRA55743.2025.11128339},
  eprint        = {2409.10161},
  archivePrefix = {arXiv},
  primaryClass  = {cs.RO},
  url           = {https://arxiv.org/abs/2409.10161}
}"""


def cite():
    """BibTeX for the SplatSim paper."""
    return BIBTEX


def robots():
    """The built-in robots: name -> what it is, its joints, limits, cameras and home pose."""
    from .library import load_robot, names
    import mujoco
    import numpy as np
    out = {}
    for n in names():
        cfg, xml, _, _ = load_robot(n)
        m = mujoco.MjModel.from_xml_path(xml)
        J = [j for a in cfg["arms"].values() for j in a["joints"]]
        out[n] = dict(title=cfg["title"], joints=J, limits_deg={j: np.degrees(m.joint(j).range).round().tolist() for j in J},
                      home_deg=np.degrees(cfg["home"]).round(1).tolist(), arms=list(cfg["arms"]), cameras=list(cfg["cameras"]),
                      policy_cameras=cfg.get("policy_cameras", list(cfg["cameras"])), workspace=cfg["workspace"], source=cfg["source"], cameras_note=cfg["camera_note"])
    return out


def scan_to_data(scan, task, robot=None, deg=None, episodes=10, out="dataset", robot_folder=None, say=print, **kw):
    """Beta. A raw Gaussian splat of a robot in, a LeRobot dataset out: finds the robot, makes it movable, runs the task."""
    import os
    from .data import make_dataset
    from .rigging import rig as _rig
    folder = robot_folder or os.path.normpath(str(out)) + "_robot"
    path = _rig(scan, robot, out=folder, deg=deg, say=say)
    return dict(make_dataset(path, task, episodes=episodes, out=out, say=say, **kw), robot_folder=path)


def __getattr__(name):                                        # import the heavy parts only when they are used
    where = dict(Sim="sim", rig="rigging", from_model="rigging", make_dataset="data", make_video="data", load="io", save_ply="io")
    if name in where:
        import importlib
        return getattr(importlib.import_module("." + where[name], __name__), name)
    raise AttributeError(f"splatsim_easy has no '{name}'. It has: Sim, robots, make_dataset, make_video, rig, from_model, scan_to_data, load, save_ply, cite.")


__all__ = ["Sim", "robots", "make_dataset", "make_video", "rig", "from_model", "scan_to_data", "load", "save_ply", "cite"]

"""python -m pytest tests        (about five minutes on two CPU cores)"""
import json
import os
import subprocess
import sys
import numpy as np
import pytest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from capture import capture, scramble  # noqa: E402
from splatsim_easy import Sim, io, make_dataset, rig, robots  # noqa: E402

ALL = ["ur5", "franka", "yam", "aloha", "so101"]


def cli(*args, cwd):
    r = subprocess.run([sys.executable, "-m", "splatsim_easy", *args], capture_output=True, text=True, cwd=cwd)
    return r.returncode, json.loads(r.stdout.strip().splitlines()[-1])


@pytest.mark.parametrize("name", ALL)
def test_robot_shows_in_every_camera_that_should_see_it(name):
    sim = Sim(name, objects=["apple", "plate"])
    for cam in sim.cameras:
        im = sim.image(cam)
        assert im.shape == (360, 640, 3) and im.std() > 8
    assert sim.visible() > 0.01


@pytest.mark.parametrize("name", ALL)
def test_robot_does_a_task(name):
    sim = Sim(name, objects=["apple", "plate"], background=None, seed=1)
    good = 0
    for _ in range(3):
        sim.reset(randomize=True)
        good += sim.run("put the apple on the plate")["success"]
    assert good >= 2


@pytest.mark.parametrize("name", ALL)
def test_joints_go_where_they_are_told(name):
    sim = Sim(name)
    home = np.array(robots()[name]["home_deg"])
    sim.set_joints(deg=home + 3, grip=0.5)
    assert np.allclose(list(sim.state()["joints_deg"].values()), home + 3, atol=0.2)
    with pytest.raises(ValueError, match="needs"):
        sim.set_joints(deg=[0, 0])


def test_reach():
    sim = Sim("franka")
    sim.reach(0.5, 0.1, 0.1)
    assert np.linalg.norm(np.array(sim.state()["fingertips"]) - [0.5, 0.1, 0.1]) < 0.01
    with pytest.raises(ValueError):
        sim.reach(2.0, 0, 0.1)


@pytest.mark.parametrize("name", ALL)
def test_scan_with_known_angles(name, tmp_path):
    rng = np.random.default_rng(2)
    sim = Sim(name, objects=["apple", "plate"], seed=2)
    sim.reset(randomize=True)
    s, T = scramble(capture(sim, rng), rng)
    path = rig(s, name, out=str(tmp_path / "robot"), rad=sim.data.qpos[sim._adr], say=lambda *a: None)
    scan = Sim(path).config["scan"]
    assert scan["score"] > 0.8
    M = np.array(scan["matrix"]) @ T                                         # should be the identity
    if name == "aloha" and M[0, 0] < 0:                                      # its arms look alike, so half a turn is just as right
        M = np.diag([-1, -1, 1, 1]) @ M
    assert abs(np.cbrt(np.linalg.det(M[:3, :3])) - 1) < 0.08 and np.linalg.norm(M[:3, 3]) < 0.06


@pytest.mark.parametrize("name", ["ur5", "franka"])
def test_scan_with_unknown_angles(name, tmp_path):
    rng = np.random.default_rng(1)
    sim = Sim(name, objects=["apple", "plate"], seed=1)
    sim.reset(randomize=True)
    s, _ = scramble(capture(sim, rng), rng)
    path = rig(s, name, out=str(tmp_path / "robot"), say=lambda *a: None)
    bend = np.degrees(sim.data.qpos[sim._adr])[1:4]                          # the first joint cannot be told from the base's turn
    assert np.allclose(np.array(Sim(path).config["scan"]["joints_deg"])[1:4], bend, atol=8)


def test_wrong_angles_are_refused(tmp_path):
    rng = np.random.default_rng(1)
    sim = Sim("franka", objects=["apple", "plate"], seed=1)
    s, _ = scramble(capture(sim, rng), rng)
    with pytest.raises(LookupError, match="not found with confidence|Nothing"):
        rig(s, "franka", out=str(tmp_path / "robot"), deg=[0, 60, 0, -40, 0, 60, 0], say=lambda *a: None)
    assert not (tmp_path / "robot").exists()


def test_dataset(tmp_path):
    r = make_dataset("so101", "pick up the block", episodes=1, out=str(tmp_path / "d"), size=(320, 180), cameras=["front"], say=lambda *a: None)
    info = json.load(open(tmp_path / "d" / "meta" / "info.json"))
    assert info["total_episodes"] == 1 and info["total_frames"] == r["frames"] and os.path.exists(r["preview"])


def test_splat_files_survive_a_round_trip(tmp_path):
    s = Sim("so101", background=None).splats
    for name in ("a.ply", "a.spz"):
        (io.save_ply if name.endswith("ply") else io.save_spz)(str(tmp_path / name), s)
        t = io.load(str(tmp_path / name))
        assert len(t["xyz"]) == len(s["xyz"]) and np.abs(t["xyz"] - s["xyz"]).max() < 2e-3 and np.abs(t["rgb"] - s["rgb"]).max() < 0.02


def test_command_line(tmp_path):
    code, r = cli("image", "--robot", "yam", "--objects", "apple,plate", "--out", "a.png", cwd=tmp_path)
    assert code == 0 and r["ok"] and (tmp_path / "a.png").exists()
    for bad in (["image", "--robot", "kuka"], ["image", "--deg", "1 2"], ["video", "--task", "fold the shirt"], ["scan", "--splat", "missing.ply", "--robot", "ur5"], ["fly"]):
        code, r = cli(*bad, cwd=tmp_path)
        assert code == 1 and not r["ok"] and len(r["error"]) > 20


def test_any_other_robot(tmp_path):
    """A URDF-like model without a scan: it can be posed and photographed, and says what it cannot do."""
    from splatsim_easy import from_model
    xml = tmp_path / "two_link.xml"
    xml.write_text("""<mujoco><worldbody><body name="a" pos="0 0 .05"><joint name="turn" axis="0 0 1" range="-170 170" limited="true"/><geom type="capsule" fromto="0 0 0 0 0 .3" size=".04"/>
      <body name="b" pos="0 0 .3"><joint name="bend" axis="0 1 0" range="-100 100" limited="true"/><geom type="capsule" fromto="0 0 0 0 0 .3" size=".03"/></body></body></worldbody></mujoco>""")
    sim = Sim(from_model(str(xml), str(tmp_path / "bot"), say=lambda *a: None))
    a = sim.image()
    sim.set_joints(deg=[30, 60])
    assert np.abs(sim.image().astype(int) - a).mean() > 0.5
    with pytest.raises(ValueError, match="gripper"):
        sim.grip(1)

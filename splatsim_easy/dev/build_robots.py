"""Build the robot folders in splatsim_easy/assets/robots from public simulator models.

You only need this to change the built-in robots. It reads these folders, which you can set as environment variables:
  MENAGERIE     a clone of github.com/google-deepmind/mujoco_menagerie
  SPLATSIM      sisbot.urdf of the SplatSim repository (found by itself when this folder is inside the repository)
  UR5_MESHES    the ur5/visual meshes from SplatSim's pybullet-playground-wrapper submodule
  UR5_SCAN      the reduced UR5 scan: assets/splats/ur5/ of github.com/qureshinomaan/qureshinomaan.github.io
Run: python dev/build_robots.py [name ...]
"""
import json
import os
import sys
import mujoco
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))
from splatsim_easy import from_sim  # noqa: E402
from splatsim_easy.model import R2q, grip_poses, q2R, strip, tcp  # noqa: E402
from splatsim_easy.library import save_robot  # noqa: E402

M = os.environ.get("MENAGERIE", "mujoco_menagerie")
OUT = os.path.join(ROOT, "src", "splatsim_easy", "assets", "robots")
D405 = dict(fx=634.09, fy=634.09, w=1280, h=720)      # 1.93 mm lens on a 3.896 x 2.14 mm sensor


def rot(axis, deg):
    a, (x, y, z) = np.radians(deg), np.eye(3)["xyz".index(axis)]
    K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K


def child(path):
    s = mujoco.MjSpec.from_file(path)
    for k in list(s.keys):
        s.delete(k)
    return s


def arm(prefix, joints, grip_act, open_, closed, tcp_site, acts=None):
    return dict(joints=[prefix + j for j in joints], actuators=[prefix + a for a in (acts or joints)],
                gripper=dict(actuator=prefix + grip_act, open=open_, closed=closed), tcp=tcp_site)


def cam(body, pos, R, K=D405, **kw):
    return dict(body=body, pos=np.round(pos, 6).tolist(), quat=np.round(R2q(R), 7).tolist(), **K, **kw)


def look(eye, at, up=(0, 0, 1)):
    z = np.subtract(at, eye).astype(float); z /= np.linalg.norm(z)
    x = np.cross(z, up); x /= np.linalg.norm(x)
    return np.stack([x, np.cross(z, x), z], 1)


GL2CV = np.diag([1.0, -1, -1])          # MuJoCo cameras look along -z


def franka():
    s = child(f"{M}/franka_emika_panda/panda.xml")
    tcp(s, "hand", "tcp", [0, 0, 0.1034], [0, 0, 1], [0, 1, 0])
    J = [f"joint{i}" for i in range(1, 8)]
    return s, dict(
        title="Franka Panda with the Franka Hand", source="MuJoCo Menagerie franka_emika_panda (Apache-2.0)",
        arms=dict(arm=arm("", J, "actuator8", 255, 0, "tcp", [f"actuator{i}" for i in range(1, 8)])),
        home=[0, -0.35, 0, -2.35, 0, 2.0, 0.785],
        cameras=dict(front=cam("world", [1.12, 0.62, 0.60], look([1.12, 0.62, 0.60], [0.30, 0.0, 0.22])),
                     top=cam("world", [0.5, 0, 1.15], look([0.5, 0, 1.15], [0.46, 0, 0], (1, 0, 0))),
                     wrist=cam("hand", [0.072, 0, 0.012], look([0.072, 0, 0.012], [0.012, 0, 0.16], (1, 0, 0)))),
        camera_note="Franka has no standard camera set, so these three are ours.",
        workspace=dict(x=[0.38, 0.62], y=[-0.24, 0.24]), object_scale=0.85, table="clean")


def yam():
    s = mujoco.MjSpec()
    for side, y in (("left", 0.305), ("right", -0.305)):
        s.attach(child(f"{M}/i2rt_yam/yam_linear_4310.xml"), prefix=side + "_", frame=s.worldbody.add_frame(pos=[0, y, 0]))
        tcp(s, side + "_link_6", side + "_tcp", [0, 0, 0.1347], [0, 0, 1], [1, 0, 0])
    J = [f"joint{i}" for i in range(1, 7)]
    # I2RT yam_station_linear_4310_d405: arms 0.61 m apart, overhead D405 0.954 m up, 60 degrees below horizontal
    top = q2R([0.183, -0.683, 0.683, -0.183])
    return s, dict(
        title="Bimanual I2RT YAM station (two arms, overhead and wrist D405 cameras)",
        source="MuJoCo Menagerie i2rt_yam (MIT); station layout from github.com/i2rt-robotics/i2rt yam_station_linear_4310_d405 (MIT)",
        arms={k: arm(k + "_", J, "gripper", 0.0475, -0.005, k + "_tcp") for k in ("left", "right")},
        home=[0, 1.05, 1.15, -0.95, 0, 0] * 2,
        cameras=dict(top=cam("world", [-0.166, 0, 0.954], top),
                     left_wrist=cam("left_wrist_camera", [0, 0, 0], np.eye(3)), right_wrist=cam("right_wrist_camera", [0, 0, 0], np.eye(3)),
                     view=cam("world", [-0.66, 0.66, 0.80], look([-0.66, 0.66, 0.80], [0.30, -0.10, 0.10]))),
        default_camera="view", policy_cameras=["top", "left_wrist", "right_wrist"],
        camera_note="top, left_wrist and right_wrist are at I2RT's published station positions. view is ours, for watching.",
        workspace=dict(x=[0.26, 0.48], y=[-0.28, 0.28]), tilts=[0, 20, 40, 55], max_z=0.2, object_scale=0.85, table="clean", turned=0.66)


def aloha():
    s = child(f"{M}/aloha/aloha.xml")
    for side in ("left", "right"):       # turned so that x is forward and y is left, like the other robots
        b = s.body(side + "/base_link")
        b.pos, b.quat = rot("z", -90) @ b.pos, R2q(rot("z", -90) @ q2R(b.quat))
    for side in ("left", "right"):
        s.add_exclude(name=side + "_fingers", bodyname1=side + "/left_finger_link", bodyname2=side + "/right_finger_link")
        tcp(s, side + "/gripper_link", side + "_tcp", [0.13, 0, -0.003], [1, 0, 0], [0, 1, 0])
    J = ["waist", "shoulder", "elbow", "forearm_roll", "wrist_angle", "wrist_rotate"]
    Z = rot("z", -90)
    hi, lo = q2R([0.976332, 0.216277, 0, 0]), q2R([0.672659, 0.739953, 0, 0])
    w = q2R([np.cos(2.70525955359 / 2), np.sin(2.70525955359 / 2), 0, 0])
    return s, dict(
        title="ALOHA 2 (two ViperX 300 arms)", source="MuJoCo Menagerie aloha (BSD-3-Clause)",
        arms={k: arm(k + "/", J, "gripper", 0.037, 0.002, k + "_tcp") for k in ("left", "right")},
        home=[0, -0.96, 1.16, 0, 0.9, 0] * 2,
        cameras=dict(top=cam("world", Z @ [0, -0.303794, 1.02524], Z @ hi @ GL2CV),
                     low=cam("world", Z @ [0, -0.377167, 0.0316055], Z @ lo @ GL2CV),
                     left_wrist=cam("left/gripper_base", [0, -0.0824748, -0.0095955], w @ GL2CV),
                     right_wrist=cam("right/gripper_base", [0, -0.0824748, -0.0095955], w @ GL2CV),
                     view=cam("world", [-0.88, 0.52, 0.80], look([-0.88, 0.52, 0.80], [0.10, -0.06, 0.10]))),
        default_camera="view", policy_cameras=["top", "low", "left_wrist", "right_wrist"],
        camera_note="top, low and the wrist cameras are at the ALOHA 2 positions from Menagerie (cam_high, cam_low, cam_left_wrist, cam_right_wrist). view is ours, for watching.",
        workspace=dict(x=[-0.12, 0.16], y=[-0.18, 0.18]), max_z=0.2, object_scale=0.7, table="clean", turned=0.42)


def so101():
    s = child(f"{M}/robotstudio_so101/so101.xml")
    J = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
    return s, dict(
        title="SO-101 (LeRobot)", source="MuJoCo Menagerie robotstudio_so101 (Apache-2.0)",
        arms=dict(arm=arm("", J, "gripper", 1.2, -0.17, "tcp")),
        home=[0, -0.9, 0.9, 0.9, 0],
        cameras=dict(front=cam("world", [0.62, 0.34, 0.36], look([0.62, 0.34, 0.36], [0.17, 0, 0.07])),
                     top=cam("world", [0.24, 0, 0.62], look([0.24, 0, 0.62], [0.22, 0, 0], (1, 0, 0)))),
        camera_note="wrist is Menagerie's SO-101 wrist camera. front and top are ours.",
        workspace=dict(x=[0.17, 0.27], y=[-0.13, 0.13]), tilts=[0, 20, 40, 55], max_z=0.1, object_scale=0.55, table="clean")


SPLATSIM = os.environ.get("SPLATSIM", os.path.join(os.path.dirname(ROOT), "splatsim", "robot_definitions", "urdf", "sisbot.urdf"))
UR5_MESHES = os.environ.get("UR5_MESHES", os.path.join(os.path.dirname(ROOT), "submodules", "pybullet-playground-wrapper", "pybullet_playground", "meshes", "ur5", "visual"))


def ur5_model():
    """The paper's robot: UR5 with a Robotiq 2F-85. The arm comes from SplatSim's URDF, the gripper from Menagerie."""
    import xml.etree.ElementTree as ET
    u = ET.parse(SPLATSIM).getroot()
    F = lambda e, k, d: [float(t) for t in ((e.get(k) if e is not None else None) or d).split()]

    def rpy(r, p, y):
        return rot("z", np.degrees(y)) @ rot("y", np.degrees(p)) @ rot("x", np.degrees(r))
    s = mujoco.MjSpec()
    s.compiler.degree = False
    names = ["base_link", "shoulder_link", "upper_arm_link", "forearm_link", "wrist_1_link", "wrist_2_link", "wrist_3_link"]
    joints = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
    caps = [None, [([0, 0, -0.04], [0, 0, 0.03], 0.058)], [([0, 0, 0.0], [0, 0, 0.42], 0.055)], [([0, 0, 0.0], [0, 0, 0.38], 0.045)],
            [([0, 0.0, 0], [0, 0.09, 0], 0.042)], [([0, 0, 0], [0, 0, 0.09], 0.042)], [([0, 0.02, 0], [0, 0.07, 0], 0.038)]]
    parent = s.worldbody
    for i, n in enumerate(names):
        link = next(l for l in u.findall("link") if l.get("name") == n)
        if i:
            j = next(j for j in u.findall("joint") if j.find("child").get("link") == n)
            o = j.find("origin")
            b = parent.add_body(name=n, pos=F(o, "xyz", "0 0 0"), quat=R2q(rpy(*F(o, "rpy", "0 0 0"))))
            b.add_joint(name=joints[i - 1], axis=F(j.find("axis"), "xyz", "1 0 0"), range=[-2 * np.pi, 2 * np.pi] if i != 3 else [-2.79, 2.79],
                        armature=0.1, damping=2)
            size = 150 if i < 4 else 28
            a = s.add_actuator(name=joints[i - 1], target=joints[i - 1], trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=2000 if i < 4 else 500, kv=400 if i < 4 else 100)
            a.forcerange = [-size, size]
        else:
            b = parent.add_body(name=n, pos=[0, 0, 0.02566])
        I = link.find("inertial")
        if I is not None:
            t = I.find("inertia")
            b.explicitinertial, b.mass = True, float(I.find("mass").get("value"))
            b.ipos, b.inertia = F(I.find("origin"), "xyz", "0 0 0"), np.maximum([float(t.get(k)) for k in ("ixx", "iyy", "izz")], 1e-4)
        v = link.find("visual")
        f = os.path.basename(v.find("geometry/mesh").get("filename"))
        s.add_mesh(name=n, file=os.path.join(UR5_MESHES, f))
        o = v.find("origin")
        b.add_geom(name=n + "_visual", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=n, pos=F(o, "xyz", "0 0 0"), quat=R2q(rpy(*F(o, "rpy", "0 0 0"))),
                   contype=0, conaffinity=0, group=2, rgba=[0.7, 0.7, 0.72, 1])
        for p, q, r in caps[i] or []:
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_CAPSULE, fromto=[*p, *q], size=[r, 0, 0], group=3)
        parent = b
    j = next(j for j in u.findall("joint") if j.get("name") == "arm_gripper_joint").find("origin")
    base = np.array(F(j, "xyz", "0 0 0")), rpy(*F(j, "rpy", "0 0 0"))
    mount = np.array([0, 0, 0.0108]), q2R([1, 0, 0, -1])               # base inside Menagerie's base_mount, plus its own offset
    R = base[1] @ mount[1].T
    s.attach(child(f"{M}/robotiq_2f85/2f85.xml"), prefix="", frame=parent.add_frame(pos=base[0] - R @ mount[0], quat=R2q(R)))
    tcp(s, "base", "tcp", [0, 0, 0.145], [0, 0, 1], [0, 1, 0])
    return s, joints


def ur5():
    s, joints = ur5_model()
    return s, dict(
        title="UR5 with a Robotiq 2F-85 (a real scan, from the SplatSim paper)",
        source="Real Gaussian splat scan and UR5 kinematics from SplatSim; gripper model from MuJoCo Menagerie robotiq_2f85 (BSD-2-Clause)",
        arms=dict(arm=arm("", joints, "fingers_actuator", 0, 255, "tcp")),
        home=np.radians([0, -90, 90, -90, -90, 0]).round(5).tolist(),
        cameras=dict(front=cam("world", [1.18, 0.62, 0.58], look([1.18, 0.62, 0.58], [0.33, 0.0, 0.17])),
                     top=cam("world", [0.5, 0, 1.15], look([0.5, 0, 1.15], [0.46, 0, 0], (1, 0, 0))),
                     wrist=cam("base", [0.085, 0, 0.02], look([0.085, 0, 0.02], [0.015, 0, 0.18], (1, 0, 0)))),
        camera_note="These three cameras are ours.",
        workspace=dict(x=[0.36, 0.6], y=[-0.24, 0.24]), object_scale=0.9, table="ur5")


BUILDERS = dict(ur5=ur5, franka=franka, yam=yam, aloha=aloha, so101=so101)
SPACING = dict(ur5=0.0025, franka=0.0024, yam=0.0019, aloha=0.0021, so101=0.0014)


def build(name):
    s, cfg = BUILDERS[name]()
    s.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    s.option.cone, s.option.impratio, s.option.timestep = mujoco.mjtCone.mjCONE_ELLIPTIC, 10, 0.002
    m = s.compile()
    if name == "so101":
        d = mujoco.MjData(m); mujoco.mj_forward(m, d)
        g = m.body("gripper").id
        site = m.site("gripperframe").id
        Rg, pg = d.xmat[g].reshape(3, 3), d.xpos[g]
        tip = Rg.T @ (d.site_xpos[site] - pg)
        jaw = np.mean([d.geom_xpos[m.geom(f"moving_jaw_sph_tip{i}").id] for i in (1, 2, 3)], 0)
        fix = np.mean([d.geom_xpos[m.geom(f"fixed_jaw_sph_tip{i}").id] for i in (1, 2, 3)], 0)
        close = Rg.T @ (jaw - fix)
        appr = Rg.T @ d.site_xmat[site].reshape(3, 3)[:, 0]
        print("so101 frame", tip.round(4), "approach", appr.round(3), "close", close.round(4))
        tcp(s, "gripper", "tcp", tip, appr, close)
        fj = Rg.T @ (fix - pg) - tip
        cfg["arms"]["arm"]["gripper"]["fixed_jaw"] = round(float(fj @ close / np.linalg.norm(close)), 4)
        print("fixed jaw at", cfg["arms"]["arm"]["gripper"]["fixed_jaw"])
        c = m.camera("wrist_cam")
        f = 360 / np.tan(np.radians(61) / 2)
        cfg["cameras"]["wrist"] = cam("gripper", c.pos, q2R(c.quat) @ GL2CV, dict(fx=round(f, 2), fy=round(f, 2), w=1280, h=720))
        m = s.compile()
    home = np.zeros(m.nq)
    names = [j for a in cfg["arms"].values() for j in a["joints"]]
    for j, v in zip(names, cfg["home"]):
        home[m.joint(j).qposadr[0]] = v
    splats = from_sim.splats_from_model(m, home, SPACING[name])
    strip(s, m)
    grip_poses(s.compile(), cfg, home)
    save_robot(os.path.join(OUT, name), s, splats, dict(name=name, **cfg))
    print(name, len(splats["xyz"]), "splats,", sum(os.path.getsize(os.path.join(OUT, name, f)) for f in os.listdir(os.path.join(OUT, name))) // 1024, "KB")


WEB = os.path.join(os.environ.get("UR5_SCAN", "qureshinomaan.github.io/assets/splats/ur5"), "")


def real_ur5():
    """Swap the simulated UR5 surface for the real scan: put the scan together, then label it again with KNN, fingers included."""
    import shutil
    import tempfile
    from scipy.spatial.transform import Rotation as Q
    from splatsim_easy import io
    from splatsim_easy.rigging import rig
    r = json.load(open(WEB + "rig.json"))
    T, frames = np.eye(4), [np.eye(4)]
    for j, q in zip(r["joints"], r["q_capture"]):
        A, B = np.eye(4), np.eye(4)
        A[:3, :3], A[:3, 3] = Q.from_euler("xyz", j["rpy"]).as_matrix(), j["xyz"]
        B[:3, :3] = Q.from_rotvec(np.array(j["axis"]) * q).as_matrix()
        T = T @ A @ B
        frames.append(T)
    parts = [io.load(WEB + "scene.spz")]
    for l, F in zip(r["links"], frames):
        s, R = io.load(WEB + l["file"]), Q.from_matrix(F[:3, :3])
        quat = (R * Q.from_quat(s["quat"][:, [1, 2, 3, 0]])).as_quat()[:, [3, 0, 1, 2]]
        parts.append(io.make(s["xyz"] @ F[:3, :3].T + F[:3, 3], quat, s["scale"], s["rgb"], s["alpha"]))
    tmp = tempfile.mkdtemp()
    M4 = np.eye(4)
    M4[2, 3] = 0.02566
    rig(io.join(*parts), "ur5", tmp + "/ur5", deg=[0, -90, 90, -90, -90, 0], grip=0.0, align_matrix=M4)
    here = os.path.join(OUT, "ur5")
    cfg, new = json.load(open(here + "/robot.json")), json.load(open(tmp + "/ur5/robot.json"))
    shutil.move(here + "/splats.spz", here + "/surface.spz")
    shutil.copy(tmp + "/ur5/splats.spz", here + "/splats.spz")
    cfg["surface_links"], cfg["links"] = cfg["links"], new["links"]
    json.dump(cfg, open(here + "/robot.json", "w"), indent=1)
    print("ur5: real scan,", sum(l["splats"] for l in cfg["links"]), "splats")


if __name__ == "__main__":
    for n in sys.argv[1:] or BUILDERS:
        build(n)
        if n == "ur5":
            real_ur5()

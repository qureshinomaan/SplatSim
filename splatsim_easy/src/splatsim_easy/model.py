"""Helpers that turn a MuJoCo or URDF model into a small, mesh-free robot.xml, and read URDF files robustly."""
import os
import tempfile
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from scipy.spatial import ConvexHull
from .from_sim import visual_geoms


def R2q(R):
    q = np.empty(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).ravel())
    return q


def q2R(q):
    R = np.empty(9)
    mujoco.mju_quat2Mat(R, np.asarray(q, float) / np.linalg.norm(q))
    return R.reshape(3, 3)


def hull(m, g, n=40):
    """Convex hull of a colliding mesh geom in its body frame, cut down to n points."""
    k = m.geom_dataid[g]
    V = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]] @ q2R(m.geom_quat[g]).T + m.geom_pos[g]
    V = V[ConvexHull(V).vertices]
    pick = [int(np.argmax(V[:, 0]))]
    d = np.linalg.norm(V - V[pick[0]], axis=1)
    while len(pick) < min(n, len(V)):
        pick.append(int(np.argmax(d)))
        d = np.minimum(d, np.linalg.norm(V - V[pick[-1]], axis=1))
    return V[pick]


def grip_poses(m, cfg, home, n=11):
    """Where every finger joint sits as the gripper goes from closed to open, measured by running the motor."""
    arm_joints = {j for a in cfg["arms"].values() for j in a["joints"]}
    for a in cfg["arms"].values():
        root = m.jnt_bodyid[m.joint(a["joints"][-1]).id]
        inside = lambda b: b == root or (b != 0 and inside(m.body_parentid[b]))
        fingers = [m.joint(j).name for j in range(m.njnt) if m.joint(j).name not in arm_joints and inside(m.jnt_bodyid[j])]
        d, G = mujoco.MjData(m), a["gripper"]
        rows = []
        for g in np.linspace(1, 0, n):
            for _ in range(2500 if not rows else 700):
                for b in cfg["arms"].values():           # hold the arms still
                    for j in b["joints"]:
                        d.qpos[m.joint(j).qposadr[0]], d.qvel[m.joint(j).dofadr[0]] = home[m.joint(j).qposadr[0]], 0
                d.ctrl[m.actuator(G["actuator"]).id] = G["closed"] + g * (G["open"] - G["closed"])
                mujoco.mj_step(m, d)
            rows.append([d.qpos[m.joint(j).qposadr[0]] for j in fingers])
        G["pose"] = {j: np.round(c[::-1], 5).tolist() for j, c in zip(fingers, np.array(rows).T)}


def strip(spec, m):
    """Drop everything only the eye needs. The splats replace it. Collision meshes become small hulls."""
    for b in list(spec.bodies):
        if b.name == "world":
            continue
        i = m.body(b.name).id
        b.gravcomp = 1                       # real arms compensate gravity in their own controllers
        b.explicitinertial = True
        b.fullinertia = [np.nan] * 6
        b.mass, b.ipos, b.iquat, b.inertia = m.body_mass[i], m.body_ipos[i], m.body_iquat[i], m.body_inertia[i]
    geoms = list(spec.geoms)
    assert len(geoms) == m.ngeom
    visual = set(visual_geoms(m))
    order = {id(g): g.id for g in geoms}
    n = 0
    for g in geoms:
        i = order[id(g)]
        hits = m.geom_contype[i] or m.geom_conaffinity[i]
        if not hits:
            spec.delete(g)
        elif m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH:
            n += 1
            mesh = spec.add_mesh(name=f"hull{n}")
            mesh.uservert = np.round(hull(m, i), 5).ravel()
            g.meshname, g.pos, g.quat, g.material = f"hull{n}", [0, 0, 0], [1, 0, 0, 0], ""
        else:
            g.material = ""
    used = {g.meshname for g in spec.geoms}
    for x in list(spec.meshes):
        if x.name not in used:
            spec.delete(x)
    for x in list(spec.materials):                                          # defaults may still name a material, so keep it, without pictures
        x.textures = [""] * len(x.textures)
    for x in list(spec.textures) + list(spec.keys) + list(spec.lights) + list(spec.cameras):
        spec.delete(x)
    return visual


def tcp(spec, body, name, pos, approach, close):
    """A site at the grasp point: z points out of the gripper, y is the closing direction."""
    z = np.asarray(approach, float); z /= np.linalg.norm(z)
    y = np.asarray(close, float); y -= z * (y @ z); y /= np.linalg.norm(y)
    s = spec.body(body).add_site(name=name, pos=pos, quat=R2q(np.stack([np.cross(y, z), y, z], 1)))
    s.size = [0.004] * 3
    return s


# ---- reading a user's robot model ----------------------------------------------------------------------------------

def _find_mesh(name, folder):
    """Resolve package:// and relative mesh paths by looking next to the URDF and in the folders above it."""
    clean = name.split("://", 1)[-1]
    parts = clean.split("/")
    for k in range(len(parts)):
        tail = os.path.join(*parts[k:])
        up = folder
        for _ in range(6):
            p = os.path.join(up, tail)
            if os.path.isfile(p):
                return p
            up = os.path.dirname(up)
    up, seen = folder, 0                                                    # last try: the same file name anywhere near the URDF
    for _ in range(3):
        for where, _, files in os.walk(up):
            seen += len(files)
            if parts[-1] in files:
                return os.path.join(where, parts[-1])
            if seen > 20000:
                break
        up = os.path.dirname(up)
    raise FileNotFoundError(f"The URDF uses the mesh {name}, but that file is not next to the URDF or in a folder above it.")


def load_spec(path):
    """MjSpec from a MuJoCo .xml or a .urdf. URDF mesh paths are resolved and .dae meshes converted."""
    path = os.path.abspath(str(path))
    if not os.path.isfile(path):
        raise FileNotFoundError(f"There is no robot model at {path}.")
    root = ET.parse(path).getroot()
    if root.tag == "mujoco":
        return mujoco.MjSpec.from_file(path)
    if root.tag != "robot":
        raise ValueError(f"{path} is neither a URDF (<robot>) nor a MuJoCo model (<mujoco>).")
    tmp = tempfile.mkdtemp(prefix="splatsim_")
    done = {}
    for mesh in root.iter("mesh"):
        src = _find_mesh(mesh.get("filename"), os.path.dirname(path))
        if src not in done:
            dst = os.path.join(tmp, f"m{len(done)}" + os.path.splitext(src)[1].lower())
            if dst.endswith((".stl", ".obj")):
                os.symlink(src, dst) if hasattr(os, "symlink") and os.name != "nt" else __import__("shutil").copy(src, dst)
            else:
                import trimesh
                dst = os.path.splitext(dst)[0] + ".stl"
                trimesh.load(src, force="mesh").export(dst)
            done[src] = dst
        mesh.set("filename", done[src])
    for m in root.findall("mujoco"):
        root.remove(m)
    ext = ET.SubElement(root, "mujoco")
    ET.SubElement(ext, "compiler", strippath="false", discardvisual="false", fusestatic="false", balanceinertia="true", boundmass="1e-4", boundinertia="1e-8")
    out = os.path.join(tmp, "robot.urdf")
    ET.ElementTree(root).write(out)
    return mujoco.MjSpec.from_file(out)


def guess_arms(m):
    """For a model we know nothing about: the arm is the longest chain of hinges, up to where the fingers branch off."""
    has = np.zeros(m.nbody, int)                                            # joints in the subtree of each body
    for b in range(m.nbody - 1, 0, -1):
        has[b] += m.body_jntnum[b]
        has[m.body_parentid[b]] += has[b]
    best = []
    for tip in range(m.nbody):
        path, k = [], tip
        while k:
            path.append(k)
            k = m.body_parentid[k]
        chain = []
        for b in path[::-1]:
            chain += [m.joint(j).name for j in range(m.body_jntadr[b], m.body_jntadr[b] + m.body_jntnum[b]) if m.jnt_type[j] == 3] if m.body_jntnum[b] else []
            if sum(has[c] > 0 for c in range(1, m.nbody) if m.body_parentid[c] == b) > 1:
                break
        if len(chain) > len(best):
            best = chain
    return best


def add_motors(spec, m, joints, prefix="hold_"):
    """Position motors for joints that have none, so that physics can hold the pose."""
    have = {m.joint(m.actuator_trnid[i, 0]).name: m.actuator(i).name for i in range(m.nu) if m.actuator_trntype[i] == 0}
    names = []
    for j in joints:
        if j not in have:
            a = spec.add_actuator(name=prefix + j, target=j, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            a.set_to_position(kp=400, kv=40)
            have[j] = a.name
        names.append(have[j])
    return names

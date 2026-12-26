"""Make a movable robot out of your own files.

rig(scan, robot, deg=[...])   a Gaussian splat scan of a real robot -> robot folder, with your own room as the background
from_model(urdf_or_xml)       any URDF or MuJoCo model -> robot folder, no scan needed
"""
import json
import os
import shutil
import tempfile
import mujoco
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree
from . import align, io
from .from_sim import splats_from_model
from .model import add_motors, guess_arms, load_spec, strip
from .render import quat_to_mat
from .library import folder, names, save_robot

GOOD, SURE = 0.70, 0.87         # the match needed when the joint angles are given, and when they are not (free joints can fit wrong things better)


def _finish(tmp, out):
    """Put a finished folder in its place. Nothing is left behind when something fails before this."""
    if os.path.isdir(out):
        shutil.rmtree(out)
    os.makedirs(os.path.dirname(os.path.abspath(out)), exist_ok=True)
    shutil.move(tmp, out)
    return out


def _free(out):
    out = os.path.normpath(str(out))
    if os.path.exists(out) and not os.path.exists(os.path.join(out, "robot.json")) and (not os.path.isdir(out) or os.listdir(out)):
        raise FileExistsError(f'"{out}" already exists and is not a robot folder. Choose another name.')
    return out


def from_model(model, out, deg=None, spacing=0.0025, say=print):
    """Turn any URDF or MuJoCo .xml into a robot folder that Sim can load. Returns the folder."""
    out = _free(out)
    spec = load_spec(model)
    for k in list(spec.keys):
        spec.delete(k)
    for g in list(spec.worldbody.geoms):                                    # floors and other scenery are not the robot
        spec.delete(g)
    m = spec.compile()
    chain = guess_arms(m)
    rest = [m.joint(j).name for j in range(m.njnt) if m.jnt_type[j] in (2, 3) and m.joint(j).name not in chain]
    joints = chain + rest
    if not joints:
        raise ValueError(f"{model} has no hinge or slide joints, so there is nothing to move.")
    q = np.zeros(m.nq)
    mid = [0.0 if m.jnt_range[m.joint(j).id][0] <= 0 <= m.jnt_range[m.joint(j).id][1] or not m.joint(j).limited[0] else float(m.jnt_range[m.joint(j).id].mean()) for j in joints]
    home = np.radians(np.asarray(deg, float)) if deg is not None else np.array(mid)
    if len(home) != len(joints):
        raise ValueError(f"This model has {len(joints)} joints, but deg has {len(home)} numbers. Order: {', '.join(joints)}.")
    for j, v in zip(joints, home):
        q[m.joint(j).qposadr[0]] = v
    say(f"Sampling {m.ngeom} shapes, about half a minute ...")
    s = splats_from_model(m, q, spacing)
    d = mujoco.MjData(m)
    d.qpos[:] = q
    mujoco.mj_forward(m, d)
    X = np.einsum("ijk,ik->ij", d.xmat.reshape(-1, 3, 3)[s["body"]], s["xyz"]) + d.xpos[s["body"]]
    sink = float(np.percentile(X[:, 2], 0.02))                              # stand it on the table
    for b in spec.worldbody.bodies:
        b.pos = np.array(b.pos) - [0, 0, sink]
    X[:, 2] -= sink
    strip(spec, m)
    acts = add_motors(spec, m, joints)
    spec.compile()
    c, r = (X.min(0) + X.max(0)) / 2, float(np.linalg.norm(X.max(0) - X.min(0)))
    eye = c + r * np.array([0.95, 0.75, 0.5])
    z = (c - eye) / np.linalg.norm(c - eye)
    x = np.cross(z, [0, 0, 1.0]); x /= np.linalg.norm(x)
    quat = np.empty(4)
    mujoco.mju_mat2Quat(quat, np.stack([x, np.cross(z, x), z], 1).ravel())
    above = [float(c[0]), float(c[1]), float(X[:, 2].max() + 0.75 * r)]
    cfg = dict(name=os.path.basename(os.path.normpath(out)), title=os.path.basename(str(model)), source=str(os.path.basename(str(model))),
               arms=dict(arm=dict(joints=joints, actuators=acts)), arm_joints=len(chain), home=np.round(home, 5).tolist(),
               cameras=dict(front=dict(body="world", pos=eye.round(4).tolist(), quat=quat.round(6).tolist(), fx=620.0, fy=620.0, w=1280, h=720),
                            top=dict(body="world", pos=np.round(above, 4).tolist(), quat=[0.0, 0.7071068, -0.7071068, 0.0], fx=620.0, fy=620.0, w=1280, h=720)),
               workspace=dict(x=[0.3, 0.55], y=[-0.25, 0.25]), object_scale=0.85, table="clean")
    tmp = os.path.join(tempfile.mkdtemp(prefix="splatsim_"), "robot")
    save_robot(tmp, spec, s, cfg)
    from .sim import Sim
    Sim(tmp, background=None)                                               # make sure it really loads
    _finish(tmp, out)
    say(f"{len(s['xyz']):,} splats, {len(joints)} joints: {', '.join(joints)}")
    return out


def label(xyz, ref, ref_label, k=10, reach=0.02):
    """KNN: give every splat the label most common among its k nearest points on the robot model. -1 if none is within reach."""
    d, i = cKDTree(ref).query(xyz, k=k, distance_upper_bound=max(reach, 0.03), workers=-1)
    lab = np.r_[ref_label, -1][np.minimum(i, len(ref))]
    out = np.full(len(xyz), -1)
    near = d[:, 0] < reach
    L = lab[near]
    n = ref_label.max() + 1
    votes = np.zeros((len(L), n), np.int16)
    for c in range(k):
        ok = L[:, c] >= 0
        votes[np.flatnonzero(ok), L[ok, c]] += 1
    out[near] = votes.argmax(1)
    return out, d[:, 0]


def rig(scan, robot=None, out="my_robot", deg=None, rad=None, grip=None, align_matrix=None, points=None, say=print, tries=3, force=False):
    """Turn a raw Gaussian splat scan into a movable robot in its own room.

    scan    .ply or .spz file. Any scale, any orientation, straight from 3DGS training.
    robot   "ur5", "franka", "yam", "aloha", "so101", or your own URDF / MuJoCo .xml / robot folder. None tries the built-in ones.
    deg     the joint angles the robot had while you scanned it. Leave it out and they are estimated (beta, slower, can fail).
    grip    how open the gripper was, 0 to 1. Estimated if you leave it out.
    align_matrix, points   only if the automatic alignment fails: a 4x4 matrix, or three or more pairs [splat xyz, robot xyz].
    """
    out = _free(out)
    s = io.load(scan) if not isinstance(scan, dict) else scan
    say(f"Scan: {len(s['xyz']):,} Gaussians")
    if deg is not None:
        rad = np.radians(np.asarray(deg, float))
    tmp = None
    if robot is not None and str(robot).lower().endswith((".urdf", ".xml")):
        tmp = tempfile.mkdtemp(prefix="splatsim_")
        robot = from_model(robot, os.path.join(tmp, "model"), say=say)
    choices = [robot] if robot is not None else sorted(names(), key=lambda n: ("ur5 franka yam so101 aloha".split().index(n) if n in "ur5 franka yam so101 aloha" else 9))
    if rad is not None and robot is None:
        raise ValueError(f"Say which robot these joint angles belong to: robot= one of {', '.join(names())}.")
    best, need = None, SURE if rad is None and align_matrix is None and points is None else GOOD
    for r in choices:
        say(f"Looking for {r if tmp is None else 'your robot'} ...")
        if align_matrix is not None or points is not None:
            T = np.asarray(align_matrix, float) if align_matrix is not None else align.from_pairs([p[0] for p in points], [p[1] for p in points])
            f, body = align.refit(s, r, T, rad, grip)
        else:
            f = None
            for seed in range(tries if rad is None and robot is not None else 1):
                try:
                    g, body = align.find(s, r, rad, grip, say=say, seed=seed)
                except LookupError as e:
                    say(f"  {e}")
                    continue
                if f is None or g.score > f.score:
                    f = g
                if f.score >= need:
                    break
            if f is None:
                continue
        if best is None or f.score > best[0].score:
            best = f, r, body
        if best[0].score >= SURE:
            break
    if best is None or (best[0].score < need and not force):
        sc = 0 if best is None else best[0].score
        raise LookupError(
            f"The robot was not found with confidence (match {sc:.0%}, needs {need:.0%}). "
            + ("Give the joint angles it had during the scan, for example deg=[0, -90, 90, -90, -90, 0]; aloha and so101 always need them. " if rad is None else
               "Check the robot's name and the joint angles. To let the tool find out both, leave out the robot and the angles. ")
            + "If nothing helps, call rig from Python with points=[([x, y, z] in the scan, [x, y, z] on the robot), ...] for three places you recognise.")
    f, r, body = best
    say(f"Found {r if tmp is None else 'your robot'}: match {f.score:.0%}, 1 unit in the scan = {f.scale:.4g} m"
        + ("" if rad is not None else f"\n  estimated angles of its {len(f.q)} joints, in degrees: " + " ".join(str(int(round(v))) for v in np.degrees(f.q))))
    made = os.path.join(tempfile.mkdtemp(prefix="splatsim_"), os.path.basename(out))
    _write(s, f, body, r, made, say)
    path = _finish(made, out)
    if tmp:
        shutil.rmtree(tmp, ignore_errors=True)
    return path


def _floating(y, scale, alpha):
    """Blobs that hang in the air on their own, which 3DGS training leaves behind. Surfaces always have close neighbours."""
    solid = np.flatnonzero(alpha > 0.1)
    big = scale.max(1)
    tree = cKDTree(y[solid])
    r = np.minimum(1.2 * big + 0.012, 0.6)
    out = np.zeros(len(y), bool)
    look = np.flatnonzero((np.abs(y) < 8).all(1))
    d = tree.query(y[look], k=7, workers=-1)[0]
    out[look] = d[:, 6] > r[look]
    return out


def _write(s, f, body, robot, out, say):
    m = body.m
    body.pose(f.q, f.grip)
    ref, owner = body.dense
    X = body.points(ref, owner)
    R0 = f.R
    y = f.apply(s["xyz"].astype(float))
    sc = s["scale"] * f.scale
    # world rotation applied to every Gaussian
    from scipy.spatial.transform import Rotation
    q = (Rotation.from_matrix(R0) * Rotation.from_quat(s["quat"][:, [1, 2, 3, 0]])).as_quat()[:, [3, 0, 1, 2]]
    # table: the plane the robot stands on, or the densest flat layer near its base
    if f.table is not None:
        nrm, off = f.table
        nrm, off = (nrm, off) if nrm[2] > 0 else (-nrm, -off)
        tilt = np.degrees(np.arccos(np.clip(nrm[2], -1, 1)))
        plane = lambda p: (off - p[:, 0] * nrm[0] - p[:, 1] * nrm[1]) / nrm[2]
    else:
        near = (np.linalg.norm(y[:, :2], axis=1) < 0.9) & (np.abs(y[:, 2]) < 0.12) & (s["alpha"] > 0.4)
        h = np.histogram(y[near, 2], 120, (-0.12, 0.12))
        z0 = float(h[1][np.argmax(ndimage.gaussian_filter1d(h[0].astype(float), 2))] + 0.001)
        plane, tilt = (lambda p: np.full(len(p), z0)), 0.0
    ws = body.cfg.get("workspace", dict(x=[0.3, 0.55], y=[-0.25, 0.25]))
    mid = np.array([[np.mean(ws["x"]), np.mean(ws["y"]), 0]])
    table_z = float(plane(mid)[0])
    # KNN: which link does each Gaussian belong to?
    lab, dist = label(y, X, owner.astype(int), reach=0.018)
    height = y[:, 2] - plane(y)
    big = sc.max(1) > 0.07
    lab[big | ((np.abs(height) < 0.010) & (dist > 0.005)) | (height < -0.02)] = -1
    mine = lab >= 0
    moving = np.zeros(m.nbody, bool)
    moving[np.unique(body.b[body.moves.any(1)])] = True
    dm = cKDTree(X[moving[owner]]).query(y, distance_upper_bound=0.05)[0]
    halo = ~mine & (height > 0.012) & ((dm < 0.035) | ((dm < 0.05) & (s["alpha"] < 0.6)))      # haze that would stay behind when the arm moves
    lone = ~mine & ~halo & _floating(y, sc, s["alpha"])
    say(f"  {mine.sum():,} Gaussians belong to the robot; {halo.sum() + lone.sum():,} stray ones floating in the air were dropped")
    Rb, tb = body.d.xmat.reshape(-1, 3, 3)[lab[mine]], body.d.xpos[lab[mine]]
    qb = Rotation.from_matrix(Rb).inv() * Rotation.from_quat(q[mine][:, [1, 2, 3, 0]])
    rob = io.make(np.einsum("ikj,ik->ij", Rb, y[mine] - tb), qb.as_quat()[:, [3, 0, 1, 2]], sc[mine], s["rgb"][mine], s["alpha"][mine])
    rob["body"] = lab[mine].astype(np.int32)
    b = ~mine & ~halo & ~lone & np.isfinite(y).all(1) & (np.abs(y) < 60).all(1)
    yb = y[b].copy()
    yb[:, 2] -= plane(yb) - table_z if tilt < 5 else 0                     # a slightly tilted table becomes level
    bg = io.make(yb, q[b], sc[b], s["rgb"][b], s["alpha"][b])
    # the free part of the table
    hz = bg["xyz"][:, 2] - table_z
    solid = bg["alpha"] > 0.4
    on = solid & (np.abs(hz) < 0.012) & (np.linalg.norm(bg["xyz"][:, :2] - mid[0, :2], axis=1) < 1.6)
    box = [[float(v) for v in np.percentile(bg["xyz"][on, i], (1, 99))] for i in (0, 1)] if on.sum() > 100 else [[-0.2, 1.0], [-0.8, 0.8]]
    c = 0.02
    g0 = np.array([ws["x"][0] - 0.3, ws["y"][0] - 0.3])
    shape = np.ceil((np.array([ws["x"][1], ws["y"][1]]) + 0.3 - g0) / c).astype(int)
    grid = np.zeros(shape)
    ij = np.floor((bg["xyz"][:, :2] - g0) / c).astype(int)
    ok = np.all((ij >= 0) & (ij < shape), 1) & solid & (hz > 0.015) & (hz < 0.45)
    np.add.at(grid, tuple(ij[ok].T), 1)
    wood = np.zeros(shape)
    ok2 = np.all((ij >= 0) & (ij < shape), 1) & on
    np.add.at(wood, tuple(ij[ok2].T), 1)
    blocked = ndimage.binary_opening(grid > 2, iterations=1) | ~ndimage.binary_closing(np.pad(wood > 0, 5), iterations=4)[5:-5, 5:-5]
    cells = np.argwhere(blocked)
    cfg = {k: v for k, v in body.cfg.items() if k not in ("links", "table", "turned", "surface_links")}
    title = cfg.get("title", str(robot)).split(" (")[0]
    cfg.update(name=os.path.basename(os.path.normpath(out)), title=f"{title} (your scan)", based_on=body.cfg.get("name", str(robot)), source="Rigged from a Gaussian splat scan with splatsim_easy.rig",
               table_z=round(table_z, 4), table_box=np.round(box, 3).tolist(), blocked=dict(origin=g0.round(3).tolist(), cell=c, cells=cells.tolist()),
               scan=dict(score=round(f.score, 3), cover=round(f.cover, 3), metres_per_unit=f.scale, matrix=f.matrix().round(8).tolist(),
                         joints_deg=np.degrees(f.q).round(2).tolist(), joints_given=bool(f.known), grip=np.round(f.grip, 2).tolist() if f.grip is not None else None))
    save_robot(out, body.spec, rob, cfg)
    io.save_spz(os.path.join(out, "background.spz"), bg, bits=12)
    return out

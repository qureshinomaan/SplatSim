"""Sim: a robot made of Gaussian splats, moved by the MuJoCo physics simulator.

    from splatsim_easy import Sim
    sim = Sim("franka", objects=["apple", "plate"])
    sim.set_joints(deg=[0, -20, 0, -135, 0, 115, 45], grip=1)
    sim.save("franka.png")
"""
import os
import numpy as np
import mujoco
from scipy.ndimage import gaussian_filter
from . import background as bg
from . import io, objects as obj, render
from .library import folder, load_robot

CELL = 0.005
MAP = (-1.0, -1.0, 480, 440)             # shadow map: x0, y0, cells along x and y


def _mat(q):
    return render.quat_to_mat(np.asarray(q, float)[None])[0]


def _numbers(v, what):
    if isinstance(v, str):
        v = v.replace(",", " ").split()
    try:
        return np.array([float(k) for k in np.atleast_1d(v)])
    except (TypeError, ValueError):
        raise ValueError(f"{what} has to be a list of numbers, for example [0, -45, 0, -135, 0, 90, 45].") from None


class Sim:
    """One robot, a few objects and cameras.

    robot: "franka", "yam", "aloha", "so101", "ur5", or the path of a robot folder you made
    objects: any of "apple", "banana", "block", "plate"
    background: "lab" (the real table from the SplatSim paper), a .ply/.spz splat file in the robot's frame, or None
    size: image width and height in pixels
    """

    def __init__(self, robot="franka", objects=(), background="lab", size=(640, 360), seed=None):
        self._folder = robot
        self.config, xml, s, link = load_robot(robot)
        self.robot = self.config.get("name", str(robot))
        self.size = tuple(int(k) for k in size)
        self.rng = np.random.default_rng(seed)
        self.objects = [objects] if isinstance(objects, str) else list(objects)
        for o in self.objects:
            if o not in obj.INFO:
                raise ValueError(f'Unknown object "{o}". Use any of: {", ".join(obj.names())}.')
        self.object_scale = float(self.config.get("object_scale", 1))
        spec = mujoco.MjSpec.from_file(xml)
        G = mujoco.mjtGeom
        self.table_z = z = float(self.config.get("table_z", 0))
        self.table_box = (x0, x1), (y0, y1) = self.config.get("table_box") or bg.table_box(self.config.get("turned"))
        spec.worldbody.add_geom(name="splatsim_table", type=G.mjGEOM_BOX, size=[(x1 - x0) / 2, (y1 - y0) / 2, 0.05],
                                pos=[(x0 + x1) / 2, (y0 + y1) / 2, z - 0.05], friction=[0.8, 0.02, 0.002], condim=4, contype=1, conaffinity=1)
        spec.worldbody.add_geom(name="splatsim_floor", type=G.mjGEOM_PLANE, size=[4, 4, 0.1], pos=[0, 0, z - 0.75], contype=1, conaffinity=1)
        for o in self.objects:
            obj.add(spec, o, self.object_scale)
        self.model = m = spec.compile()
        self.data = d = mujoco.MjData(m)
        self._ik = mujoco.MjData(m)
        # splats: robot links first, then objects, each tied to one MuJoCo body
        bodies = np.array([m.body(l["body"]).id for l in self.config["links"]])
        parts, body = [s], [bodies[link]]
        for o in self.objects:
            p = obj.splats(o, self.object_scale)
            parts.append(p)
            body.append(np.full(len(p["xyz"]), m.body("object_" + o).id))
        self.splats = io.join(*parts)
        self.body = np.concatenate(body).astype(np.int32)
        self._cov = render.covariances(self.splats["quat"], self.splats["scale"])
        self._load_background(background)
        # names
        self.arms = self.config.get("arms") or {}
        self.joint_names = [j for a in self.arms.values() for j in a["joints"]] or \
            [m.joint(i).name for i in range(m.njnt) if m.jnt_type[i] in (2, 3) and not m.joint(i).name.startswith("object_")]
        self._adr = np.array([m.joint(j).qposadr[0] for j in self.joint_names], int)
        self._dof = np.array([m.joint(j).dofadr[0] for j in self.joint_names], int)
        self.limits_deg = np.degrees(np.array([m.joint(j).range if m.joint(j).limited[0] else [-2 * np.pi, 2 * np.pi] for j in self.joint_names]))
        self.cameras = list(self.config.get("cameras", {}))
        self.default_camera = self.config.get("default_camera", self.cameras[0] if self.cameras else None)
        self.last_task = None
        self.reset()

    # ---- setting things up -------------------------------------------------------------------------------------

    def _load_background(self, background):
        self._bg = None
        self._still = {}
        if background is None:
            return
        own = os.path.join(folder(self._folder), "background.spz")
        if background == "lab":
            s = io.load(own) if os.path.exists(own) else bg.load(self.config.get("table", "clean"), self.config.get("turned"))
        else:
            s = io.load(background)
        self._bg = s, render.covariances(s["quat"], s["scale"])

    def reset(self, randomize=False):
        """Back to the home pose, gripper open, objects in a row. randomize=True scatters the objects."""
        d, m = self.data, self.model
        mujoco.mj_resetData(m, d)
        mujoco.mj_forward(m, d)
        home = self.config.get("home")
        self.set_joints(rad=home if home is not None else d.qpos[self._adr], grip=1.0 if any(a.get("gripper") for a in self.arms.values()) else None)
        ws = self.config.get("workspace", dict(x=[0.3, 0.6], y=[-0.25, 0.25]))
        spots = self._scatter(ws) if randomize else self._row(ws)
        for o, (x, y, yaw) in zip(self.objects, spots):
            self.place(o, x, y, yaw)
        return self

    def _row(self, ws):
        """The same tidy layout every time."""
        if len(self.objects) <= 2 and "blocked" not in self.config:
            ys = [0.0] if len(self.objects) == 1 else [ws["y"][1] * 0.6, ws["y"][0] * 0.6]
            return [(sum(ws["x"]) / 2, y, 0.0) for y in ys[:len(self.objects)]]
        return [(x, y, 0.0) for x, y, _ in self._scatter(ws, np.random.default_rng(4))]

    def _scatter(self, ws, rng=None):
        rng, got = rng or self.rng, []
        for _ in range(400):
            got = []
            for o in self.objects:
                r = obj.INFO[o]["radius"] * self.object_scale
                for _ in range(60):
                    x, y = rng.uniform(*ws["x"]), rng.uniform(*ws["y"])
                    if self._free(x, y, r) and all(np.hypot(x - a, y - b) > r + q + 0.03 * self.object_scale + 0.01 for a, b, _, q in got):
                        got.append((x, y, rng.uniform(-60, 60), r))
                        break
                else:
                    break
            if len(got) == len(self.objects):
                return [g[:3] for g in got]
        raise ValueError("These objects do not fit on the free part of the table together. Use fewer objects.")

    def _free(self, x, y, r):
        """False where a scanned table has other things on it."""
        b = self.config.get("blocked")
        if not b or not b["cells"]:
            return True
        c = (np.array(b["cells"]) + 0.5) * b["cell"] + b["origin"]
        return np.hypot(c[:, 0] - x, c[:, 1] - y).min() > r + b["cell"]

    def place(self, name, x, y, yaw_deg=0.0, z=0.0):
        """Put an object on the table at x, y (metres: x forward from the robot, y to its left)."""
        self._check_object(name)
        a = self.model.joint("object_" + name).qposadr[0]
        self.data.qpos[a:a + 7] = [x, y, self.table_z + z + 0.0005, np.cos(np.radians(yaw_deg) / 2), 0, 0, np.sin(np.radians(yaw_deg) / 2)]
        v = self.model.joint("object_" + name).dofadr[0]
        self.data.qvel[v:v + 6] = 0
        mujoco.mj_forward(self.model, self.data)
        return self

    def _check_object(self, name):
        if name not in self.objects:
            have = ", ".join(self.objects) or "none"
            raise ValueError(f'There is no "{name}" here (objects: {have}). Create it with Sim("{self.robot}", objects=["{name}", ...]).')

    # ---- moving the robot --------------------------------------------------------------------------------------

    def _arm(self, arm):
        if arm not in self.arms:
            raise ValueError(f'Unknown arm "{arm}". This robot has: {", ".join(self.arms) or "no arms configured"}.')
        k = list(self.arms).index(arm)
        n = [len(a["joints"]) for a in self.arms.values()]
        return slice(sum(n[:k]), sum(n[:k + 1]))

    def set_joints(self, deg=None, rad=None, grip=None, arm=None):
        """Move the joints straight to these angles. Give deg=[...] or rad=[...], in the order of sim.joint_names.

        grip: 0 closed to 1 open. Two-arm robots take [left, right] or one number for both.
        arm: "left" or "right" sets only that arm.
        """
        if (deg is None) == (rad is None) and not (deg is None and grip is not None):
            raise ValueError("Give the angles once: set_joints(deg=[...]) for degrees or set_joints(rad=[...]) for radians.")
        if grip is not None:
            self._has_grip()
        part = self._arm(arm) if arm else slice(0, len(self.joint_names))
        if deg is not None or rad is not None:
            q = np.radians(_numbers(deg, "deg")) if deg is not None else _numbers(rad, "rad")
            want = self.joint_names[part]
            if len(q) == self.config.get("arm_joints") and len(q) < len(want):       # just the arm: fingers stay as they are
                q = np.r_[q, self.data.qpos[self._adr[part]][len(q):]]
            if len(q) != len(want):
                raise ValueError(f"{self.robot} needs {len(want)} angles, got {len(q)}. Order: {', '.join(want)}.")
            lo, hi = np.radians(self.limits_deg[part]).T
            bad = np.flatnonzero((q < lo - 1e-3) | (q > hi + 1e-3))
            if len(bad):
                i = bad[0]
                raise ValueError(f"{want[i]} = {np.degrees(q[i]):.1f} deg is outside its range, {np.degrees(lo[i]):.0f} to {np.degrees(hi[i]):.0f} deg."
                                 + (" These numbers look like degrees: use deg=[...]." if rad is not None and np.abs(q).max() > 7 else ""))
            self.data.qpos[self._adr[part]] = np.clip(q, lo, hi)
        self.data.qvel[:] = 0
        if grip is not None:
            self._set_grip(grip, arm)
        self._hold()
        mujoco.mj_forward(self.model, self.data)
        return self

    def grip(self, value, arm=None):
        """Open (1) or close (0) the gripper right away, without physics."""
        self._has_grip()
        self._set_grip(value, arm)
        self._hold()
        mujoco.mj_forward(self.model, self.data)
        return self

    def _has_grip(self):
        if not any(a.get("gripper") for a in self.arms.values()):
            raise ValueError("The gripper of this robot is not set up, so grip cannot open or close it. Set its joints with deg (command line: --deg) instead.")

    def _set_grip(self, value, arm=None):
        arms = [arm] if arm else list(self.arms)
        if arm:
            self._arm(arm)
        v = np.broadcast_to(_numbers(value, "grip"), (len(arms),)) if np.size(value) in (1, len(arms)) else None
        if v is None or np.any((v < -1e-6) | (v > 1 + 1e-6)):
            raise ValueError(f"grip goes from 0 (closed) to 1 (open): one number, or {len(self.arms)} numbers for {', '.join(self.arms)}.")
        for a, g in zip(arms, v):
            G = self.arms[a].get("gripper")
            if not G:
                continue
            for j, table in G.get("pose", {}).items():
                self.data.qpos[self.model.joint(j).qposadr[0]] = np.interp(g, np.linspace(0, 1, len(table)), table)
            self.data.ctrl[self.model.actuator(G["actuator"]).id] = G["closed"] + g * (G["open"] - G["closed"])

    def _hold(self):
        for a in self.arms.values():
            for j, u in zip(a["joints"], a["actuators"]):
                self.data.ctrl[self.model.actuator(u).id] = self.data.qpos[self.model.joint(j).qposadr[0]]

    def step(self, seconds=0.1):
        """Let physics run while the motors hold their targets."""
        for _ in range(max(1, round(seconds / self.model.opt.timestep))):
            mujoco.mj_step(self.model, self.data)
        return self

    def solve(self, x, y, z, yaw_deg=0.0, arm=None, start=None, tilt_deg=None):
        """Inverse kinematics: joint angles (rad) that put the closed fingertips at x, y, z with the gripper pointing down.

        yaw_deg turns the gripper about the vertical. At 0 the fingers close along y. tilt_deg leans the gripper outwards, which
        reaches further; leave it out to use the smallest lean that works. Raises ValueError if the point is out of reach.
        """
        arm = arm or self.nearest_arm(y)
        self._arm(arm)
        if "tcp" not in self.arms[arm]:
            raise ValueError("This robot has no fingertip point (tcp) in robot.json, so it cannot be moved by position. Use set_joints.")
        away = np.inf
        for t in [tilt_deg] if tilt_deg is not None else self.config.get("tilts", [0]):
            q, off = self._solve(np.array([x, y, z], float), yaw_deg, t, arm, start)
            if q is not None:
                return q
            away = min(away, off)
        ws = self.config.get("workspace", {})
        raise ValueError(f"{arm if len(self.arms) > 1 else self.robot} cannot reach x={x:.3f}, y={y:.3f}, z={z:.3f} with the gripper pointing down "
                         f"(closest: {away * 100:.1f} cm away). It works best within x {ws.get('x')}, y {ws.get('y')}, z up to {self.config.get('max_z', 0.3)}.")

    def _solve(self, target, yaw_deg, tilt_deg, arm, start):
        part, d, m = self._arm(arm), self._ik, self.model
        site = m.site(self.arms[arm]["tcp"]).id
        a, t = np.radians(yaw_deg), np.radians(tilt_deg)
        c = np.array([-np.sin(a), np.cos(a), 0])
        out = np.array([np.cos(a), np.sin(a), 0])
        base = m.jnt_bodyid[m.joint(self.arms[arm]["joints"][0]).id]
        out *= np.sign(out[:2] @ (target[:2] - self.data.xpos[base][:2])) or 1.0
        Z = np.sin(t) * out - np.cos(t) * np.array([0, 0, 1.0])
        goal = np.stack([np.cross(c, Z), c, Z], 1)
        adr, dof = self._adr[part], self._dof[part]
        lo, hi = np.radians(self.limits_deg[part]).T
        rest = np.array(self.config.get("home", np.zeros(len(self.joint_names))))[part]
        now = self.data.qpos[adr] if start is None else np.asarray(start, float)
        rng, away = np.random.default_rng(0), np.inf
        J = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        eye = np.eye(len(dof))
        d.qpos[:] = self.data.qpos
        for k in range(6):
            q = (now if k == 0 else rest if k == 1 else rest + rng.normal(0, 0.5, len(rest))).clip(lo, hi)
            last = np.inf
            for it in range(90):
                d.qpos[adr] = q
                mujoco.mj_kinematics(m, d)
                mujoco.mj_comPos(m, d)
                R = d.site_xmat[site].reshape(3, 3)
                dp = target - d.site_xpos[site]
                dr = 0.5 * sum(np.cross(R[:, i], goal[:, i]) for i in range(3))
                if R[:, 2] @ goal[:, 2] < 0 or R[:, 1] @ goal[:, 1] < -0.2:
                    dr = dr / max(np.linalg.norm(dr), 1e-6)
                e = np.linalg.norm(dp), np.linalg.norm(dr)
                if e[0] < 3e-4 and e[1] < 3e-3:
                    break
                if it % 15 == 14:
                    if e[0] + 0.3 * e[1] > 0.93 * last:              # stuck
                        break
                    last = e[0] + 0.3 * e[1]
                mujoco.mj_jacSite(m, d, J[0], J[1], site)
                A = np.r_[J[0][:, dof], 0.3 * J[1][:, dof]]
                H = A.T @ A + 1e-4 * eye
                dq = np.linalg.solve(H, A.T @ np.r_[np.clip(dp, -0.08, 0.08), 0.3 * dr])
                dq += (eye - np.linalg.solve(H, A.T @ A)) @ (0.05 * (rest - q))
                q = (q + dq * min(1, 0.4 / max(np.abs(dq).max(), 1e-9))).clip(lo, hi)
            if e[0] < 2e-3 and e[1] < 0.035:
                return q, 0.0
            away = min(away, e[0] + 0.1 * e[1])
        return None, away

    def reach(self, x, y, z, yaw_deg=0.0, arm=None, tilt_deg=None):
        """Move the fingertips straight to a point, gripper pointing down (or leaning, see solve).

        Two-arm robots use the left arm for y >= 0 and the right one for y < 0, unless you say arm="left" or arm="right".
        Raises ValueError, and does not move, if the point is out of reach.
        """
        arm = arm or self.nearest_arm(y)
        return self.set_joints(rad=self.solve(x, y, z, yaw_deg, arm, tilt_deg=tilt_deg), arm=arm)

    def nearest_arm(self, y):
        arms = list(self.arms)
        return arms[0] if len(arms) < 2 or y >= 0 else arms[1]

    # ---- looking -----------------------------------------------------------------------------------------------

    def camera(self, name=None):
        """(view, K): the 4x4 world-to-camera matrix (OpenCV axes) and fx, fy, cx, cy for this image size."""
        name = name or self.default_camera
        if name not in self.config.get("cameras", {}):
            raise ValueError(f'Unknown camera "{name}". Use one of: {", ".join(self.cameras)}.')
        c = self.config["cameras"][name]
        W, H = self.size
        s = max(W / c["w"], H / c["h"])
        b = self.model.body(c["body"]).id
        Rb, tb = self.data.xmat[b].reshape(3, 3), self.data.xpos[b]
        R, t = Rb @ _mat(c["quat"]), Rb @ np.array(c["pos"]) + tb
        V = np.eye(4)
        V[:3, :3], V[:3, 3] = R.T, -R.T @ t
        return V, (c["fx"] * s, c["fy"] * s, W / 2, H / 2)

    def add_camera(self, name, eye, target, fov_deg=60, up=(0, 0, 1)):
        """Add your own fixed camera at `eye`, looking at `target` (metres)."""
        z = np.subtract(target, eye).astype(float); z /= np.linalg.norm(z)
        x = np.cross(z, up)
        x = np.cross(z, (1, 0, 0)) if np.linalg.norm(x) < 1e-6 else x
        x /= np.linalg.norm(x)
        q = np.empty(4)
        mujoco.mju_mat2Quat(q, np.stack([x, np.cross(z, x), z], 1).ravel())
        W, H = self.size
        f = H / 2 / np.tan(np.radians(fov_deg) / 2)
        self.config.setdefault("cameras", {})[name] = dict(body="world", pos=list(map(float, eye)), quat=q.tolist(), fx=f, fy=f, w=W, h=H)
        self._still.pop(name, None)
        self.cameras = list(self.config["cameras"])
        self.default_camera = self.default_camera or name
        return self

    def _backdrop(self, name, V, K):
        fixed = self.config["cameras"][name]["body"] == "world"
        if fixed and name in self._still:
            return self._still[name]
        W, H = self.size
        if self._bg is None:
            out = np.tile(bg.BACKDROP, (H, W, 1)), np.full((H, W), np.inf, np.float32), None
        else:
            s, cov = self._bg
            im, T, z, _ = render.rasterize(s["xyz"], cov, s["rgb"], s["alpha"], np.zeros(len(cov), np.int32), V, K, self.size, cut=0.25)
            z, table = self._table(z, V, K)
            out = im + T[..., None] * bg.BACKDROP, z + 0.012, table
        if fixed:
            self._still[name] = out
        return out

    def _table(self, z, V, K):
        """Give table pixels the exact depth of the table top, and find where on the table each one is (for shadows)."""
        W, H = self.size
        v, u = np.mgrid[:H, :W].astype(np.float32) + 0.5
        R = V[:3, :3].astype(np.float32)
        ray = np.stack([(u - K[2]) / K[0], (v - K[3]) / K[1], np.ones_like(u)], -1) @ R      # world direction for depth 1
        eye = -(R.T @ V[:3, 3].astype(np.float32))
        with np.errstate(divide="ignore", invalid="ignore"):
            zt = (self.table_z - eye[2]) / ray[..., 2]
        x, y = eye[0] + ray[..., 0] * zt, eye[1] + ray[..., 1] * zt
        (x0, x1), (y0, y1) = self.table_box
        on = (zt > 0) & np.isfinite(zt) & (x > x0) & (x < x1) & (y > y0) & (y < y1) & (z > zt - 0.05 - 0.06 * zt)
        z = np.where(on, zt - 0.006, z)
        return z, (on, ((x[on] - MAP[0]) / CELL - 0.5).astype(np.float32), ((y[on] - MAP[1]) / CELL - 0.5).astype(np.float32))

    def _shadow(self, xyz):
        """How dark the table is under the robot and objects: soft light from above, darker where things are close."""
        dark = np.ones(MAP[2:], np.float32)
        x, y, z = xyz.T
        z = z - self.table_z
        for lo, hi, blur, k, n in ((0.0, 0.03, 0.007, 0.42, 1), (0.03, 0.12, 0.022, 0.30, 2), (0.12, 0.35, 0.055, 0.22, 4), (0.35, 0.9, 0.12, 0.12, 8)):
            s = np.flatnonzero((z >= lo) & (z < hi))
            c, shape = CELL * n, (MAP[2] // n, MAP[3] // n)                  # wide blurs need fewer cells
            i = ((x[s] - 0.12 * z[s] - MAP[0]) / c).astype(np.int32)
            j = ((y[s] - 0.10 * z[s] - MAP[1]) / c).astype(np.int32)
            ok = (i >= 0) & (j >= 0) & (i < shape[0]) & (j < shape[1])
            if not ok.any():
                continue
            occ = np.zeros(shape, np.float32)
            occ[i[ok], j[ok]] = 1
            occ = gaussian_filter(occ, blur / c, truncate=3)
            dark *= 1 - k * (occ if n == 1 else render.enlarge(occ, n))
        return dark

    def _moved(self):
        d = self.data
        return render.move(self.splats["xyz"], self._cov, self.body, d.xmat.reshape(-1, 3, 3), d.xpos)

    def render(self, camera=None):
        """Everything one camera sees: dict with rgb (H,W,3 uint8), depth (metres) and body (MuJoCo body id, 0 = background)."""
        name = camera or self.default_camera
        V, K = self.camera(name)
        xyz, cov = self._moved()
        back, zmax, table = self._backdrop(name, V, K)
        dark = np.ones(self.size[::-1], np.float32)
        if table is not None:
            on, i, j = table
            dark[on] = render.sample(self._shadow(xyz), i, j)
        im, T, z, seg = render.rasterize(xyz, cov, self.splats["rgb"], self.splats["alpha"], self.body, V, K, self.size, zmax)
        rgb = np.empty((*self.size[::-1], 3), np.uint8)
        render.compose(im, T, back.astype(np.float32), dark, rgb)
        front = np.isfinite(z)
        return dict(rgb=rgb, depth=np.where(front, z, zmax - 0.012), body=np.where(front, seg, 0))

    def image(self, camera=None):
        """A photo-like picture as a (height, width, 3) uint8 array."""
        return self.render(camera)["rgb"]

    def visible(self, camera=None):
        """Which part of the picture shows the robot, 0 to 1. Close to 0 means it is out of frame."""
        b = self.render(camera)["body"]
        mine = np.isin(b, [self.model.body(l["body"]).id for l in self.config["links"]])
        return round(float(mine.mean()), 4)

    def save(self, path, camera=None):
        """Save a picture. camera="all" puts every camera side by side."""
        from PIL import Image
        if camera == "all":
            ims = [self.image(c) for c in self.cameras]
            n = 2 if len(ims) > 1 else 1
            ims += [np.full_like(ims[0], 255)] * (-len(ims) % n)
            a = np.vstack([np.hstack(ims[i:i + n]) for i in range(0, len(ims), n)])
        else:
            a = self.image(camera)
        Image.fromarray(a).save(path)
        return str(path)

    def save_ply(self, path, background=True):
        """Save the posed scene as a 3D Gaussian splat file that any splat viewer opens."""
        d = self.data
        q = d.xquat[self.body]
        p = self.splats["quat"].astype(float)
        w0, x0, y0, z0 = q.T
        w1, x1, y1, z1 = p.T
        quat = np.stack([w0 * w1 - x0 * x1 - y0 * y1 - z0 * z1, w0 * x1 + x0 * w1 + y0 * z1 - z0 * y1,
                         w0 * y1 - x0 * z1 + y0 * w1 + z0 * x1, w0 * z1 + x0 * y1 - y0 * x1 + z0 * w1], 1)
        s = dict(self.splats, xyz=self._moved()[0], quat=quat.astype(np.float32))
        if background and self._bg is not None:
            s = io.join(s, self._bg[0])
        (io.save_spz if str(path).endswith(".spz") else io.save_ply)(path, s)
        return str(path)

    # ---- knowing -----------------------------------------------------------------------------------------------

    def state(self):
        """Joint angles, gripper, fingertip and object positions as plain numbers, ready for JSON.

        Two-arm robots give grip and fingertips per arm: {"left": ..., "right": ...}.
        """
        d, m = self.data, self.model
        both = len(self.arms) > 1
        grip = {k: round(self.grip_now(k), 3) for k in self.arms if self.arms[k].get("gripper")}
        tips = {k: np.round(d.site_xpos[m.site(a["tcp"]).id], 4).tolist() for k, a in self.arms.items() if "tcp" in a}
        out = dict(robot=self.robot, joints_deg={j: round(float(np.degrees(v)), 2) for j, v in zip(self.joint_names, d.qpos[self._adr])},
                   grip=grip if both else next(iter(grip.values()), None), fingertips=tips if both else next(iter(tips.values()), None), objects={})
        for o in self.objects:
            b = m.body("object_" + o).id
            R = d.xmat[b].reshape(3, 3)
            out["objects"][o] = dict(position=np.round(d.xpos[b], 4).tolist(), yaw_deg=round(float(np.degrees(np.arctan2(R[1, 0], R[0, 0]))), 1))
        return out

    def grip_now(self, arm):
        """How open a gripper is right now, 0 to 1, from its joints."""
        G = self.arms[arm]["gripper"]
        for j, t in G.get("pose", {}).items():
            if abs(t[-1] - t[0]) > 1e-4:
                return float(np.clip((self.data.qpos[self.model.joint(j).qposadr[0]] - t[0]) / (t[-1] - t[0]), 0, 1))
        return float(np.clip((self.data.ctrl[self.model.actuator(G["actuator"]).id] - G["closed"]) / (G["open"] - G["closed"]), 0, 1))

    def __repr__(self):
        return f"Sim({self.robot!r}, joints={len(self.joint_names)}, cameras={self.cameras}, objects={self.objects})"

    def run(self, task, **kw):
        """Do a task with physics, for example sim.run("put the apple on the plate"). See splatsim_easy.demo."""
        from .demo import run
        return run(self, task, **kw)

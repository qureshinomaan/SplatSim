"""Pick-and-place with real physics: grasp with friction, lift, carry, let go, check that it worked."""
import re
import mujoco
import numpy as np
from . import objects as obj

EXAMPLES = ["put the apple on the plate", "put the banana on the plate", "put the block on the plate", "pick up the apple",
            "put the apple on the plate, then put the banana on the plate"]


class Failed(RuntimeError):
    """The robot tried and it did not work. The message says what went wrong."""


def parse(task, objects):
    """"put the apple on the plate, then pick up the banana" -> [("put", "apple", "plate"), ("lift", "banana", None)]"""
    text = " " + re.sub(r"[^a-z0-9 ,;]", " ", str(task).lower()) + " "
    out = []
    for part in re.split(r",| then |;| and (?=put|place|pick|lift|grab|stack|move|the )", text):
        found = sorted((m.start(), o) for o in obj.INFO for m in re.finditer(rf"\b{o}s?\b", part))
        seen = list(dict.fromkeys(o for _, o in found))
        if not part.strip() or not re.search(r"[a-z]", part):
            continue
        if not seen:
            if part.strip() in ("then", "and", "please"):
                continue
            raise ValueError(f'"{part.strip()}" names no known object. Use {", ".join(obj.names())}. Example: "{EXAMPLES[0]}".')
        missing = [o for o in seen if o not in objects]
        if missing:
            raise ValueError(f'There is no {missing[0]} on the table. Create the scene with objects={sorted(set(objects) | set(seen))}.')
        if len(seen) >= 2:
            if seen[0] == "plate":
                raise ValueError(f'The robot can move {", ".join(o for o in obj.names() if o != "plate")}, but not the plate. Example: "{EXAMPLES[0]}".')
            out.append(("put", seen[0], seen[1]))
        elif re.search(r"\b(pick|lift|grab|grasp|take|raise|hold)\b", part):
            if seen[0] == "plate":
                raise ValueError("The plate is too wide to pick up. Pick up " + ", ".join(o for o in obj.names() if o != "plate") + ".")
            out.append(("lift", seen[0], None))
        elif out and out[-1][0] == "put":
            out.append(("put", seen[0], out[-1][2]))
        else:
            raise ValueError(f'Say what to do with the {seen[0]}, for example "put the {seen[0]} on the plate" or "pick up the {seen[0]}".')
    if not out:
        raise ValueError(f'Give a task such as "{EXAMPLES[0]}".')
    return out


def objects_in(task):
    """The objects a task needs, so that a scene can be made for it."""
    text = str(task).lower()
    return [o for o in obj.names() if re.search(rf"\b{o}s?\b", text)]


class Runner:
    """Moves the arms through waypoints with their own motors and calls on_frame at a fixed rate."""

    def __init__(self, sim, fps=15, on_frame=None, speed=1.0):
        self.sim, self.fps, self.on_frame, self.speed = sim, fps, on_frame, speed
        self.m, self.d = sim.model, sim.data
        self.time = 0.0
        self.next = 0.0
        self.k = min(1.0, max(0.55, sim.object_scale / 0.85))               # shorter moves for small robots
        self.q = {a: np.array([self.d.qpos[self.m.joint(j).qposadr[0]] for j in c["joints"]]) for a, c in sim.arms.items()}
        self.g = {a: sim.grip_now(a) for a in sim.arms}

    def _command(self):
        for a, c in self.sim.arms.items():
            for u, v in zip(c["actuators"], self.q[a]):
                self.d.ctrl[self.m.actuator(u).id] = v
            G = c.get("gripper")
            if G:
                self.d.ctrl[self.m.actuator(G["actuator"]).id] = G["closed"] + self.g[a] * (G["open"] - G["closed"])

    def _tick(self):
        self._command()
        if self.on_frame and self.time >= self.next - 1e-9:
            self.on_frame(self)
            self.next += 1 / self.fps
        mujoco.mj_step(self.m, self.d)
        self.time += self.m.opt.timestep

    def command(self):
        """What the motors are being told right now: joint angles (rad) and gripper (0-1), arm by arm."""
        return np.concatenate([np.r_[self.q[a], self.g[a]] for a in self.sim.arms])

    def wait(self, seconds):
        for _ in range(int(seconds / self.speed / self.m.opt.timestep)):
            self._tick()

    def grip(self, arm, value, seconds=0.45):
        g0 = self.g[arm]
        n = int(seconds / self.speed / self.m.opt.timestep)
        for i in range(n):
            self.g[arm] = g0 + (value - g0) * min(1, 1.6 * (i + 1) / n)
            self._tick()

    def joints(self, arm, target, seconds=None, top=1.3):
        q0 = self.q[arm].copy()
        dist = np.abs(target - q0).max()
        T = max(0.35, 1.9 * dist / top) if seconds is None else max(seconds, 1.9 * dist / 2.6)
        n = max(1, int(T / self.speed / self.m.opt.timestep))
        for i in range(n):
            s = (i + 1) / n
            self.q[arm] = q0 + (target - q0) * (s * s * s * (10 - 15 * s + 6 * s * s))
            self._tick()

    def line(self, arm, p0, p1, yaw, tilt, seconds):
        """A straight line of the fingertips."""
        n = max(2, int(np.linalg.norm(np.subtract(p1, p0)) / 0.02))
        q, way = self.q[arm], []
        for s in np.linspace(0, 1, n + 1)[1:]:
            q = self.sim.solve(*(np.asarray(p0) + (np.asarray(p1) - p0) * s), yaw_deg=yaw, arm=arm, start=q, tilt_deg=tilt)
            way.append(q)
        way = np.array([self.q[arm]] + way)
        N = max(1, int(seconds / self.speed / self.m.opt.timestep))
        for i in range(N):
            s = (i + 1) / N
            u = (s * s * (3 - 2 * s)) * (len(way) - 1)
            k = min(int(u), len(way) - 2)
            self.q[arm] = way[k] + (way[k + 1] - way[k]) * (u - k)
            self._tick()


def _where(sim, name):
    b = sim.model.body("object_" + name).id
    return sim.data.xpos[b].copy(), sim.data.xmat[b].reshape(3, 3).copy()


def _wrap(a):
    return (a + 180) % 360 - 180


def _pose(yaw, tilt, out):
    """Gripper rotation: columns are sideways, closing direction, pointing direction. out: horizontal direction away from the base."""
    a, t = np.radians(yaw), np.radians(tilt)
    c = np.array([-np.sin(a), np.cos(a), 0])
    d = np.array([np.cos(a), np.sin(a), 0])
    d = d * (np.sign(d[:2] @ out) or 1.0)
    Z = np.sin(t) * d - np.cos(t) * np.array([0, 0, 1.0])
    return np.stack([np.cross(c, Z), c, Z], 1)


def _base(sim, arm):
    m = sim.model
    return sim.data.xpos[m.jnt_bodyid[m.joint(sim.arms[arm]["joints"][0]).id]][:2]


def _yaws(sim, arm, name, R, xy):
    """Useful gripper angles (deg) for an object. Arms with five joints can only lean along the direction they face."""
    a = obj.INFO[name]["angles"]
    v = xy - _base(sim, arm)
    face = np.degrees(np.arctan2(v[1], v[0]))
    if a == "any":
        return [face] + list(np.arange(-90, 90, 22.5))
    y = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    out = [y + k * a for k in range(-2, 3)]
    near = min(out + [y + 180], key=lambda v: min(abs(_wrap(v - face)), abs(_wrap(v - face + 180))))
    off = _wrap(near - face)
    off = off - 180 if off > 90 else off + 180 if off < -90 else off
    return out + ([face] if abs(off) < 28 and len(sim.arms[arm]["joints"]) < 6 else [])


def _low(sim, name, R):
    """How far the lowest point of an object is below its origin when it is turned by R."""
    m = sim.model
    b = m.body("object_" + name).id
    low = np.inf
    for g in range(m.body_geomadr[b], m.body_geomadr[b] + m.body_geomnum[b]):
        q = np.empty(9)
        mujoco.mju_quat2Mat(q, m.geom_quat[g])
        G, c, size, T = R @ q.reshape(3, 3), R @ m.geom_pos[g], m.geom_size[g], m.geom_type[g]
        if T == mujoco.mjtGeom.mjGEOM_ELLIPSOID:
            r = np.linalg.norm(G[2] * size)
        elif T == mujoco.mjtGeom.mjGEOM_CAPSULE:
            r = size[0] + size[1] * abs(G[2, 2])
        elif T == mujoco.mjtGeom.mjGEOM_CYLINDER:
            r = size[0] * np.hypot(G[2, 0], G[2, 1]) + size[1] * abs(G[2, 2])
        else:
            r = np.abs(G[2]) @ size
        low = min(low, c[2] - r)
    return low


def _lowest(sim, name):
    p, R = _where(sim, name)
    return p[2] + _low(sim, name, R)


def _plan_grasp(sim, run, arm, name, goal):
    """The gripper angle that reaches the object with the least joint movement: (cost, yaw, tilt, grasp point, height above it)."""
    info, s = obj.INFO[name], sim.object_scale
    p, R = _where(sim, name)
    centre = p + R @ (np.r_[info.get("grasp_xy", (0, 0)), 0] * s)
    lift = max(0.0, _lowest(sim, name) - sim.table_z - 0.002)
    z = sim.table_z + lift + max(info["grasp_z"] * s, sim.config.get("lowest_tip", 0.004))
    G = sim.arms[arm]["gripper"]
    best = None
    tried = set()
    for tilt in sim.config.get("tilts", [0]):
        for yaw in _yaws(sim, arm, name, R, centre[:2]):
            for flip in (0, 180):
                y = round(_wrap(yaw + flip), 2)
                if (y, tilt) in tried or (abs(y) > 135 and flip):
                    continue
                tried.add((y, tilt))
                c = np.r_[centre[:2], z]
                if "fixed_jaw" in G:                                        # only one jaw moves: put the still one right next to the object
                    c = c - _pose(y, 0, np.zeros(2))[:, 1] * (G["fixed_jaw"] + info["width"] * s / 2 + 0.004)
                for up in (0.09 * run.k, 0.06 * run.k):
                    try:
                        over = sim.solve(c[0], c[1], z + up, y, arm, tilt_deg=tilt, start=run.q[arm])
                        down = sim.solve(c[0], c[1], z, y, arm, start=over, tilt_deg=tilt)
                    except ValueError:
                        continue
                    if np.abs(down - over).max() > 1.2:
                        continue
                    cost = np.abs(over - run.q[arm]).max() + 0.4 * np.abs(over - run.q[arm]).mean() + np.abs(down - over).max() + 0.012 * tilt
                    if best is None or cost < best[0]:
                        best = cost, y, tilt, c, up
                    break
        if best is not None and best[0] < 2.2:
            break
    return best


def _pick(sim, run, name, target=None):
    p, _ = _where(sim, name)
    goal = _where(sim, target)[0] if target else None
    can = [a for a, c in sim.arms.items() if "tcp" in c and c.get("gripper")]
    if not can:
        raise Failed("This robot has no gripper set up in robot.json, so it can be posed but not grasp.")
    order = sorted(can, key=lambda a: np.hypot(*(_base(sim, a) - p[:2])) + (0.8 * np.hypot(*(_base(sim, a) - goal[:2])) if target else 0))
    plan, why = None, ""
    for arm in order:
        if target:                                                          # is the goal within reach of this arm at all?
            try:
                sim.solve(goal[0], goal[1], sim.table_z + 0.08 * run.k, np.degrees(np.arctan2(*(goal[:2] - _base(sim, arm))[::-1])), arm)
            except ValueError:
                why = f" and the {target} at x={goal[0]:.2f}, y={goal[1]:.2f}"
                continue
        plan = _plan_grasp(sim, run, arm, name, goal)
        if plan:
            break
    if not plan:
        ws = sim.config["workspace"]
        raise Failed(f"No arm can reach the {name} at x={p[0]:.2f}, y={p[1]:.2f}{why}. Keep things within x {ws['x']}, y {ws['y']}.")
    _, yaw, tilt, g, up = plan
    over = g + [0, 0, up]
    if run.g[arm] < 0.95:
        run.grip(arm, 1.0, 0.25)
    run.g[arm] = 1.0
    run.joints(arm, sim.solve(*over, yaw_deg=yaw, arm=arm, start=run.q[arm], tilt_deg=tilt))
    run.wait(0.15)
    run.line(arm, over, g, yaw, tilt, 0.7)
    run.wait(0.2)
    run.grip(arm, 0.0, 0.55)
    for h in (0.13 * run.k, 0.10 * run.k, up, 0.05 * run.k):
        try:
            sim.solve(*(g + [0, 0, h]), yaw_deg=yaw, arm=arm, start=run.q[arm], tilt_deg=tilt)
            run.line(arm, g, g + [0, 0, h], yaw, tilt, 0.8)
            break
        except ValueError:
            continue
    q, _ = _where(sim, name)
    if q[2] - p[2] < 0.5 * h:
        raise Failed(f"The {name} slipped out of the gripper.")
    return arm, yaw, tilt


def _surface(sim, target, s):
    """Height of the top of the thing we put something on."""
    p, _ = _where(sim, target)
    return p[2] + (0.004 if target == "plate" else obj.INFO[target]["height"]) * s


def _put(sim, run, name, target, arm, yaw, tilt):
    s = sim.object_scale
    site = sim.model.site(sim.arms[arm]["tcp"]).id
    tcp, Rt = sim.data.site_xpos[site].copy(), sim.data.site_xmat[site].reshape(3, 3).copy()
    p, R = _where(sim, name)
    rel, Rrel = Rt.T @ (p - tcp), Rt.T @ R                                  # how the object sits in the gripper
    goal, _ = _where(sim, target)
    spot = np.zeros(2)
    if target == "plate":                                                   # leave room if something is already on the plate
        others = [_where(sim, o)[0][:2] for o in sim.objects if o not in (name, target) and np.hypot(*(_where(sim, o)[0][:2] - goal[:2])) < 0.1 * s]
        if others:
            away = goal[:2] - np.mean(others, 0)
            away = away / np.linalg.norm(away) if np.linalg.norm(away) > 0.005 else np.array([0.0, np.sign(_base(sim, arm)[1] - goal[1]) or 1.0])
            spot = away * 0.045 * s
    v = goal[:2] - _base(sim, arm)
    face = np.degrees(np.arctan2(v[1], v[0]))
    grip_xy = np.r_[obj.INFO[name].get("grasp_xy", (0, 0)), 0] * s
    best = None
    for yw in [yaw] + [_wrap(k) for k in (face, face + 180, yaw + 45, yaw - 45, yaw + 90, yaw - 90)]:
        for tl in dict.fromkeys([tilt] + list(sim.config.get("tilts", [0]))):
            P = _pose(yw, tl, v)
            Ro = P @ Rrel
            off = P @ rel
            t = np.r_[goal[:2] + spot - (off + Ro @ grip_xy)[:2], _surface(sim, target, s) + 0.006 * s - off[2] - _low(sim, name, Ro)]
            for up in (0.07 * run.k, 0.045 * run.k):
                try:
                    q = sim.solve(t[0], t[1], t[2] + up, yw, arm, start=run.q[arm], tilt_deg=tl)
                    e = sim.solve(*t, yaw_deg=yw, arm=arm, start=q, tilt_deg=tl)
                except ValueError:
                    continue
                if np.abs(e - q).max() > 1.2:
                    continue
                cost = np.abs(q - run.q[arm]).max() + 0.4 * np.abs(q - run.q[arm]).mean() + 0.01 * abs(tl - tilt)
                if best is None or cost < best[0]:
                    best = cost, yw, tl, t, up, q
                break
        if best is not None and best[0] < 1.8:
            break
    if best is None:
        raise Failed(f"The {arm if len(sim.arms) > 1 else 'robot'} cannot reach the {target} at x={goal[0]:.2f}, y={goal[1]:.2f} with the {name} in its gripper.")
    _, yw, tl, t, up, q = best
    over = t + [0, 0, up]
    run.joints(arm, q, top=1.0)
    run.wait(0.2)
    now, _ = _where(sim, name)
    if np.linalg.norm(now[:2] - goal[:2]) > 0.14 * s + 0.02:
        raise Failed(f"The {name} was dropped on the way.")
    run.line(arm, over, t, yw, tl, 0.7)
    run.wait(0.15)
    run.grip(arm, 1.0, 0.4)
    run.line(arm, t, over, yw, tl, 0.6)


def on_top(sim, name, target):
    """Is the object resting on the target?"""
    p, R = _where(sim, name)
    t, _ = _where(sim, target)
    s = sim.object_scale
    c = p + R @ (np.r_[obj.INFO[name].get("grasp_xy", (0, 0)), 0] * s)
    return bool(np.hypot(*(c[:2] - t[:2])) < (0.105 if target == "plate" else 0.03) * s and _lowest(sim, name) > t[2] + 0.001 * s)


def run(sim, task, fps=15, on_frame=None, speed=1.0, go_home=True):
    """Do a task. Returns dict(success, message, seconds). Never raises for a failed grasp; does raise for a task it cannot understand."""
    steps = parse(task, sim.objects)
    r = Runner(sim, fps, on_frame, speed)
    r.wait(0.3)
    done = []
    try:
        for what, name, target in steps:
            arm, yaw, tilt = _pick(sim, r, name, target)
            if what == "put":
                _put(sim, r, name, target, arm, yaw, tilt)
                done.append((name, target))
                k = list(sim.arms).index(arm)
                n = len(sim.arms[arm]["joints"])
                if go_home:
                    r.joints(arm, np.array(sim.config["home"])[k * n:(k + 1) * n], top=1.6)
            else:
                r.wait(0.5)
                p, _ = _where(sim, name)
                if p[2] < sim.table_z + 0.05 * r.k:
                    raise Failed(f"The {name} slipped out of the gripper.")
        r.wait(0.5)
        for name, target in done:
            if not on_top(sim, name, target):
                raise Failed(f"The {name} did not stay on the {target}.")
        msg = "Done: " + ", ".join([f"the {a} is on the {b}" for a, b in done] + [f"holding the {n}" for w, n, _ in steps if w == "lift"]) + "."
        out = dict(success=True, message=msg)
    except Failed as e:
        out = dict(success=False, message=str(e))
    except ValueError as e:                                                  # inverse kinematics gave up on the way
        out = dict(success=False, message=f"The arm got stuck: {e}")
    return dict(out, seconds=round(r.time, 1))

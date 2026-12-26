"""splatsim: the command line. Every command ends with one line of JSON: {"ok": true, ...} or {"ok": false, "error": ...}."""
import argparse
import json
import os
import sys

EXAMPLES = {
    "robots": "splatsim robots",
    "image": 'splatsim image --robot franka --deg "0 -20 0 -135 0 115 45" --grip 1 --objects apple,plate --out franka.png',
    "video": 'splatsim video --robot yam --task "put the apple on the plate" --out yam.mp4',
    "data": 'splatsim data --robot yam --task "put the apple on the plate" --episodes 10 --out my_data',
    "scan": 'splatsim scan --splat point_cloud.ply --robot ur5 --deg "0 -90 90 -90 -90 0" --out my_ur5',
    "auto": 'splatsim auto --splat point_cloud.ply --robot ur5 --task "put the apple on the plate" --episodes 10 --out my_data',
    "model": "splatsim model --file my_robot.urdf --out my_robot",
    "check": "splatsim check",
    "cite": "splatsim cite",
}


class Parser(argparse.ArgumentParser):
    def error(self, message):
        cmd = self.prog.split()[-1]
        raise ValueError(f"{message}. Example: {EXAMPLES.get(cmd, EXAMPLES['image'])}")


def numbers(text):
    try:
        return [float(v) for v in text.replace(",", " ").replace("[", " ").replace("]", " ").split()]
    except ValueError:
        raise ValueError(f'"{text}" is not a list of numbers. Write angles like --deg "0 -90 90 -90 -90 0".') from None


def build():
    p = Parser(prog="splatsim", description="Photo-like robot simulation with Gaussian splats. No GPU needed.",
               formatter_class=argparse.RawDescriptionHelpFormatter, epilog="examples:\n  " + "\n  ".join(EXAMPLES.values()))
    sub = p.add_subparsers(dest="cmd", parser_class=Parser, metavar="command")

    def add(name, help_):
        return sub.add_parser(name, help=help_, description=help_, epilog="example:\n  " + EXAMPLES[name], formatter_class=argparse.RawDescriptionHelpFormatter)

    def common(q, task=False):
        q.add_argument("--robot", default="franka", help="ur5, franka, yam, aloha, so101, or a robot folder you made")
        q.add_argument("--background", default="lab", help='"lab" (default), "none", or a .ply/.spz splat file')
        q.add_argument("--size", default="640x360", help="image size, for example 640x360")
        q.add_argument("--seed", type=int, default=0)
        if task:
            q.add_argument("--task", required=True, help='for example "put the apple on the plate"')
    add("robots", "List the built-in robots with their joints, limits and cameras")
    q = add("image", "Pose a robot and take a picture")
    common(q)
    q.add_argument("--deg", help='joint angles in degrees, for example "0 -90 90 -90 -90 0"; default: the home pose')
    q.add_argument("--rad", help="joint angles in radians instead")
    q.add_argument("--grip", help="0 closed to 1 open; two-arm robots can take two numbers")
    q.add_argument("--objects", default="", help="apple, banana, block, plate; separated by commas")
    q.add_argument("--random", action="store_true", help="scatter the objects")
    q.add_argument("--camera", default=None, help='a camera name, or "all"')
    q.add_argument("--out", default="splatsim.png")
    q.add_argument("--ply", help="also save the posed scene as a splat file (.ply or .spz)")
    q = add("video", "Film one successful run of a task")
    common(q, True)
    q.add_argument("--camera", default=None, help='a camera name, or "all"')
    q.add_argument("--out", default="demo.mp4")
    q = add("data", "Make a LeRobot v3.0 dataset of a task")
    common(q, True)
    q.add_argument("--episodes", type=int, default=10)
    q.add_argument("--fps", type=int, default=15)
    q.add_argument("--cameras", help="separated by commas; default: the robot's own policy cameras")
    q.add_argument("--out", default="dataset")
    q.add_argument("--overwrite", action="store_true")
    for name, help_ in (("scan", "Turn a Gaussian splat scan of a real robot into a movable robot"),
                        ("auto", "Beta: raw splat in, LeRobot dataset out")):
        q = add(name, help_)
        q.add_argument("--splat", required=True, help=".ply or .spz from 3DGS training, any scale and orientation")
        q.add_argument("--robot", default=None, help="ur5, franka, yam, aloha, so101, or your own .urdf/.xml; left out: tries the built-in ones")
        q.add_argument("--deg", help="the joint angles during the scan, in degrees (recommended); left out: estimated (beta)")
        q.add_argument("--grip", type=float, help="how open the gripper was, 0 to 1; left out: estimated")
        if name == "auto":
            q.add_argument("--task", required=True)
            q.add_argument("--episodes", type=int, default=10)
            q.add_argument("--fps", type=int, default=15)
            q.add_argument("--size", default="640x360")
            q.add_argument("--seed", type=int, default=0)
            q.add_argument("--overwrite", action="store_true")
        q.add_argument("--out", default="my_robot" if name == "scan" else "dataset")
    q = add("model", "Turn any URDF or MuJoCo model into a splat robot, without a scan")
    q.add_argument("--file", required=True)
    q.add_argument("--deg", help="its home pose in degrees")
    q.add_argument("--out", default="my_robot")
    add("check", "Test this installation in about a minute")
    add("cite", "BibTeX of the SplatSim paper")
    return p


def size(text):
    try:
        w, h = (int(v) for v in text.lower().replace("*", "x").split("x"))
    except ValueError:
        raise ValueError(f'"{text}" is not a size. Write it like 640x360.') from None
    if not (64 <= w <= 3840 and 64 <= h <= 2160):
        raise ValueError("The size has to be between 64x64 and 3840x2160.")
    return w - w % 2, h - h % 2


def fair(scan):
    out = dict(match=scan["score"])
    if scan["score"] < 0.8:
        out["warning"] = "The match is only fair. If parts of the robot look torn in the picture, check the joint angles and --grip."
    return out


def go(a):
    say = lambda *t: print(*t, flush=True)
    if a.cmd == "robots":
        from . import robots
        R = robots()
        for n, r in R.items():
            say(f"{n}: {r['title']}\n  joints ({len(r['joints'])}): {', '.join(r['joints'])}\n  home (deg): {' '.join(f'{v:g}' for v in r['home_deg'])}\n  cameras: {', '.join(r['cameras'])}")
        return dict(robots=list(R), objects=["apple", "banana", "block", "plate"], next=EXAMPLES["image"])
    if a.cmd == "cite":
        from . import cite
        say(cite())
        return dict(key="qureshi2025splatsim", arxiv="2409.10161", doi="10.1109/ICRA55743.2025.11128339")
    if a.cmd == "image":
        from .sim import Sim
        s = Sim(a.robot, objects=[o.strip().lower() for o in a.objects.replace(" ", ",").split(",") if o.strip()],
                background=None if a.background == "none" else a.background, size=size(a.size), seed=a.seed)
        if a.random:
            s.reset(randomize=True)
        g = numbers(a.grip) if a.grip is not None else None
        g = g[0] if g is not None and len(g) == 1 else g
        if a.deg is not None or a.rad is not None:
            s.set_joints(deg=numbers(a.deg) if a.deg is not None else None, rad=numbers(a.rad) if a.rad is not None else None, grip=g)
        elif g is not None:
            s.grip(g)
        s.save(a.out, a.camera)
        out = dict(file=a.out, camera=a.camera or s.default_camera, cameras=s.cameras)
        if a.camera != "all" and s.visible(a.camera) < 0.002:
            out["warning"] = "The robot is not in this picture. Try --camera all, or another pose."
        out["state"] = s.state()
        if a.ply:
            out["ply"] = s.save_ply(a.ply)
        return out
    if a.cmd == "video":
        from .data import make_video
        return make_video(a.robot, a.task, a.out, a.camera, size(a.size if a.size != "640x360" else "960x540"), seed=a.seed, background=None if a.background == "none" else a.background)
    if a.cmd == "data":
        from .data import make_dataset
        cams = [c.strip() for c in a.cameras.split(",")] if a.cameras else None
        r = make_dataset(a.robot, a.task, a.episodes, a.out, cams, size(a.size), a.fps, a.seed, None if a.background == "none" else a.background, overwrite=a.overwrite, say=say)
        return dict(r, load=f'LeRobotDataset("local/{os.path.basename(os.path.normpath(a.out))}", root="{a.out}")')
    if a.cmd in ("scan", "auto"):
        deg = numbers(a.deg) if a.deg is not None else None
        if a.cmd == "scan":
            from .rigging import rig
            path = rig(a.splat, a.robot, a.out, deg=deg, grip=a.grip, say=say)
            from .sim import Sim
            s = Sim(path)
            pic = s.save(path + "/check.png", "all")
            return dict(robot=path, **fair(s.config["scan"]), joints_deg=s.config["scan"]["joints_deg"], picture=pic,
                        next=f'Look at {pic}. Then: splatsim data --robot {path} --task "put the apple on the plate" --out my_data')
        from . import scan_to_data
        r = scan_to_data(a.splat, a.task, a.robot, deg, a.episodes, a.out, say=say, fps=a.fps, size=size(a.size), seed=a.seed, overwrite=a.overwrite)
        with open(os.path.join(r["robot_folder"], "robot.json")) as f:
            return dict(r, **fair(json.load(f)["scan"]))
    if a.cmd == "model":
        from .rigging import from_model
        path = from_model(a.file, a.out, deg=numbers(a.deg) if a.deg is not None else None, say=say)
        from .sim import Sim
        s = Sim(path)
        return dict(robot=path, joints=s.joint_names, picture=s.save(path + "/check.png"), next=f"splatsim image --robot {path} --out pose.png")
    if a.cmd == "check":
        import tempfile
        from .library import names
        from .sim import Sim
        d = tempfile.mkdtemp()
        for n in names():
            s = Sim(n, objects=["apple", "plate"])
            s.save(f"{d}/{n}.png")
            r = s.run("put the apple on the plate")
            say(f"  {n}: picture ok, {r['message']}")
            if not r["success"]:
                raise RuntimeError(f"{n} failed its test run: {r['message']}")
        return dict(message="Everything works.", pictures=d)


def main(argv=None):
    argv = sys.argv[1:] if argv is None else argv
    try:
        p = build()
        if not argv or argv[0] in ("-h", "--help", "help"):
            p.print_help()
            return 0
        a = p.parse_args(argv)
        out = go(a)
        print(json.dumps(dict(ok=True, **{k: v for k, v in out.items() if k != "success"})))
        return 0
    except (ValueError, LookupError, RuntimeError, OSError) as e:
        print(json.dumps(dict(ok=False, error=str(e))))
        return 1


if __name__ == "__main__":
    sys.exit(main())

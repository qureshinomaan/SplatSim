"""Training data: run a task many times with random object positions and save it as a LeRobot v3.0 dataset."""
import json
import os
import shutil
import time
import numpy as np
from . import demo
from .sim import Sim


class LeRobotWriter:
    """Writes the LeRobot v3.0 layout without needing LeRobot or PyTorch. The dataset is valid after every episode."""

    def __init__(self, root, fps, state_names, cameras, size, robot_type):
        import pyarrow  # noqa: F401  (fail early if it is missing)
        self.root, self.fps, self.cameras, self.size = str(root), fps, list(cameras), size
        for d in ("meta/episodes/chunk-000", "data/chunk-000"):
            os.makedirs(os.path.join(self.root, d), exist_ok=True)
        n = len(state_names)
        vec = lambda: dict(dtype="float32", shape=[n], names=list(state_names))
        self.features = {"observation.state": vec(), "action": vec()}
        for c in self.cameras:
            self.features[f"observation.images.{c}"] = dict(
                dtype="video", shape=[size[1], size[0], 3], names=["height", "width", "channels"],
                info={"video.fps": fps, "video.height": size[1], "video.width": size[0], "video.channels": 3, "video.codec": "h264",
                      "video.pix_fmt": "yuv420p", "video.is_depth_map": False, "has_audio": False})
        for k, t in (("timestamp", "float32"), ("frame_index", "int64"), ("episode_index", "int64"), ("index", "int64"), ("task_index", "int64")):
            self.features[k] = dict(dtype=t, shape=[1], names=None)
        self.robot_type, self.tasks, self.episodes, self.frames = robot_type, [], [], 0
        self.columns, self.image_stats = {}, {c: [] for c in self.cameras}

    def add(self, state, action, images, task):
        """state, action: (T, n) arrays. images: camera -> list of T uint8 pictures."""
        import pyarrow as pa
        import pyarrow.parquet as pq
        T, ep = len(state), len(self.episodes)
        chunk, file = divmod(ep, 1000)
        if task not in self.tasks:
            self.tasks.append(task)
        cols = {"observation.state": np.asarray(state, np.float32), "action": np.asarray(action, np.float32),
                "timestamp": (np.arange(T) / self.fps).astype(np.float32), "frame_index": np.arange(T), "episode_index": np.full(T, ep),
                "index": np.arange(self.frames, self.frames + T), "task_index": np.full(T, self.tasks.index(task))}
        arrays = {}
        for k, v in cols.items():
            if v.ndim == 2:
                arrays[k] = pa.FixedSizeListArray.from_arrays(pa.array(v.ravel(), pa.float32()), v.shape[1])
            else:
                arrays[k] = pa.array(v, pa.float32() if v.dtype == np.float32 else pa.int64())
        path = os.path.join(self.root, f"data/chunk-{chunk:03d}/file-{file:03d}.parquet")
        os.makedirs(os.path.dirname(path), exist_ok=True)
        pq.write_table(pa.table(arrays), path, compression="snappy")
        row = {"episode_index": ep, "tasks": [task], "length": T, "data/chunk_index": chunk, "data/file_index": file,
               "dataset_from_index": self.frames, "dataset_to_index": self.frames + T}
        stats = {k: _stats(v.reshape(T, -1)) for k, v in cols.items()}
        for c in self.cameras:
            key = f"observation.images.{c}"
            p = os.path.join(self.root, f"videos/{key}/chunk-{chunk:03d}/file-{file:03d}.mp4")
            os.makedirs(os.path.dirname(p), exist_ok=True)
            write_video(p, images[c], self.fps)
            row.update({f"videos/{key}/chunk_index": chunk, f"videos/{key}/file_index": file, f"videos/{key}/from_timestamp": 0.0,
                        f"videos/{key}/to_timestamp": T / self.fps})
            px = np.stack(images[c][::max(1, T // 40)])[:, ::4, ::4].reshape(-1, 3) / 255.0
            s = _stats(px)
            s["count"] = np.array([len(images[c][::max(1, T // 40)])])
            stats[key] = {k: (v if k == "count" else v.reshape(3, 1, 1)) for k, v in s.items()}
            self.image_stats[c].append((px.mean(0), px.var(0), px.min(0), px.max(0), len(px), s))
        row.update({"meta/episodes/chunk_index": 0, "meta/episodes/file_index": 0})
        for k, s in stats.items():
            for name, v in s.items():
                row[f"stats/{k}/{name}"] = np.asarray(v).tolist()
        self.episodes.append(row)
        self.frames += T
        for k, v in cols.items():
            self.columns.setdefault(k, []).append(v.reshape(T, -1))
        self._meta()

    def _meta(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        meta = os.path.join(self.root, "meta")
        pq.write_table(pa.Table.from_pylist(self.episodes), os.path.join(meta, "episodes/chunk-000/file-000.parquet"))
        col = lambda n, p, t: dict(name=n, field_name=n, pandas_type=p, numpy_type=t, metadata=None)
        pandas = dict(index_columns=["task"], column_indexes=[dict(name=None, field_name=None, pandas_type="unicode", numpy_type="object", metadata=dict(encoding="UTF-8"))],
                      columns=[col("task_index", "int64", "int64"), col("task", "unicode", "object")], creator=dict(library="pyarrow", version=pa.__version__), pandas_version="2.2.0")
        t = pa.table({"task_index": pa.array(range(len(self.tasks)), pa.int64()), "task": pa.array(self.tasks)})
        pq.write_table(t.replace_schema_metadata({"pandas": json.dumps(pandas)}), os.path.join(meta, "tasks.parquet"))
        n = len(self.episodes)
        info = dict(codebase_version="v3.0", robot_type=self.robot_type, total_episodes=n, total_frames=self.frames, total_tasks=len(self.tasks), chunks_size=1000,
                    data_files_size_in_mb=100, video_files_size_in_mb=200, fps=self.fps, splits=dict(train=f"0:{n}"),
                    data_path="data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet",
                    video_path="videos/{video_key}/chunk-{chunk_index:03d}/file-{file_index:03d}.mp4", features=self.features)
        stats = {k: _stats(np.concatenate(v)) for k, v in self.columns.items()}
        for c, rows in self.image_stats.items():
            m, v, lo, hi, k, _ = zip(*rows)
            w = np.array(k, float)[:, None] / sum(k)
            mean = (w * m).sum(0)
            s = dict(min=np.min(lo, 0), max=np.max(hi, 0), mean=mean, std=np.sqrt((w * (np.array(v) + (np.array(m) - mean) ** 2)).sum(0)))
            for q in ("q01", "q10", "q50", "q90", "q99"):
                s[q] = (w * [r[5][q] for r in rows]).sum(0)
            stats[f"observation.images.{c}"] = {**{a: b.reshape(3, 1, 1) for a, b in s.items()}, "count": np.array([sum(int(r[5]["count"][0]) for r in rows)])}
        plain = {k: {a: np.asarray(b).tolist() for a, b in s.items()} for k, s in stats.items()}
        for name, x in (("info.json", info), ("stats.json", plain)):
            with open(os.path.join(meta, name), "w") as f:
                json.dump(x, f, indent=1 if name == "info.json" else None)


def _stats(x):
    q = np.quantile(x, [0.01, 0.1, 0.5, 0.9, 0.99], axis=0)
    out = dict(min=x.min(0), max=x.max(0), mean=x.mean(0), std=x.std(0), count=np.array([len(x)]))
    out.update({f"q{int(p * 100):02d}": v for p, v in zip((0.01, 0.1, 0.5, 0.9, 0.99), q)})
    return out


def write_video(path, frames, fps, crf=20, gop=2):
    """H.264 mp4. gop=2 keeps single frames quick to read, which training needs."""
    import av
    h, w = frames[0].shape[:2]
    with av.open(str(path), "w") as f:
        s = f.add_stream("libx264", rate=int(fps))
        c, w, h = s.codec_context, w - w % 2, h - h % 2
        c.width, c.height, c.pix_fmt, c.options = w, h, "yuv420p", dict(crf=str(crf), g=str(gop), preset="veryfast")
        for im in frames:
            for p in s.encode(av.VideoFrame.from_ndarray(np.ascontiguousarray(im[:h, :w]), format="rgb24")):
                f.mux(p)
        for p in s.encode():
            f.mux(p)
    return str(path)


def record(sim, task, fps=15):
    """Run a task once and keep everything needed to draw it later. Returns (result, qpos per frame, states, actions)."""
    Q, S, A = [], [], []
    k = [len(a["joints"]) for a in sim.arms.values()]

    def frame(r):
        d = sim.data
        Q.append(d.qpos.copy())
        q = d.qpos[sim._adr]
        S.append(np.concatenate([np.r_[p, sim.grip_now(a)] for p, a in zip(np.split(q, np.cumsum(k)[:-1]), sim.arms)]))
        A.append(r.command())
    out = demo.run(sim, task, fps=fps, on_frame=frame)
    A = A[1:] + A[-1:]                                                       # the action is where the motors are sent next
    return out, np.array(Q), np.array(S), np.array(A)


def replay(sim, qpos, camera):
    """Draw recorded frames from one camera."""
    import mujoco
    keep = sim.data.qpos.copy()
    out = []
    for q in qpos:
        sim.data.qpos[:] = q
        mujoco.mj_forward(sim.model, sim.data)
        out.append(sim.image(camera))
    sim.data.qpos[:] = keep
    mujoco.mj_forward(sim.model, sim.data)
    return out


def state_names(sim):
    out = []
    for a, c in sim.arms.items():
        out += list(c["joints"]) + [(a + "_" if len(sim.arms) > 1 else "") + "gripper"]
    return out


def make_dataset(robot, task, episodes=10, out="dataset", cameras=None, size=(640, 360), fps=15, seed=0, background="lab", extra_objects=(), overwrite=False, say=print):
    """Make a LeRobot v3.0 dataset of successful demonstrations.

    robot: a built-in name or a robot folder made by rig. task: for example "put the apple on the plate".
    cameras: default is the robot's own policy cameras. Returns a dict with the folder and what is in it.
    """
    wanted = demo.objects_in(task)
    things = wanted + [o for o in extra_objects if o not in wanted]
    demo.parse(task, things)                                                 # complain about the task before doing any work
    if int(episodes) < 1:
        raise ValueError("episodes has to be 1 or more.")
    if os.path.exists(out) and os.listdir(out):
        if not overwrite:
            raise FileExistsError(f'"{out}" already has files in it. Choose another folder, or pass overwrite=True (command line: --overwrite).')
        shutil.rmtree(out)
    sim = Sim(robot, objects=things, background=background, size=size, seed=seed)
    cams = list(cameras or sim.config.get("policy_cameras") or sim.cameras)
    for c in cams:
        sim.camera(c)
    names = state_names(sim)
    w = LeRobotWriter(out, fps, names, cams, tuple(size), sim.config.get("based_on", sim.robot))
    say(f"{sim.robot}: {episodes} episodes of \"{task}\", cameras {', '.join(cams)}, {size[0]}x{size[1]} at {fps} fps")
    log, tries, t0, sheet = [], 0, time.time(), []
    while len(log) < episodes:
        if tries >= 12 + 6 * episodes:
            raise RuntimeError(f"Only {len(log)} of {tries} attempts worked, so this stopped early. Last problem: {res['message']} The {len(log)} good episodes are in {out}.")
        tries += 1
        sim.reset(randomize=True)
        start = sim.state()["objects"]
        res, Q, S, A = record(sim, task, fps)
        if not res["success"]:
            continue
        images = {c: replay(sim, Q, c) for c in cams}
        w.add(S, A, images, task)
        log.append(dict(episode=len(log), frames=len(Q), seconds=res["seconds"], objects=start, message=res["message"]))
        if len(log) <= 3:
            sheet += [np.hstack([images[c][i][::2, ::2] for c in cams[:4]]) for i in (0, len(Q) // 2, len(Q) - 1)]
        took = time.time() - t0
        say(f"  episode {len(log)}/{episodes}: {len(Q)} frames" + (f", about {took / len(log) * (episodes - len(log)) / 60:.1f} min left" if len(log) < episodes else ""))
    _preview(sheet, cams[:4], os.path.join(out, "preview.png"))
    cam = {c: dict(sim.config["cameras"][c]) for c in cams}
    note = dict(made_with="splatsim_easy", robot=sim.robot, task=task, attempts=tries, seed=seed,
                state="joint angles in radians, then gripper 0 (closed) to 1 (open), arm by arm", action="the next joint and gripper targets, same order and units",
                names=names, cameras=cam, camera_convention="pose in the frame of `body`; quaternion w,x,y,z; x right, y down, z forward; fx, fy for a w x h image", episodes=log)
    with open(os.path.join(out, "meta", "splatsim.json"), "w") as f:
        json.dump(note, f, indent=1)
    return dict(folder=str(out), episodes=len(log), frames=w.frames, attempts=tries, cameras=cams, fps=fps, state_names=names,
                preview=os.path.join(str(out), "preview.png"), minutes=round((time.time() - t0) / 60, 1))


def _preview(rows, cams, path):
    """Start, middle and end of the first episodes, with labels."""
    from PIL import Image, ImageDraw
    h, w = rows[0].shape[0], rows[0].shape[1] // len(cams)
    page = Image.new("RGB", (w * len(cams) + 84, h * len(rows) + 22), "white")
    d = ImageDraw.Draw(page)
    for i, c in enumerate(cams):
        d.text((84 + i * w + 4, 5), c, fill="black")
    for k, r in enumerate(rows):
        page.paste(Image.fromarray(r), (84, 22 + k * h))
        d.text((4, 22 + k * h + 4), f"episode {k // 3}\n{('start', 'middle', 'end')[k % 3]}", fill="black")
    page.save(path)


def make_video(robot, task, out="demo.mp4", camera=None, size=(960, 540), fps=24, seed=0, background="lab", extra_objects=()):
    """Film one successful run. camera="all" puts every camera in one picture."""
    things = demo.objects_in(task)
    sim = Sim(robot, objects=things + [o for o in extra_objects if o not in things], background=background, size=size, seed=seed)
    for _ in range(12):
        sim.reset(randomize=True)
        res, Q, _, _ = record(sim, task, fps)
        if res["success"]:
            break
    else:
        raise RuntimeError(f"No attempt worked. Last problem: {res['message']}")
    if camera == "all":
        cams = (sim.cameras + sim.cameras)[:4] if len(sim.cameras) in (3,) else sim.cameras[:4]
        parts = [replay(sim, Q, c) for c in cams]
        frames = [np.vstack([np.hstack(f[:2]), np.hstack(f[2:4])]) if len(f) == 4 else np.hstack(f) for f in zip(*parts)]
    else:
        frames = replay(sim, Q, camera)
    write_video(out, frames, fps, crf=21, gop=48)
    return dict(res, file=str(out), frames=len(frames))

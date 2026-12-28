"""Read and write Gaussian splat files: .ply (the usual 3DGS layout) and .spz (compact)."""
import gzip
import struct
import numpy as np

SH0 = 0.28209479177387814


def make(xyz, quat, scale, rgb, alpha, **extra):
    out = dict(xyz=xyz, quat=quat, scale=scale, rgb=rgb, alpha=alpha)
    out = {k: np.ascontiguousarray(v, np.float32) for k, v in out.items()}
    out.update(extra)
    return out


def load(path):
    """Load a splat file. Returns arrays: xyz, quat (w,x,y,z), scale (metres), rgb (0-1), alpha (0-1)."""
    path = str(path)
    if path.endswith(".spz"):
        return load_spz(path)
    if path.endswith(".ply"):
        return load_ply(path)
    raise ValueError(f"{path}: use a .ply or .spz Gaussian splat file.")


def load_ply(path):
    raw = open(path, "rb").read()
    end = raw.find(b"end_header")
    if not raw.startswith(b"ply") or end < 0:
        raise ValueError(f"{path} is not a PLY file.")
    head = raw[:end].decode("ascii", "replace").split("\n")
    if not any("binary_little_endian" in h for h in head):
        raise ValueError(f"{path}: only binary little-endian PLY files are supported, which is what 3DGS training writes.")
    kinds = dict(float="f4", float32="f4", double="f8", uchar="u1", uint8="u1", int="i4", uint="u4", short="i2", ushort="u2", char="i1")
    fields, n, inside = [], 0, False
    for line in head:
        w = line.split()
        if w[:1] == ["element"]:
            inside = w[1] == "vertex"
            if inside:
                n = int(w[2])
            elif n == 0:
                raise ValueError(f"{path}: the vertex element has to come first.")
        elif inside and w[:1] == ["property"] and w[1] != "list":
            fields.append((w[2], "<" + kinds[w[1]]))
    names = [f[0] for f in fields]
    need = ["x", "y", "z", "scale_0", "scale_1", "rot_0", "rot_3", "opacity", "f_dc_0"]
    missing = [k for k in need if k not in names]
    if missing:
        raise ValueError(f"{path} is a plain point cloud, not a Gaussian splat: it has no {', '.join(missing)}. "
                         "Use point_cloud.ply from 3DGS training (point_cloud/iteration_30000/).")
    v = np.frombuffer(raw, np.dtype(fields), n, raw.find(b"\n", end) + 1)
    col = lambda *k: np.stack([v[i].astype(np.float32) for i in k], 1)
    scale = [f"scale_{i}" for i in range(3) if f"scale_{i}" in names]
    s = np.exp(col(*scale))
    if s.shape[1] == 2:
        s = np.c_[s, np.full(len(s), s.min() * 0.1)]
    return make(col("x", "y", "z"), col("rot_0", "rot_1", "rot_2", "rot_3"), s,
                np.clip(0.5 + SH0 * col("f_dc_0", "f_dc_1", "f_dc_2"), 0, 1), 1 / (1 + np.exp(-v["opacity"].astype(np.float32))))


def save_ply(path, s):
    n = len(s["xyz"])
    names = ["x", "y", "z", "nx", "ny", "nz", "f_dc_0", "f_dc_1", "f_dc_2", "opacity", "scale_0", "scale_1", "scale_2", "rot_0", "rot_1", "rot_2", "rot_3"]
    a = np.clip(s["alpha"], 1e-4, 1 - 1e-4)
    data = np.c_[s["xyz"], np.zeros((n, 3)), (s["rgb"] - 0.5) / SH0, np.log(a / (1 - a)), np.log(np.maximum(s["scale"], 1e-7)), s["quat"]].astype("<f4")
    with open(path, "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\n" % n + "".join(f"property float {k}\n" for k in names) + "end_header\n").encode())
        f.write(data.tobytes())


def load_spz(path):
    b = np.frombuffer(gzip.decompress(open(path, "rb").read()), np.uint8)
    magic, ver, n, sh, bits, flags, _ = struct.unpack("<IIIBBBB", b[:16].tobytes())
    if magic != 0x5053474E or ver not in (2, 3):
        raise ValueError(f"{path}: unsupported .spz version.")
    o = [16]

    def take(k):
        o[0] += k * n
        return b[o[0] - k * n:o[0]].reshape(n, k)
    a = take(9).reshape(n, 3, 3).astype(np.int32)
    x = a[..., 0] | a[..., 1] << 8 | a[..., 2] << 16
    x = np.where(x & 0x800000, x - (1 << 24), x) / (1 << bits)
    alpha = take(1)[:, 0] / 255
    rgb = np.clip(0.5 + SH0 * (take(3) / 255 - 0.5) / 0.15, 0, 1)
    scale = np.exp(take(3) / 16 - 10)
    if ver == 2:
        q = take(3) / 127.5 - 1
        q = np.c_[np.sqrt(np.maximum(0, 1 - (q ** 2).sum(1))), q]
    else:
        w = take(4).astype(np.uint32)
        w = w[:, 0] | w[:, 1] << 8 | w[:, 2] << 16 | w[:, 3] << 24
        big, r, q = w >> 30, w.copy(), np.zeros((n, 4))
        for i in (3, 2, 1, 0):
            u = big != i
            m = (r & 511) / 511 * 2 ** -0.5
            q[u, i] = np.where(r >> 9 & 1, -m, m)[u]
            r = np.where(u, r >> 10, r)
        q[np.arange(n), big] = np.sqrt(np.maximum(0, 1 - (q ** 2).sum(1)))
        q = q[:, [3, 0, 1, 2]]
    return make(x, q, scale, rgb, alpha)


def save_spz(path, s, bits=14):
    n = len(s["xyz"])
    x = np.round(s["xyz"].astype(float) * (1 << bits)).astype(np.int64) & 0xFFFFFF
    pos = np.stack([x & 255, x >> 8 & 255, x >> 16 & 255], -1).astype(np.uint8)
    u8 = lambda v: np.clip(np.round(v), 0, 255).astype(np.uint8)
    q = s["quat"] / np.linalg.norm(s["quat"], axis=1, keepdims=True)
    q = np.where(q[:, :1] < 0, -q, q)[:, 1:]
    body = b"".join(p.tobytes() for p in (pos, u8(s["alpha"] * 255), u8(((s["rgb"] - 0.5) / SH0 * 0.15 + 0.5) * 255),
                                          u8((np.log(np.maximum(s["scale"], 1e-9)) + 10) * 16), u8((q + 1) * 127.5)))
    with open(path, "wb") as f:
        f.write(gzip.compress(struct.pack("<IIIBBBB", 0x5053474E, 2, n, 0, bits, 0, 0) + body, 9))


def pick(s, idx):
    return {k: v[idx] for k, v in s.items()}


def join(*parts):
    keys = set(parts[0])
    for p in parts[1:]:
        keys &= set(p)
    return {k: np.concatenate([p[k] for p in parts]) for k in keys}

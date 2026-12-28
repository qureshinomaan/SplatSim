"""Five robots, each at work in its own cube cut out of a photo-like place. Used for the README and the web page.

python dev/export_web.py                         first: the robots, the wood and the motions (writes web/robots)
python dev/cubes.py build                        cut the places out of the scans and write what the page and the film need
python dev/cubes.py still out.png [view] [t]     one picture, t from 0 to 1 through the loop
python dev/cubes.py film out.mp4 [view]          the whole loop
python dev/cubes.py outline [view]               the edge of the cubes as a CSS clip-path, to let them float on a page

Views: wide (all five, slow camera), tall (one after the other, for phones), and with a camera that stands still readme,
row and cluster (two, one and two, for phones).

Every cube has a floor and two walls as pictures, taken straight on from the scan, and everything that stands in the
room as Gaussian splats. The cube's own frame: the corner of the room is at (0, 0.5, 0), x comes out of the left wall,
y points at the right wall, z is up, and one unit is the length of an edge.

The rooms come from "SA3D_R&D_XP47" by Stephane Agullo (https://sa3d.fr), CC BY 4.0, https://superspl.at/view?id=cdcec084.
The file is an example in https://github.com/playcanvas/engine; say where it is with APARTMENT=.../apartment.sog. The UR5
stands in the real lab, which is part of this package.
"""
import io as _io
import json
import os
import subprocess
import sys
import zipfile
import numpy as np
from numba import njit, prange
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import binary_closing, gaussian_filter
from scipy.spatial.transform import Rotation
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [os.path.join(ROOT, "src"), os.path.join(ROOT, "dev")]
from splatsim_easy import background as bg, io, render  # noqa: E402

APARTMENT = os.environ.get("APARTMENT", "engine/examples/assets/splats/apartment.sog")        # github.com/playcanvas/engine
WEB = os.path.join(ROOT, "web", "robots")
FONT = "/usr/share/fonts/opentype/inter/InterDisplay-Bold.otf"
FPS = 30
HOUSE, TERRACE = ((-11.2, -9.0), (-4.2, -1.9)), ((-4.75, -2.85), (-6.35, -5.05))              # floor without furniture
# place: corner of the room, direction the left wall faces, height of the floor, metres per edge, boxes to clear out, light
PLACES = dict(
    aloha=dict(place="Dining room", corner=(-5.55, -0.58), out=(0, -1), floor=0.0, size=2.2, clear=[((0.13, 1.2), (-0.7, 0.12), (0.0, 2)), ((0.0, 0.2), (-0.7, -0.05), (0.02, 0.62))], ground=HOUSE, light=1.12),
    franka=dict(place="Living room", corner=(-11.38, -8.08), out=(0, 1), floor=0.0, size=2.4, clear=[((0.36, 1.2), (-0.7, 0.17), (0.0, 2)), ((0.14, 1.2), (-0.7, 0.6), (0.0, 0.05)), ((0.0, 0.10), (-0.7, 0.03), (0.28, 0.66)), ((0.84, 1.2), (-0.7, 0.6), (0.0, 0.27))], ground=HOUSE, light=1.18, dark=(-0.5, -0.02, 0.30, 0.64)),
    yam=dict(place="Terrace", corner=(-4.95, -0.33), out=(1, 0), floor=-0.14, size=2.3, clear=[((0.375, 1.2), (-0.7, 0.6), (0.0, 0.66)), ((0.46, 1.2), (-0.7, 0.6), (0.0, 0.75)), ((0.29, 1.2), (0.06, 0.44), (0.0, 0.60)), ((-0.1, 1.2), (-0.7, 0.02), (0.0, 2)), ((-0.1, 0.13), (-0.7, 0.6), (0.0, 0.075))], ground=TERRACE, light=1.3,
             left=dict(corner=(-0.36, -5.35), out=(-1, 0), floor=0.95, light=1.05)),    # the wisteria grows on the other side of the same terrace
    ur5=dict(place="The real lab", lab=True, size=0.78, clear=[], light=1.0),
    so101=dict(place="Kitchen", corner=(-14.0, -0.58), out=(1, 0), floor=0.0, size=1.9, clear=[((0.345, 1.2), (-0.7, 0.45), (0.0, 2)), ((-0.1, 0.4), (-0.7, -0.465), (0.0, 0.47))], ground=HOUSE, light=1.2, panel=(0.0, -0.5, 0.0, 0.337, -0.486, 0.482)))

ORDER = ["aloha", "franka", "yam", "ur5", "so101"]
NAMES = dict(aloha="ALOHA 2", franka="Franka", yam="YAM \u00d7 2", ur5="UR5", so101="SO-101")
# robot scale, table in the robot's frame (metres: x0, x1, y0, y1), where the robot's origin stands, which way it looks, table height
SET = dict(
    aloha=dict(k=0.62, table=(-0.30, 0.36, -0.76, 0.76), at=(0.53, -0.02), turn=0, high=0.20),
    franka=dict(k=0.84, table=(-0.22, 0.74, -0.36, 0.36), at=(0.625, 0.135), turn=-90, high=0.17),
    yam=dict(k=0.84, table=(-0.22, 0.64, -0.52, 0.52), at=(0.42, -0.02), turn=0, high=0.19),
    ur5=dict(k=1.0, table=(-0.16, 0.74, -0.38, 0.44), at=(0.20, -0.03), turn=0, high=0.17),
    so101=dict(k=1.42, table=(-0.09, 0.37, -0.24, 0.22), at=(0.68, 0.10), turn=-90, high=0.20))
WALL, BASE, TILE, PAD = 0.035, 0.10, 640, 8
CREAM = np.array([0.955, 0.94, 0.905])


def load_sog(path):
    """PlayCanvas' packed splats: a zip with pictures in it."""
    z = zipfile.ZipFile(path)
    m = json.loads(z.read("meta.json"))
    n = m["count"]
    im = lambda f: np.asarray(Image.open(_io.BytesIO(z.read(f))).convert("RGBA")).reshape(-1, 4)[:n]  # noqa: E731
    lo, hi = (im(f)[:, :3].astype(np.uint32) for f in m["means"]["files"])
    a, b = np.array(m["means"]["mins"]), np.array(m["means"]["maxs"])
    v = a + (b - a) * (((hi << 8) | lo) / 65535.0)
    r = im(m["quats"]["files"][0])
    c, k = (r[:, :3] / 255.0 - 0.5) * np.sqrt(2), r[:, 3].astype(int) - 252
    q = np.empty((n, 4))
    q[np.arange(n), k] = np.sqrt(np.maximum(0, 1 - (c ** 2).sum(1)))
    order = np.array([[1, 2, 3], [0, 2, 3], [0, 1, 3], [0, 1, 2]])
    for j in range(3):
        q[np.arange(n), order[k, j]] = c[:, j]
    h = im(m["sh0"]["files"][0])
    rgb = np.clip(0.5 + 0.28209479 * np.array(m["sh0"]["codebook"])[h[:, :3]], 0, 1)
    s = io.make(np.sign(v) * (np.exp(np.abs(v)) - 1), q, np.exp(np.array(m["scales"]["codebook"])[im(m["scales"]["files"][0])[:, :3]]), rgb, h[:, 3] / 255.0)
    return move(s, np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]]))           # its y axis points down


def move(s, R, k=1.0, t=(0, 0, 0)):
    q = (Rotation.from_matrix(R) * Rotation.from_quat(s["quat"][:, [1, 2, 3, 0]])).as_quat()[:, [3, 0, 1, 2]]
    return dict(s, xyz=(k * s["xyz"] @ np.asarray(R).T + np.asarray(t)).astype("f4"), quat=q.astype("f4"), scale=(s["scale"] * k).astype("f4"))


def picture(s, centre, right, down, size, pixels, depth, light=1.0, fill=None):
    """The splats seen straight on, without perspective. depth: how far in front of and behind the plane to look."""
    right, down = np.array(right, float), np.array(down, float)
    fwd = np.cross(right, down)
    d = (s["xyz"] - centre) @ fwd
    keep = (d > -depth[0]) & (d < depth[1]) & (np.abs((s["xyz"] - centre) @ right) < size[0] / 2 + 0.2) & (np.abs((s["xyz"] - centre) @ down) < size[1] / 2 + 0.2)
    p = io.pick(s, keep)
    far, (W, H) = 200.0, pixels
    f = W / size[0] * far
    V = np.eye(4)
    V[:3, :3] = np.stack([right, down, fwd])
    V[:3, 3] = -V[:3, :3] @ (np.asarray(centre, float) - fwd * far)
    im, T, _, _ = render.rasterize(p["xyz"], render.covariances(p["quat"], p["scale"]), p["rgb"], p["alpha"], np.zeros(len(p["alpha"]), np.int32), V, (f, f, W / 2, H / 2), (W, H))
    a = 1 - T[..., None]
    if fill is None:                                                          # holes take the colour around them
        fill = gaussian_filter(im, (24, 24, 0)) / np.maximum(gaussian_filter(a, (24, 24, 0)), 1e-3)
    return np.clip((im + (1 - a) * fill) * light, 0, 1)


def frame(s, p):
    """The room in the cube's own frame."""
    n1 = np.array(p["out"], float)
    n2, k = np.array([n1[1], -n1[0]]), 1 / p["size"]
    R = np.array([[n1[0], n1[1], 0], [-n2[0], -n2[1], 0], [0, 0, 1.0]])
    return move(s, R, k, -k * R @ np.array([*p["corner"], p["floor"]]) + np.array([0, 0.5, 0]))


def rot(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1.0]])


def corner_shade(N, deep=0.42, soft=0.10):
    d = (np.arange(N) + 0.5) / N
    return ((1 - deep * np.exp(-d / soft))[:, None] * (1 - deep * np.exp(-(1 - d) / soft))[None]).astype(np.float32)[..., None]


def wall_shade(N, left):
    """Walls get darker towards the corner and the floor."""
    d, z = (np.arange(N) + 0.5) / N, 1 - (np.arange(N) + 0.5) / N
    c = 1 - 0.26 * np.exp(-((1 - d) if left else d) / 0.09)
    return ((1 - 0.30 * np.exp(-z / 0.08))[:, None] * c[None])[..., None].astype(np.float32)


def room(flat, p, N=TILE):
    """Pictures of the two walls and the floor, and the splats of everything that stands in front of them."""
    s, g = frame(flat, p), p["light"]
    x, q = s["xyz"], dict(p, **p.get("left", {}))
    left = picture(frame(flat, q) if "left" in p else s, (0, 0, 0.5), (0, 1, 0), (0, 0, -1), (1, 1), (N, N), (0.06 if "left" in p else 0.03, 4.0), q["light"])
    if "dark" in p:                                                           # a television that is switched off
        y0, y1, z0, z1 = p["dark"]
        part = left[int((1 - z1) * N):int((1 - z0) * N), int((y0 + 0.5) * N):int((y1 + 0.5) * N)]
        screen = binary_closing(np.pad(part.mean(-1) < 0.12, 30), iterations=16)[30:-30, 30:-30]
        part[screen] = np.median(part[screen], 0)
    if "panel" in p:                                                          # marble from the counter top, kept where the counter hides the wall
        h, w = round(0.44 * N), round(0.31 * N)
        stone = picture(s, (0.169, -0.17, 0.46), (1, 0, 0), (0, -1, 0), (0.29, 0.29), (300, 300), (0.06, 0.06), g)
        left[-h:, :w] = 0.84 * np.asarray(Image.fromarray((stone * 255).astype(np.uint8)).resize((w, h), Image.LANCZOS)) / 255 / wall_shade(N, True)[-h:, :w].clip(0.75)
    right = picture(s, (0.5, 0.5, 0.5), (1, 0, 0), (0, 0, -1), (1, 1), (N, N), (0.03, 4.0), g)
    (gx0, gx1), (gy0, gy1) = p["ground"]
    w, h, px = gx1 - gx0, gy1 - gy0, N / p["size"]
    floor = picture(flat, np.array([(gx0 + gx1) / 2, (gy0 + gy1) / 2, p["floor"]]), (1, 0, 0), (0, -1, 0), (w, h), (round(w * px), round(h * px)), (0.05, 0.3), g)
    i = np.arange(N)
    wrap = lambda i, n: np.abs((i + n) % (2 * n) - n).clip(0, n - 1)  # noqa: E731
    floor = floor[wrap(i, floor.shape[0])][:, wrap(i, floor.shape[1])]
    inside = (x[:, 0] > 0.03) & (x[:, 0] < 0.995) & (x[:, 1] > -0.495) & (x[:, 1] < 0.47) & (x[:, 2] > 0.008) & (x[:, 2] < 1.0)
    for box in p["clear"]:
        inside &= ~np.all([(x[:, i] > box[i][0]) & (x[:, i] < box[i][1]) for i in range(3)], 0)
    q = io.pick(s, inside & (s["alpha"] > 0.05))
    c6 = render.covariances(q["quat"], q["scale"])
    e, y = 2.4 * np.sqrt(c6[:, [0, 3, 5]]), q["xyz"]                           # a clean cut: nothing reaches out of the cube
    f = np.minimum.reduce([np.ones(len(y)), (1 - y[:, 0]) / e[:, 0], (y[:, 1] + 0.5) / e[:, 1], (1 - y[:, 2]) / e[:, 2]])
    q["scale"] = (q["scale"] * f.clip(0.1, 1)[:, None]).astype("f4")
    q = io.pick(q, f > 0.3)
    q["rgb"] = np.clip(q["rgb"] * g, 0, 1).astype("f4")
    return left, right, floor, q


def lab(p, N=TILE):
    """The real lab: a piece of its wall on the left, and plain plaster from the same wall on the right."""
    s, L = bg.load("ur5"), p["size"]
    wall = lambda y, z, w: picture(s, (-0.47, y, z), (0, 1, 0), (0, 0, -1), (w, w), (N, N), (0.10, 0.4), p["light"])  # noqa: E731
    plain = gaussian_filter(wall(-1.04, 0.20, 0.20), (30, 30, 0))
    grey = plain * np.array([0.80, 0.80, 0.81]) * (1 + 0.012 * gaussian_filter(np.random.default_rng(0).standard_normal((N, N)), 0.8)[..., None])
    return wall(-0.19, L / 2 - 0.02, L), plain * 0.97, np.clip(grey, 0, 1), None


def table_top(name):
    """Wood from the real scan. The UR5 keeps its own table, with the plate it is bolted to."""
    im = np.asarray(Image.open(os.path.join(WEB, "room.ur5.jpg" if name == "ur5" else "table.jpg")).convert("RGB"))
    (h, w), (x0, x1, y0, y1), k = im.shape[:2], SET[name]["table"], 0.85 * SET[name]["k"]
    if name == "ur5":
        u0, u1, v0, v1 = (y0 + 0.738) / 1.486, (y1 + 0.738) / 1.486, (max(x0, -0.1) + 0.1) / 0.878, min((x1 + 0.1) / 0.878, 1)
    else:                                                                     # stretches without knots, 85 cm of wood per cube
        u0, v0 = dict(aloha=(0.008, 0.20), yam=(0.303, 0.12), franka=(0.505, 0.10), so101=(0.785, 0.14))[name]
        u1, v1 = u0 + (y1 - y0) * k / 5.14, v0 + (x1 - x0) * k / 0.9
    return np.asarray(Image.fromarray(im[int(v0 * h):int(v1 * h), int(u0 * w):int(u1 * w)]).resize((TILE, TILE), Image.LANCZOS)).astype(np.float32) / 255


def label(text, w, h):
    im = Image.new("L", (w * 2, h * 2))
    ImageDraw.Draw(im).text((0.047 * w * 2, h), text, fill=255, anchor="lm", font=ImageFont.truetype(FONT, round(1.41 * h)) if os.path.exists(FONT) else ImageFont.load_default(round(1.41 * h)))
    a = np.asarray(im.resize((w, h), Image.LANCZOS)).astype(np.float32)[..., None] / 255
    return CREAM * (1 - a) + a * np.array([0.05, 0.16, 0.19])


# one picture per cube holds everything: left wall, right wall, floor, table top, and a strip with the name and a white patch
SIDE = 2 * (TILE + 2 * PAD)
STRIP = (SIDE - 2 * PAD - 48, 128)
SHEET = (SIDE, SIDE + STRIP[1] + 2 * PAD)
SPOT = dict(left=(0, 0), right=(1, 0), floor=(0, 1), top=(1, 1))


def sheet(name, left, right, floor):
    G, N = SET[name], TILE
    x0, x1, y0, y1 = G["table"]
    u, v = np.meshgrid((np.arange(N) + 0.5) / N - 0.5, (np.arange(N) + 0.5) / N)
    p = (np.stack([v - G["at"][0], u - G["at"][1]], -1) @ rot(G["turn"])[:2, :2]) / G["k"]
    under = ((p[..., 0] > x0) & (p[..., 0] < x1) & (p[..., 1] > y0) & (p[..., 1] < y1)).astype(np.float32)
    under = (1 - 0.50 * gaussian_filter(under, 26) - 0.16 * gaussian_filter(under, 70))[..., None]        # the table's shadow
    tiles = dict(left=left * wall_shade(N, True), right=right * wall_shade(N, False) * 0.93, floor=floor * corner_shade(N) * under, top=table_top(name))
    W, H = SHEET
    A = np.ones((H, W, 3), np.float32)
    edge = lambda im: np.pad(im, ((PAD, PAD), (PAD, PAD), (0, 0)), mode="edge")  # noqa: E731
    for k, (c, r) in SPOT.items():
        n = N + 2 * PAD
        A[r * n:(r + 1) * n, c * n:(c + 1) * n] = edge(tiles[k])
    A[SIDE:, :STRIP[0] + 2 * PAD] = edge(label(NAMES[name], *STRIP))
    return Image.fromarray((np.clip(A, 0, 1) * 255 + 0.5).astype(np.uint8))


def boxes(name, sheet):
    """Everything with flat faces, as [box, is it part of the table, faces]. A face is a colour, or a map from a point to the sheet."""
    (W, H), n, G = SHEET, TILE + 2 * PAD, SET[name]
    def on(tile, u, v):                                                       # u, v: rows that turn a point (x, y, z, 1) into 0..1
        c, r = SPOT[tile]
        o, s = np.array([c * n + PAD, r * n + PAD]), np.array([TILE, TILE])
        return np.array([(np.array(u) * s[0] + [0, 0, 0, o[0]]) / W, (np.array(v) * s[1] + [0, 0, 0, o[1]]) / H])
    white = {q: CREAM * m for q, m in ((0, 0.6), (1, 1.0), (2, 0.80), (3, 0.7), (4, 0.4), (5, 1.02))}
    word = np.array([(np.array([0, 1 / (1 + WALL), 0, 0.5 / (1 + WALL)]) * STRIP[0] + [0, 0, 0, PAD]) / W, (np.array([0, 0, -1 / BASE, 0]) * STRIP[1] + [0, 0, 0, SIDE + PAD]) / H])
    out = [([-WALL, -0.5, -BASE, 1, 0.5 + WALL, 0], 0, {**white, 5: on("floor", [0, 1, 0, 0.5], [1, 0, 0, 0]), 1: word}),
           ([-WALL, -0.5, 0, 0, 0.5 + WALL, 1], 0, {**white, 1: on("left", [0, 1, 0, 0.5], [0, 0, -1, 1])}),
           ([0, 0.5, 0, 1, 0.5 + WALL, 1], 0, {**white, 2: on("right", [1, 0, 0, 0], [0, 0, -1, 1])})]
    if "panel" in PLACES[name]:                                               # closes the kitchen counter where the cut goes through it
        c = PLACES[name]["panel"]
        out.append((list(c), 0, {**white, 2: on("left", [0.305 / c[3], 0, 0, 0.002], [0, 0, -0.435 / c[5], 0.998])}))
    X0, X1, Y0, Y1 = (v * G["k"] for v in G["table"])
    wood = np.asarray(sheet)[n + PAD:n + PAD + TILE, n + PAD:n + PAD + TILE].reshape(-1, 3).mean(0) / 255
    side = {q: wood * m for q, m in ((0, 0.55), (1, 0.80), (2, 0.62), (3, 0.5), (4, 0.25))}
    out.append(([X0, Y0, -0.026, X1, Y1, 0], 1, {**side, 5: on("top", [0, 1 / (Y1 - Y0), 0, -Y0 / (Y1 - Y0)], [1 / (X1 - X0), 0, 0, -X0 / (X1 - X0)])}))
    dark = {q: np.array([0.16, 0.17, 0.18]) * m for q, m in ((0, 0.7), (1, 1.1), (2, 0.8), (3, 0.7), (4, 0.5), (5, 1))}
    for x in (X0 + 0.02, X1 - 0.05):
        for y in (Y0 + 0.02, Y1 - 0.05):
            out.append(([x, y, -G["high"], x + 0.03, y + 0.03, -0.026], 1, dark))
    return out


def faces(name, B):
    """The same boxes for the web page: per face four corners, four places on the sheet and a colour, all as whole numbers."""
    G, out = SET[name], []
    T, c = rot(G["turn"]), np.array([*G["at"], G["high"]])
    for box, table, F in B:
        for f, v in F.items():
            if f == 4:                                                        # nobody looks at it from below
                continue
            a, (i, j) = f // 2, [(1, 2), (2, 0), (0, 1)][f // 2]
            P = np.zeros((4, 3))
            P[:, a] = box[a + 3 * (f % 2)]
            for k, (s, t) in enumerate(((0, 0), (1, 0), (1, 1), (0, 1))):
                P[k, i], P[k, j] = box[i + 3 * s], box[j + 3 * t]
            if f % 2 == 0:
                P = P[::-1]                                                   # corners run counter-clockwise, seen from outside
            uv = P @ v[:, :3].T + v[:, 3] if np.ndim(v) == 2 else np.tile([1 - 24 / SHEET[0], 1 - 72 / SHEET[1]], (4, 1))
            rgb = (np.clip(v if np.ndim(v) == 1 else np.ones(3), 0, 1) * 255 + 0.5).astype(int)
            if table:
                P = P @ T.T + c
            out += [int(round(x * 1e4)) for x in np.concatenate([P.ravel(), uv.ravel()])] + [int(rgb[0] << 16 | rgb[1] << 8 | rgb[2])]
    return out


def build():
    os.makedirs(os.path.join(WEB, "cubes"), exist_ok=True)
    flat, out = load_sog(APARTMENT), []
    for name in ORDER:
        p, G = PLACES[name], SET[name]
        left, right, floor, stuff = lab(p) if p.get("lab") else room(flat, p)
        im = sheet(name, left, right, floor)
        f = os.path.join(WEB, "cubes", name)
        im.save(f + ".webp", quality=84, method=6)
        if stuff is not None:
            io.save_spz(f + ".spz", stuff, bits=14)
        out.append(dict(name=name, label=NAMES[name], place=p["place"], stuff=stuff is not None, scale=G["k"], table=list(G["table"]), at=[*G["at"], G["high"]], turn=G["turn"],
                        faces=faces(name, boxes(name, im))))
        print(name, 0 if stuff is None else len(stuff["alpha"]), "splats", {e: os.path.getsize(f + e) // 1024 for e in (".webp", ".spz") if os.path.exists(f + e)}, "KB", flush=True)
    json.dump(dict(cubes=out), open(os.path.join(WEB, "cubes.json"), "w"), separators=(",", ":"))


# ---------------------------------------------------------------- the film
@njit(parallel=True, fastmath=True, cache=True)
def paint(D, E, hull, box, own, uv, tex, flat, shade, out, depth):
    """Boxes with pictures on them. D: ray per pixel. E: frames (two rows of axes, then the camera's position).

    hull: one box round every cube, to skip pixels early. own: cube of each box. uv: per face a 2x4 map from the hit point to
    the cube's sheet, all zero for a plain colour. shade: a soft shadow map for every table top.
    """
    H, W = out.shape[:2]
    th, tw = tex.shape[1:3]
    m = shade.shape[1]
    for y in prange(H):
        inside = np.zeros(len(hull), np.uint8)
        for x in range(W):
            best, bb, bf = 1e9, -1, -1
            for c in range(len(hull)):
                inside[c] = _enter(D[y, x], E[int(hull[c, 6])], hull[c])[0] < 1e8
            for b in range(len(box)):
                if not inside[own[b]]:
                    continue
                t, f = _enter(D[y, x], E[int(box[b, 6])], box[b])
                if t < best:
                    best, bb, bf = t, b, f
            depth[y, x] = best
            if bb < 0:
                continue
            R, B, M, col = E[int(box[bb, 6])], box[bb], uv[bb, bf], flat[bb, bf]
            p0 = R[2, 0] + (R[0, 0] * D[y, x, 0] + R[0, 1] * D[y, x, 1]) * best
            p1 = R[2, 1] + (R[1, 0] * D[y, x, 0] + R[1, 1] * D[y, x, 1]) * best
            p2 = R[2, 2] + D[y, x, 2] * best
            if M[0, 3] > 0:
                b_ = (M[0, 0] * p0 + M[0, 1] * p1 + M[0, 2] * p2 + M[0, 3]) * tw - 0.5
                a = (M[1, 0] * p0 + M[1, 1] * p1 + M[1, 2] * p2 + M[1, 3]) * th - 0.5
                i, j, k = int(a), int(b_), own[bb]
                s, r = a - i, b_ - j
                for c in range(3):
                    out[y, x, c] = (tex[k, i, j, c] * (1 - r) + tex[k, i, j + 1, c] * r) * (1 - s) + (tex[k, i + 1, j, c] * (1 - r) + tex[k, i + 1, j + 1, c] * r) * s
            else:
                for c in range(3):
                    out[y, x, c] = col[c]
            if bf == 5 and B[7] > 0:
                a = min(max((p0 - B[0]) / (B[3] - B[0]) * m - 0.5, 0.0), m - 1.001)
                b_ = min(max((p1 - B[1]) / (B[4] - B[1]) * m - 0.5, 0.0), m - 1.001)
                i, j, k = int(a), int(b_), own[bb]
                s, r = a - i, b_ - j
                g = (shade[k, i, j] * (1 - r) + shade[k, i, j + 1] * r) * (1 - s) + (shade[k, i + 1, j] * (1 - r) + shade[k, i + 1, j + 1] * r) * s
                for c in range(3):
                    out[y, x, c] *= g


@njit(fastmath=True, cache=True)
def _enter(d, R, b):
    t0, t1, f = 0.0, 1e9, -1
    for a in range(3):
        v = R[a, 0] * d[0] + R[a, 1] * d[1] if a < 2 else d[2]
        o = R[2, a]
        if abs(v) < 1e-9:
            if o < b[a] or o > b[a + 3]:
                return 1e9, -1
            continue
        p, q, g = (b[a] - o) / v, (b[a + 3] - o) / v, 2 * a
        if p > q:
            p, q, g = q, p, 2 * a + 1
        if p > t0:
            t0, f = p, g
        if q < t1:
            t1 = q
    return (t0, f) if t0 < t1 and f >= 0 else (1e9, -1)


# size of the picture, field of view, the middle of the picture (x, y, z), distance of the camera
VIEWS = dict(wide=((1600, 640), 33.0, (0.05, 0.355, 0.11), 12.4), tall=((780, 920), 8.5, (0.0, 0.354, 0.10), 12.4), readme=((1200, 366), 33.0, (0.05, 0.355, 0.36), 12.4),
             row=((1800, 484), 32.0, (0.05, 0.355, 0.39), 12.4), cluster=((900, 1244), 10.2, (0.0, 0.354, 0.323), 18.0))


class Cubes:
    PITCH, BACK = 1.33, 0.62

    def __init__(self, view="wide"):
        import lineup
        self.size, self.fov, self.mid, self.far = VIEWS[view]
        self.view, self.tall = view, view == "tall"
        who = {name: (sim, q) for name, _, sim, q in lineup.load()}
        self.sims, self.Q = [who[n][0] for n in ORDER], [who[n][1] for n in ORDER]
        self.loop = max(len(q) for q in self.Q)
        self.pitch = 1.52 if self.tall else self.PITCH
        if view == "cluster":
            self.at = [np.array([0.0, y * 0.765, z * 1.49]) for y, z in ((-1, -1), (-1, 1), (0, 0), (1, 1), (1, -1))]
        else:                                                                 # a zigzag row, or a straight one that goes round for ever
            self.at = [np.array([0.0 if self.tall or i % 2 == 0 else -self.BACK, (i - 2) * self.pitch, 0.0]) for i in range(5)]
        self.turn, tex, B = rot(45), [], []
        self.props, self.shift, self.fit, self.seat = [], [np.zeros(3)] * 5, [], []
        for i, n in enumerate(ORDER):
            G, im = SET[n], Image.open(os.path.join(WEB, "cubes", n + ".webp")).convert("RGB")
            tex.append(np.asarray(im).astype(np.float32) / 255)
            B += [(i, 2 * i + t, t, b, f) for b, t, f in boxes(n, im)]
            self.seat.append((self.turn @ np.array([*G["at"], G["high"]]), self.turn @ rot(G["turn"])))
            self.fit.append(tuple(v * G["k"] for v in G["table"]))
            path = os.path.join(WEB, "cubes", n + ".spz")
            q = move(io.load_spz(path), self.turn) if os.path.exists(path) and PLACES[n].get("lab") is None else None
            self.props.append(None if q is None else (q["xyz"], render.covariances(q["quat"], q["scale"]), q["rgb"], q["alpha"]))
        self.tex = np.stack(tex)
        self.box = np.array([[*b, fr, t] for _, fr, t, b, _ in B], float)
        self.own = np.array([i for i, *_ in B])
        self.hull = np.array([[-WALL, -0.5, -BASE, 1, 0.5 + WALL, 1, 2 * i] for i in range(5)], float)
        self.uv, self.flat = np.zeros((len(B), 6, 2, 4)), np.ones((len(B), 6, 3))
        for b, (*_, F) in enumerate(B):
            for f, v in F.items():
                (self.uv if np.ndim(v) == 2 else self.flat)[b, f] = v

    def robot(self, i, frame):
        """Splats of robot i and its things, and the soft shadow under them."""
        import mujoco
        s, q, k = self.sims[i], self.Q[i], SET[ORDER[i]]["k"]
        s.data.qpos[:] = q[int(round(np.clip(frame, 0, len(q) - 1)))]
        mujoco.mj_kinematics(s.model, s.data)
        x, c = s._moved()
        o, R = self.seat[i]
        M = np.empty((len(c), 3, 3), np.float32)
        for j, (a, b) in enumerate(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
            M[:, a, b] = M[:, b, a] = c[:, j]
        A = (k * R).astype(np.float32)
        M = A @ M @ A.T
        return (x @ A.T + (o + self.at[i] + self.shift[i]).astype(np.float32)), M[:, [0, 0, 0, 1, 1, 2], [0, 1, 2, 1, 2, 2]], self.shadow(x * k, s.splats["alpha"], self.fit[i])

    @staticmethod
    def shadow(x, alpha, fit, n=160):
        """Soft shadows on the table: sharp and dark where something touches, wide and faint further up."""
        X0, X1, Y0, Y1 = fit
        out = np.ones((n, n), np.float32)
        sx, sy = n / (X1 - X0), n / (Y1 - Y0)
        for lo, hi, blur, dark in ((0, 0.03, 0.008, 0.50), (0.03, 0.12, 0.024, 0.38), (0.12, 0.35, 0.055, 0.28), (0.35, 1.2, 0.11, 0.18)):
            m = (x[:, 2] >= lo) & (x[:, 2] < hi) & (alpha > 0.3)
            i, j = ((x[m, 0] - 0.16 * x[m, 2] - X0) * sx).astype(int), ((x[m, 1] - Y0) * sy).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < n) & (j < n)
            occ = np.zeros((n, n), np.float32)
            occ[i[ok], j[ok]] = 1
            out *= 1 - dark * gaussian_filter(occ, (blur * sx, blur * sy), truncate=3)
        return out

    def camera(self, eye, at, fov):
        z = np.subtract(at, eye).astype(float)
        z /= np.linalg.norm(z)
        x = np.cross(z, [0, 0, 1.0])
        x /= np.linalg.norm(x)
        V = np.eye(4)
        V[:3, :3] = np.stack([x, np.cross(z, x), z])
        V[:3, 3] = -V[:3, :3] @ np.asarray(eye, float)
        W, H = self.size
        f = W / 2 / np.tan(np.radians(fov) / 2)
        return V, (f, f, W / 2, H / 2)

    def draw(self, eye, at, fov, frames, seen=range(5), back=("#04121a", "#17414a"), ss=2):
        """frames: how far every robot is in its recorded motion. seen: the cubes that are in the picture."""
        import cv2
        W, H = self.size
        V, K = self.camera(eye, at, fov)
        parts, shade = [], np.ones((5, 160, 160), np.float32)
        for i in seen:
            x, c, shade[i] = self.robot(i, frames[i])
            parts.append((x, c, self.sims[i].splats["rgb"], self.sims[i].splats["alpha"]))
            if self.props[i]:
                parts.append((self.props[i][0] + (self.at[i] + self.shift[i]).astype(np.float32), *self.props[i][1:]))
        E = np.zeros((10, 3, 3))
        for i in range(5):
            o = self.at[i] + self.shift[i]
            for j, (p, R) in enumerate(((o, self.turn), (o + self.seat[i][0], self.seat[i][1]))):
                E[2 * i + j, :2] = R.T[:2]
                E[2 * i + j, 2] = R.T @ (np.asarray(eye, float) - p)
        w, h = W * ss, H * ss
        v, x = np.mgrid[:h, :w].astype(np.float32)
        D = np.stack([((x + 0.5) / ss - K[2]) / K[0], ((v + 0.5) / ss - K[3]) / K[1], np.ones_like(x)], -1).astype(np.float64) @ V[:3, :3]
        a, b = (np.array([int(c[i:i + 2], 16) for i in (1, 3, 5)], np.float32) / 255 for c in back)
        g = np.exp(-(((x - w / 2) / (0.62 * max(w, h))) ** 2 + ((v - 0.46 * h) / (0.7 * h)) ** 2))[..., None]
        out, depth = (a * (1 - g) + b * g).astype(np.float32), np.empty((h, w))
        paint(D, E, self.hull, self.box, self.own, self.uv, self.tex, self.flat, shade, out, depth)
        out = cv2.resize(out, (W, H), interpolation=cv2.INTER_AREA)
        z = depth[ss // 2::ss, ss // 2::ss]
        zmax = np.where(z < 1e8, z + 0.004, np.inf).astype(np.float32)
        X, C, rgb, al = (np.concatenate([p[j] for p in parts]) for j in range(4))
        im, T, _, _ = render.rasterize(X, C, rgb, al, np.zeros(len(X), np.int32), V, K, self.size, zmax)
        return (np.clip(im + T[..., None] * out, 0, 1) * 255 + 0.5).astype(np.uint8)

    def at_time(self, t):
        """The picture at t = 0..1 through the loop."""
        return self.one_by_one(t) if self.tall else self.together(t)

    def look(self, a=0.0, y=0.0, e=0.42):
        """The camera: a turns it to the side, y carries it along the row."""
        c, r = np.array(self.mid) + [0, y, 0], self.far
        return dict(eye=(c[0] + r * np.cos(a) * np.cos(e), c[1] + r * np.sin(a) * np.cos(e), c[2] + r * np.sin(e)), at=c, fov=self.fov)

    def together(self, t):
        v = 1 - abs(2 * t - 1)                                                # there and back again
        f = [v * (self.loop + 10) - 5 + (len(q) - self.loop) / 2 for q in self.Q]
        return self.draw(**self.look(0.05 * np.sin(2 * np.pi * t) if self.view == "wide" else 0), frames=f)

    def outline(self, inset=1.4):
        """The edge of the cubes in the picture, a little inside, as percentages: polygon(...) for clip-path."""
        from shapely.geometry import MultiPoint, Polygon
        from shapely.ops import unary_union
        V, K = self.camera(**self.look())
        shapes = []
        for i in range(5):
            b = self.hull[i]
            P = np.array([[x, y, z] for x in (b[0], b[3]) for y in (b[1], b[4]) for z in (b[2], b[5])]) @ self.turn.T + self.at[i]
            q = P @ V[:3, :3].T + V[:3, 3]
            shapes.append(MultiPoint(np.stack([K[0] * q[:, 0] / q[:, 2] + K[2], K[1] * q[:, 1] / q[:, 2] + K[3]], 1)).convex_hull)
        # the ledge of the base sticks out no further than the walls, so the hull of a cube is its edge
        u = unary_union(shapes).buffer(-inset, join_style=2)
        rings = [np.array(g.exterior.coords)[:-1] for g in (u.geoms if u.geom_type == "MultiPolygon" else [u])]
        path = [p for r in rings for p in [*r, r[0]]] + [r[0] for r in rings[::-1][1:]]      # one line that visits every piece and goes back the same way
        W, H = self.size
        return "polygon(" + ",".join(f"{100 * x / W:.2f}% {100 * y / H:.2f}%" for x, y in path) + ")"

    HOLD = 0.56                                                               # part of its turn that the camera rests on a cube

    def one_by_one(self, t):
        s = (t * 5 + 2) % 5                                                   # starts at the middle one
        i, u = int(s), s % 1
        w = np.clip((u - self.HOLD) / (1 - self.HOLD), 0, 1)
        y = i + w ** 3 * (w * (6 * w - 15) + 10)
        a = -0.075 * np.cos(np.pi * (u / self.HOLD if u < self.HOLD else 1 + w))
        frames, seen = [], []
        for k, q in enumerate(self.Q):
            d = (y - k + 2.5) % 5 - 2.5                                       # cubes behind the camera line up again in front
            self.shift[k] = np.array([0, (y - d - k) * self.pitch, 0])
            if abs(d) < 1.45:
                seen.append(k)
            g = (s - k + 2.5) % 5 - 2.5                                       # a robot works from just before its turn to just after
            frames.append((g + 0.30) / 1.12 * (len(q) + 8) - 4)
        return self.draw(**self.look(a, (y - 2) * self.pitch), frames=frames, seen=seen)


def film(S, out):
    """An mp4 is a master in high quality, to be made smaller for the page. A webp is ready for the README."""
    webp = out.endswith(".webp")
    fps, (w, h) = 12 if webp else FPS, S.size
    n = (20 if S.tall else 12) * fps
    how = ["-c:v", "libwebp_anim", "-lossless", "0", "-q:v", "72", "-compression_level", "6", "-loop", "0"] if webp else [
        "-vf", "scale=out_color_matrix=bt709:out_range=tv", "-c:v", "libx264", "-preset", "veryfast", "-crf", "10", "-pix_fmt", "yuv420p", "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "iec61966-2-1"]
    ff = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", *how, out], stdin=subprocess.PIPE)
    for i in range(n):
        ff.stdin.write(S.at_time((i / n + (0 if S.view in ("wide", "tall") else 0.275)) % 1).tobytes())
        if i % fps == 0:
            print(i, "of", n, flush=True)
    ff.stdin.close()
    return ff.wait()


if __name__ == "__main__":
    what = sys.argv[1]
    if what == "build":
        build()
    else:
        S = Cubes(next((a for a in sys.argv[2:] if a in VIEWS), "wide"))
        if what == "outline":
            print(S.outline())
        elif what == "film":
            sys.exit(film(S, sys.argv[2]))
        else:
            Image.fromarray(S.at_time(float(sys.argv[-1]) if sys.argv[-1][0].isdigit() else 0.275)).save(sys.argv[2])

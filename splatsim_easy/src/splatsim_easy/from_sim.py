"""Turn a simulated robot (MuJoCo MJCF or URDF) into Gaussian splats, one label per link.

Because the splats are sampled from the simulator's own meshes, every label is exact.
"""
import numpy as np
from numba import njit

GOLDEN = np.pi * (3 - 5 ** 0.5)


def _hemisphere(n):
    k = np.arange(n) + 0.5
    z = k / n                       # cosine-ish weighting is done by the caller
    r = np.sqrt(1 - z * z)
    return np.stack([r * np.cos(GOLDEN * k), r * np.sin(GOLDEN * k), z], 1)


def _frame(n):
    """Rotation matrices whose z axis is n, and the matching w,x,y,z quaternions."""
    q = np.stack([1 + n[:, 2], -n[:, 1], n[:, 0], np.zeros(len(n))], 1)
    flip = q[:, 0] < 1e-6
    q[flip] = [0, 1, 0, 0]
    return q / np.linalg.norm(q, axis=1, keepdims=True)


def _geom_triangles(m, g):
    """Triangles of a visual geom in its body frame, with a colour per corner."""
    import mujoco
    R = np.empty(9)
    mujoco.mju_quat2Mat(R, m.geom_quat[g])
    R = R.reshape(3, 3)
    size, kind = m.geom_size[g], m.geom_type[g]
    uv = None
    if kind == mujoco.mjtGeom.mjGEOM_MESH:
        k = m.geom_dataid[g]
        V = m.mesh_vert[m.mesh_vertadr[k]:m.mesh_vertadr[k] + m.mesh_vertnum[k]]
        fa, fn = m.mesh_faceadr[k], m.mesh_facenum[k]
        F = m.mesh_face[fa:fa + fn]
        if m.mesh_texcoordadr[k] >= 0:
            uv = m.mesh_texcoord[m.mesh_texcoordadr[k]:][m.mesh_facetexcoord[fa:fa + fn]]
    else:
        V, F = _primitive(kind, size)
    tri = (V[F] @ R.T + m.geom_pos[g]).astype(float)
    mat = m.geom_matid[g]
    rgba = m.mat_rgba[mat] if mat >= 0 else m.geom_rgba[g]
    tex = m.mat_texid[mat, 1] if mat >= 0 else -1
    return tri, uv, rgba, tex


def _primitive(kind, size):
    import mujoco
    G = mujoco.mjtGeom
    if kind == G.mjGEOM_BOX:
        V = np.array([[x, y, z] for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)], float) * size
        F = np.array([[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1], [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]])
        return V, F
    if kind == G.mjGEOM_PLANE:
        return np.zeros((3, 3)), np.zeros((0, 3), int)
    nu, nv = 24, 13
    a = np.linspace(0, 2 * np.pi, nu, endpoint=False)
    if kind == G.mjGEOM_CYLINDER:
        prof = np.array([[0, -size[1]], [size[0], -size[1]], [size[0], size[1]], [0, size[1]]])
    else:
        t = np.linspace(-np.pi / 2, np.pi / 2, nv)
        r = size[0]
        h = size[1] if kind == G.mjGEOM_CAPSULE else 0
        prof = np.stack([r * np.cos(t), r * np.sin(t) + np.sign(np.sin(t)) * h], 1)
        if kind == G.mjGEOM_ELLIPSOID:
            prof = np.stack([np.cos(t), np.sin(t)], 1)
    V = np.array([[p[0] * np.cos(b), p[0] * np.sin(b), p[1]] for p in prof for b in a])
    if kind == G.mjGEOM_ELLIPSOID:
        V = V * size
    F = [[i * nu + j, i * nu + (j + 1) % nu, (i + 1) * nu + (j + 1) % nu] for i in range(len(prof) - 1) for j in range(nu)]
    F += [[i * nu + j, (i + 1) * nu + (j + 1) % nu, (i + 1) * nu + j] for i in range(len(prof) - 1) for j in range(nu)]
    return V, np.array(F)


@njit(cache=True)
def _thin(keys, dist, order):
    """Keep the point nearest the centre of each occupied cell. `order` sorts by key, then distance."""
    keep = np.zeros(len(keys), np.bool_)
    last = -1
    for i in order:
        if keys[i] != last:
            keep[i] = True
            last = keys[i]
    return keep


def visual_geoms(m):
    """The geoms a person would see: not collision-only shapes, not planes, not invisible."""
    collide = (m.geom_contype != 0) | (m.geom_conaffinity != 0)
    seen = (m.geom_group < 3) & (m.geom_type != 0)
    per_body_visual = {b for b, c, s in zip(m.geom_bodyid, collide, seen) if s and not c}
    return [g for g in range(m.ngeom) if seen[g] and (not collide[g] or m.geom_bodyid[g] not in per_body_visual)]


def splats_from_model(m, qpos=None, spacing=0.002, geoms=None, light=(0.25, 0.2, 0.95), rays=32, seed=0):
    """Sample every visible surface of a compiled MuJoCo model as thin Gaussians in body frames.

    spacing: distance between splats in metres. Shading and occlusion are baked at `qpos`.
    Returns a dict: xyz, quat, scale, rgb, alpha, body.
    """
    import mujoco
    rng = np.random.default_rng(seed)
    d = mujoco.MjData(m)
    if qpos is not None:
        d.qpos[:] = qpos
    elif m.nkey:
        d.qpos[:] = m.key_qpos[0]
    mujoco.mj_forward(m, d)
    geoms = visual_geoms(m) if geoms is None else geoms
    P, N, C, B = [], [], [], []
    for g in geoms:
        tri, uv, rgba, tex = _geom_triangles(m, g)
        if not len(tri):
            continue
        cr = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        area = np.linalg.norm(cr, axis=1) / 2
        ok = area > 1e-12
        tri, cr, area = tri[ok], cr[ok], area[ok]
        n = int(area.sum() / spacing ** 2 * 6) + 50
        f = np.searchsorted(np.cumsum(area) / area.sum(), rng.random(n)).clip(0, len(area) - 1)
        a, b = rng.random((2, n))
        s = np.sqrt(a)
        w = np.stack([1 - s, s * (1 - b), s * b], 1)
        P.append(np.einsum("ij,ijk->ik", w, tri[f]))
        N.append(cr[f] / (2 * area[f, None]))
        rgb = np.tile(rgba[:3], (n, 1)).astype(float)
        if tex >= 0 and uv is not None:
            t = np.einsum("ij,ijk->ik", w, uv[ok][f])
            H, W, ch, adr = m.tex_height[tex], m.tex_width[tex], m.tex_nchannel[tex], m.tex_adr[tex]
            img = m.tex_data[adr:adr + H * W * ch].reshape(H, W, ch)
            rgb *= img[((1 - t[:, 1]) % 1 * (H - 1)).astype(int), (t[:, 0] % 1 * (W - 1)).astype(int), :3] / 255
        C.append(rgb)
        B.append(np.full(n, m.geom_bodyid[g], np.int32))
    P, N, C, B = map(np.concatenate, (P, N, C, B))
    # one splat per cell, separately for surfaces facing different ways
    cell = np.floor(P / spacing).astype(np.int64)
    side = np.argmax(np.abs(N), 1) * 2 + (N[np.arange(len(N)), np.argmax(np.abs(N), 1)] > 0)
    cell -= cell.min(0)
    dim = cell.max(0) + 1
    key = (((B.astype(np.int64) * 6 + side) * dim[0] + cell[:, 0]) * dim[1] + cell[:, 1]) * dim[2] + cell[:, 2]
    off = np.linalg.norm(P / spacing % 1 - 0.5, axis=1)
    keep = _thin(key, off, np.lexsort((off, key)))
    P, N, C, B = P[keep], N[keep], C[keep], B[keep]
    # light it: how much of the sky each point sees, plus one soft main light
    Rb, tb = d.xmat.reshape(-1, 3, 3)[B], d.xpos[B]
    Pw, Nw = np.einsum("ijk,ik->ij", Rb, P) + tb, np.einsum("ijk,ik->ij", Rb, N)
    was = m.geom_group.copy()                      # only visible shapes block light: collision shapes often enclose them
    m.geom_group[:] = 5
    m.geom_group[geoms] = 0
    group = np.array([1, 0, 0, 0, 0, 0], np.uint8)
    dirs = _hemisphere(rays)
    q = _frame(Nw)
    from .render import quat_to_mat
    M = quat_to_mat(q)
    L = np.asarray(light, float)
    L = L / np.linalg.norm(L)
    sky = np.zeros(len(P)); seen = np.zeros(len(P)); lit = np.zeros(len(P))
    dist = np.empty(rays + 1); gid = np.empty(rays + 1, np.int32)
    for i in range(len(P)):
        v = dirs @ M[i].T
        mujoco.mj_multiRay(m, d, Pw[i] + Nw[i] * 5e-4, np.vstack([v, L]).ravel(), group, 0, -1, gid, dist, None, rays + 1, 10.0)
        free = (dist[:rays] < 0) | (dist[:rays] > 0.25)
        w = dirs[:, 2] * (0.35 + 0.65 * np.clip(v[:, 2] * 0.5 + 0.5, 0, 1))
        sky[i] = (w * free).sum() / dirs[:, 2].sum()
        seen[i] = free.mean()
        lit[i] = dist[rays] < 0
    m.geom_group[:] = was
    keep = seen > 0.04               # drop surfaces buried inside the robot
    shade = 0.12 + 0.78 * sky + 0.42 * lit * np.clip(Nw @ L, 0, 1)
    rgb = np.clip(C * shade[:, None] + 0.035 * sky[:, None], 0, 1)
    sc = np.tile([0.62 * spacing, 0.62 * spacing, 0.12 * spacing], (len(P), 1))
    up = np.where(N[:, 2:] < 0, -N, N)   # a disc looks the same from both sides; this keeps the quaternion well away from w = 0
    out = dict(xyz=P, quat=_frame(up), scale=sc, rgb=rgb, alpha=np.full(len(P), 0.96), body=B)
    return {k: v[keep].astype(np.int32 if k == "body" else np.float32) for k, v in out.items()}

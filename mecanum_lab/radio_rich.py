"""A richer radio for research runs (`wifi.propagation: "rich"`): what the straight-line budget of wifi.py
leaves out, so a robot that *learns* the straight-line model is not tested against that same model.

wifi.py computes one path: the straight line AP -> robot, attenuated by the length it runs inside each wall.
A predictor that fits exactly that model to readings of exactly that model will look better than it is in
any real building (the "inverse crime"). This module adds four effects the predictor does not model, each a
standard textbook approximation:

* **diffraction** around wall corners: the path AP -> corner -> robot with the knife-edge loss J(v) of
  ITU-R P.526 (v from the bending angle and the two leg lengths); the strongest corner path counts;
* **reflection**, first order, image method: a mirror source behind every wall face of at least `min_face` m
  the robot and the AP both see from the front, with a reflection loss per material (`reflection_db`);
* **correlated shadowing**: a Gaussian random field per transmitter, `shadow_sigma_db` (4 dB) with a
  correlation length `shadow_corr_m` (3 m) — the slow, place-bound variation furniture and clutter cause;
* **fast fading** of every reading: Rician with K = `fading_k_db` (6 dB), drawn by wifi.py from the
  simulation's noise stream.

The paths are added as powers (incoherent: no phase, the average over a few wavelengths). Every leg is still
attenuated by the walls it crosses, with the same rectangles, materials and slab test as wifi.py. The field of
an access point is computed once on a grid (`grid`, 0.25 m) and cached on disk; `levels(points)` computes it
directly at arbitrary points, for transmitters that are not access points (relays).

numpy only, and only imported when `propagation` is "rich": the default simulator stays stdlib-only.
"""
import hashlib
import json
import math
import os

import numpy as np

# Reflection loss in dB at a wall face, 2.4 GHz, oblique incidence: rough values (|Gamma| of concrete and
# brick about 0.4-0.5, plasterboard and wood about 0.3, metal close to 1; ITU-R P.2040 permittivities).
REFLECTION_DB = {"": 6.0, "concrete": 6.0, "brick": 7.0, "wood": 10.0, "drywall": 10.0, "glass": 7.0,
                 "metal": 1.0, "rack": 8.0}
DEFAULTS = {"grid": 0.25, "diffraction": True, "reflection": True, "shadow_sigma_db": 4.0, "shadow_corr_m": 3.0,
            "fading_k_db": 6.0, "frequency_ghz": 2.4, "seed": 1, "min_face": 0.75, "reflection_db": {},
            "cache": True}
EPS = 0.02                    # m: corners and reflection points sit this far in front of the wall


def options(cfg):
    out = dict(DEFAULTS, **(cfg or {}))
    out["reflection_db"] = dict(REFLECTION_DB, **{str(k): float(v) for k, v in (out["reflection_db"] or {}).items()})
    return out


def knife_edge_db(v):
    """J(v) of ITU-R P.526 (single knife edge), 0 for v <= -0.78."""
    v = np.asarray(v, float)
    j = 6.9 + 20.0 * np.log10(np.sqrt((v - 0.1) ** 2 + 1.0) + v - 0.1)
    return np.where(v > -0.78, j, 0.0)


class Walls:
    """The rectangles of a world as arrays, with the slab test of wifi._chord vectorised over many segments."""

    def __init__(self, walls, db_per_m):
        self.rects = list(walls or [])
        r = self.rects
        self.x0 = np.array([w.x0 for w in r], float)
        self.y0 = np.array([w.y0 for w in r], float)
        self.x1 = np.array([w.x1 for w in r], float)
        self.y1 = np.array([w.y1 for w in r], float)
        self.alpha = np.array([db_per_m.get(getattr(w, "material", ""), db_per_m[""]) for w in r], float)
        self.material = [getattr(w, "material", "") for w in r]

    def inside(self, x, y):
        x, y = np.asarray(x, float)[..., None], np.asarray(y, float)[..., None]
        return np.any((x > self.x0) & (x < self.x1) & (y > self.y0) & (y < self.y1), axis=-1)

    def loss(self, ax, ay, bx, by):
        """dB of the straight segments a -> b (broadcast arrays): length inside each wall times its dB/m."""
        ax, ay, bx, by = np.broadcast_arrays(*(np.asarray(v, float) for v in (ax, ay, bx, by)))
        if not self.rects:
            return np.zeros(ax.shape)
        dx, dy = (bx - ax)[..., None], (by - ay)[..., None]
        lo, hi = np.zeros(dx.shape[:-1] + (len(self.rects),)), np.ones(dx.shape[:-1] + (len(self.rects),))
        for o, d, a, b in ((ax[..., None], dx, self.x0, self.x1), (ay[..., None], dy, self.y0, self.y1)):
            flat = np.abs(d) < 1e-12
            with np.errstate(divide="ignore", invalid="ignore"):
                t1, t2 = (a - o) / d, (b - o) / d
            t_lo = np.where(flat, np.where((o >= a) & (o <= b), -np.inf, np.inf), np.minimum(t1, t2))
            t_hi = np.where(flat, np.where((o >= a) & (o <= b), np.inf, -np.inf), np.maximum(t1, t2))
            lo, hi = np.maximum(lo, t_lo), np.minimum(hi, t_hi)
        frac = np.clip(hi - lo, 0.0, None)
        length = frac * np.hypot(dx, dy)
        return (length * self.alpha).sum(axis=-1)

    def corners(self):
        """Wall corners a wave can bend around: the corner points whose outward diagonal neighbour is free."""
        out = []
        for w in self.rects:
            for cx, cy, sx, sy in ((w.x0, w.y0, -1, -1), (w.x1, w.y0, 1, -1), (w.x0, w.y1, -1, 1), (w.x1, w.y1, 1, 1)):
                px, py = cx + sx * EPS, cy + sy * EPS
                if not self.inside(px, py) and not self.inside(cx + sx * 0.2, cy + sy * 0.2):
                    out.append((px, py))
        return np.array(out, float).reshape(-1, 2)

    def faces(self, min_face):
        """Reflecting faces: (axis, coordinate of the face line, lo, hi, outward sign, material), axis 0 = the face
        is a vertical line x = const. Kept if long enough and free in front of its middle."""
        out = []
        for w in self.rects:
            for axis, c, lo, hi, sign in ((0, w.x0, w.y0, w.y1, -1), (0, w.x1, w.y0, w.y1, 1),
                                          (1, w.y0, w.x0, w.x1, -1), (1, w.y1, w.x0, w.x1, 1)):
                if hi - lo < min_face:
                    continue
                mid = 0.5 * (lo + hi)
                px, py = (c + sign * 0.1, mid) if axis == 0 else (mid, c + sign * 0.1)
                if not self.inside(px, py):
                    out.append((axis, c, lo, hi, sign, getattr(w, "material", "")))
        return out


def level(tx_dbm, n, d0, length):
    return tx_dbm - 10.0 * n * np.log10(np.maximum(length, d0) / d0)


def field(walls: Walls, src, pts, tx_dbm, n, d0, opt):
    """dBm at the points `pts` (N, 2) from a transmitter at `src`, without shadowing and fading."""
    pts = np.atleast_2d(np.asarray(pts, float))
    sx, sy = float(src[0]), float(src[1])
    px, py = pts[:, 0], pts[:, 1]
    lam = 0.299792458 / float(opt["frequency_ghz"])
    direct = level(tx_dbm, n, d0, np.hypot(px - sx, py - sy)) - walls.loss(sx, sy, px, py)
    power = 10.0 ** (direct / 10.0)
    if opt["diffraction"]:
        best = np.full(px.size, -np.inf)
        for cx, cy in walls.corners():
            d1 = math.hypot(cx - sx, cy - sy)
            if d1 < 1e-6:
                continue
            leg1 = float(walls.loss(sx, sy, cx, cy))
            d2 = np.maximum(np.hypot(px - cx, py - cy), 1e-6)
            u1 = np.array([(cx - sx) / d1, (cy - sy) / d1])
            cos = ((px - cx) * u1[0] + (py - cy) * u1[1]) / d2
            theta = np.arccos(np.clip(cos, -1.0, 1.0))               # bending angle at the corner
            v = theta * np.sqrt(2.0 * d1 * d2 / (lam * (d1 + d2)))
            lvl = level(tx_dbm, n, d0, d1 + d2) - knife_edge_db(v) - leg1 - walls.loss(cx, cy, px, py)
            best = np.maximum(best, lvl)
        power += 10.0 ** (best / 10.0)
    if opt["reflection"]:
        for axis, c, lo, hi, sign, mat in walls.faces(opt["min_face"]):
            s_n, s_t = (sx, sy) if axis == 0 else (sy, sx)
            p_n, p_t = (px, py) if axis == 0 else (py, px)
            if (s_n - c) * sign <= 0:                                # the source is behind the face
                continue
            front = (p_n - c) * sign > 0
            img_n = 2 * c - s_n
            with np.errstate(divide="ignore", invalid="ignore"):      # points behind the face: not used
                t = (c - img_n) / (p_n - img_n)
                q_t = s_t + t * (p_t - s_t)                          # where the image ray meets the face line
                ok = front & (q_t >= lo) & (q_t <= hi)
            if not ok.any():
                continue
            q_n = c + sign * EPS
            qx, qy = (q_n, q_t) if axis == 0 else (q_t, q_n)
            path = np.hypot(p_n - img_n, p_t - s_t)
            lvl = (level(tx_dbm, n, d0, path) - opt["reflection_db"].get(mat, opt["reflection_db"][""])
                   - walls.loss(sx, sy, qx, qy) - walls.loss(qx, qy, px, py))
            power += np.where(ok, 10.0 ** (lvl / 10.0), 0.0)
    return 10.0 * np.log10(np.maximum(power, 1e-30))


def _smooth(a, sigma_cells):
    """Separable Gaussian filter (numpy only), edges reflected."""
    if sigma_cells <= 0:
        return a
    r = max(1, int(3 * sigma_cells))
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma_cells) ** 2)
    k /= k.sum()
    for axis in (0, 1):
        pad = [(0, 0), (0, 0)]
        pad[axis] = (r, r)
        b = np.pad(a, pad, mode="reflect")
        a = np.apply_along_axis(lambda m: np.convolve(m, k, mode="valid"), axis, b)
    return a


class Grid:
    """Values on a regular grid over the world, bilinear in between."""

    def __init__(self, values, step, ox=0.0, oy=0.0):
        self.v, self.step, self.ox, self.oy = values, float(step), float(ox), float(oy)

    def at(self, x, y):
        h, w = self.v.shape
        fx = np.clip((np.asarray(x, float) - self.ox) / self.step - 0.5, 0, w - 1.000001)
        fy = np.clip((np.asarray(y, float) - self.oy) / self.step - 0.5, 0, h - 1.000001)
        c, r = np.floor(fx).astype(int), np.floor(fy).astype(int)
        tx, ty = fx - c, fy - r
        c1, r1 = np.minimum(c + 1, w - 1), np.minimum(r + 1, h - 1)
        v = self.v
        return ((1 - tx) * (1 - ty) * v[r, c] + tx * (1 - ty) * v[r, c1] + (1 - tx) * ty * v[r1, c]
                + tx * ty * v[r1, c1])


def shadow_grid(size, src, opt):
    """The correlated shadowing of one transmitter: zero mean, `shadow_sigma_db`, seeded by seed and position."""
    step = float(opt["grid"])
    w, h = max(2, int(math.ceil(size[0] / step))), max(2, int(math.ceil(size[1] / step)))
    if opt["shadow_sigma_db"] <= 0:
        return Grid(np.zeros((h, w)), step)
    key = f"{opt['seed']}:{round(float(src[0]), 2)}:{round(float(src[1]), 2)}".encode()
    rng = np.random.default_rng(int.from_bytes(hashlib.sha256(key).digest()[:8], "little"))
    a = _smooth(rng.standard_normal((h, w)), opt["shadow_corr_m"] / step / math.sqrt(2.0))
    a = (a - a.mean()) / max(a.std(), 1e-9) * opt["shadow_sigma_db"]
    return Grid(a, step)


def fading_db(noise, k_db):
    """One Rician draw in dB (mean power 1) from the simulation's noise stream."""
    k = 10.0 ** (k_db / 10.0)
    los = math.sqrt(k / (k + 1.0))
    s = math.sqrt(1.0 / (2.0 * (k + 1.0)))
    re, im = los + noise.gauss(s), noise.gauss(s)
    return 10.0 * math.log10(max(re * re + im * im, 1e-12))


class RichRadio:
    """The field of one transmitter: on a cached grid for the simulation, directly for arbitrary points."""

    def __init__(self, world, src, tx_dbm, n, d0, db_per_m, cfg=None):
        self.opt = options(cfg)
        self.world, self.src = world, (float(src[0]), float(src[1]))
        self.tx, self.n, self.d0 = float(tx_dbm), float(n), float(d0)
        self.walls = Walls(world.walls, db_per_m)
        self.shadow = shadow_grid(world.size, self.src, self.opt)
        self._grid = None

    def _key(self):
        walls = [(w.x0, w.y0, w.x1, w.y1, getattr(w, "material", "")) for w in self.walls.rects]
        opt = {k: v for k, v in self.opt.items() if k not in ("fading_k_db", "cache")}
        blob = json.dumps([walls, self.src, self.tx, self.n, self.d0, list(self.walls.alpha), opt, self.world.size],
                          sort_keys=True, default=str)
        return hashlib.sha256(blob.encode()).hexdigest()[:20]

    def grid(self):
        """The field (with shadowing) on the grid; computed once, cached under ~/.cache/mecanum_lab."""
        if self._grid is not None:
            return self._grid
        step = float(self.opt["grid"])
        path = os.path.join(os.path.expanduser("~"), ".cache", "mecanum_lab", f"rich_{self._key()}.npz")
        if self.opt["cache"] and os.path.exists(path):
            values = np.load(path)["v"]
        else:
            w = max(2, int(math.ceil(self.world.size[0] / step)))
            h = max(2, int(math.ceil(self.world.size[1] / step)))
            gx, gy = np.meshgrid((np.arange(w) + 0.5) * step, (np.arange(h) + 0.5) * step)
            pts = np.column_stack([gx.ravel(), gy.ravel()])
            values = np.concatenate([field(self.walls, self.src, pts[i:i + 4000], self.tx, self.n, self.d0, self.opt)
                                     for i in range(0, len(pts), 4000)]).reshape(h, w)
            if self.opt["cache"]:
                os.makedirs(os.path.dirname(path), exist_ok=True)
                np.savez_compressed(path, v=values)
        self._grid = Grid(values + self.shadow.v[:values.shape[0], :values.shape[1]], step)
        return self._grid

    def level(self, x, y):
        """dBm at one point (grid, with shadowing, without fading) — what the simulation reads."""
        return float(self.grid().at(x, y))

    def levels(self, pts):
        """dBm at many points, computed directly (with shadowing) — for transmitters off the grid (relays)."""
        pts = np.atleast_2d(np.asarray(pts, float))
        out = [field(self.walls, self.src, pts[i:i + 4000], self.tx, self.n, self.d0, self.opt)
               for i in range(0, len(pts), 4000)]
        return np.concatenate(out) + self.shadow.at(pts[:, 0], pts[:, 1])

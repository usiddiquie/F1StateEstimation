"""Offline track pipeline.

OSM circuit relation (layout) + lidar terrain model (elevation) -> public/tracks/<id>.json

Usage:  uv run --project track-builder python track-builder/build_track.py spa

Coordinate frame of the output: local ENU in metres, origin at the OSM start node.
  x = east, y = north, z = height above sea level (not shifted, so values match maps).
Everything is resampled to a uniform arc-length step so the browser can index by s.
"""

from __future__ import annotations

import argparse
import json
import math
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
import requests
from scipy import sparse
from scipy.interpolate import splev, splprep
from scipy.ndimage import gaussian_filter1d
from scipy.optimize import minimize
from scipy.spatial import cKDTree

ROOT = Path(__file__).resolve().parent
CACHE = ROOT / "cache"
OUT_DIR = ROOT.parent / "public" / "tracks"
HEADERS = {"User-Agent": "SensorDataFusion-track-builder/0.1"}
EARTH_R = 6_378_137.0

TRACKS = {
    "spa": dict(
        name="Circuit de Spa-Francorchamps",
        osm_relation=284560,
        dem="wallonia",
        width=12.0,  # OSM has no widths; Spa is roughly 10-16 m. Constant for now.
    ),
}

DS = 2.0  # output arc-length step [m]
DEM_STEP_CENTER = 5.0  # elevation sample spacing along the centerline [m]
DEM_STEP_LATERAL = 10.0  # spacing of left/right samples used for camber [m]
DEM_LATERAL_OFFSET = 4.0  # how far left/right of centre to sample for camber [m]
TERRAIN_STEP = 40.0  # spacing of the surrounding terrain grid [m]
TERRAIN_MARGIN = 700.0  # terrain extends this far beyond the track bounding box [m]
CAR_MARGIN = 1.6  # racing line keeps this far from the edge (half car width + safety) [m]


# --------------------------------------------------------------------------- http


def get_json(url: str, *, params=None, data=None, tries: int = 6) -> dict:
    for attempt in range(tries):
        try:
            if data is not None:
                r = requests.post(url, data=data, headers=HEADERS, timeout=90)
            else:
                r = requests.get(url, params=params, headers=HEADERS, timeout=30)
            if r.status_code == 200 and r.text.lstrip().startswith("{"):
                return r.json()
            reason = f"HTTP {r.status_code}"
        except requests.RequestException as e:  # network hiccup, retry
            reason = str(e)
        wait = 2 + 4 * attempt
        print(f"  request failed ({reason}), retrying in {wait}s")
        time.sleep(wait)
    raise RuntimeError(f"giving up on {url}")


# ---------------------------------------------------------------------------- OSM


def fetch_relation(rel_id: int) -> dict:
    path = CACHE / f"osm_rel_{rel_id}.json"
    if path.exists():
        return json.loads(path.read_text())
    print(f"fetching OSM relation {rel_id}")
    q = f"[out:json][timeout:60];rel({rel_id});out geom;"
    d = get_json("https://overpass-api.de/api/interpreter", data={"data": q})
    # member tags (names, oneway) are not included by `out geom`, fetch them separately
    q2 = f"[out:json][timeout:60];rel({rel_id});way(r);out tags;"
    tags = get_json("https://overpass-api.de/api/interpreter", data={"data": q2})
    d["way_tags"] = {str(e["id"]): e.get("tags", {}) for e in tags["elements"]}
    CACHE.mkdir(exist_ok=True)
    path.write_text(json.dumps(d))
    return d


def chain_loop(ways: list[dict], tol_m: float = 3.0) -> tuple[np.ndarray, int]:
    """Join unordered way polylines into one closed loop.

    Returns (points lat/lon, orientation vote). The vote is >0 when the chain order
    agrees with the direction of `oneway=yes` ways (i.e. the driving direction).
    """
    segs = [(np.array([[g["lat"], g["lon"]] for g in w["geometry"]]), w["oneway"]) for w in ways]
    chain, oneway = segs.pop(0)
    chain = list(chain)
    vote = 1 if oneway else 0

    def d(a, b):  # rough metres between two lat/lon points
        dy = (a[0] - b[0]) * 111_320
        dx = (a[1] - b[1]) * 111_320 * math.cos(math.radians(a[0]))
        return math.hypot(dx, dy)

    while segs:
        head, tail = chain[0], chain[-1]
        best = None  # (dist, index, mode)
        for i, (s, _) in enumerate(segs):
            for mode, dist in (
                ("append", d(tail, s[0])),
                ("append_rev", d(tail, s[-1])),
                ("prepend", d(head, s[-1])),
                ("prepend_rev", d(head, s[0])),
            ):
                if best is None or dist < best[0]:
                    best = (dist, i, mode)
        dist, i, mode = best
        if dist > tol_m:
            raise RuntimeError(f"gap of {dist:.1f} m while chaining ways; layout is not one loop")
        s, ow = segs.pop(i)
        agrees = mode in ("append", "prepend")
        if ow:
            vote += 1 if agrees else -1
        if mode == "append":
            chain += list(s[1:])
        elif mode == "append_rev":
            chain += list(s[::-1][1:])
        elif mode == "prepend":
            chain = list(s[:-1]) + chain
        else:
            chain = list(s[::-1][:-1]) + chain

    if d(chain[0], chain[-1]) > tol_m:
        raise RuntimeError("chained layout does not close")
    return np.array(chain[:-1]), vote


# ------------------------------------------------------------------------ geometry


class LocalFrame:
    """Equirectangular tangent plane. Error < 1e-4 over a few km, plenty for this."""

    def __init__(self, lat0: float, lon0: float):
        self.lat0, self.lon0 = lat0, lon0
        self.kx = EARTH_R * math.cos(math.radians(lat0)) * math.pi / 180
        self.ky = EARTH_R * math.pi / 180

    def to_xy(self, latlon: np.ndarray) -> np.ndarray:
        return np.c_[(latlon[:, 1] - self.lon0) * self.kx, (latlon[:, 0] - self.lat0) * self.ky]

    def to_latlon(self, xy: np.ndarray) -> np.ndarray:
        return np.c_[self.lat0 + xy[:, 1] / self.ky, self.lon0 + xy[:, 0] / self.kx]


def resample_closed(xy: np.ndarray, ds: float, smooth_sigma: float = 0.6):
    """Periodic smoothing spline through xy, resampled at uniform arc length.

    Returns points, unit tangents, signed curvature, arc length, step.
    """
    pts = np.vstack([xy, xy[:1]])
    tck, _ = splprep([pts[:, 0], pts[:, 1]], s=len(pts) * smooth_sigma**2, per=1)
    u_dense = np.linspace(0, 1, 20_000, endpoint=False)
    dx, dy = splev(u_dense, tck, der=1)
    seg = np.hypot(dx, dy) / len(u_dense)
    s_dense = np.concatenate([[0], np.cumsum(seg)])
    length = s_dense[-1]
    n = int(round(length / ds))
    ds = length / n
    s = np.arange(n) * ds
    u = np.interp(s, s_dense, np.append(u_dense, 1.0))
    x, y = splev(u, tck)
    dx, dy = splev(u, tck, der=1)
    ddx, ddy = splev(u, tck, der=2)
    kappa = (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)
    t = np.c_[dx, dy] / np.hypot(dx, dy)[:, None]
    return np.c_[x, y], t, kappa, s, ds


def periodic_interp(s_query: np.ndarray, s: np.ndarray, v: np.ndarray, length: float):
    return np.interp(s_query, np.append(s, length), np.append(v, v[0]), period=length)


def signed_area(xy: np.ndarray) -> float:
    x, y = xy[:, 0], xy[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


# ----------------------------------------------------------------------------- DEM


class WalloniaDEM:
    """Point samples from the Wallonia lidar terrain model (MNT 2021-2022, 50 cm).

    Uses the public ArcGIS `identify` endpoint, one point per request, cached on disk.
    """

    URL = "https://geoservices.wallonie.be/arcgis/rest/services/RELIEF/WALLONIE_MNT_2021_2022/MapServer/identify"

    def __init__(self):
        self.path = CACHE / "dem_wallonia.json"
        self.cache: dict[str, float] = json.loads(self.path.read_text()) if self.path.exists() else {}

    @staticmethod
    def key(lat: float, lon: float) -> str:
        return f"{lat:.6f},{lon:.6f}"  # ~10 cm grid, finer than the DEM

    def _one(self, latlon) -> float:
        lat, lon = latlon
        params = dict(
            geometry=f"{lon},{lat}",
            geometryType="esriGeometryPoint",
            sr=4326,
            layers="all",
            tolerance=0,
            mapExtent=f"{lon - 0.01},{lat - 0.01},{lon + 0.01},{lat + 0.01}",
            imageDisplay="400,400,96",
            returnGeometry="false",
            f="json",
        )
        res = get_json(self.URL, params=params)["results"]
        if not res:
            return float("nan")
        return float(res[0]["attributes"]["Stretch.Pixel Value"])

    def sample(self, latlon: np.ndarray) -> np.ndarray:
        keys = [self.key(a, b) for a, b in latlon]
        todo = sorted({k for k in keys if k not in self.cache})
        if todo:
            print(f"  sampling DEM at {len(todo)} new points (cached: {len(keys) - len(todo)})")
            pts = [tuple(map(float, k.split(","))) for k in todo]
            with ThreadPoolExecutor(max_workers=8) as pool:
                for i, (k, z) in enumerate(zip(todo, pool.map(self._one, pts))):
                    self.cache[k] = z
                    if (i + 1) % 200 == 0:
                        print(f"    {i + 1}/{len(todo)}")
                        self.path.write_text(json.dumps(self.cache))
            self.path.write_text(json.dumps(self.cache))
        return np.array([self.cache[k] for k in keys])


DEMS = {"wallonia": WalloniaDEM}


# --------------------------------------------------------------------- racing line


def min_curvature_offsets(p, normal, w_left, w_right, margin, iters: int = 3):
    """Classic minimum-curvature racing line as a bounded linear least-squares problem.

    The line is r_i = p_i + n_i * normal_i. On a uniform grid the discrete second
    difference r_{i-1} - 2 r_i + r_{i+1} ~ kappa * ds^2, so we minimise its squared
    norm over the lateral offsets n, subject to staying inside the track.
    Re-linearised a few times around the previous solution.
    """
    N = len(p)
    one = np.ones(N)
    D = sparse.diags([one, -2 * one, one], [-1, 0, 1], shape=(N, N), format="lil")
    D[0, N - 1] = 1
    D[N - 1, 0] = 1
    D = D.tocsr()
    lo, hi = -(w_right - margin), (w_left - margin)
    n = np.zeros(N)
    for _ in range(iters):
        base = p + n[:, None] * normal
        # r(n + dn) second difference = A dn + b
        A = sparse.vstack([D @ sparse.diags(normal[:, 0]), D @ sparse.diags(normal[:, 1])]).tocsr()
        b = np.concatenate([D @ base[:, 0], D @ base[:, 1]])
        At = A.T.tocsr()

        def f(dn):
            r = A @ dn + b
            return float(r @ r), 2 * (At @ r)

        res = minimize(f, np.zeros(N), jac=True, method="L-BFGS-B",
                       bounds=list(zip(lo - n, hi - n)), options=dict(maxiter=20000, maxfun=40000))
        n = np.clip(n + res.x, lo, hi)
    # the 4th-difference objective is ill-conditioned, so L-BFGS leaves high-frequency
    # ripple; a light low-pass removes it without changing the line's shape
    return np.clip(gaussian_filter1d(n, sigma=4, mode="wrap"), lo, hi)


# ---------------------------------------------------------------------------- main


def build(track_id: str):
    cfg = TRACKS[track_id]
    osm = fetch_relation(cfg["osm_relation"])
    rel, tags = osm["elements"][0], osm["way_tags"]

    start = next(m for m in rel["members"] if m["type"] == "node" and m["role"] == "start")
    ways = []
    for m in rel["members"]:
        if m["type"] != "way" or m["role"] not in ("",):  # skip pit_lane etc.
            continue
        t = tags.get(str(m["ref"]), {})
        ways.append(dict(geometry=m["geometry"], oneway=t.get("oneway") == "yes", name=t.get("name")))
    print(f"{len(ways)} track ways")

    latlon, vote = chain_loop(ways)
    frame = LocalFrame(start["lat"], start["lon"])
    xy = frame.to_xy(latlon)
    if vote < 0:
        xy = xy[::-1]
    elif vote == 0:  # no direction info: assume clockwise
        if signed_area(xy) > 0:
            xy = xy[::-1]
    # rotate so the loop starts at the start/finish node
    i0 = int(np.argmin(np.hypot(xy[:, 0], xy[:, 1])))
    xy = np.roll(xy, -i0, axis=0)

    p, t, kappa, s, ds = resample_closed(xy, DS)
    L = len(p) * ds
    normal = np.c_[-t[:, 1], t[:, 0]]  # left normal
    print(f"length {L:.0f} m, {len(p)} samples at {ds:.3f} m, "
          f"{'clockwise' if signed_area(p) < 0 else 'counter-clockwise'}")

    # ---- elevation and camber from the DEM
    dem = DEMS[cfg["dem"]]()
    sc = np.arange(0, L, DEM_STEP_CENTER)
    pc = np.c_[periodic_interp(sc, s, p[:, 0], L), periodic_interp(sc, s, p[:, 1], L)]
    zc = dem.sample(frame.to_latlon(pc))
    sl = np.arange(0, L, DEM_STEP_LATERAL)
    pl = np.c_[periodic_interp(sl, s, p[:, 0], L), periodic_interp(sl, s, p[:, 1], L)]
    nl = np.c_[periodic_interp(sl, s, normal[:, 0], L), periodic_interp(sl, s, normal[:, 1], L)]
    zl = dem.sample(frame.to_latlon(pl + DEM_LATERAL_OFFSET * nl))
    zr = dem.sample(frame.to_latlon(pl - DEM_LATERAL_OFFSET * nl))
    for name, arr in (("centre", zc), ("left", zl), ("right", zr)):
        bad = np.isnan(arr)
        if bad.any():
            print(f"  warning: {bad.sum()} {name} DEM samples missing, interpolating")
            idx = np.arange(len(arr))
            arr[bad] = np.interp(idx[bad], idx[~bad], arr[~bad], period=len(arr))

    z = gaussian_filter1d(periodic_interp(s, sc, zc, L), sigma=6.0 / ds, mode="wrap")
    bank_raw = np.arctan2(zl - zr, 2 * DEM_LATERAL_OFFSET)
    bank = gaussian_filter1d(periodic_interp(s, sl, bank_raw, L), sigma=25.0 / ds, mode="wrap")
    bank = np.clip(bank, -math.radians(10), math.radians(10))
    grade = np.gradient(np.concatenate([z[-2:], z, z[:2]]), ds)[2:-2]

    # ---- racing line
    w = cfg["width"] / 2
    w_left = np.full(len(p), w)
    w_right = np.full(len(p), w)
    n = min_curvature_offsets(p, normal, w_left, w_right, CAR_MARGIN)
    rl_xy = p + n[:, None] * normal
    # only resample: the line is already smooth, and a smoothing spline loose enough
    # to smooth further cuts tight corners, taking the line off the road at La Source
    rp, rt, rkappa, rs, rds = resample_closed(rl_xy, DS, smooth_sigma=0.02)
    # height of the racing line: nearest centre point's height plus camber across the offset
    _, near = cKDTree(p).query(rp)
    off = np.einsum("ij,ij->i", rp - p[near], normal[near])
    rz = z[near] + off * np.tan(bank[near])

    # ---- named corners (from OSM way names)
    corners = []
    for wy in ways:
        if not wy["name"]:
            continue
        g = wy["geometry"]
        mid = frame.to_xy(np.array([[g[len(g) // 2]["lat"], g[len(g) // 2]["lon"]]]))[0]
        i = int(np.argmin(np.hypot(*(p - mid).T)))
        corners.append(dict(name=wy["name"], s=round(float(s[i]), 1)))
    corners.sort(key=lambda c: c["s"])
    # several ways can share a name (e.g. split segments): keep the first
    seen, uniq = set(), []
    for c in corners:
        if c["name"] not in seen:
            seen.add(c["name"])
            uniq.append(c)

    # ---- surrounding terrain grid (coarse; the browser flattens it under the track)
    lo_xy = p.min(axis=0) - TERRAIN_MARGIN
    hi_xy = p.max(axis=0) + TERRAIN_MARGIN
    gx = np.arange(lo_xy[0], hi_xy[0] + TERRAIN_STEP, TERRAIN_STEP)
    gy = np.arange(lo_xy[1], hi_xy[1] + TERRAIN_STEP, TERRAIN_STEP)
    GX, GY = np.meshgrid(gx, gy)  # row = y, column = x
    print(f"terrain grid {len(gx)} x {len(gy)}")
    gz = dem.sample(frame.to_latlon(np.c_[GX.ravel(), GY.ravel()])).reshape(GX.shape)
    if np.isnan(gz).any():
        gz[np.isnan(gz)] = np.nanmean(gz)

    r3 = lambda a: [round(float(v), 3) for v in a]  # noqa: E731
    r5 = lambda a: [round(float(v), 5) for v in a]  # noqa: E731
    out = dict(
        id=track_id,
        name=cfg["name"],
        source=dict(
            layout=f"OpenStreetMap relation {cfg['osm_relation']} (ODbL)",
            elevation="Service public de Wallonie, MNT 2021-2022 lidar (50 cm)",
        ),
        origin=dict(lat=start["lat"], lon=start["lon"]),
        length=round(L, 2),
        ds=ds,
        centerline=dict(
            x=r3(p[:, 0]), y=r3(p[:, 1]), z=r3(z),
            heading=r5(np.arctan2(t[:, 1], t[:, 0])),
            kappa=r5(kappa), bank=r5(bank), grade=r5(grade),
            widthLeft=r3(w_left), widthRight=r3(w_right),
        ),
        racingLine=dict(
            ds=rds, length=round(len(rp) * rds, 2),
            x=r3(rp[:, 0]), y=r3(rp[:, 1]), z=r3(rz),
            heading=r5(np.arctan2(rt[:, 1], rt[:, 0])),
            kappa=r5(gaussian_filter1d(rkappa, sigma=3, mode="wrap")),
        ),
        corners=uniq,
        terrain=dict(
            x0=round(float(gx[0]), 2), y0=round(float(gy[0]), 2), step=TERRAIN_STEP,
            nx=len(gx), ny=len(gy), z=[round(float(v), 2) for v in gz.ravel()],
        ),
    )
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    path = OUT_DIR / f"{track_id}.json"
    path.write_text(json.dumps(out, separators=(",", ":")))

    print(f"elevation {z.min():.1f} .. {z.max():.1f} m  (range {z.max() - z.min():.1f} m)")
    print(f"max grade {np.abs(grade).max() * 100:.1f}%  max camber {math.degrees(np.abs(bank).max()):.1f} deg")
    print(f"centerline min radius {1 / np.abs(kappa).max():.1f} m")
    print(f"racing line length {len(rp) * rds:.0f} m, min radius {1 / np.abs(rkappa).max():.1f} m")
    print("corners:", ", ".join(f"{c['name']}@{c['s']:.0f}" for c in uniq))
    print(f"wrote {path} ({path.stat().st_size / 1024:.0f} KB)")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("track", choices=sorted(TRACKS))
    build(ap.parse_args().track)

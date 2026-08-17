"""
lidar_heights.py — real building heights and roof massing from USGS 3DEP LiDAR.

USGS publishes its LiDAR point clouds as Entwine Point Tiles (EPT) on a public
S3 bucket (usgs-lidar-public), covering nearly all of the lower 48.  This module

  1. finds the EPT dataset(s) covering the bbox (via the hobu/usgs-lidar index),
  2. streams just enough of the octree to reach a target point density,
  3. rasterises a DSM (roof surface) and a DTM (ground) at ~1.5 m,
  4. gives every footprint a measured height (95th percentile above ground), and
  5. for "hero" buildings (tall enough to matter in print) replaces the flat
     extrusion with stacked prisms cut from the LiDAR heightfield, so setbacks,
     bulkheads and spires appear without any city-specific data.

    pip install laspy lazrs requests scipy shapely

Nothing here is NYC-specific.  Everything degrades gracefully: if no LiDAR is
found, or a download fails, the caller keeps its original buildings.
"""
from __future__ import annotations

import io
import json
import math
import os
import re
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import requests
import shapely
from shapely.geometry import box, Polygon, MultiPolygon
from shapely.ops import unary_union

INDEX_URL = "https://raw.githubusercontent.com/hobuinc/usgs-lidar/master/boundaries/resources.geojson"
FT = 0.3048
NOISE_CLASSES = {7, 18}          # low / high noise
GROUND_CLASS = 2
WATER_CLASS = 9


# ----------------------------------------------------------------------------- http + cache
class Cache:
    def __init__(self, root):
        self.root = root
        os.makedirs(root, exist_ok=True)
        self.sess = requests.Session()

    def _path(self, url):
        safe = re.sub(r"[^A-Za-z0-9._-]+", "_", url.split("://", 1)[-1])
        return os.path.join(self.root, safe[-200:])

    def get(self, url, retries=3, timeout=120):
        p = self._path(url)
        if os.path.exists(p):
            with open(p, "rb") as fh:
                return fh.read()
        err = None
        for k in range(retries):
            try:
                r = self.sess.get(url, timeout=timeout)
                if r.status_code == 404:
                    return None
                r.raise_for_status()
                with open(p + ".tmp", "wb") as fh:
                    fh.write(r.content)
                os.replace(p + ".tmp", p)
                return r.content
            except Exception as e:  # noqa
                err = e
                time.sleep(1.5 * (k + 1))
        raise RuntimeError(f"download failed {url}: {err}")

    def get_json(self, url):
        b = self.get(url)
        return None if b is None else json.loads(b)


# ----------------------------------------------------------------------------- dataset discovery
def _year(name):
    m = re.findall(r"(19|20)(\d{2})", name)
    return int(m[-1][0] + m[-1][1]) if m else 0


def find_ept_datasets(bbox_wgs, cache: Cache, max_datasets=2):
    """EPT datasets whose footprint intersects the bbox, newest & densest first."""
    west, south, east, north = bbox_wgs
    idx = cache.get_json(INDEX_URL)
    if not idx:
        return []
    want = box(west, south, east, north)
    hits = []
    for f in idx["features"]:
        try:
            g = shapely.geometry.shape(f["geometry"])
        except Exception:  # noqa
            continue
        if not g.intersects(want):
            continue
        p = f["properties"]
        frac = g.intersection(want).area / want.area
        hits.append(dict(name=p["name"], url=p["url"], count=p.get("count", 0),
                         year=_year(p["name"]), coverage=frac))
    # datasets that cover the whole bbox first, then newest, then densest
    hits = [h for h in hits if h["coverage"] >= 0.05]
    hits.sort(key=lambda h: (round(h["coverage"], 1), h["year"], h["count"]), reverse=True)
    out, covered = [], 0.0
    for h in hits:
        if covered >= 0.98:
            break
        out.append(h)
        covered += h["coverage"]
        if covered >= 0.98 or len(out) >= max_datasets:
            break
    return out


# ----------------------------------------------------------------------------- EPT octree
class EPT:
    def __init__(self, url, cache: Cache):
        self.cache = cache
        self.base = url.rsplit("/", 1)[0]
        self.meta = cache.get_json(url)
        if self.meta is None:
            raise RuntimeError(f"no ept.json at {url}")
        b = self.meta["bounds"]
        self.b0 = np.array(b[:3], float)
        self.size = float(b[3] - b[0])           # cube
        srs = self.meta.get("srs", {}) or {}
        self.epsg = srs.get("horizontal")
        self.wkt = srs.get("wkt", "")
        vert = str(srs.get("vertical", "")) + " " + self.wkt.lower()
        self.z_feet = ("foot" in vert) or (srs.get("vertical") in ("6360", "8228", "6647"))
        self._hier = {}
        self._loaded = set()
        self._load_hier("0-0-0-0")

    def _load_hier(self, key):
        if key in self._loaded:
            return
        d = self.cache.get_json(f"{self.base}/ept-hierarchy/{key}.json") or {}
        self._hier.update(d)
        self._loaded.add(key)

    def count(self, key):
        c = self._hier.get(key)
        if c == -1:
            self._load_hier(key)
            c = self._hier.get(key, 0)
        return c or 0

    def node_box(self, key):
        d, x, y, z = (int(v) for v in key.split("-"))
        w = self.size / (2 ** d)
        return (self.b0[0] + x * w, self.b0[1] + y * w, self.b0[0] + (x + 1) * w, self.b0[1] + (y + 1) * w)

    def nodes_intersecting(self, bbox_ept, max_depth=16):
        """Depth-first walk; yields (key, count) for every occupied node touching bbox_ept."""
        x0, y0, x1, y1 = bbox_ept
        stack = ["0-0-0-0"]
        while stack:
            k = stack.pop()
            n = self.count(k)
            if n <= 0:
                continue
            bx0, by0, bx1, by1 = self.node_box(k)
            if bx1 < x0 or bx0 > x1 or by1 < y0 or by0 > y1:
                continue
            yield k, n
            d, x, y, z = (int(v) for v in k.split("-"))
            if d >= max_depth:
                continue
            for dx in (0, 1):
                for dy in (0, 1):
                    for dz in (0, 1):
                        ck = f"{d + 1}-{2 * x + dx}-{2 * y + dy}-{2 * z + dz}"
                        if ck in self._hier or self._hier.get(ck) == -1:
                            stack.append(ck)

    def plan(self, bbox_ept, max_points):
        """Choose the deepest octree level whose cumulative point count fits the budget."""
        nodes = list(self.nodes_intersecting(bbox_ept))
        per_depth = {}
        for k, n in nodes:
            per_depth.setdefault(int(k.split("-")[0]), []).append((k, n))
        chosen, total = [], 0
        for d in sorted(per_depth):
            s = sum(n for _, n in per_depth[d])
            if chosen and total + s > max_points:
                break
            chosen += [k for k, _ in per_depth[d]]
            total += s
        return chosen, total, max(int(k.split("-")[0]) for k in chosen) if chosen else -1

    def read_node(self, key):
        import laspy
        b = self.cache.get(f"{self.base}/ept-data/{key}.laz")
        if not b:
            return None
        las = laspy.read(io.BytesIO(b))
        cls = np.asarray(las.classification, dtype=np.uint8)
        return np.asarray(las.x, float), np.asarray(las.y, float), np.asarray(las.z, float), cls


# ----------------------------------------------------------------------------- point loading
def load_points(bbox_wgs, epsg, cache: Cache, max_points=6_000_000, workers=8, verbose=True):
    """-> dict(x, y, z, cls) in EPSG:`epsg` metres, or None if no LiDAR."""
    from pyproj import Transformer
    sets = find_ept_datasets(bbox_wgs, cache)
    if not sets:
        if verbose:
            print("  LiDAR: no 3DEP dataset covers this area")
        return None
    west, south, east, north = bbox_wgs
    X, Y, Z, C = [], [], [], []
    for ds in sets:
        try:
            ept = EPT(ds["url"], cache)
        except Exception as e:  # noqa
            print(f"  LiDAR: {ds['name']} unreadable ({e})")
            continue
        src = f"EPSG:{ept.epsg}" if ept.epsg else ept.wkt
        to_ept = Transformer.from_crs("EPSG:4326", src, always_xy=True)
        to_utm = Transformer.from_crs(src, f"EPSG:{epsg}", always_xy=True)
        ex, ey = to_ept.transform([west, east, west, east], [south, south, north, north])
        bbox_ept = (min(ex), min(ey), max(ex), max(ey))
        budget = max_points // len(sets)
        keys, n, depth = ept.plan(bbox_ept, budget)
        if not keys:
            continue
        if verbose:
            print(f"  LiDAR: {ds['name']} ({ds['year'] or 'year?'}) — {len(keys)} nodes to depth {depth}, "
                  f"~{n / 1e6:.1f}M pts{' [feet]' if ept.z_feet else ''}")
        t0 = time.time()
        with ThreadPoolExecutor(workers) as ex_:
            for r in ex_.map(ept.read_node, keys):
                if r is None:
                    continue
                x, y, z, c = r
                m = (x >= bbox_ept[0]) & (x <= bbox_ept[2]) & (y >= bbox_ept[1]) & (y <= bbox_ept[3])
                if not m.any():
                    continue
                ux, uy = to_utm.transform(x[m], y[m])
                X.append(np.asarray(ux, np.float32)); Y.append(np.asarray(uy, np.float32))
                Z.append((z[m] * (FT if ept.z_feet else 1.0)).astype(np.float32)); C.append(c[m])
        if verbose:
            print(f"  LiDAR: downloaded in {time.time() - t0:.0f}s")
    if not X:
        return None
    return dict(x=np.concatenate(X), y=np.concatenate(Y), z=np.concatenate(Z), cls=np.concatenate(C))


# ----------------------------------------------------------------------------- rasters
class Surface:
    """DSM (max of non-ground returns) and DTM (ground) on a regular grid in UTM metres."""

    def __init__(self, pts, xmin, ymin, xmax, ymax, cell=1.5, ground_cell=10.0, dem_at=None):
        from scipy import ndimage
        self.cell, self.x0, self.y0 = cell, xmin, ymin
        self.nx = int(math.ceil((xmax - xmin) / cell)) + 1
        self.ny = int(math.ceil((ymax - ymin) / cell)) + 1
        x, y, z, c = pts["x"], pts["y"], pts["z"], pts["cls"]
        inb = (x >= xmin) & (x <= xmax) & (y >= ymin) & (y <= ymax)
        x, y, z, c = x[inb], y[inb], z[inb], c[inb]

        # ---- ground (coarse, median-ish via min-of-cell then median filter)
        g = c == GROUND_CLASS
        if g.sum() < 100:            # unclassified cloud: take the low envelope of everything
            g = np.ones_like(c, bool)
        gnx = int(math.ceil((xmax - xmin) / ground_cell)) + 1
        gny = int(math.ceil((ymax - ymin) / ground_cell)) + 1
        gi = np.clip(((y[g] - ymin) / ground_cell).astype(int), 0, gny - 1)
        gj = np.clip(((x[g] - xmin) / ground_cell).astype(int), 0, gnx - 1)
        gmin = np.full(gny * gnx, np.inf, np.float32)
        np.minimum.at(gmin, gi * gnx + gj, z[g])
        gmin = gmin.reshape(gny, gnx)
        gmin[~np.isfinite(gmin)] = np.nan
        self._fill_nearest(gmin)
        gmin = ndimage.median_filter(gmin, size=3)
        self.ground_coarse, self.ground_cell = gmin, ground_cell

        # ---- unit sanity check against the terrain DEM (feet slipping through)
        self.unit_scale = 1.0
        if dem_at is not None:
            gy, gx = np.mgrid[0:gny:max(gny // 20, 1), 0:gnx:max(gnx // 20, 1)]
            px, py = xmin + gx.ravel() * ground_cell, ymin + gy.ravel() * ground_cell
            dem = np.asarray(dem_at(px, py), float)
            lid = gmin[gy.ravel(), gx.ravel()]
            ok = np.isfinite(dem) & np.isfinite(lid) & (dem > 0.5)
            if ok.sum() > 20:
                em = np.nanmedian(np.abs(lid[ok] - dem[ok]))
                ef = np.nanmedian(np.abs(lid[ok] * FT - dem[ok]))
                if ef + 8 < em and em > 25:
                    self.unit_scale = FT

        # ---- roof surface (max of non-ground, non-noise, non-water returns)
        keep = (c != GROUND_CLASS) & ~np.isin(c, list(NOISE_CLASSES)) & (c != WATER_CLASS)
        i = np.clip(((y[keep] - ymin) / cell).astype(int), 0, self.ny - 1)
        j = np.clip(((x[keep] - xmin) / cell).astype(int), 0, self.nx - 1)
        dsm = np.full(self.ny * self.nx, -np.inf, np.float32)
        np.maximum.at(dsm, i * self.nx + j, z[keep])
        dsm = dsm.reshape(self.ny, self.nx)
        dsm[~np.isfinite(dsm)] = np.nan
        self.dsm = dsm * self.unit_scale
        self.ground_coarse = self.ground_coarse * self.unit_scale

    @staticmethod
    def _fill_nearest(a):
        from scipy import ndimage
        m = np.isnan(a)
        if m.all() or not m.any():
            return
        idx = ndimage.distance_transform_edt(m, return_distances=False, return_indices=True)
        a[m] = a[tuple(idx[:, m])]

    def ground(self, x, y):
        i = np.clip(((np.asarray(y) - self.y0) / self.ground_cell).astype(int), 0, self.ground_coarse.shape[0] - 1)
        j = np.clip(((np.asarray(x) - self.x0) / self.ground_cell).astype(int), 0, self.ground_coarse.shape[1] - 1)
        return self.ground_coarse[i, j]

    def window(self, poly):
        """(rel_height grid, mask, cell-centre x, y arrays, i0, j0) for cells inside `poly`."""
        bx0, by0, bx1, by1 = poly.bounds
        j0 = max(int((bx0 - self.x0) / self.cell) - 1, 0)
        j1 = min(int((bx1 - self.x0) / self.cell) + 2, self.nx)
        i0 = max(int((by0 - self.y0) / self.cell) - 1, 0)
        i1 = min(int((by1 - self.y0) / self.cell) + 2, self.ny)
        if i1 <= i0 or j1 <= j0:
            return None
        jj, ii = np.meshgrid(np.arange(j0, j1), np.arange(i0, i1))
        cx = self.x0 + (jj + 0.5) * self.cell
        cy = self.y0 + (ii + 0.5) * self.cell
        mask = shapely.contains_xy(poly, cx, cy)
        if not mask.any():
            return None
        rel = self.dsm[i0:i1, j0:j1] - self.ground(cx, cy)
        return rel, mask, cx, cy, i0, j0


# ----------------------------------------------------------------------------- apply to buildings
def measure_height(surf: Surface, poly, min_cover=0.15, min_cells=4):
    w = surf.window(poly)
    if w is None:
        return None
    rel, mask, *_ = w
    v = rel[mask]
    v = v[np.isfinite(v)]
    if len(v) < min_cells or len(v) < min_cover * mask.sum():
        return None
    h = float(np.percentile(v, 95))
    return h if h > 1.0 else None


def _cells_union(surf, cells, i0, j0, poly):
    cell = surf.cell
    boxes = [box(surf.x0 + (j0 + j) * cell, surf.y0 + (i0 + i) * cell,
                 surf.x0 + (j0 + j + 1) * cell, surf.y0 + (i0 + i + 1) * cell) for i, j in cells]
    u = unary_union(boxes).intersection(poly).buffer(0)
    return list(u.geoms) if isinstance(u, MultiPolygon) else ([u] if isinstance(u, Polygon) else [])


def roof_prisms(surf: Surface, poly, step_m=3.0, min_piece_area=6.0, min_cover=0.3, same_tol=0.03):
    """Stacked prisms approximating the LiDAR heightfield within `poly`.
    -> list of (polygon, top_h) or None if the footprint is too poorly covered.
    Consecutive levels with the same outline are merged into one taller prism."""
    from scipy import ndimage
    w = surf.window(poly)
    if w is None:
        return None
    rel, mask, cx, cy, i0, j0 = w
    rel = rel.copy()
    have = mask & np.isfinite(rel)
    if have.sum() < max(6, min_cover * mask.sum()):
        return None
    rel[~have] = np.nan
    Surface._fill_nearest(rel)                     # fill sparse gaps from neighbours
    rel = ndimage.median_filter(rel, size=3)       # de-speckle (antennas, birds, edge mixing)
    rel[~mask] = np.nan
    top = float(np.nanmax(rel[mask]))
    if top < 2.0:
        return None
    levels = list(np.arange(step_m, top, step_m)) + [top]
    filled = np.nan_to_num(rel, nan=-1)
    out = []                                       # [ [polygon, top_h], ... ] mutable
    prev = None                                    # (list of polygons at previous level)
    for L in levels:
        cells = np.argwhere(mask & (filled >= L - 1e-6))
        if len(cells) == 0:
            break
        polys = [p for p in _cells_union(surf, cells, i0, j0, poly) if p.area >= min_piece_area]
        if not polys:
            break
        # whole footprint still covered -> just a taller slab
        cover = sum(p.area for p in polys) / poly.area
        if cover >= 1 - same_tol and prev is None:
            if out and out[-1][0] is poly:
                out[-1][1] = float(L)
            else:
                out.append([poly, float(L)])
            continue
        # same outline as previous level -> raise the previous prisms
        if prev is not None and len(prev) == len(polys):
            same = True
            for a_, b_ in zip(prev, polys):
                if a_.symmetric_difference(b_).area > same_tol * max(a_.area, b_.area):
                    same = False
                    break
            if same:
                for k in range(len(polys)):
                    out[-len(polys) + k][1] = float(L)
                prev = polys
                continue
        for p in polys:
            out.append([p.simplify(surf.cell * 0.4), float(L)])
        prev = polys
    if not out:
        return None
    return [(p, h) for p, h in out]


def apply_lidar(bldgs, surf: Surface, mode="override", scale_mm_per_m=None, hero_mm=15.0,
                step_m=3.0, max_hero=400, verbose=True):
    """
    bldgs: list of (poly, min_h, top_h, roof_shape, roof_h, name[, height_known])
    mode : 'fill'     -> only buildings without a data height get LiDAR heights
           'override' -> every measurable building gets its LiDAR height
    Hero buildings (printed height >= hero_mm) become stacked LiDAR prisms.
    Returns a new list in the same 6/7-tuple format.
    """
    out, n_h, n_hero = [], 0, 0
    heroes = []
    for b in bldgs:
        poly, min_h, top_h, shape, roof_h, name = b[:6]
        known = b[6] if len(b) > 6 else True
        h = None
        if min_h == 0 and (mode == "override" or not known):
            h = measure_height(surf, poly)
        if h is not None:
            top_h, shape, roof_h, n_h = h, "flat", 0.0, n_h + 1
            known = True
        printed = top_h * scale_mm_per_m if scale_mm_per_m else 0.0
        if h is not None and printed >= hero_mm and len(heroes) < max_hero:
            heroes.append((poly, top_h, name))
            continue
        out.append((poly, min_h, top_h, shape, roof_h, name, known))
    # tallest first so the cap keeps the ones that matter
    heroes.sort(key=lambda t: -t[1])
    for poly, top_h, name in heroes:
        pr = roof_prisms(surf, poly, step_m=step_m)
        if not pr:
            out.append((poly, 0.0, top_h, "flat", 0.0, name, True))
            continue
        n_hero += 1
        for p, t in pr:
            out.append((p, 0.0, t, "flat", 0.0, name, True))
    if verbose:
        print(f"  LiDAR: {n_h} building heights measured, {n_hero} hero buildings rebuilt from heightfield")
    return out

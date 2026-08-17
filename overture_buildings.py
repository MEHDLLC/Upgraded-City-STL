"""
overture_buildings.py — building footprints + heights from Overture Maps.

Overture merges OpenStreetMap, Microsoft and Google/Esri footprints and carries a
`height` / `num_floors` for most polygons, so far fewer buildings fall back to a
guessed default height than with OSM alone.  Data is read straight from
Overture's public S3 parquet (anonymous, no key) with bbox pushdown via pyarrow.

    pip install overturemaps pyarrow

Public API
----------
fetch_overture_buildings(bbox_wgs, epsg, clip_box, default_levels, min_area,
                         release=None)
    -> list of (polygon, min_h, wall_top_h, roof_shape, roof_h, name, height_known)

The first six fields match city_stl.fetch_buildings(); `height_known` is True
when height/floors came from data rather than `default_levels` (used by the
LiDAR step to decide what to fill in).
"""
from __future__ import annotations

import time
import numpy as np
import shapely
from shapely.geometry import Polygon, MultiPolygon
from shapely.ops import unary_union

FLOOR_M = 3.2           # metres per storey when only num_floors is known
GROUND_M = 1.0          # extra for ground floor / parapet
_POINTED = {"pyramidal", "gabled", "hipped", "half-hipped", "mansard", "cone",
            "gambrel", "round", "saltbox"}
_DOMED = {"dome", "onion"}


def _f(v):
    try:
        v = float(v)
        return None if np.isnan(v) else v
    except (TypeError, ValueError):
        return None


def _name(v):
    """Overture `names` is a struct {primary, common, rules}."""
    if isinstance(v, dict):
        v = v.get("primary")
    return v if isinstance(v, str) and v else None


def _geometry(row, default_levels):
    """-> (min_h, wall_top_h, roof_shape, roof_h, height_known)"""
    total = _f(row.get("height"))
    known = total is not None
    if total is None:
        lv = _f(row.get("num_floors"))
        if lv is not None:
            total, known = lv * FLOOR_M + GROUND_M, True
        else:
            total = default_levels * FLOOR_M + GROUND_M
    min_h = _f(row.get("min_height")) or 0.0
    if min_h >= total:
        min_h = 0.0
    shape = str(row.get("roof_shape") or "flat").lower()
    roof_h = _f(row.get("roof_height"))
    if shape in _POINTED or shape in _DOMED:
        if roof_h is None:
            roof_h = min(max(0.35 * (total - min_h), 2.0), 0.6 * (total - min_h))
        roof_h = min(roof_h, 0.9 * (total - min_h))
        return min_h, total - roof_h, shape, roof_h, known
    return min_h, total, "flat", 0.0, known


def _read(overture_type, bbox, release):
    """Stream one Overture type for a bbox into a list of dict rows (WGS84 WKB geometry)."""
    from overturemaps import core
    cols_wanted = ["id", "geometry", "height", "num_floors", "min_height", "roof_shape",
                   "roof_height", "names", "has_parts", "building_id", "subtype", "class"]
    reader = core.record_batch_reader(overture_type, bbox=bbox, release=release)
    rows = []
    if reader is None:
        return rows
    for batch in reader:
        cols = [c for c in cols_wanted if c in batch.schema.names]
        d = batch.select(cols).to_pylist()
        rows.extend(d)
    return rows


def fetch_overture_buildings(bbox_wgs, epsg, clip_box, default_levels, min_area,
                             release=None, include_parts=True, verbose=True):
    west, south, east, north = bbox_wgs
    bbox = (west, south, east, north)
    from pyproj import Transformer
    tr = Transformer.from_crs("EPSG:4326", f"EPSG:{epsg}", always_xy=True)

    t0 = time.time()
    if verbose:
        print("  fetching Overture buildings" + (" & parts" if include_parts else "") + " ...")
    bldg = _read("building", bbox, release)
    parts = _read("building_part", bbox, release) if include_parts else []
    if verbose:
        print(f"  {len(bldg)} buildings + {len(parts)} parts in {time.time() - t0:.0f}s")

    def to_utm(rows):
        if not rows:
            return []
        geoms = shapely.from_wkb([r["geometry"] for r in rows])
        geoms = shapely.transform(geoms, lambda xy: np.column_stack(tr.transform(xy[:, 0], xy[:, 1])))
        return list(geoms)

    bg, pg = to_utm(bldg), to_utm(parts)

    # Buildings that have parts: the parts carry the 3D massing, drop the outline
    # when the parts cover most of it (same rule city_stl uses for OSM).
    drop = set()
    if pg:
        by_parent = {}
        for r, g in zip(parts, pg):
            by_parent.setdefault(r.get("building_id"), []).append(g)
        for i, r in enumerate(bldg):
            ps = by_parent.get(r["id"])
            if ps and bg[i] is not None and bg[i].area > 0:
                cov = unary_union(ps).intersection(bg[i]).area / bg[i].area
                if cov >= 0.5:
                    drop.add(i)

    out = []
    for i, (r, g) in enumerate(zip(bldg + parts, bg + pg)):
        if i < len(bldg) and i in drop:
            continue
        if g is None or g.is_empty:
            continue
        g = g.intersection(clip_box)
        if g.is_empty:
            continue
        min_h, top_h, shape, roof_h, known = _geometry(r, default_levels)
        nm = _name(r.get("names"))
        polys = list(g.geoms) if isinstance(g, MultiPolygon) else [g]
        for p in polys:
            if isinstance(p, Polygon) and p.area >= min_area:
                out.append((p, min_h, top_h, shape, roof_h, nm, known))
    if verbose:
        n_known = sum(1 for o in out if o[6])
        print(f"  {len(out)} footprints kept, {n_known} with real heights "
              f"({100 * n_known / max(len(out), 1):.0f}%)")
    return out

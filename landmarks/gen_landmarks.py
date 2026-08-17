"""
Generate simplified, printable placeholder STLs for Lower Manhattan landmarks.
All models are in METERS, roughly real-world size, centred on (0,0), base at z=0,
so city_stl.py can either use them as-is or rescale to height_m.
"""
import json, os, math
import numpy as np
import trimesh
from trimesh.creation import box, cylinder, cone, icosphere, extrude_polygon
from shapely.geometry import Polygon

OUT = os.path.dirname(os.path.abspath(__file__))
os.makedirs(OUT, exist_ok=True)

def T(m, x=0, y=0, z=0):
    m = m.copy(); m.apply_translation([x, y, z]); return m

def Rz(m, deg):
    m = m.copy(); m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(deg), [0, 0, 1])); return m

def bx(sx, sy, sz, x=0, y=0, z=0):
    """box with base at z (not centred in z)"""
    return T(box([sx, sy, sz]), x, y, z + sz / 2)

def cyl(r, h, x=0, y=0, z=0, sec=32):
    return T(cylinder(radius=r, height=h, sections=sec), x, y, z + h / 2)

def cn(r, h, x=0, y=0, z=0, sec=32):
    return T(cone(radius=r, height=h, sections=sec), x, y, z)

def frustum(r0, r1, h, x=0, y=0, z=0, sec=32):
    # tapered cylinder via linear extrusion of a polygon along z with scale
    circle = Polygon([(r0 * math.cos(a), r0 * math.sin(a)) for a in np.linspace(0, 2 * math.pi, sec, endpoint=False)])
    m = extrude_polygon(circle, h)
    v = m.vertices.copy()
    s = r1 / r0
    k = v[:, 2] / h
    v[:, 0] *= (1 - k) + k * s
    v[:, 1] *= (1 - k) + k * s
    m.vertices = v
    return T(m, x, y, z)

def sph(r, x=0, y=0, z=0):
    return T(icosphere(subdivisions=3, radius=r), x, y, z)

def pyramid(sx, sy, h, x=0, y=0, z=0):
    verts = np.array([[-sx/2,-sy/2,0],[sx/2,-sy/2,0],[sx/2,sy/2,0],[-sx/2,sy/2,0],[0,0,h]])
    faces = np.array([[0,2,1],[0,3,2],[0,1,4],[1,2,4],[2,3,4],[3,0,4]])
    return T(trimesh.Trimesh(verts, faces), x, y, z)

def gable(sx, sy, h_wall, h_roof, x=0, y=0, z=0):
    body = bx(sx, sy, h_wall, x, y, z)
    v = np.array([[-sx/2,-sy/2,0],[sx/2,-sy/2,0],[sx/2,sy/2,0],[-sx/2,sy/2,0],[-sx/2,0,h_roof],[sx/2,0,h_roof]],float)
    f = np.array([[0,2,1],[0,3,2],[0,1,5],[0,5,4],[2,3,4],[2,4,5],[1,2,5],[3,0,4]])
    roof = trimesh.Trimesh(v,f); roof.fix_normals()
    return [body, T(roof, x, y, z + h_wall)]

def merge(parts, name):
    parts = [p for p in parts if p is not None]
    try:
        m = trimesh.boolean.union(parts, engine="manifold")
        if m.is_empty:
            raise ValueError
    except Exception:
        m = trimesh.util.concatenate(parts)
    m.merge_vertices()
    m.export(os.path.join(OUT, name + ".stl"))
    b = m.bounds
    return m, b[1] - b[0]

def statue(ped_w, ped_h, fig_h, fig_r=None):
    fig_r = fig_r or ped_w * 0.28
    return [bx(ped_w, ped_w, ped_h),
            frustum(fig_r, fig_r * 0.6, fig_h * 0.7, z=ped_h),
            sph(fig_r * 0.55, z=ped_h + fig_h * 0.7 + fig_r * 0.45)]

def ship(L, B, hull_h, masts, mast_h, deckhouse=None):
    hull = Polygon([(-L/2, 0), (-L/2*0.85, -B/2), (L/2*0.75, -B/2), (L/2, 0), (L/2*0.75, B/2), (-L/2*0.85, B/2)])
    parts = [extrude_polygon(hull, hull_h)]
    if deckhouse:
        parts.append(bx(*deckhouse, z=hull_h))
    for mx in masts:
        parts.append(cyl(0.45, mast_h, x=mx, z=hull_h))
        parts.append(bx(B * 0.9, 0.5, 0.5, x=mx, z=hull_h + mast_h * 0.55))  # yard
    parts.append(cyl(0.3, L * 0.18, x=L/2, z=hull_h))  # bowsprit stub (vertical placeholder simplified)
    return parts

def bridge(L, W, tower_h, tower_w, deck_h, arch_top):
    parts = [bx(L, W, 3.0, z=deck_h)]  # deck
    for tx in (-L/4, L/4):
        for side in (-1, 1):
            parts.append(bx(tower_w, tower_w*0.6, tower_h, x=tx, y=side*(W/2 - tower_w*0.3)))
        parts.append(bx(tower_w, W, tower_h - arch_top, x=tx, z=arch_top))  # lintel above arch
        parts.append(bx(tower_w, W, deck_h * 0.4, x=tx))  # tower base
    # cable stubs
    for tx in (-L/4, L/4):
        for dx in (-L/8, L/8):
            c = box([abs(dx)*1.05, 1.0, 1.0])
            ang = math.atan2(tower_h - deck_h - 4, abs(dx))
            c.apply_transform(trimesh.transformations.rotation_matrix(-ang * np.sign(dx), [0, 1, 0]))
            c.apply_translation([tx + dx/2, 0, deck_h + 4 + (tower_h - deck_h - 4)/2])
            parts.append(c)
    return parts

# ---------------------------------------------------------------- models
models = {}

# The Sphere (Koenig) ~7.6 m dia bronze on low plinth
models["the_sphere"] = [bx(9, 9, 0.6), sph(3.8, z=0.6 + 3.6)]

# Triumph of the Human Spirit: abstract 15 m granite on base
models["triumph_of_the_human_spirit"] = [bx(6, 6, 1.0), frustum(2.2, 0.6, 14, z=1.0, sec=6),
                                          bx(7, 1.2, 1.5, z=8, y=0)]

# America's Response Monument: horse & rider ~5 m on 1 m plinth
models["america_s_response_monument"] = [bx(4, 2.5, 1.0), bx(3.2, 1.2, 1.4, z=1.0),
                                          cyl(0.35, 1.2, x=1.4, z=2.2), cyl(0.3, 2.0, z=2.4), sph(0.35, z=4.7)]

# Netherland Monument: flagpole ~21 m on stone base
models["netherland_monument"] = [bx(4, 4, 1.4), bx(2, 2, 1.0, z=1.4), cyl(0.2, 19, z=2.4), sph(0.35, z=21.4)]

# Titanic Memorial Lighthouse ~18 m
models["titanic_memorial_lighthouse"] = [bx(5, 5, 4), frustum(1.6, 1.2, 10, z=4), cyl(1.4, 2.0, z=14),
                                          cn(1.5, 1.6, z=16), cyl(0.15, 1.2, z=17.5), sph(0.5, z=18)]

# NY Vietnam Veterans Memorial: glass-block wall 20 m x 5 m
models["new_york_vietnam_veterans_memorial"] = [bx(20, 1.0, 5.0)]

# 9/11 Memorial: two square voids (63 m) as raised rims + museum pavilion
pool = 63; rim = 3
def pool_at(x, y):
    return [bx(pool + 2*rim, rim, 1.0, x, y - pool/2 - rim/2), bx(pool + 2*rim, rim, 1.0, x, y + pool/2 + rim/2),
            bx(rim, pool, 1.0, x - pool/2 - rim/2, y), bx(rim, pool, 1.0, x + pool/2 + rim/2, y),
            bx(9, 9, 1.0, x, y)]  # inner void hint
models["national_september_11_memorial_museum"] = pool_at(-40, 55) + pool_at(40, -55) + \
    [bx(60, 40, 20, x=60, y=40)]  # museum pavilion (approx)

# Wavertree: iron ship 87 m LOA, 3 masts ~40 m
models["wavertree"] = ship(87, 12, 5, masts=[-25, 0, 25], mast_h=40)
# Ambrose lightship: 41 m, 2 masts ~20 m with lantern
amb = ship(41, 9, 4, masts=[-9, 9], mast_h=17, deckhouse=(12, 6, 3))
amb += [sph(1.2, x=-9, z=4 + 17), sph(1.2, x=9, z=4 + 17)]
models["ambrose"] = amb
# Sherman Zwicker: 43 m schooner, 2 masts ~30 m
models["sherman_zwicker"] = ship(43, 8, 3.5, masts=[-8, 8], mast_h=28)

# Giovanni da Verrazzano statue ~5 m
models["giovanni_da_verrazzano"] = statue(3.0, 2.2, 2.8)
# George Washington (Federal Hall) ~6 m incl. pedestal
models["george_washington"] = statue(3.0, 2.4, 3.6)

# NYC Police Memorial: low granite wall + water channel, ~30 m
models["new_york_city_police_memorial"] = [bx(30, 1.2, 3.0), bx(30, 4, 0.4, y=3)]

# Bridges (oriented along X; rotate in city_stl to match bearing ~ Brooklyn 55°, Manhattan 40°)
models["brooklyn_bridge"] = bridge(L=312, W=26, tower_h=84, tower_w=18, deck_h=41, arch_top=60)
models["manhattan_bridge"] = bridge(L=464, W=37, tower_h=102, tower_w=16, deck_h=41, arch_top=70)

# East Coast Memorial: 8 granite pylons (2 rows of 4) + eagle
ecm = []
for i in range(4):
    for side in (-1, 1):
        ecm.append(bx(1.8, 6.0, 5.8, x=-9 + i * 6, y=side * 7))
ecm += [bx(3, 3, 1.5, x=14), bx(2, 2, 2.0, x=14, z=1.5), sph(1.3, x=14, z=4.5)]
models["east_coast_memorial"] = ecm

# Soldiers' Monument (Trinity churchyard): gothic spire ~10 m
models["soldiers_monument"] = [bx(4, 4, 1.0), bx(3, 3, 3.5, z=1.0), pyramid(3, 3, 5.5, z=4.5)]

# African Burial Ground: Ancestral Chamber ~7 m wedge + circular court
abg = [cyl(9, 0.5), frustum(4.5, 4.5, 7.3, z=0.5, sec=3)]
models["african_burial_ground_national_monument"] = abg

# Irish Hunger Memorial: cantilevered wedge, ~30x50 m, rising to ~8 m
wedge = Polygon([(-25, 0), (25, 0), (25, 8), (-25, 2.5)])
w = extrude_polygon(wedge, 30)  # profile in xz? extrude along z -> rotate
w.apply_transform(trimesh.transformations.rotation_matrix(math.radians(90), [1, 0, 0]))
w.apply_translation([0, 15, 0])
b = w.bounds; w.apply_translation([0, 0, -b[0][2]])
models["irish_hunger_memorial"] = [w, bx(6, 6, 6.5, x=15, y=-3)]  # cottage stub

# Buildings
models["center_for_brooklyn_history"] = [bx(30, 34, 22), bx(30, 34, 6, z=22)] # ~28 m
models["capitale"] = [bx(45, 40, 24), gable(45, 20, 0.5, 4, z=23.5)[1] if False else bx(30, 20, 4, z=24)]
models["fdny_ladder_8"] = [bx(15, 30, 16), bx(15, 30, 1.0, z=16)]
models["saint_paul_s_chapel"] = gable(40, 22, 12, 6) + [bx(9, 9, 30, x=-14, z=0), cyl(3.5, 8, x=-14, z=30, sec=8), cyl(2.5, 6, x=-14, z=38, sec=8),
                                                       cn(2.8, 20, x=-14, z=44, sec=8), cyl(0.15, 3, x=-14, z=64)]
# adjust so tower ~ 67 m total: scale later via height_m; keep proportions
models["new_york_stock_exchange"] = [bx(48, 45, 12), bx(48, 45, 30, z=12)] + \
    [cyl(1.4, 27, x=-18 + i * 6, y=-24, z=12, sec=16) for i in range(6)] + \
    [pyramid(48, 8, 6, y=-21, z=42), bx(30, 30, 18, z=42, y=6)]  # pediment + tower ~60 m

# Time Landscape: 12x60 m plot with trees
tl = [bx(60, 12, 0.5)]
rng = np.random.default_rng(3)
for i in range(9):
    x = -26 + i * 6.5; y = rng.uniform(-3.5, 3.5); h = rng.uniform(7, 12)
    tl += [cyl(0.4, h * 0.45, x=x, y=y, z=0.5), sph(h * 0.32, x=x, y=y, z=0.5 + h * 0.6)]
models["time_landscape"] = tl

# ---------------------------------------------------------------- export
report = {}
for name, parts in models.items():
    m, size = merge(parts, name)
    report[name] = dict(size_m=[round(float(s), 1) for s in size], faces=len(m.faces), watertight=bool(m.is_watertight))
    print(f"{name:45s} {report[name]}")
json.dump(report, open(os.path.join(OUT, "_report.json"), "w"), indent=1)

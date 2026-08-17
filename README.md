# City STL

Generate a 3D-printable STL of any city — terrain plus buildings — with no local install.

## Run it (GitHub Actions)

1. **Actions → Build city STL → Run workflow**.
2. Location can be a place name (`Chelsea, Manhattan, New York`), a US ZIP (`10001`),
   or coordinates (`40.7484, -73.9857`). Enter size in km and printed width in mm.
3. Download the STL from **Artifacts** on the finished run.

## Run it locally

```
pip install -r requirements.txt
python city_stl.py "Seattle, WA" --x-km 4 --y-km 3 --width-mm 150 -o seattle.stl
```

## Previews

Every run also produces PNG renders — one per tile plus, for tiled runs, an
`_assembled.png` showing all tiles together with the seams marked — so you can
check the result before downloading or slicing anything.

## Tiling (big prints)

Set **tiles** to e.g. `3x3` and the model is written as separate STLs that butt
together edge-to-edge (`name_r1_c1.stl` … r1 is the south row, c1 the west column;
a `_layout.txt` shows the grid). Printed width is the whole assembled model, so
10 km at 600 mm wide in 3x3 tiles gives nine 200 mm pieces at 1:16,700 — three
times the height detail of a single 200 mm print. Buildings and landmarks that
cross a tile edge are cut cleanly so each half prints on its own tile.

## Building detail

Footprints come from **Overture Maps** by default (`--buildings auto`), which
merges OpenStreetMap, Microsoft and Google/Esri buildings and carries a height or
floor count for most of them, so far fewer buildings fall back to
`--default-levels`. Overture `building_part`s and `roof_shape` are honoured the
same way OSM `building:part` / `roof:shape` are. If Overture can't be reached the
script falls back to OpenStreetMap; `--buildings osm` forces it.

### LiDAR heights and roof massing (`--lidar`)

`--lidar override` (the workflow default) streams USGS 3DEP LiDAR for the area
from the public `usgs-lidar-public` EPT bucket — nearly the whole lower 48 is
covered, nothing city-specific — and:

* measures every building's height (95th-percentile roof return above local
  ground) and replaces the data/default value, and
* rebuilds every building that would print taller than `--lidar-hero-mm`
  (default 15 mm) as stacked prisms cut from the LiDAR heightfield, so
  setbacks, bulkheads, wedding-cake tiers and spires appear automatically.

`--lidar fill` only measures buildings whose source had no height. Point budget,
raster cell and prism step are `--lidar-points` (6 M), `--lidar-cell-m` (1.5) and
`--lidar-step-m` (3). Downloads are cached in `.cache/` (the workflow keeps it
between runs). Vertical units in feet are detected and converted. If no dataset
covers the area the step is skipped and you get plain extrusions.

Rule of thumb for what to expect at 1 : 4000 (a 4 km city at 1000 mm): a floor
is 0.8 mm, so LiDAR massing is what makes 20 mm+ towers recognisable; below
~10 mm the flat extrusion is already all a nozzle can resolve.

## Scouting: which landmarks need a model?

Before a big build, run the workflow with **scout** ticked. Instead of building, it
lists everything in the area that won't look right as an extruded box — statues,
monuments, towers, cathedrals, stadiums, and the tallest named buildings — with
coordinates and heights pre-filled, as `NAME_landmark_suggestions.json` /
`.txt`. Copy the entries you want into `landmarks/landmarks.json`, upload matching
STLs, then run the real build.

## Landmarks (real 3D models)

Statues and sculptural buildings can't be reconstructed from footprints. Drop a
printable STL into `landmarks/` and describe it in `landmarks/landmarks.json`:

| field          | meaning                                                                 |
| -------------- | ----------------------------------------------------------------------- |
| `name`         | label for the log                                                       |
| `lat`, `lon`   | where to place it                                                       |
| `file`         | STL/OBJ filename inside `landmarks/`                                    |
| `height_m`     | real-world height; model is scaled uniformly to this                    |
| `radius_m`     | OSM footprints within this distance are removed (default 60)            |
| `match_name`   | also remove any OSM building whose name contains this text (optional)   |
| `rotation_deg` | spin about vertical axis (optional)                                     |
| `rotate_x_deg` | set to 90 for Y-up models that import lying down (optional)             |

Entries whose file is missing are skipped, so you can keep the list long and only
add models as you find them (Printables / Thingiverse — check the licence).

Data: Overture Maps / OpenStreetMap buildings, USGS 3DEP LiDAR (Entwine Point
Tiles on `usgs-lidar-public`, indexed by hobu/usgs-lidar), AWS Terrain Tiles for
elevation. `landmarks/gen_landmarks.py` regenerates the simplified Lower
Manhattan placeholder STLs shipped in `landmarks/`.

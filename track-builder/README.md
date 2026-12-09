# track-builder

An offline Python tool that turns open data about a real race track into one JSON file the browser app loads (`public/tracks/<id>.json`). Spa-Francorchamps (`spa`) is the only track set up so far.

## Usage

Run from the repository root:

```bash
uv run --project track-builder python track-builder/build_track.py spa
```

To look at a built track in 3D, with the start/finish line and named corners labelled:

```bash
uv run --project track-builder python track-builder/plot_track.py spa
```

Add `--terrain` to draw the surrounding hills, `--exaggeration N` to change the vertical stretch (default 3), and `--out file.png` to save an image instead of opening a window. Labels are placed so they don't overlap in the starting view; if you rotate the plot, they may overlap.

## What it does

1. **Layout:** downloads the circuit from OpenStreetMap (Overpass API), drops the pit lane, and joins the road segments into one closed loop in the driving direction.
2. **Centreline:** converts it to local metres (x = east, y = north, origin at the start/finish line), smooths it, and resamples it every 2 m with heading and curvature at each point.
3. **Elevation and camber:** samples the Wallonia 50 cm lidar terrain model along the centreline and to each side of it, giving height, grade and camber.
4. **Racing line:** computes a minimum-curvature line that stays inside the track edges.
5. **Corners:** places named corners from OSM at their distance along the track.
6. **Terrain:** samples a coarse height grid around the track so the scene has landscape.

## Caching

Responses from OSM and the lidar service are saved in `cache/`, so re-runs work offline and only fetch points that aren't cached yet.

## Data sources

- Layout: © OpenStreetMap contributors (ODbL)
- Elevation: Service public de Wallonie, MNT 2021-2022 lidar

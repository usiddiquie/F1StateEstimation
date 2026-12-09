"""3D plot of a built track, with the start/finish line and named corners labelled.

Reads public/tracks/<id>.json (the output of build_track.py).

Usage:  uv run --project track-builder python track-builder/plot_track.py spa
        uv run --project track-builder python track-builder/plot_track.py spa --out spa.png --terrain
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import cast

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import cm, colormaps, colors
from mpl_toolkits.mplot3d import proj3d
from mpl_toolkits.mplot3d.axes3d import Axes3D

TRACKS_DIR = Path(__file__).resolve().parent.parent / "public" / "tracks"
LABEL_LEVELS = 4  # stem heights to choose from when names would overlap


def load(track_id: str) -> dict:
    path = TRACKS_DIR / f"{track_id}.json"
    if not path.exists():
        raise SystemExit(f"{path} not found; run build_track.py {track_id} first")
    return json.loads(path.read_text())


def plot(track: dict, *, exaggeration: float, terrain: bool):
    c = track["centerline"]
    x, y, z = (np.array(c[k]) for k in "xyz")
    heading, bank = np.array(c["heading"]), np.array(c["bank"])
    wl, wr = np.array(c["widthLeft"]), np.array(c["widthRight"])
    s = np.arange(len(x)) * track["ds"]

    # track edges: offset along the left normal, tilted by the camber
    nx, ny = -np.sin(heading), np.cos(heading)
    left = np.c_[x + wl * nx, y + wl * ny, z + wl * np.tan(bank)]
    right = np.c_[x - wr * nx, y - wr * ny, z - wr * np.tan(bank)]
    # close the loop so the ribbon has no gap at start/finish
    left, right, zc = np.vstack([left, left[:1]]), np.vstack([right, right[:1]]), np.append(z, z[0])

    fig = plt.figure(figsize=(13, 10))
    ax = cast(Axes3D, fig.add_subplot(projection="3d"))
    norm = colors.Normalize(z.min(), z.max())

    if terrain:
        t = track["terrain"]
        gx = t["x0"] + np.arange(t["nx"]) * t["step"]
        gy = t["y0"] + np.arange(t["ny"]) * t["step"]
        GX, GY = np.meshgrid(gx, gy)
        GZ = np.array(t["z"]).reshape(t["ny"], t["nx"])
        # sink the terrain slightly so it doesn't poke through the track
        ax.plot_surface(GX, GY, GZ - 3, cmap="Greys", alpha=0.25, linewidth=0,
                        rstride=1, cstride=1, antialiased=False, zorder=0)

    # the track surface as a ribbon between the two edges, coloured by height
    RX = np.vstack([left[:, 0], right[:, 0]])
    RY = np.vstack([left[:, 1], right[:, 1]])
    RZ = np.vstack([left[:, 2], right[:, 2]])
    ax.plot_surface(RX, RY, RZ, facecolors=colormaps["viridis"](norm(np.vstack([zc, zc]))),
                    rstride=1, cstride=1, linewidth=0, antialiased=False, shade=False)
    ax.plot(left[:, 0], left[:, 1], left[:, 2], color="k", lw=0.5)
    ax.plot(right[:, 0], right[:, 1], right[:, 2], color="k", lw=0.5)

    span = z.max() - z.min()
    stem = 0.2 * span  # height of the shortest label stem
    zlo, zhi = z.min(), z.max() + stem * (LABEL_LEVELS + 0.5)
    if terrain:
        zlo, zhi = min(zlo, GZ.min() - 3), max(zhi, GZ.max())
    ax.set_zlim(zlo, zhi)

    # equal scale in x and y; z stretched so the elevation is visible
    xr, yr = (np.ptp(gx), np.ptp(gy)) if terrain else (np.ptp(x), np.ptp(y))
    ax.set_box_aspect((xr, yr, (zhi - zlo) * exaggeration), zoom=1.0 if terrain else 1.2)
    ax.set_xlabel("east [m]")
    ax.set_ylabel("north [m]")
    ax.set_zlabel("height [m]")
    ax.view_init(elev=35, azim=-60)
    fig.colorbar(cm.ScalarMappable(norm=norm, cmap="viridis"), ax=ax, shrink=0.5, pad=0.08,
                 label="track height above sea level [m]")
    ax.set_title(f"{track['name']}  ·  {track['length'] / 1000:.3f} km, "
                 f"{span:.0f} m elevation range (height ×{exaggeration:g})")
    fig.tight_layout()

    # labels: a stem rising from the track to the name. Where names would overlap on
    # screen, the later one gets a taller stem. Placement is worked out for the initial
    # view, so the layout must be fixed (drawn once) before projecting.
    fig.canvas.draw()
    ax.autoscale(False)
    renderer = fig.canvas.get_renderer()  # type: ignore[attr-defined]
    proj = ax.get_proj()

    def to_screen(px: float, py: float, pz: float) -> np.ndarray:
        u, v, _ = proj3d.proj_transform(px, py, pz, proj)
        return ax.transData.transform((u, v))

    labels = [(0, "Start / Finish", "crimson")] + [
        (int(np.argmin(np.abs(s - c["s"]))), c["name"], "black") for c in track["corners"]
    ]
    boxes: list[tuple[float, float, float, float]] = []
    for i, text, color in labels:
        probe = fig.text(0, 0, text, fontsize=9, fontweight="bold")
        bb = probe.get_window_extent(renderer)
        probe.remove()
        for level in range(LABEL_LEVELS):
            top = z[i] + stem * (1 + level)
            cx, cy = to_screen(x[i], y[i], top + 0.08 * stem)
            box = (cx - bb.width / 2 - 4, cy - 2, cx + bb.width / 2 + 4, cy + bb.height + 2)
            if not any(box[0] < b[2] and b[0] < box[2] and box[1] < b[3] and b[1] < box[3]
                       for b in boxes):
                break
        boxes.append(box)
        ax.plot([x[i], x[i]], [y[i], y[i]], [z[i], top], color=color, lw=1)
        ax.scatter(x[i], y[i], z[i], color=color, s=18, depthshade=False)
        ax.text(x[i], y[i], top + 0.08 * stem, text, color=color, fontsize=9,
                ha="center", va="bottom", fontweight="bold")
    return fig


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="3D plot of a built track.")
    ap.add_argument("track", help="track id, e.g. spa")
    ap.add_argument("--out", type=Path, help="save to this image file instead of opening a window")
    ap.add_argument("--exaggeration", type=float, default=3.0, help="vertical scale factor (default 3)")
    ap.add_argument("--terrain", action="store_true", help="draw the surrounding terrain")
    args = ap.parse_args()

    fig = plot(load(args.track), exaggeration=args.exaggeration, terrain=args.terrain)
    if args.out:
        fig.savefig(args.out, dpi=150)
        print(f"wrote {args.out}")
    else:
        plt.show()

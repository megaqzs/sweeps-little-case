"""Pictures of an optimized sweep, drawn in the case frame (the open end
is X = 0 and the board leaves towards -X)."""

from pathlib import Path

import numpy as np
from shapely.geometry import LineString
from shapely.geometry.base import BaseGeometry

from .. import svg
from ..outline import Outline, case_frame
from .optimizer import SweepResult, place_board


def write_svg(result: SweepResult, outline: Outline, path: Path) -> Path:
    """An SVG with the layers Outline.from_svg() reads (swept_area and
    pcb_outline), so it can be edited in Inkscape and used as the outline,
    plus the board where it ends up and its path, for reference."""
    place = case_frame(result.direction, result.open_end)
    trajectory = LineString(result.poses()[:, :2] + result.pivot)
    layers: dict[str, tuple[BaseGeometry, str]] = {"swept_area": (outline.swept, "#f97316")}
    if outline.board is not None:
        layers["pcb_outline"] = (outline.board, "#16a34a")
    layers["board_end"] = (place(result.board_at(-1)), "#2563eb")
    layers["path"] = (place(trajectory), "#1d4ed8")
    return svg.write_layers(path, layers)


def write_gif(result: SweepResult, path: Path, fps: int = 30, max_frames: int = 240) -> Path:
    """An animation of the board leaving the case along the optimized path."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter

    place = case_frame(result.direction, result.open_end)
    poses = result.poses()
    frame_index = np.linspace(0, len(poses) - 1, min(max_frames, len(poses))).round().astype(int)
    frames = poses[frame_index]
    swept = place(result.swept)
    start, end = place(result.board_at(0)), place(result.board_at(-1))
    pivots = np.asarray(place(LineString(poses[:, :2] + result.pivot)).coords)

    fig, ax = plt.subplots(figsize=(9, 7))
    ax.set_aspect("equal")
    ax.set_title("Optimized path out of the case")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Y (mm)")
    ax.grid(alpha=0.2)

    def fill(geom, **style):
        return [ax.fill(*g.exterior.xy, **style)[0] for g in getattr(geom, "geoms", [geom])]

    fill(swept, color="#f97316", alpha=0.25, edgecolor="#ea580c", linewidth=0.8)
    fill(start, color="#16a34a", alpha=0.5, edgecolor="#15803d", linewidth=0.8)
    fill(end, color="#2563eb", alpha=0.15, edgecolor="#1d4ed8", linewidth=0.8)
    ax.axvline(0, color="#6b7280", linewidth=0.8, linestyle=":")
    minx, miny, maxx, maxy = np.array([g.bounds for g in (swept, start, end)]).T
    margin = 0.05 * max(maxx.max() - minx.min(), maxy.max() - miny.min())
    ax.set_xlim(minx.min() - margin, maxx.max() + margin)
    ax.set_ylim(miny.min() - margin, maxy.max() + margin)

    trail, = ax.plot([], [], "--", color="#2563eb", linewidth=1.2)
    text = ax.text(0.02, 0.97, "", transform=ax.transAxes, verticalalignment="top")
    moving = []

    def update(i):
        nonlocal moving
        for patch in moving:
            patch.remove()
        pose = frames[i]
        moving = fill(place(place_board(result.board, result.pivot, pose)),
                      color="#2563eb", alpha=0.8, edgecolor="#1d4ed8", linewidth=0.8)
        trail.set_data(pivots[: frame_index[i] + 1, 0], pivots[: frame_index[i] + 1, 1])
        text.set_text(f"Frame {i + 1}/{len(frames)}\nAngle {np.degrees(pose[2]):.1f}°")
        return moving + [trail, text]

    animation = FuncAnimation(fig, update, frames=len(frames), interval=1000 / fps, blit=False)
    path.parent.mkdir(parents=True, exist_ok=True)
    animation.save(path, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return path

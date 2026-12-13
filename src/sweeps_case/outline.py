"""The 2D outline the case is built around.

Case frame: mm, the open end of the pocket is the line X = 0, the pocket
extends towards +X, and the board leaves towards -X. The body is
extruded along Z.
"""

from dataclasses import dataclass
from pathlib import Path
from typing import cast

import numpy as np
import shapely
from shapely.affinity import translate
from shapely.geometry.base import BaseGeometry

from . import svg
from .geometry import Area, as_area
from .params import Case


@dataclass(frozen=True)
class Outline:
    swept: Area                  # everything the board passes through inside the case
    board: Area | None = None    # the board at rest, for the fit check
    source: str = ""

    @classmethod
    def from_svg(cls, path: str | Path, layer: str = "swept_area", board_layer: str | None = "pcb_outline") -> "Outline":
        """An outline drawn in an SVG, already placed with its open end at X = 0."""
        swept = svg.read_layer(path, layer)
        board = None
        if board_layer and board_layer in svg.layer_names(path):
            board = svg.read_layer(path, board_layer)
        return cls(swept=swept, board=board, source=f"{path} (layer {layer})")

    @classmethod
    def from_sweep(cls, result, simplify_tolerance: float) -> "Outline":
        """The swept area of an optimized path, moved into the case frame."""
        place = case_frame(result.direction, result.open_end)
        swept = simplify_outside(place(result.swept), simplify_tolerance)
        # Simplifying grows the outline a little on every side: trim it back
        # to the open end
        _, y0, x1, y1 = swept.bounds
        swept = as_area(swept.intersection(shapely.box(0, y0 - 1, x1 + 1, y1 + 1)))
        return cls(swept=swept, board=place(result.board_at(0)), source="optimized sweep")

    def open_end_span(self) -> tuple[float, float]:
        """(start, width) in Y of the opening at the open end."""
        x0 = self.swept.bounds[0]
        edge = self.swept.intersection(shapely.box(x0 - 1, -1e6, x0 + 0.01, 1e6))
        if edge.is_empty:
            raise ValueError("outline has no opening at its open end")
        _, y0, _, y1 = edge.bounds
        return y0, y1 - y0


def case_frame(direction, open_end: float):
    """A function that rotates and moves geometry so the board leaves
    along -X and the open end, open_end along direction, lands on X = 0."""
    d = np.asarray(direction, dtype=float)
    d /= np.linalg.norm(d)
    angle = np.pi - np.arctan2(d[1], d[0])   # turns direction onto -X
    c, s = np.cos(angle), np.sin(angle)
    rotation = np.array([[c, -s], [s, c]])
    # After turning, the open end is at -open_end on the X axis
    shift = np.array([open_end, 0.0])

    def place[G: BaseGeometry](geom: G) -> G:
        # transform() only moves coordinates, so the kind of geometry is kept
        return cast(G, shapely.transform(geom, lambda xy: xy @ rotation.T + shift))

    return place


def offset(area: Area, distance: float, mitre_limit: float) -> Area:
    """Grow an outline by distance, keeping corners sharp like OpenSCAD's offset(delta=)."""
    return as_area(area.buffer(distance, join_style="mitre", mitre_limit=mitre_limit))


def simplify_outside(area: Area, tolerance: float) -> Area:
    """Fewer vertices, without cutting into the original anywhere."""
    if tolerance <= 0:
        return area
    simple = as_area(offset(area, tolerance, mitre_limit=10).simplify(tolerance, preserve_topology=True))
    if area.difference(simple).area > 1e-9:
        simple = as_area(simple.union(area))
    return simple


@dataclass(frozen=True)
class Profiles:
    pocket: Area     # the outline plus pocket_outset of clearance
    outer: Area      # outside of the walls

    @classmethod
    def build(cls, outline: Outline, case: Case) -> "Profiles":
        pocket = translate(offset(outline.swept, case.pocket_outset, case.mitre_limit), -case.pocket_outset)
        return cls(pocket=pocket, outer=offset(pocket, case.wall_thickness, case.mitre_limit))

    def width_at(self, x: float) -> tuple[float, float]:
        """(start, end) in Y of the outside of the walls at X = x."""
        _, y0, _, y1 = self.outer.bounds
        cut = self.outer.intersection(shapely.LineString([(x, y0 - 1), (x, y1 + 1)]))
        if cut.is_empty:
            raise ValueError(f"the case has no wall at X = {x:g}")
        _, start, _, end = cut.bounds
        return start, end


def fit_problems(outline: Outline, profiles: Profiles, tolerance: float = 1e-3) -> list[str]:
    """Ways the pocket fails to hold the board, as readable messages."""
    problems = []
    outside = outline.swept.difference(profiles.pocket).area
    if outside > tolerance:
        problems.append(f"{outside:.3f} mm² of the swept outline is outside the pocket")
    if outline.board is not None:
        outside = outline.board.difference(profiles.pocket).area
        if outside > tolerance:
            problems.append(f"{outside:.3f} mm² of the board at rest is outside the pocket")
    return problems

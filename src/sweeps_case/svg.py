"""Read and write outlines in SVG files.

Coordinates are in mm with Y up and the origin at the bottom-left corner
of the page, the same frame OpenSCAD's import() uses. SVG pixels are
1/96 inch.
"""

from collections.abc import Mapping
from pathlib import Path

import numpy as np
import shapely
import svgelements as se
from shapely.geometry import Polygon
from shapely.geometry.base import BaseGeometry

from .geometry import Area, as_area

MM_PER_PX = 25.4 / 96
INKSCAPE_LABEL = "{http://www.inkscape.org/namespaces/inkscape}label"


def _layers(svg: se.SVG) -> list[tuple[str, se.Group]]:
    """(name, group) for each Inkscape layer, outer layers first."""
    layers = []
    for element in svg.elements():
        if isinstance(element, se.Group):
            label = (element.values or {}).get(INKSCAPE_LABEL)
            if label is not None:
                layers.append((str(label), element))
    return layers


def layer_names(path: str | Path) -> list[str]:
    return [name for name, _ in _layers(se.SVG.parse(str(path), reify=True, ppi=96))]


def read_layer(path: str | Path, layer: str, tolerance: float = 0.01) -> Area:
    """The filled area of the shapes in an Inkscape layer.

    Closed subpaths combine with the even-odd rule, so a subpath inside
    another makes a hole. Curves are split into lines no further than
    tolerance (mm) from the curve.
    """
    svg = se.SVG.parse(str(path), reify=True, ppi=96)
    groups = [group for name, group in _layers(svg) if name == layer]
    if not groups:
        raise ValueError(
            f"{path}: no layer named {layer!r} (layers: {', '.join(layer_names(path)) or 'none'})"
        )

    page_height = float(svg.height)
    tolerance_px = tolerance / MM_PER_PX
    areas = []
    for group in groups:
        for shape in group.select(lambda e: isinstance(e, se.Shape)):
            area = _filled_area(se.Path(shape), tolerance_px)
            if not area.is_empty:
                areas.append(area)
    if not areas:
        raise ValueError(f"{path}: layer {layer!r} has no closed shapes")

    area = shapely.union_all(areas)
    # SVG pixels with Y down -> mm with Y up from the bottom of the page
    return as_area(shapely.transform(
        area, lambda xy: np.column_stack([xy[:, 0], page_height - xy[:, 1]]) * MM_PER_PX
    ))


def _filled_area(path: se.Path, tolerance: float) -> BaseGeometry:
    area = Polygon()
    for subpath in path.as_subpaths():
        points = _flatten(se.Path(subpath), tolerance)
        if len(points) >= 3:
            ring = shapely.make_valid(Polygon(points))
            area = area.symmetric_difference(ring)
    return area


def _point(p: se.Point | None) -> complex:
    # complex(p) works but gives numpy's complex type, which Python deprecates there
    if p is None or p.x is None or p.y is None:
        raise ValueError("SVG path has a point without coordinates")
    return complex(float(p.x), float(p.y))


def _flatten(path: se.Path, tolerance: float) -> list[tuple[float, float]]:
    points = []
    for segment in path.segments():
        if isinstance(segment, (se.Move, se.Line, se.Close)):
            points.append(_point(segment.end))
        else:
            points.extend(_subdivide(segment, 0.0, 1.0, tolerance))
    return [(p.real, p.imag) for p in points]


def _subdivide(segment, t0: float, t1: float, tolerance: float, depth: int = 0) -> list[complex]:
    """Points along a curve, ending at t1, close enough to it to be joined by lines."""
    a = _point(segment.point(t0))
    b = _point(segment.point(t1))
    tm = (t0 + t1) / 2
    m = _point(segment.point(tm))
    chord = b - a
    if abs(chord) > 1e-12:
        error = abs((m - a).real * chord.imag - (m - a).imag * chord.real) / abs(chord)
    else:
        error = abs(m - a)
    # Always split twice, so an S-shaped curve isn't mistaken for a line
    if depth >= 2 and (error <= tolerance or depth >= 16):
        return [b]
    return _subdivide(segment, t0, tm, tolerance, depth + 1) + _subdivide(segment, tm, t1, tolerance, depth + 1)


def write_layers(path: str | Path, layers: Mapping[str, tuple[BaseGeometry, str]], margin: float = 5.0) -> Path:
    """Write an SVG, in mm, with one Inkscape layer per (geometry, colour).

    Polygons are filled; lines are drawn as strokes. read_layer() reads
    the polygons back in the same frame.
    """
    path = Path(path)
    everything = shapely.union_all([g for g, _ in layers.values()])
    _, _, maxx, maxy = everything.bounds
    # The page's corner is the origin, as read_layer() expects, so anything
    # at negative X or Y sits off the page; Inkscape still shows it
    width = max(maxx, 0) + margin
    height = max(maxy, 0) + margin

    def ring_d(coords) -> str:
        pts = [f"{x:.5f},{height - y:.5f}" for x, y in coords]
        return "M " + " L ".join(pts) + " Z"

    def element(geom: BaseGeometry, colour: str) -> str:
        parts = []
        for g in getattr(geom, "geoms", [geom]):
            if isinstance(g, Polygon):
                d = " ".join(ring_d(r.coords) for r in [g.exterior, *g.interiors])
                parts.append(f'<path d="{d}" fill="{colour}" fill-opacity="0.5" fill-rule="evenodd" stroke="none"/>')
            elif g.geom_type == "LineString":
                pts = " ".join(f"{x:.5f},{height - y:.5f}" for x, y in g.coords)
                parts.append(f'<polyline points="{pts}" fill="none" stroke="{colour}" stroke-width="0.3" stroke-dasharray="1 0.5"/>')
        return "\n    ".join(parts)

    out = [
        '<?xml version="1.0" encoding="UTF-8"?>',
        '<svg xmlns="http://www.w3.org/2000/svg" '
        'xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape" '
        f'width="{width:.5f}mm" height="{height:.5f}mm" viewBox="0 0 {width:.5f} {height:.5f}">',
    ]
    for i, (name, (geom, colour)) in enumerate(layers.items(), 1):
        out.append(f'  <g inkscape:groupmode="layer" id="layer{i}" inkscape:label="{name}">')
        out.append(f"    {element(geom, colour)}")
        out.append("  </g>")
    out.append("</svg>")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text("\n".join(out) + "\n", encoding="utf-8")
    return path

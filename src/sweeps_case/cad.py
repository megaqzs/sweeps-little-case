"""Turn shapely outlines into build123d shapes, and narrow build123d's types."""

from build123d import Compound, Face, Part, Sketch, Wire, extrude
from shapely.geometry import Polygon

from .geometry import Area, as_polygon


def _wire(ring) -> Wire:
    points = list(ring.coords)[:-1]   # shapely repeats the first point at the end
    return Wire.make_polygon([(x, y, 0) for x, y in points], close=True)


def face(polygon: Polygon) -> Face:
    """The polygon, holes included, in the XY plane."""
    return Face(_wire(polygon.exterior), [_wire(h) for h in polygon.interiors])


def extrude_area(area: Area, height: float) -> Part:
    """Extrude an outline up +Z, whichever way it winds. It must be in one
    piece: a case outline in several would make a case in several."""
    return extrude(face(as_polygon(area)), height, dir=(0, 0, 1))


# build123d types +, - and & as returning Compound | Wire. A shape combined
# with shapes of its kind (or a list of them) comes back as that kind, or as
# a Compound when the result is in separate pieces.

def _not_one(shape, kind: str) -> TypeError:
    if isinstance(shape, Compound):
        return TypeError(f"expected one {kind}, but the result is in separate pieces")
    return TypeError(f"expected a {kind}, got a {type(shape).__name__}")


def as_part(shape) -> Part:
    if not isinstance(shape, Part):
        raise _not_one(shape, "Part")
    return shape


def as_sketch(shape) -> Sketch:
    if not isinstance(shape, Sketch):
        raise _not_one(shape, "Sketch")
    return shape

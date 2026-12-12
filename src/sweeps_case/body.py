"""The case body: the outline extruded, with the pocket, the lid slot, the
rail grooves and the detent notches cut out of it."""

import shapely
from build123d import Align, Box, Cylinder, Part, Pos, Rot

from .cad import as_part, extrude_area
from .geometry import Area, as_area
from .layout import Layout
from .outline import Profiles

MIN = (Align.MIN, Align.MIN, Align.MIN)


def pocket_cutout(profiles: Profiles, layout: Layout) -> Area:
    """The pocket, extended past X = 0 to make the slot the lid sits in.

    It removes the open end's wall between the top and bottom plates. The
    slot runs the full width in Y, so the lid can slide out of either
    side, and stops at X = clearance, so the lid's inner face clears the
    ends of the side walls.
    """
    _, y0, _, y1 = profiles.outer.bounds
    slot = shapely.box(layout.end_x - 1, y0 - 1, layout.c, y1 + 1)
    return as_area(profiles.pocket.union(slot))


def rail_grooves(profiles: Profiles, layout: Layout) -> list[Part]:
    """Grooves in the bottom and top plates, running the full width in Y."""
    lid, c = layout.p.lid, layout.c
    _, y0, _, y1 = profiles.outer.bounds
    x, width = layout.tongue_x0 - c, lid.rail_width + 2 * c
    eps = 0.01
    bottom = Pos(x, y0 - 1, layout.slot_z0 - lid.rail_depth) * Box(width, y1 - y0 + 2, lid.rail_depth + eps, align=MIN)
    top = Pos(x, y0 - 1, layout.slot_z1 - eps) * Box(width, y1 - y0 + 2, lid.rail_depth + eps, align=MIN)
    return [bottom, top]


def detent_notches(layout: Layout) -> list[Part]:
    """Round notches in the bottom lip where the lid's bumps rest when closed."""
    det = layout.p.detent
    x0 = layout.end_x - 1
    length = layout.tongue_x0 - x0
    radius = det.radius + det.notch_clearance
    return [
        Pos(x0, y, layout.bump_cz) * Rot(0, 90, 0)
        * Cylinder(radius, length, align=(Align.CENTER, Align.CENTER, Align.MIN))
        for y in layout.detent_ys
    ]


def build_body(profiles: Profiles, layout: Layout) -> Part:
    case = layout.p.case
    body = extrude_area(profiles.outer, layout.total_height)
    body = as_part(body - Pos(0, 0, case.bottom_thickness) * extrude_area(pocket_cutout(profiles, layout), case.pocket_height))
    return as_part(body - [*rail_grooves(profiles, layout), *detent_notches(layout)])

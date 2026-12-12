"""The sliding lid.

A vertical plate in the YZ plane. Its inner half (X = -rail_width .. 0)
is taller than its outer half: the extra height top and bottom forms the
tongues that run in the grooves.

Near each lower corner a slot frees a cantilever arm along the bottom
edge. The arm carries a bump under the lid's outer half that rides on
the body's bottom lip and drops into a notch when the lid is closed.

The 2D sketches are drawn on Plane.YZ, so sketch (x, y) is (Y, Z), and
extruded along +X.
"""

from build123d import Align, Circle, Part, Plane, Pos, Rectangle, Sketch, extrude

from .cad import as_part, as_sketch
from .layout import Layout

MIN = (Align.MIN, Align.MIN)
EPS = 0.01


def _yz_slab(sketch: Sketch, x_from: float, x_to: float) -> Part:
    return extrude(Plane.YZ.offset(x_from) * sketch, x_to - x_from)


def flex_slot(layout: Layout, y_end: float, direction: int) -> Sketch:
    """The slot that frees one detent arm; direction is +1 at the -Y end
    of the lid, -1 at the +Y end. The slot ends in a half circle at the
    arm's root, which spreads the bending stress there."""
    det = layout.p.detent
    zc = layout.arm_top + det.slot / 2
    outside = y_end - direction                    # starts past the end of the lid
    root = y_end + direction * (det.inset + det.arm_length)
    slot = Pos((outside + root) / 2, zc) * Rectangle(abs(root - outside), det.slot)
    return as_sketch(slot + Pos(root, zc) * Circle(det.slot / 2))


def flex_slots(layout: Layout) -> list[Sketch]:
    return [flex_slot(layout, layout.lid_y0, 1), flex_slot(layout, layout.lid_y1, -1)]


def detent_bumps(layout: Layout) -> list[Sketch]:
    """The part of each bump circle that hangs below the lid."""
    r, h = layout.p.detent.radius, layout.bump_height

    def bump(y: float) -> Sketch:
        circle = Pos(y, layout.bump_cz) * Circle(r)
        below = Pos(y - r, layout.lid_bottom - h - 1) * Rectangle(2 * r, h + 1 + EPS, align=MIN)
        return as_sketch(circle & below)

    return [bump(y) for y in layout.detent_ys]


def lid_outer(layout: Layout) -> Sketch:
    """Full width; clears the slot floor and ceiling by the clearance."""
    c, width = layout.c, layout.lid_y1 - layout.lid_y0
    plate = Pos(layout.lid_y0, layout.slot_z0 + c) * Rectangle(width, layout.p.case.pocket_height - 2 * c, align=MIN)
    return as_sketch(as_sketch(plate + detent_bumps(layout)) - flex_slots(layout))


def lid_inner(layout: Layout) -> Sketch:
    """Reaches into the grooves top and bottom (the tongues)."""
    c, lid, width = layout.c, layout.p.lid, layout.lid_y1 - layout.lid_y0
    height = layout.p.case.pocket_height + 2 * lid.rail_depth - 2 * c
    plate = Pos(layout.lid_y0, layout.slot_z0 - lid.rail_depth + c) * Rectangle(width, height, align=MIN)
    return as_sketch(plate - flex_slots(layout))


def build_lid(layout: Layout) -> Part:
    """The lid in its closed position."""
    outer = _yz_slab(lid_outer(layout), layout.lid_x0, layout.tongue_x0 + EPS)
    inner = _yz_slab(lid_inner(layout), layout.tongue_x0, 0)
    return as_part(outer + inner)

"""The 3D parts, compared with what kb-container.scad produced for the same
outline (OpenSCAD 2021.01, with only the swept_area layer in the SVG)."""

from dataclasses import replace
from functools import cache

import pytest
from build123d import Location
from shapely.geometry import LineString, Polygon

from sweeps_case.model import Model
from sweeps_case.outline import Outline
from sweeps_case.params import Lid, Params

# kb-container.scad's hand-typed opening, so the parts match its output
SCAD_PARAMS = replace(Params(), lid=Lid(span=(14.29375, 80.602)))


@cache
def model() -> Model:
    return Model(SCAD_PARAMS, Outline.from_svg("swept.svg"))


def test_body_matches_openscad():
    body = model().body
    assert body.is_valid and len(body.solids()) == 1
    assert body.volume == pytest.approx(79944.6, rel=1e-4)
    bb = body.bounding_box()
    assert (bb.min.X, bb.min.Y, bb.min.Z) == pytest.approx((-3.084, -3.08, 0), abs=0.01)
    assert (bb.max.X, bb.max.Y, bb.max.Z) == pytest.approx((116.75, 99.10, 45.5), abs=0.01)


def test_lid_matches_openscad():
    lid = model().lid_print()
    assert lid.is_valid and len(lid.solids()) == 1
    assert lid.volume == pytest.approx(8903.89, rel=1e-5)
    bb = lid.bounding_box()
    # Laid flat on the bed, inner face down
    assert (bb.min.X, bb.min.Y, bb.min.Z) == pytest.approx((0, 0, 0), abs=1e-6)
    assert (bb.max.X, bb.max.Y, bb.max.Z) == pytest.approx((43, 86.802, 2.5), abs=1e-3)


def test_closed_lid_does_not_touch_the_body():
    assert (model().body & model().lid).volume < 1e-6
    assert model().problems() == []


@pytest.mark.parametrize("dy", [-30, 5, 30])
def test_only_the_detent_bumps_catch_when_the_lid_slides(dy):
    # The slot and grooves run the full width, so sliding along Y is free
    # apart from the bumps riding up out of their notches (the arms flex)
    lay = model().layout
    overlap = model().body & model().lid.moved(Location((0, dy, 0)))
    assert overlap.volume > 0
    bb = overlap.bounding_box()
    assert bb.min.Z >= lay.lid_bottom - lay.bump_height - 1e-6
    assert bb.max.Z <= lay.slot_z0 + 1e-6


def test_lid_slides_clear_once_out():
    assert (model().body & model().lid.moved(Location((0, 150, 0)))).volume < 1e-6


def test_lid_cannot_be_pulled_straight_out():
    # The tongues sit in the grooves, so moving the lid out along -X collides
    lid, body = model().lid, model().body
    assert (body & lid.moved(Location((-1, 0, 0)))).volume > 1


def test_section_is_cut_through_the_first_detent():
    section = model().section()
    y = model().layout.detent_ys[0]
    for part in section.children:
        assert part.bounding_box().min.Y == pytest.approx(y, abs=1e-6)


# The side walls meet the open end at 45°, so the outside of the walls
# flares out past the opening there, as with an optimized outline
FLARED = Outline(Polygon([(0, 10), (0, 80), (20, 60), (70, 60), (70, 30), (20, 30)]), source="flared")


@pytest.mark.parametrize("outline", [FLARED, Outline.from_svg("swept.svg")], ids=["flared", "swept.svg"])
def test_lid_ends_flush_with_the_walls_at_its_outer_face(outline):
    m = Model(Params(), outline)
    lay = m.layout
    walls = m.profiles.outer.intersection(LineString([(lay.lid_x0, -1e3), (lay.lid_x0, 1e3)]))
    assert (lay.lid_y0, lay.lid_y1) == pytest.approx((walls.bounds[1], walls.bounds[3]), abs=1e-9)
    bb = m.lid.bounding_box()
    assert (bb.min.Y, bb.max.Y) == pytest.approx((lay.lid_y0, lay.lid_y1), abs=1e-6)
    assert m.problems() == []

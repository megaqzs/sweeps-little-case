import numpy as np
import pytest
import shapely
from shapely.geometry import Point, Polygon

from sweeps_case.outline import Outline, Profiles, case_frame, fit_problems, simplify_outside
from sweeps_case.params import Case


def test_simplify_outside_never_cuts_in():
    angles = np.linspace(0, 2 * np.pi, 2000, endpoint=False)
    radius = 30 + 0.02 * np.sin(angles * 150)                 # a finely wrinkled circle
    wrinkled = Polygon(np.column_stack([radius * np.cos(angles), radius * np.sin(angles)]))
    simple = simplify_outside(wrinkled, 0.05)
    assert wrinkled.difference(simple).area < 1e-9
    assert shapely.get_num_coordinates(simple) < shapely.get_num_coordinates(wrinkled) / 5
    assert simple.area - wrinkled.area < 0.1 * wrinkled.length   # grew by under 0.1 mm


@pytest.mark.parametrize("direction", [(-1, 0), (1, 0), (0, 1), (0.6, -0.8)])
def test_case_frame_puts_the_open_end_on_x_zero(direction):
    d = np.array(direction, dtype=float)
    open_end = 7.0
    on_open_end = Point(*(d * open_end))
    inside = Point(*(d * (open_end - 5)))      # behind the open end, inside the case
    place = case_frame(direction, open_end)
    assert place(on_open_end).x == pytest.approx(0)
    assert place(inside).x == pytest.approx(5)
    # The board leaves towards -X
    assert place(Point(*(d * (open_end + 1)))).x == pytest.approx(-1)


def test_opening_is_measured_from_the_outline():
    # kb-container.scad had lid_offset = 14.29375 and lid_width = 80.602 typed in
    start, width = Outline.from_svg("swept.svg").open_end_span()
    assert start == pytest.approx(14.2686, abs=1e-3)
    assert width == pytest.approx(80.6027, abs=1e-3)


def test_fit_check_catches_a_board_outside_the_pocket():
    outline = Outline.from_svg("swept.svg")
    assert outline.board is not None
    # The hand-drawn outline misses about 1 mm² of the board...
    assert outline.board.difference(outline.swept).area == pytest.approx(1.05, abs=0.05)
    # ...which the default clearance covers, but no clearance does not
    assert fit_problems(outline, Profiles.build(outline, Case())) == []
    problems = fit_problems(outline, Profiles.build(outline, Case(pocket_outset=0)))
    assert len(problems) == 1 and "board at rest" in problems[0]


def test_profiles_grow_by_the_outset_and_the_wall():
    square = Outline(swept=shapely.box(0, 0, 10, 10))
    profiles = Profiles.build(square, Case(pocket_outset=0.5, wall_thickness=2))
    assert profiles.pocket.bounds == pytest.approx((-0.5, -0.5, 10.5, 10.5))
    assert profiles.outer.bounds == pytest.approx((-2.5, -2.5, 12.5, 12.5))
    assert profiles.outer.area == pytest.approx(15**2)       # corners stay sharp

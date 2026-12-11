import pytest
from shapely.geometry import Polygon

from sweeps_case import svg


def test_board_outline_is_read_as_vectors_in_mm():
    board = svg.read_layer("object.svg", "pcb_outline")
    assert isinstance(board, Polygon)
    minx, miny, maxx, maxy = board.bounds
    assert maxx - minx == pytest.approx(113.66, abs=0.01)
    assert maxy - miny == pytest.approx(94.56, abs=0.01)


def test_layers_land_where_openscad_puts_them():
    # The hand-drawn outline's open end sits at X = 0, and the lid rectangle
    # (4 mm wide, 80.602 mm tall) just outside it
    swept = svg.read_layer("swept.svg", "swept_area")
    lid = svg.read_layer("swept.svg", "lid")
    assert swept.bounds[0] == pytest.approx(0.0175, abs=1e-3)
    minx, miny, maxx, maxy = lid.bounds
    assert maxx - minx == pytest.approx(4.0, abs=1e-3)
    assert maxy - miny == pytest.approx(80.602, abs=1e-3)
    assert maxx == pytest.approx(swept.bounds[0], abs=1e-3)


def test_only_the_named_layer_is_read():
    # OpenSCAD 2021.01 ignores layer= and imports every layer; this must not
    swept = svg.read_layer("swept.svg", "swept_area")
    assert swept.bounds[0] > 0


def test_missing_layer_names_the_layers_there_are():
    with pytest.raises(ValueError, match="swept_area, lid"):
        svg.read_layer("swept.svg", "no_such_layer")


def test_written_layers_read_back_in_place(tmp_path):
    swept = svg.read_layer("swept.svg", "swept_area")
    shifted = Polygon([(-4, 10), (0, 10), (0, 20), (-4, 20)])   # off the page, like the lid
    path = svg.write_layers(tmp_path / "out.svg", {"a": (swept, "#f00"), "b": (shifted, "#00f")})
    # Within a micron (svgelements' mm-to-px factor is off in the 7th digit)
    assert svg.read_layer(path, "a").hausdorff_distance(swept) < 1e-3
    assert svg.read_layer(path, "b").hausdorff_distance(shifted) < 1e-3

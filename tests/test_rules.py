from dataclasses import replace

import pytest

from sweeps_case.layout import DesignError, Layout
from sweeps_case.outline import Outline
from sweeps_case.params import Case, Detent, Lid, Params

OUTLINE = Outline.from_svg("swept.svg")


def test_default_design_passes():
    assert Layout.build(Params(), OUTLINE).problems() == []


@pytest.mark.parametrize("change, message", [
    (dict(lid=Lid(rail_width=2.5)), "rail_width must be smaller"),
    (dict(lid=Lid(rail_depth=2.0)), "less than 0.6 mm of plate"),
    (dict(case=Case(wall_thickness=1.0)), "outer rail lip"),
    (dict(lid=Lid(rail_depth=0.9)), "bump is taller than the tongue"),
    (dict(detent=Detent(radius=0.9)), "radius must be at least"),
    (dict(detent=Detent(inset=1.0)), "overhangs the end of the lid"),
    (dict(detent=Detent(slot=0.7)), "slot must be bigger"),
    (dict(detent=Detent(arm_length=40)), "arms are too long"),
])
def test_each_rule_catches_its_mistake(change, message):
    params = replace(Params(), **change)
    with pytest.raises(DesignError) as error:
        Layout.build(params, OUTLINE)
    assert any(message in problem for problem in error.value.problems)


def test_all_broken_rules_are_reported_together():
    params = replace(Params(), lid=Lid(rail_depth=2.0), detent=Detent(arm_length=40))
    with pytest.raises(DesignError) as error:
        Layout.build(params, OUTLINE)
    assert len(error.value.problems) == 2


def test_lid_span_can_be_set_by_hand():
    layout = Layout.build(replace(Params(), lid=Lid(span=(14.29375, 80.602))), OUTLINE)
    assert (layout.lid_offset, layout.lid_width) == (14.29375, 80.602)

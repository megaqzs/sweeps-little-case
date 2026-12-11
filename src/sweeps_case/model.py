"""The whole case: builds the parts and the views used to export or check them."""

from dataclasses import dataclass
from functools import cached_property

from build123d import Align, Box, Color, Compound, Part, Pos, Rot

from .body import build_body
from .layout import Layout
from .lid import build_lid
from .outline import Outline, Profiles, fit_problems
from .params import Params

PARTS = ("body", "lid", "assembly", "section")


@dataclass
class Model:
    params: Params
    outline: Outline

    @cached_property
    def profiles(self) -> Profiles:
        return Profiles.build(self.outline, self.params.case)

    @cached_property
    def layout(self) -> Layout:
        return Layout.build(self.params, self.outline)

    @cached_property
    def body(self) -> Part:
        return build_body(self.profiles, self.layout)

    @cached_property
    def lid(self) -> Part:
        """In its closed position."""
        return build_lid(self.layout)

    def lid_print(self) -> Part:
        """Laid flat with the inner face on the bed: the tongues print on
        the bed and the bumps and arms are in-plane, so nothing overhangs."""
        lay = self.layout
        lid_p = lay.p.lid
        return Pos(-(lay.slot_z0 - lid_p.rail_depth + lay.c), -lay.lid_y0, 0) * Rot(0, 90, 0) * self.lid

    def assembly(self) -> Compound:
        body, lid = self.body, self.lid
        body.label, body.color = "body", Color("gainsboro")
        lid.label, lid.color = "lid", Color("darkorange")
        return Compound(label="case", children=[body, lid])

    def section(self) -> Compound:
        """Cut through the first detent: shows both tongues, the arm and the bump."""
        y = self.layout.detent_ys[0]
        bb = self.body.bounding_box()
        keep = Pos(bb.min.X - 10, y, bb.min.Z - 10) * Box(
            bb.size.X + 20, bb.max.Y - y + 10, bb.size.Z + 20, align=(Align.MIN, Align.MIN, Align.MIN)
        )
        body, lid = self.body & keep, self.lid & keep
        body.label, body.color = "body", Color("gainsboro")
        lid.label, lid.color = "lid", Color("darkorange")
        return Compound(label="section", children=[body, lid])

    def part(self, name: str):
        """A part by name, as exported: the lid comes ready to print."""
        match name:
            case "body":
                return self.body
            case "lid":
                return self.lid_print()
            case "assembly":
                return self.assembly()
            case "section":
                return self.section()
        raise ValueError(f"unknown part {name!r}; choose from {', '.join(PARTS)}")

    def problems(self) -> list[str]:
        """Design rules, then the fit of the board, then the lid against the body."""
        rules = Layout.build(self.params, self.outline, check=False).problems()
        problems = rules + fit_problems(self.outline, self.profiles)
        if rules:
            return problems   # the parts can't be built until the rules pass
        overlap = (self.body & self.lid).volume
        if overlap > 1e-6:
            problems.append(f"the closed lid overlaps the body by {overlap:.4f} mm³")
        return problems

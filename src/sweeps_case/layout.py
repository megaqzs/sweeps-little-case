"""Dimensions derived from the parameters and the outline, and the design
rules they must satisfy."""

import math
from dataclasses import dataclass

from .outline import Outline, Profiles
from .params import Params


class DesignError(ValueError):
    def __init__(self, problems: list[str]):
        self.problems = problems
        super().__init__("design rules broken:\n  - " + "\n  - ".join(problems))


@dataclass(frozen=True)
class Layout:
    p: Params
    lid_offset: float     # Y where the opening starts at the open end
    lid_width: float      # Y width of the opening
    lid_y0: float         # Y range of the lid
    lid_y1: float

    @classmethod
    def build(cls, params: Params, outline: Outline, check: bool = True) -> "Layout":
        if params.lid.span:
            # As kb-container.scad had it: the lid ends flush with side
            # walls that meet the open end square
            offset, width = params.lid.span
            end_wall = params.case.pocket_outset + params.case.wall_thickness
            y0, y1 = offset - end_wall, offset + width + end_wall
        else:
            # The lid's ends are flush with the outside of the walls where
            # its outer face is, whatever angle the walls meet the open end
            # at. A lid that stands proud of the end of the case (a rule
            # reports that) is measured just inside the end instead.
            offset, width = outline.open_end_span()
            profiles = Profiles.build(outline, params.case)
            face = max(-params.lid.thickness, profiles.outer.bounds[0] + 0.01)
            y0, y1 = profiles.width_at(face)
            y0_0, y1_0 = profiles.width_at(0)
        layout = cls(params, offset, width, max(y0, y0_0), min(y1, y1_0))
        if check and (problems := layout.problems()):
            raise DesignError(problems)
        return layout

    # --- Body -------------------------------------------------------------

    @property
    def c(self) -> float:
        return self.p.lid.clearance

    @property
    def end_wall(self) -> float:
        """Material outside the outline at the open end."""
        return self.p.case.wall_thickness

    @property
    def end_x(self) -> float:
        """Outer face of the open end."""
        return -self.end_wall

    @property
    def total_height(self) -> float:
        case = self.p.case
        return case.bottom_thickness + case.pocket_height + case.top_thickness

    @property
    def slot_z0(self) -> float:
        """Floor of the lid slot."""
        return self.p.case.bottom_thickness

    @property
    def slot_z1(self) -> float:
        """Ceiling of the lid slot."""
        return self.p.case.bottom_thickness + self.p.case.pocket_height

    # --- Lid --------------------------------------------------------------

    @property
    def lid_x0(self) -> float:
        """Outer face of the lid (the inner face is X = 0)."""
        return -self.p.lid.thickness

    @property
    def tongue_x0(self) -> float:
        """The tongue fills X = tongue_x0 .. 0."""
        return -self.p.lid.rail_width

    # --- Detents ----------------------------------------------------------

    @property
    def lid_bottom(self) -> float:
        """Underside of the lid's outer half."""
        return self.slot_z0 + self.c

    @property
    def bump_height(self) -> float:
        # The lid floats +/- c in Z, so add that back
        return self.p.detent.depth + 2 * self.c

    @property
    def bump_cz(self) -> float:
        return self.lid_bottom - self.bump_height + self.p.detent.radius

    @property
    def detent_ys(self) -> tuple[float, float]:
        inset = self.p.detent.inset
        return self.lid_y0 + inset, self.lid_y1 - inset

    @property
    def arm_top(self) -> float:
        return self.lid_bottom + self.p.detent.arm_height

    # --- Rules ------------------------------------------------------------

    def problems(self) -> list[str]:
        case, lid, det = self.p.case, self.p.lid, self.p.detent
        rules = [
            (lid.rail_width < lid.thickness,
             "rail_width must be smaller than the lid thickness"),
            (lid.rail_depth <= min(case.bottom_thickness, case.top_thickness) - 0.6,
             "rail_depth leaves less than 0.6 mm of plate behind the groove"),
            (self.end_wall - lid.rail_width - self.c >= 0.8,
             "outer rail lip is under 0.8 mm: reduce rail_width or thicken the wall"),
            (self.bump_height <= lid.rail_depth,
             "detent bump is taller than the tongue: reduce detent depth or raise rail_depth"),
            (det.radius >= self.bump_height,
             "detent radius must be at least detent depth + 2 * lid clearance"),
            (det.radius < self.bump_height
             or math.sqrt(det.radius**2 - (det.radius - self.bump_height) ** 2) < det.inset,
             "detent bump overhangs the end of the lid: raise detent inset"),
            (det.slot >= det.depth + 0.3,
             "detent slot must be bigger than detent depth so the arm can flex"),
            (2 * (det.inset + det.arm_length) < self.lid_y1 - self.lid_y0 - 10,
             "detent arms are too long for this lid"),
        ]
        return [message for ok, message in rules if not ok]

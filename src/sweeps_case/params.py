"""User parameters. Edit the defaults here to change the design.

All lengths are in mm. The values match kb-container.scad, where these
settings came from.
"""

from dataclasses import dataclass, field
from pathlib import Path


@dataclass(frozen=True)
class Case:
    pocket_outset: float = 0.6       # clearance added around the swept outline
    pocket_height: float = 40.5       # inside height of the pocket (Z)
    wall_thickness: float = 2.5
    bottom_thickness: float = 2.5
    top_thickness: float = 2.5
    # Sharp corners are kept when offsetting outlines, like OpenSCAD's
    # offset(delta=); corners sharper than this ratio get bevelled.
    mitre_limit: float = 10.0
    # Simplification of the optimizer's outline, which has thousands of
    # tiny edges. Only ever grows the outline, never cuts into it.
    simplify_tolerance: float = 0.05


@dataclass(frozen=True)
class Lid:
    thickness: float = 2.5
    clearance: float = 0.25
    # A tongue on the inner half of the lid's top and bottom edges slides
    # in a groove in the top and bottom plates (the lid moves along Y only)
    rail_width: float = 1.25         # tongue thickness in X
    rail_depth: float = 1.5          # how far the tongue reaches into each plate
    # None sizes the lid to the case: its ends are flush with the outside
    # of the walls at its outer face. Or the opening at X = 0 as (start,
    # width), as kb-container.scad had it typed in: the lid then ends a
    # wall's thickness (plus pocket_outset) past it on each side.
    span: tuple[float, float] | None = None


@dataclass(frozen=True)
class Detent:
    """A sprung arm at each lower corner of the lid, with a bump that drops
    into a notch in the body's bottom lip when the lid is closed."""
    depth: float = 0.5               # how far the bump drops into its notch (= spring travel)
    radius: float = 1.5              # bump radius: larger gives a gentler click
    inset: float = 3.0               # bump centre distance from the end of the lid
    arm_length: float = 18.0         # bump to root of the arm: longer is softer
    arm_height: float = 1.0          # arm height above the tongue: taller is stiffer
    slot: float = 1.0                # gap above the arm that lets it flex
    notch_clearance: float = 0.1     # notch radius minus bump radius


@dataclass(frozen=True)
class Sweep:
    """Search for the motion that takes the board out of the case while
    sweeping the least area. The pocket is the area swept.

    The board pivots on its centroid. The defaults were converted from the
    pixel-based settings of path_optimize.py (1 px = 0.1424 mm there).
    """
    object_svg: Path = Path("object.svg")
    object_layer: str = "pcb_outline"
    flatten_tolerance: float = 0.01  # max error when turning SVG curves into lines

    direction: tuple[float, float] = (-1.0, 0.0)   # the board leaves along this
    start_angle: float = 0.0                       # radians
    # The path ends when the board's trailing edge is this far past the
    # opening. 0 ends it the moment the board is clear: past that, the
    # motion no longer changes the pocket.
    end_margin: float = 0.0
    target_offset: tuple[float, float] = (0.0, -14.2)  # sideways shift of the first guess
    waypoints: int = 20

    lambda_length: float = 0.14      # cost per mm of travel, in mm² of swept area
    lambda_rotation: float = 0.02    # cost per radian of rotation, in mm²
    monotonic: bool = True           # waypoints may not move back towards the case

    # Poses are sampled so no point of the board moves further than this
    # between one and the next (rotation included)
    max_step: float = 0.43
    min_samples_per_segment: int = 6

    # "cobyqa" (derivative-free) or "gradient" (SLSQP with the analytic
    # gradient of the swept area, see sweep/gradient.py: far fewer evaluations)
    method: str = "gradient"
    max_iterations: int = 200
    initial_trust_radius: float = 7.0
    # COBYQA stops once its steps are this small: mm for positions, and the
    # same scale for angles (a radian counts as a tenth of the board's perimeter)
    final_trust_radius: float = 0.01


@dataclass(frozen=True)
class Params:
    case: Case = field(default_factory=Case)
    lid: Lid = field(default_factory=Lid)
    detent: Detent = field(default_factory=Detent)
    sweep: Sweep = field(default_factory=Sweep)

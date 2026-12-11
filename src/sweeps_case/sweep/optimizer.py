"""Find a rigid motion that takes the board out of the case while sweeping
the least area. The case's pocket is the area swept.

The board starts at rest and the path ends once the board is entirely
past its own leading edge (the open end), measured along the exit
direction (plus end_margin, 0 by default). Only the motion up to there
shapes the pocket, so every waypoint but the last must stop short of that,
and only the part of the sweep before the open end counts. The end pose,
angle included, is free.

A path is a list of waypoints (x, y, angle): the pivot's offset from where
it starts and the board's rotation about the pivot. The board moves
straight between waypoints while turning at a steady rate.
"""

import time
from dataclasses import dataclass, field

import numpy as np
import shapely
from scipy.optimize import LinearConstraint, NonlinearConstraint, minimize
from shapely.geometry import Polygon

from ..geometry import Area, as_area, as_polygon
from ..params import Sweep


@dataclass
class SweepResult:
    board: Polygon               # outline at rest, before start_angle, mm with Y up
    pivot: np.ndarray            # the board turns about this point
    direction: np.ndarray        # unit vector the board leaves along
    open_end: float              # board's leading edge along direction, at rest
    waypoints: np.ndarray        # (n, 3) x, y, angle; row 0 is the start
    max_step: float
    min_samples: int
    success: bool = False
    objective: float = float("nan")
    message: str = ""
    evaluations: int = 0
    seconds: float = 0.0
    swept: Area = field(init=False)

    def __post_init__(self):
        self.swept = swept_area(self.board, self.pivot, self.poses(), self.direction, self.open_end)

    def poses(self) -> np.ndarray:
        return sample_poses(self.waypoints, self.board, self.pivot, self.max_step, self.min_samples)

    def board_at(self, waypoint: int) -> Polygon:
        return place_board(self.board, self.pivot, self.waypoints[waypoint])


def _rotations(angles: np.ndarray) -> np.ndarray:
    c, s = np.cos(angles), np.sin(angles)
    return np.stack([np.stack([c, -s], -1), np.stack([s, c], -1)], -2)    # (m, 2, 2)


def place_board(board: Polygon, pivot, pose) -> Polygon:
    rotation = _rotations(np.array([pose[2]]))[0]
    pivot = np.asarray(pivot)
    return as_polygon(shapely.transform(board, lambda xy: (xy - pivot) @ rotation.T + pivot + pose[:2]))


def _reach(board: Polygon, pivot) -> float:
    """Distance from the pivot to the board's furthest point."""
    return float(np.linalg.norm(np.asarray(board.exterior.coords) - pivot, axis=1).max())


def sample_poses(waypoints, board: Polygon, pivot, max_step: float, min_samples: int) -> np.ndarray:
    """Poses along the path, close enough that no point of the board moves
    more than max_step between one and the next."""
    reach = _reach(board, pivot)
    chunks = []
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        travel = np.linalg.norm(b[:2] - a[:2]) + reach * abs(b[2] - a[2])
        n = max(min_samples, int(np.ceil(travel / max_step)))
        t = np.arange(n)[:, None] / n
        chunks.append(a + t * (b - a))
    chunks.append(waypoints[-1:])
    return np.concatenate(chunks)


def swept_area(board: Polygon, pivot, poses: np.ndarray, direction, open_end: float) -> Area:
    """Union of the board at every pose, keeping only what lies on the
    case's side of the open end."""
    ring = np.asarray(board.exterior.coords)                      # holes don't matter here
    pivot = np.asarray(pivot)
    # (points, 2) @ (poses, 2, 2) -> (poses, points, 2)
    placed = (ring - pivot) @ _rotations(poses[:, 2]).transpose(0, 2, 1) + pivot + poses[:, None, :2]
    d = np.asarray(direction)
    # Poses where the board is wholly past the open end add nothing
    inside = (placed @ d).min(axis=1) < open_end
    if not inside.any():
        return Polygon()
    union = shapely.union_all(shapely.polygons(placed[inside]))

    # A large box on the case side of the line through open_end
    normal = np.array([-d[1], d[0]])
    size = 10 * (max(np.ptp(placed[..., 0]), np.ptp(placed[..., 1])) + 1)
    origin = d * open_end
    case_side = Polygon([
        origin + normal * size, origin - normal * size,
        origin - normal * size - d * size, origin + normal * size - d * size,
    ])
    return as_area(union.intersection(case_side))


def trailing_edges(waypoints: np.ndarray, hull: np.ndarray, pivot, direction) -> np.ndarray:
    """How far along direction the back of the board is at each waypoint.

    hull is the board's convex hull relative to the pivot; each waypoint's
    own angle turns it.
    """
    angles = waypoints[:, 2]
    c, s = np.cos(angles), np.sin(angles)
    d = np.asarray(direction)
    # (R p) . d == p . (R^T d)
    turned = np.stack([c * d[0] + s * d[1], -s * d[0] + c * d[1]], axis=1)   # (n, 2)
    return (hull @ turned.T).min(axis=0) + (np.asarray(pivot) + waypoints[:, :2]) @ d


def projected_bounds(geom, direction) -> tuple[float, float]:
    coords = np.asarray(geom.convex_hull.exterior.coords)
    projections = coords @ direction
    return projections.min(), projections.max()


def optimize(board: Polygon, params: Sweep, log=print) -> SweepResult:
    direction = np.asarray(params.direction, dtype=float)
    direction /= np.linalg.norm(direction)
    pivot = np.asarray(board.centroid.coords[0])
    start = np.array([0.0, 0.0, params.start_angle])
    at_rest = place_board(board, pivot, start)
    trailing, leading = projected_bounds(at_rest, direction)

    # Scale angles so a radian weighs about as much as a tenth of the board's perimeter
    angle_scale = board.minimum_rotated_rectangle.length / 10
    # Fewer points make each evaluation faster; the final result uses the exact board
    rough_board = as_polygon(board.simplify(0.02))
    hull = np.asarray(as_polygon(board.convex_hull).exterior.coords) - pivot
    n = params.waypoints

    def waypoints_from(x: np.ndarray) -> np.ndarray:
        nodes = x.reshape(n, 3).copy()
        nodes[:, 2] /= angle_scale
        return np.vstack([start, nodes])

    best = {"value": np.inf, "area": np.nan}
    evaluations = 0
    started = time.monotonic()

    def objective(x: np.ndarray) -> float:
        nonlocal evaluations
        path = waypoints_from(x)
        poses = sample_poses(path, rough_board, pivot, params.max_step, params.min_samples_per_segment)
        area = swept_area(rough_board, pivot, poses, direction, leading).area
        length = np.linalg.norm(np.diff(path[:, :2], axis=0), axis=1).sum()
        rotation = np.abs(np.diff(path[:, 2])).sum()
        value = area + params.lambda_length * length + params.lambda_rotation * rotation
        evaluations += 1
        if value < best["value"]:
            best.update(value=value, area=area)
        if evaluations % 500 == 0:
            log(f"  {evaluations} evaluations, {time.monotonic() - started:.0f} s: "
                f"best objective {best['value']:.1f} (swept area {best['area']:.1f} mm²)")
        return value

    def clearances(x: np.ndarray) -> np.ndarray:
        """How far past end_margin the board is beyond the open end, at each
        waypoint after the start."""
        # Called far more often than the objective, so kept cheap
        return trailing_edges(waypoints_from(x)[1:], hull, pivot, direction) - leading - params.end_margin

    # The last waypoint is clear and the others are not: a path that cleared
    # earlier would spend its remaining waypoints where they shape nothing
    clear_lower = np.full(n, -np.inf)
    clear_lower[-1] = 0
    clear_upper = np.zeros(n)
    clear_upper[-1] = np.inf
    constraints: list[NonlinearConstraint | LinearConstraint] = [
        NonlinearConstraint(clearances, clear_lower, clear_upper)]
    if params.monotonic:
        # Each waypoint is no further back along direction than the one
        # before (to within 0.01 mm). This is linear in the variables, so
        # COBYQA gets it as such and needn't model it from samples.
        steps = np.zeros((n, 3 * n))
        for i in range(n):
            steps[i, 3 * i:3 * i + 2] = direction
            if i:
                steps[i, 3 * (i - 1):3 * (i - 1) + 2] = -direction
        constraints.append(LinearConstraint(steps, -1e-2, np.inf))

    # First guess: a straight line to just past the end margin
    target = direction * (leading - trailing + params.end_margin) + np.asarray(params.target_offset)
    t = (np.arange(n) + 1)[:, None] / n
    initial = np.hstack([t * target, np.full((n, 1), angle_scale * params.start_angle)])

    log(f"Optimizing {n} waypoints ({3 * n} variables), up to {params.max_iterations} iterations")
    solution = minimize(
        objective,
        initial.ravel(),
        method="COBYQA",
        constraints=constraints,
        options={
            "maxiter": params.max_iterations,
            "initial_tr_radius": params.initial_trust_radius,
            "final_tr_radius": params.final_trust_radius,
            "feasibility_tol": 1e-4,
        },
    )
    return SweepResult(
        board=board,
        pivot=pivot,
        direction=direction,
        open_end=leading,
        waypoints=waypoints_from(solution.x),
        max_step=params.max_step,
        min_samples=params.min_samples_per_segment,
        success=bool(solution.success),
        objective=float(solution.fun),
        message=str(solution.message),
        evaluations=evaluations,
        seconds=time.monotonic() - started,
    )

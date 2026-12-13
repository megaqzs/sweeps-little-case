"""Analytic gradient of the swept area, and a gradient-based optimizer.

The swept area is the area of the union of the board placed at every pose,
cut at the open end. Moving the board at pose i changes that area only
along the part of its outline that lies on the union's boundary: the
outline minus everything the other poses cover. With v the velocity of
the outline and n its outward normal,

    dA = integral over the exposed arcs of v . n ds

Both motions a pose has make that integrand an exact differential, so each
exposed arc's contribution depends only on its two ends, the points where
the board's outline crosses the rest of the union (or the open end):

* translation: n ds = J dp with J(dx, dy) = (dy, -dx) on a CCW ring, so an
  arc from a to b contributes J(b - a). The chord a->b, turned onto its
  normal.
* rotation about the pivot c: v = (-(p - c)_y, (p - c)_x), and
  v . n ds = -d(|p - c|^2) / 2. Along the chord's line, take the point t
  where it is tangent to a circle about c (the foot of the perpendicular
  from c). With la, lb the signed distances of a and b from t along the
  chord, a turn by alpha sweeps the triangles (c, t, a) and (c, t, b) by
  la*la*alpha/2 and lb*lb*alpha/2, so the arc contributes (la^2 - lb^2)/2.
  The signs make alpha's direction count.

The union of the other poses comes from a forward pass (prefix unions) and
a backward pass (suffix unions): everything but pose i is prefix[i - 1] ∪
suffix[i + 1], clipped to pose i's bounding box first so the union stays
small.
"""

import time

import numpy as np
import shapely
from scipy.optimize import LinearConstraint, NonlinearConstraint, minimize
from shapely.geometry import Polygon

from ..geometry import as_polygon
from ..params import Sweep
from .optimizer import SweepResult, _reach, _rotations, place_board, projected_bounds

_EMPTY = Polygon()


def sample_poses_with_weights(waypoints: np.ndarray, board: Polygon, pivot, max_step: float, min_samples: int):
    """sample_poses, plus how each pose depends on the waypoints.

    Returns poses (m, 3), and for each pose the index of the waypoint it
    starts from and its fraction t of the way to the next one:
    pose = (1 - t) * waypoints[k] + t * waypoints[k + 1].
    """
    reach = _reach(board, pivot)
    poses, segment, fraction = [], [], []
    for k, (a, b) in enumerate(zip(waypoints[:-1], waypoints[1:])):
        travel = np.linalg.norm(b[:2] - a[:2]) + reach * abs(b[2] - a[2])
        n = max(min_samples, int(np.ceil(travel / max_step)))
        t = np.arange(n) / n
        poses.append(a + t[:, None] * (b - a))
        segment.append(np.full(n, k))
        fraction.append(t)
    poses.append(waypoints[-1:])
    # The last pose is the last waypoint: t = 1 along the last segment
    segment.append([len(waypoints) - 2])
    fraction.append([1.0])
    return np.concatenate(poses), np.concatenate(segment), np.concatenate(fraction)


def _case_side(direction, open_end: float, placed: np.ndarray) -> Polygon:
    """Large boxes on each side of the line through the open end."""
    placed_poly = Polygon(placed)
    normal = np.array([-direction[1], direction[0]])
    y0, y1 = projected_bounds(placed_poly, direction)
    x0, x1 = projected_bounds(placed_poly, normal)
    origin = direction * open_end
    return Polygon([
        origin + normal * x0, origin + normal * x1,
        direction*y0 + normal*x1, direction*y0 + normal*x0,
    ])


def _passes(polygons: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Forward and backward unions: prefix[i] = P0 ∪ .. ∪ Pi and
    suffix[i] = Pi ∪ .. ∪ Pm-1."""
    m = len(polygons)
    prefix = np.empty(m, dtype=object)
    suffix = np.empty(m, dtype=object)
    prefix[0], suffix[-1] = polygons[0], polygons[-1]
    for i in range(1, m):
        prefix[i] = shapely.union(prefix[i - 1], polygons[i])
        suffix[m - 1 - i] = shapely.union(suffix[m - i], polygons[m - 1 - i])
    return prefix, suffix


def swept_area_and_gradient(board: Polygon, pivot, poses: np.ndarray, direction, open_end: float):
    """Swept area (as swept_area(...).area) and its gradient with respect
    to every pose, (m, 3): d/dx, d/dy, d/dangle."""
    ring = np.asarray(shapely.orient_polygons(board).exterior.coords)   # CCW
    pivot = np.asarray(pivot)
    d = np.asarray(direction)
    placed = (ring - pivot) @ _rotations(poses[:, 2]).transpose(0, 2, 1) + pivot + poses[:, None, :2]
    gradient = np.zeros_like(poses, dtype=float)

    # Poses wholly past the open end add nothing, and nudging them doesn't either
    inside = np.flatnonzero((placed @ d).min(axis=1) < open_end)
    if not len(inside):
        return 0.0, gradient
    placed = placed[inside]
    polygons = shapely.polygons(placed)
    rings = shapely.linearrings(placed)

    prefix, suffix = _passes(polygons)
    case_side = _case_side(d, open_end, prefix[-1])
    area = shapely.intersection(prefix[-1], case_side).area

    # Everything but pose i, only where pose i is
    before = np.concatenate([[_EMPTY], prefix[:-1]])
    after = np.concatenate([suffix[1:], [_EMPTY]])
    lo = placed.min(axis=1) - 1e-6*open_end
    hi = placed.max(axis=1) + 1e-6*open_end
    boxes = shapely.box(lo[:, 0], lo[:, 1], hi[:, 0], hi[:, 1])
    others = shapely.union(shapely.intersection(before, boxes), shapely.intersection(after, boxes))

    # The arcs of each outline on the swept area's boundary. Line
    # differences keep the ring's direction, so they still run CCW.
    exposed = shapely.intersection(shapely.difference(rings, others), case_side)
    arcs, owner = shapely.get_parts(exposed, return_index=True)
    # A whole ring left exposed (a LinearRing) has no ends and adds nothing
    lines = (shapely.get_type_id(arcs) == 1) & ~shapely.is_empty(arcs)
    arcs, owner = arcs[lines], owner[lines]
    if not len(arcs):
        return area, gradient
    a = shapely.get_coordinates(shapely.get_point(arcs, 0))
    b = shapely.get_coordinates(shapely.get_point(arcs, -1))

    # the chord vectors, used to calculate the rotation and translation gradients
    chord = b - a

    # Translation: the chord turned onto its normal
    d_xy = np.stack([chord[:, 1], -chord[:, 0]], axis=1)

    # Rotation about the pivot, which travels with the pose
    centre = pivot + poses[inside[owner], :2]
    length = np.linalg.norm(chord, axis=1)
    u = np.divide(chord, length[:, None], out=np.zeros_like(chord), where=length[:, None] > 0)
    # calculate the tangent point by projecting the centre of the rotation onto the ray
    # and adding it to an origin on the ray
    # uses the small angle identity of sin(x)=x,
    # and the triangle area identity l1*l2*sin(alpha)/2
    # to compute the gradient of the area change by
    # representing rotation with triangles from the
    # tangent point which remains on the line for small angles
    tangent = a + ((centre - a) * u).sum(axis=1)[:, None] * u
    la = np.linalg.norm(a - tangent, axis=1)
    lb = np.linalg.norm(b - tangent, axis=1)
    d_angle = la * la / 2 - lb * lb / 2

    np.add.at(gradient, (inside[owner], slice(0, 2)), d_xy)
    np.add.at(gradient[:, 2], inside[owner], d_angle)
    return area, gradient


def waypoint_gradient(pose_gradient: np.ndarray, segment: np.ndarray, fraction: np.ndarray, n_waypoints: int):
    """Chain a per-pose gradient back to the waypoints the poses lie between."""
    out = np.zeros((n_waypoints, 3))
    np.add.at(out, segment, (1 - fraction)[:, None] * pose_gradient)
    np.add.at(out, segment + 1, fraction[:, None] * pose_gradient)
    return out


def _smooth_abs(x, eps=1e-6):
    r = np.sqrt(x * x + eps * eps)
    return r - eps, x / r


def optimize_gradient(board: Polygon, params: Sweep, log=print) -> SweepResult:
    """optimize(), with SLSQP and the analytic gradient instead of COBYQA."""
    direction = np.asarray(params.direction, dtype=float)
    direction /= np.linalg.norm(direction)
    pivot = np.asarray(board.centroid.coords[0])
    start = np.array([0.0, 0.0, params.start_angle])
    trailing, leading = projected_bounds(place_board(board, pivot, start), direction)

    angle_scale = board.minimum_rotated_rectangle.length / 10
    rough_board = as_polygon(board.simplify(0.02))
    hull = np.asarray(as_polygon(board.convex_hull).exterior.coords) - pivot
    n = params.waypoints

    def waypoints_from(x):
        nodes = x.reshape(n, 3).copy()
        nodes[:, 2] /= angle_scale
        return np.vstack([start, nodes])

    def to_x(grad_waypoints):
        g = grad_waypoints[1:].copy()          # the start is fixed
        g[:, 2] /= angle_scale
        return g.ravel()

    best = {"value": np.inf, "area": np.nan}
    evaluations = 0
    started = time.monotonic()

    def objective(x):
        nonlocal evaluations
        path = waypoints_from(x)
        poses, segment, fraction = sample_poses_with_weights(
            path, rough_board, pivot, params.max_step, params.min_samples_per_segment)
        area, pose_grad = swept_area_and_gradient(rough_board, pivot, poses, direction, leading)
        grad = waypoint_gradient(pose_grad, segment, fraction, n + 1)

        steps = np.diff(path[:, :2], axis=0)
        lengths = np.sqrt((steps ** 2).sum(axis=1) + 1e-12)
        unit = steps / lengths[:, None]
        grad[1:, :2] += params.lambda_length * unit
        grad[:-1, :2] -= params.lambda_length * unit
        turns, d_turns = _smooth_abs(np.diff(path[:, 2]))
        grad[1:, 2] += params.lambda_rotation * d_turns
        grad[:-1, 2] -= params.lambda_rotation * d_turns

        value = area + params.lambda_length * lengths.sum() + params.lambda_rotation * turns.sum()
        evaluations += 1
        if value < best["value"]:
            best.update(value=value, area=area)
        if evaluations % 20 == 0:
            log(f"  {evaluations} evaluations, {time.monotonic() - started:.0f} s: "
                f"best objective {best['value']:.1f} (swept area {best['area']:.1f} mm²)")
        return value, to_x(grad)

    def clearances(x):
        path = waypoints_from(x)[1:]
        c, s = np.cos(path[:, 2]), np.sin(path[:, 2])
        turned = np.stack([c * direction[0] + s * direction[1], -s * direction[0] + c * direction[1]], axis=1)
        return (hull @ turned.T).min(axis=0) + (pivot + path[:, :2]) @ direction - leading - params.end_margin

    def clearance_jacobian(x):
        path = waypoints_from(x)[1:]
        c, s = np.cos(path[:, 2]), np.sin(path[:, 2])
        turned = np.stack([c * direction[0] + s * direction[1], -s * direction[0] + c * direction[1]], axis=1)
        back = hull[(hull @ turned.T).argmin(axis=0)]                       # (n, 2) the trailing hull point
        # d/dangle of (R p) . d, with R' p = (-s px - c py, c px - s py)
        d_angle = (-s * back[:, 0] - c * back[:, 1]) * direction[0] + (c * back[:, 0] - s * back[:, 1]) * direction[1]
        jac = np.zeros((n, 3 * n))
        rows = np.arange(n)
        jac[rows, 3 * rows] = direction[0]
        jac[rows, 3 * rows + 1] = direction[1]
        jac[rows, 3 * rows + 2] = d_angle / angle_scale
        return jac

    clear_lower = np.full(n, -np.inf)
    clear_lower[-1] = 0
    clear_upper = np.zeros(n)
    clear_upper[-1] = np.inf
    constraints: list = [NonlinearConstraint(clearances, clear_lower, clear_upper, jac=clearance_jacobian)]
    if params.monotonic:
        steps = np.zeros((n, 3 * n))
        for i in range(n):
            steps[i, 3 * i:3 * i + 2] = direction
            if i:
                steps[i, 3 * (i - 1):3 * (i - 1) + 2] = -direction
        constraints.append(LinearConstraint(steps, -1e-2, np.inf))

    target = direction * (leading - trailing + params.end_margin) + np.asarray(params.target_offset)
    t = (np.arange(n) + 1)[:, None] / n
    initial = np.hstack([t * target, np.full((n, 1), angle_scale * params.start_angle)])

    log(f"Optimizing {n} waypoints ({3 * n} variables) with SLSQP and the analytic gradient")
    solution = minimize(objective, initial.ravel(), jac=True, method="SLSQP", constraints=constraints,
                        options={"maxiter": params.max_iterations, "ftol": 1e-6})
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

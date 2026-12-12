"""The path optimizer, on a small L-shaped board so it runs quickly."""

from dataclasses import replace
from functools import cache

import numpy as np
import pytest
from shapely.affinity import translate
from shapely.geometry import Polygon

from sweeps_case.outline import Outline
from sweeps_case.params import Sweep
from sweeps_case.sweep import cache as sweep_cache
from sweeps_case.sweep.optimizer import optimize, place_board, sample_poses, swept_area, trailing_edges

BOARD = Polygon([(0, 0), (40, 0), (40, 25), (25, 25), (25, 15), (0, 15)])
PARAMS = Sweep(waypoints=4, max_iterations=40, end_margin=5, target_offset=(0, 0),
               max_step=1.0, initial_trust_radius=3)


@cache
def result():
    return optimize(BOARD, PARAMS, log=lambda *_: None)


def test_board_ends_past_the_open_end_by_the_margin():
    r = result()
    end = r.board_at(-1)
    trailing = (np.asarray(end.exterior.coords) @ r.direction).min()
    assert trailing - r.open_end >= PARAMS.end_margin - 1e-3


def test_the_path_ends_when_the_board_first_clears():
    # Waypoints past the opening shape nothing, so only the last one may be there
    r = result()
    backs = np.array([(np.asarray(r.board_at(i).exterior.coords) @ r.direction).min()
                      for i in range(len(r.waypoints))])
    assert (backs[:-1] - r.open_end <= PARAMS.end_margin + 1e-3).all()


def test_trailing_edges_follow_each_waypoints_angle():
    pivot = np.asarray(BOARD.centroid.coords[0])
    hull = np.asarray(BOARD.exterior.coords) - pivot   # the full outline has the same back as its hull
    direction = np.array([-0.6, 0.8])
    waypoints = np.array([[0, 0, 0], [-10, 3, 0.8], [-30, 5, -2.4], [-31, 5, np.pi]])
    expected = [(np.asarray(place_board(BOARD, pivot, w).exterior.coords) @ direction).min()
                for w in waypoints]
    np.testing.assert_allclose(trailing_edges(waypoints, hull, pivot, direction), expected, atol=1e-9)


def test_waypoints_never_move_back():
    # path_optimize.py passed the end constraint twice and never used this one
    r = result()
    steps = np.diff(r.waypoints[:, :2], axis=0) @ r.direction
    assert steps.min() >= -1e-2 - 1e-6


def test_swept_area_holds_the_board_and_stays_in_the_case():
    r = result()
    assert BOARD.difference(r.swept).area < 1e-6
    # Nothing past the open end (direction is -X, open end at X = 0)
    assert r.swept.bounds[0] >= -1e-9


def test_outline_in_the_case_frame():
    outline = Outline.from_sweep(result(), simplify_tolerance=0.05)
    assert outline.board is not None
    assert outline.swept.bounds[0] == pytest.approx(0, abs=1e-6)
    assert outline.board.difference(outline.swept).area < 1e-6


def test_no_point_of_the_board_jumps_further_than_max_step():
    # Sampling counted only the pivot's travel before, so a turn could leave
    # gaps at the far end of the board
    pivot = np.asarray(BOARD.centroid.coords[0])
    waypoints = np.array([[0, 0, 0], [-10, 0, 0.8], [-30, 5, -0.4]])
    poses = sample_poses(waypoints, BOARD, pivot, max_step=0.5, min_samples=2)
    corners = np.array([place_board(BOARD, pivot, p).exterior.coords for p in poses])
    jumps = np.linalg.norm(np.diff(corners, axis=0), axis=2).max(axis=1)
    assert jumps.max() <= 0.5 + 1e-9


def test_poses_past_the_open_end_add_nothing():
    pivot = np.asarray(BOARD.centroid.coords[0])
    poses = np.array([[0, 0, 0], [-100, 0, 0]])
    area = swept_area(BOARD, pivot, poses, (-1, 0), open_end=0)
    assert area.symmetric_difference(BOARD).area < 1e-9


def test_results_are_cached_and_reloaded(tmp_path, monkeypatch):
    first = sweep_cache.cached_optimize(BOARD, PARAMS, tmp_path, log=lambda *_: None)
    assert len(list(tmp_path.glob("sweep-*.json"))) == 1

    def fail(*_, **__):
        raise AssertionError("optimized again instead of using the cache")

    monkeypatch.setattr(sweep_cache, "optimize", fail)
    again = sweep_cache.cached_optimize(BOARD, PARAMS, tmp_path, log=lambda *_: None)
    np.testing.assert_array_equal(again.waypoints, first.waypoints)
    assert again.swept.symmetric_difference(first.swept).area < 1e-9


def test_cache_key_follows_what_changes_the_result():
    key = sweep_cache.cache_key(BOARD, PARAMS)
    assert sweep_cache.cache_key(BOARD, replace(PARAMS, object_svg="elsewhere.svg")) == key
    assert sweep_cache.cache_key(BOARD, replace(PARAMS, end_margin=6)) != key
    moved = translate(BOARD, 0.001)
    assert sweep_cache.cache_key(moved, PARAMS) != key


def test_gradient_matches_finite_differences():
    from sweeps_case.sweep.gradient import sample_poses_with_weights, swept_area_and_gradient, waypoint_gradient

    pivot = np.asarray(BOARD.centroid.coords[0])
    waypoints = np.array([[0, 0, 0], [-12, 4, 0.3], [-30, -6, -0.2], [-60, 2, 0.5]])
    poses, segment, fraction = sample_poses_with_weights(waypoints, BOARD, pivot, 1.0, 4)
    np.testing.assert_allclose(poses, sample_poses(waypoints, BOARD, pivot, 1.0, 4))

    area, pose_gradient = swept_area_and_gradient(BOARD, pivot, poses, (-1, 0), 0.0)
    assert area == pytest.approx(swept_area(BOARD, pivot, poses, (-1, 0), 0.0).area)
    analytic = waypoint_gradient(pose_gradient, segment, fraction, len(waypoints))

    def area_at(w):   # same samples, moved with the waypoints
        p = (1 - fraction)[:, None] * w[segment] + fraction[:, None] * w[segment + 1]
        return swept_area(BOARD, pivot, p, (-1, 0), 0.0).area

    h = 1e-4
    for k in range(1, len(waypoints)):
        for j in range(3):
            up, down = waypoints.copy(), waypoints.copy()
            up[k, j] += h
            down[k, j] -= h
            assert analytic[k, j] == pytest.approx((area_at(up) - area_at(down)) / (2 * h), rel=1e-3, abs=1e-3)


def test_gradient_optimizer_clears_the_opening_and_beats_the_first_guess():
    from sweeps_case.sweep.gradient import optimize_gradient

    r = optimize_gradient(BOARD, replace(PARAMS, max_iterations=100), log=lambda *_: None)
    trailing = (np.asarray(r.board_at(-1).exterior.coords) @ r.direction).min()
    assert trailing - r.open_end >= PARAMS.end_margin - 1e-3
    assert BOARD.difference(r.swept).area < 1e-6
    straight = BOARD.length / 2 * 40   # loose bound: well under a sweep that slides the bounding box
    assert r.swept.area < straight

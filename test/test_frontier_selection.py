# Copyright 2026 Sergei Grichine
# SPDX-License-Identifier: Apache-2.0

"""
Verify that frontier goals stay on real free cells and respect grid bounds.

The fixtures exercise a curved frontier and a point just outside an occupancy grid.
From the sourced package directory, run:

    python3 -m pytest test/test_frontier_selection.py

Both tests should pass without a running simulator or Nav2.
"""

from collections import deque

from frontier_exploration_jp.explorer import FrontierExplorer
from nav_msgs.msg import OccupancyGrid


class SearchFixture:
    """Use the production search with fixed settings and no ROS graph."""

    _compute_frontier_candidates = FrontierExplorer._compute_frontier_candidates
    _cluster_cells = FrontierExplorer._cluster_cells
    _grid_yaw = staticmethod(FrontierExplorer._grid_yaw)
    _cell_center = FrontierExplorer._cell_center
    _cost_at_world = FrontierExplorer._cost_at_world
    _goal_key = FrontierExplorer._goal_key
    _min_clearance_to_occupied = FrontierExplorer._min_clearance_to_occupied
    _too_close_to_recent = FrontierExplorer._too_close_to_recent
    min_cluster_size = 1
    min_clearance_m = 0.0
    min_unknown_pocket_cells = 0
    min_goal_distance = 0.0
    goal_cost_check = False
    goal_key_resolution = 0.2
    failures_before_blacklist = 2
    blacklist_radius_m = 0.0
    cluster_score_cap = 30.0
    distance_score_weight = 2.5
    clearance_score_weight = 4.0
    global_costmap = None
    recent_goals: deque[tuple[float, float]] = deque()
    goal_failures: dict[tuple[int, int], int] = {}


def make_grid() -> OccupancyGrid:
    """Build a map where the cluster centroid lies in unknown space."""
    grid = OccupancyGrid()
    grid.info.width = 4
    grid.info.height = 4
    grid.info.resolution = 1.0
    grid.info.origin.orientation.w = 1.0
    grid.data = [
        -1, -1, -1, -1,
        -1, 0, 0, 0,
        -1, 0, -1, -1,
        -1, 0, -1, -1,
    ]
    return grid


def test_frontier_goal_is_a_free_cluster_cell():
    """Select a real boundary cell when the centroid is unknown."""
    fixture = SearchFixture()
    grid = make_grid()
    candidates, _ = fixture._compute_frontier_candidates(grid, (0.0, 0.0))
    assert len(candidates) == 1
    for goal in candidates:
        assert fixture._cost_at_world(grid, goal.x, goal.y) == 0


def test_cost_just_outside_grid_is_missing():
    """Reject positions outside the map by less than one cell."""
    assert SearchFixture()._cost_at_world(make_grid(), -0.01, 0.5) is None

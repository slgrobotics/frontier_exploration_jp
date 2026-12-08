# Copyright 2026 Sergei Grichine
# SPDX-License-Identifier: Apache-2.0

"""
Find lidar-map frontiers and send reachable goals to Nav2.

From a sourced ROS 2 Lyrical workspace, with SLAM, TF and Nav2 available, run:

    ros2 launch frontier_exploration_jp frontier_explorer.launch.py use_sim_time:=true

The default profile logs candidate poses. Pass dry_run:=false to send goals.
The frontier algorithm was adapted from JHPHELAN's Articubot One exploration branch.
"""

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
import math
import signal
import time

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, RunningTask, TaskResult
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformException, TransformListener


Cell = tuple[int, int]
DEFAULTS: dict[str, bool | str | int | float] = {
    'autostart': True,
    'dry_run': True,
    'map_topic': 'map',
    'costmap_topic': 'global_costmap/costmap',
    'global_frame': 'map',
    'robot_base_frame': 'base_link',
    'loop_hz': 0.33,
    'min_cluster_size': 6,
    'min_goal_distance_m': 0.6,
    'goal_timeout_sec': 120.0,
    'recent_goal_memory': 6,
    'failures_before_blacklist': 2,
    'goal_key_resolution_m': 0.2,
    'no_path_recovery_cycles': 6,
    'costmap_clear_cooldown_sec': 30.0,
    'min_clearance_m': 0.4,
    'clearance_score_weight': 4.0,
    'cluster_score_cap': 30.0,
    'distance_score_weight': 2.5,
    'max_path_detour_ratio': 3.0,
    'blacklist_radius_m': 0.8,
    'min_unknown_pocket_cells': 25,
    'path_clearance_check': True,
    'path_clearance_max_cost': 90,
    'path_clearance_sample_step_m': 0.1,
    'path_clearance_skip_start_m': 0.35,
    'goal_cost_check': True,
    'goal_max_cost': 90,
}


@dataclass
class FrontierCandidate:
    """A scored frontier and its candidate goal in the global frame."""

    x: float
    y: float
    cluster_size: int
    distance_to_robot: float
    score: float


class FrontierExplorer(Node):
    """Explore map frontiers using a single Nav2 task at a time."""

    def __init__(self) -> None:
        """Read the profile and create subscriptions and the optional navigation client."""
        super().__init__('frontier_explorer')
        self.declare_parameters('', list(DEFAULTS.items()))
        settings = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.get_logger().info(
            f'use_sim_time={self.get_parameter("use_sim_time").value}, '
            + ', '.join(f'{name}={value}' for name, value in settings.items()))

        self.exploration_enabled = settings['autostart']
        self.dry_run = settings['dry_run']
        self.global_frame = settings['global_frame']
        self.robot_base_frame = settings['robot_base_frame']
        self.map_msg: OccupancyGrid | None = None
        self.global_costmap: OccupancyGrid | None = None
        self.recent_goals: deque[tuple[float, float]] = deque(
            maxlen=settings['recent_goal_memory'])
        self.goal_failures: dict[tuple[int, int], int] = {}
        self.blacklisted_xy: list[tuple[float, float]] = []
        self.active_goal: FrontierCandidate | None = None
        self.active_task: RunningTask | None = None
        self.active_goal_start: Time | None = None
        self.cancel_pending = False
        self.pause_requested = False
        self.operator_cancel = False
        self.no_path_cycles = 0
        self.last_costmap_clear_time: Time | None = None

        self.min_cluster_size = settings['min_cluster_size']
        self.min_goal_distance = settings['min_goal_distance_m']
        self.goal_timeout_sec = settings['goal_timeout_sec']
        self.failures_before_blacklist = settings['failures_before_blacklist']
        self.goal_key_resolution = settings['goal_key_resolution_m']
        self.no_path_recovery_cycles = settings['no_path_recovery_cycles']
        self.costmap_clear_cooldown_sec = settings['costmap_clear_cooldown_sec']
        self.min_clearance_m = settings['min_clearance_m']
        self.clearance_score_weight = settings['clearance_score_weight']
        self.cluster_score_cap = settings['cluster_score_cap']
        self.distance_score_weight = settings['distance_score_weight']
        self.max_path_detour_ratio = settings['max_path_detour_ratio']
        self.blacklist_radius_m = settings['blacklist_radius_m']
        self.min_unknown_pocket_cells = settings['min_unknown_pocket_cells']
        self.path_clearance_check = settings['path_clearance_check']
        self.path_clearance_max_cost = settings['path_clearance_max_cost']
        self.path_clearance_sample_step_m = settings['path_clearance_sample_step_m']
        self.path_clearance_skip_start_m = settings['path_clearance_skip_start_m']
        self.goal_cost_check = settings['goal_cost_check']
        self.goal_max_cost = settings['goal_max_cost']

        self._tick_period = max(settings['loop_hz'], 0.1) ** -1
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10), node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.navigator: BasicNavigator | None = None
        if not self.dry_run:
            # The navigator spins itself inside its API calls. It stays off the
            # explorer executor and shares its namespace and ROS clock settings.
            self.navigator = BasicNavigator(
                node_name='frontier_explorer_navigator', namespace=self.get_namespace())
            self.navigator.set_parameters([
                Parameter('use_sim_time', value=self.get_parameter('use_sim_time').value),
            ])

        self.map_sub = self.create_subscription(
            OccupancyGrid, settings['map_topic'], self._on_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.global_costmap_sub = self.create_subscription(
            OccupancyGrid, settings['costmap_topic'], self._on_global_costmap, 10)
        self.control = self.create_service(
            SetBool, '~/set_exploration_enabled', self._set_exploration_enabled)

    def run(self, should_exit: Callable[[], bool]) -> None:
        """Spin the explorer without re-entering its executor from navigation calls."""
        last_tick = self.get_clock().now()
        while rclpy.ok() and not should_exit():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pause_requested:
                self.pause_requested = False
                self._cancel_goal(operator_cancel=True)
            now = self.get_clock().now()
            if now < last_tick:
                last_tick = now
            if (now - last_tick).nanoseconds / 1e9 >= self._tick_period:
                last_tick = now
                if not should_exit():
                    try:
                        self._tick()
                    except (AttributeError, RuntimeError, TypeError) as error:
                        self.get_logger().error(
                            f'Exploration cycle failed: {error}', throttle_duration_sec=5.0)

    def _set_exploration_enabled(
        self, request: SetBool.Request, response: SetBool.Response
    ) -> SetBool.Response:
        self.exploration_enabled = request.data
        if not self.exploration_enabled:
            self.pause_requested = True
        response.success = True
        response.message = 'Exploration enabled' if request.data else 'Exploration pause requested'
        return response

    def _on_map(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def _on_global_costmap(self, msg: OccupancyGrid) -> None:
        self.global_costmap = msg

    def _tick(self) -> None:
        if self.active_goal is not None:
            self._monitor_active_goal()
            return
        if not self.exploration_enabled:
            return
        if self.map_msg is None or self.map_msg.info.resolution <= 0:
            self.get_logger().info('Waiting for the map', throttle_duration_sec=5.0)
            return
        if not self.dry_run:
            assert self.navigator is not None
            if (
                not self.navigator.nav_to_pose_client.server_is_ready()
                or not self.navigator.compute_path_to_pose_client.server_is_ready()
            ):
                self.get_logger().info(
                    'Waiting for Nav2 action servers', throttle_duration_sec=5.0)
                return
            if (self.goal_cost_check or self.path_clearance_check) and self.global_costmap is None:
                self.get_logger().info('Waiting for the global costmap', throttle_duration_sec=5.0)
                return

        robot_xy = self._get_robot_xy()
        if robot_xy is None:
            self.get_logger().warning(
                f'No transform from {self.global_frame} to {self.robot_base_frame}',
                throttle_duration_sec=5.0)
            return

        candidates, diag = self._compute_frontier_candidates(self.map_msg, robot_xy)
        # Compact one-liner used by both "no candidates" and "none feasible" paths.
        diag_str = (
            f"free={diag['free']} unknown={diag['unknown']} occupied={diag['occupied']} "
            f"frontier_cells={diag['frontier_cells']} clusters={diag['clusters']} "
            f"rej_small={diag['rej_small']} rej_blacklist={diag['rej_blacklist']} "
            f"rej_recent={diag['rej_recent']} rej_min_dist={diag['rej_min_dist']} "
            f"rej_clearance={diag['rej_clearance']} rej_pocket={diag['rej_pocket']} "
            f"rej_goal_cost={diag['rej_goal_cost']} "
            f"rej_goal_unknown={diag['rej_goal_unknown']}"
        )
        if not candidates:
            self.get_logger().info(f'No frontier candidates found. {diag_str}')
            return

        if self.dry_run:
            preview = candidates[0]
            self.get_logger().info(
                f'DRYRUN goal x={preview.x:.2f}, y={preview.y:.2f}, '
                f'cluster={preview.cluster_size}, dist={preview.distance_to_robot:.2f}, '
                f'score={preview.score:.2f}'
            )
            self.recent_goals.append((preview.x, preview.y))
            return

        assert self.navigator is not None
        best: FrontierCandidate | None = None
        rejected_detour = 0
        rejected_no_path = 0
        rejected_blocked = 0
        for candidate in candidates:
            verdict = self._evaluate_path(robot_xy, candidate.x, candidate.y)
            if verdict == 'ok':
                best = candidate
                break
            elif verdict == 'detour':
                rejected_detour += 1
            elif verdict == 'blocked':
                rejected_blocked += 1
            else:
                rejected_no_path += 1

        if best is None:
            self.get_logger().warning(
                f'No path-feasible frontier candidate found. '
                f'rejected_no_path={rejected_no_path} rejected_detour={rejected_detour} '
                f'rejected_blocked={rejected_blocked} '
                f'[pre-filter: {diag_str}]'
            )
            self.no_path_cycles += 1
            self._maybe_recover_from_no_path()
            return

        # Approach heading: face the bearing from the robot's current pose to the
        # goal. Avoids a final spin-to-yaw=0 at the goal and naturally orients the
        # lidar toward the next slice of unknown space. Exploration only — for
        # post-mapping AMCL tasks (e.g. "face the beer can"), callers set their own
        # yaw via Nav2's normal interfaces.
        approach_yaw = math.atan2(best.y - robot_xy[1], best.x - robot_xy[0])
        goal = self._make_goal_pose(best.x, best.y, approach_yaw)
        self.get_logger().info(
            f'Sending goal x={best.x:.2f}, y={best.y:.2f}, yaw={approach_yaw:.2f}'
        )
        task = self.navigator.goToPose(goal)
        self.active_goal = best
        if task is None:
            error_code, error_message = self.navigator.getTaskError()
            self.get_logger().warning(f'Goal rejected ({error_code}): {error_message}')
            self._finalize_active_goal(TaskResult.FAILED)
            return
        self.active_task = task
        self.active_goal_start = self.get_clock().now()
        self.no_path_cycles = 0

    def _maybe_recover_from_no_path(self) -> None:
        if self.navigator is None:
            return
        if self.no_path_recovery_cycles <= 0 or self.no_path_cycles < self.no_path_recovery_cycles:
            return
        if (
            not self.navigator.clear_costmap_local_srv.service_is_ready()
            or not self.navigator.clear_costmap_global_srv.service_is_ready()
        ):
            return

        now = self.get_clock().now()
        if self.last_costmap_clear_time is not None:
            elapsed = (now - self.last_costmap_clear_time).nanoseconds / 1e9
            if elapsed < self.costmap_clear_cooldown_sec:
                return

        self.get_logger().warning(
            f'No-path persisted for {self.no_path_cycles} cycles; clearing costmaps for recovery.'
        )
        try:
            self.navigator.clearAllCostmaps()
            # Let previously failed regions be reconsidered after environment refresh.
            self.goal_failures.clear()
            self.recent_goals.clear()
            self.last_costmap_clear_time = now
            self.no_path_cycles = 0
        except Exception as exc:
            self.get_logger().warning(f'Costmap recovery failed: {exc}')

    def _monitor_active_goal(self) -> None:
        assert self.navigator is not None
        assert self.active_task is not None
        assert self.active_goal_start is not None
        if self.navigator.isTaskComplete(self.active_task):
            result = self.navigator.getResult()
            if self.operator_cancel and result == TaskResult.CANCELED:
                self._clear_active_goal()
            else:
                self._finalize_active_goal(result)
            return
        if self.cancel_pending:
            return
        now = self.get_clock().now()
        if now < self.active_goal_start:
            self.active_goal_start = now
        if (now - self.active_goal_start).nanoseconds / 1e9 > self.goal_timeout_sec:
            self.get_logger().warning('Goal timed out. Canceling.')
            self._cancel_goal(operator_cancel=False)

    def _cancel_goal(self, operator_cancel: bool) -> None:
        if self.active_task is None or self.navigator is None:
            return
        self.operator_cancel = self.operator_cancel or operator_cancel
        if not self.cancel_pending:
            self.navigator.cancelTask()
            self.cancel_pending = True

    def _clear_active_goal(self) -> None:
        self.active_goal = None
        self.active_goal_start = None
        self.active_task = None
        self.cancel_pending = False
        self.operator_cancel = False

    def close(self) -> None:
        """Cancel navigation before destroying both ROS nodes."""
        try:
            self._cancel_goal(operator_cancel=True)
            if self.navigator is not None and self.active_task is not None:
                deadline = time.monotonic() + 2.0
                while not self.navigator.isTaskComplete(self.active_task):
                    if time.monotonic() >= deadline:
                        self.get_logger().warning('Nav2 goal cancellation is still pending')
                        break
        finally:
            if self.navigator is not None:
                self.navigator.destroy_node()
            self.destroy_node()

    def _finalize_active_goal(self, result: TaskResult) -> None:
        assert self.active_goal is not None
        key = self._goal_key(self.active_goal.x, self.active_goal.y)

        if result == TaskResult.SUCCEEDED:
            self.get_logger().info('Goal succeeded.')
            self.recent_goals.append((self.active_goal.x, self.active_goal.y))
            self.goal_failures.pop(key, None)
        elif result == TaskResult.CANCELED:
            self.get_logger().warning('Goal canceled.')
            self.goal_failures[key] = self.goal_failures.get(key, 0) + 1
        elif result == TaskResult.FAILED:
            self.get_logger().warning('Goal failed.')
            self.goal_failures[key] = self.goal_failures.get(key, 0) + 1
        else:
            self.get_logger().warning('Goal returned unknown status.')

        if key in self.goal_failures:
            self.get_logger().info(
                f'Goal failure count at ({self.active_goal.x:.2f}, {self.active_goal.y:.2f}): '
                f'{self.goal_failures[key]}'
            )
            if self.goal_failures[key] >= self.failures_before_blacklist:
                xy = (self.active_goal.x, self.active_goal.y)
                if xy not in self.blacklisted_xy:
                    self.blacklisted_xy.append(xy)
                    self.get_logger().warning(
                        f'Blacklisting region around x={xy[0]:.2f}, y={xy[1]:.2f} '
                        f'(radius {self.blacklist_radius_m:.2f} m).'
                    )

        self._clear_active_goal()

    def _compute_frontier_candidates(
        self, msg: OccupancyGrid, robot_xy: tuple[float, float]
    ) -> tuple[list[FrontierCandidate], dict]:
        width = msg.info.width
        height = msg.info.height
        res = msg.info.resolution
        data = msg.data

        free_cells: set[Cell] = set()
        unknown_cells: set[Cell] = set()
        occupied_cells: set[Cell] = set()

        for y in range(height):
            row = y * width
            for x in range(width):
                v = data[row + x]
                if v == 0:
                    free_cells.add((x, y))
                elif v == -1:
                    unknown_cells.add((x, y))
                elif v >= 50:
                    occupied_cells.add((x, y))

        diag = {
            'free': len(free_cells),
            'unknown': len(unknown_cells),
            'occupied': len(occupied_cells),
            'frontier_cells': 0,
            'clusters': 0,
            'rej_small': 0,
            'rej_blacklist': 0,
            'rej_recent': 0,
            'rej_min_dist': 0,
            'rej_clearance': 0,
            'rej_pocket': 0,
            'rej_goal_cost': 0,
            'rej_goal_unknown': 0,
        }

        clearance_search_cells = max(1, int(math.ceil(self.min_clearance_m / res)) + 1)

        # Frontier = free cell adjacent to unknown space.
        frontier_cells: set[Cell] = set()
        for ux, uy in unknown_cells:
            for nx, ny in ((ux - 1, uy), (ux + 1, uy), (ux, uy - 1), (ux, uy + 1)):
                if (nx, ny) in free_cells:
                    frontier_cells.add((nx, ny))

        diag['frontier_cells'] = len(frontier_cells)
        if not frontier_cells:
            return [], diag

        # Group frontier boundary cells into contiguous candidate regions.
        clusters = self._cluster_cells(frontier_cells)
        diag['clusters'] = len(clusters)
        candidates: list[FrontierCandidate] = []

        for cluster in clusters:
            if len(cluster) < self.min_cluster_size:
                diag['rej_small'] += 1
                continue

            # Use a real free cell nearest the centroid of a potentially curved cluster.
            cx = sum(c[0] for c in cluster) / len(cluster)
            cy = sum(c[1] for c in cluster) / len(cluster)
            gx, gy = min(cluster, key=lambda cell: (
                (cell[0] - cx)**2 + (cell[1] - cy)**2, cell))
            wx, wy = self._cell_center(msg, gx, gy)

            # Skip regions that have repeatedly failed to avoid ping-pong loops.
            key = self._goal_key(wx, wy)
            if self.goal_failures.get(key, 0) >= self.failures_before_blacklist:
                diag['rej_blacklist'] += 1
                continue
            # Radius-based blacklist: reject if within blacklist_radius_m of any
            # previously blacklisted goal. Catches near-variants of the same bad spot.
            if self.blacklist_radius_m > 0.0 and any(
                math.hypot(wx - bx, wy - by) < self.blacklist_radius_m
                for bx, by in self.blacklisted_xy
            ):
                diag['rej_blacklist'] += 1
                continue

            # Avoid immediately revisiting just-completed nearby goals.
            if self._too_close_to_recent(wx, wy):
                diag['rej_recent'] += 1
                continue

            dist = math.hypot(wx - robot_xy[0], wy - robot_xy[1])
            if dist < self.min_goal_distance:
                diag['rej_min_dist'] += 1
                continue

            clearance = self._min_clearance_to_occupied(
                gx, gy, occupied_cells, clearance_search_cells, res
            )
            if clearance < self.min_clearance_m:
                diag['rej_clearance'] += 1
                continue

            if self.goal_cost_check and self.global_costmap is not None:
                gc_cost = self._cost_at_world(self.global_costmap, wx, wy)
                if gc_cost is not None:
                    if gc_cost < 0:
                        diag['rej_goal_unknown'] += 1
                        continue
                    if gc_cost >= self.goal_max_cost:
                        diag['rej_goal_cost'] += 1
                        continue

            if self.min_unknown_pocket_cells > 0:
                pocket = self._unknown_pocket_size(
                    cluster, unknown_cells, cap=self.min_unknown_pocket_cells * 2
                )
                if pocket < self.min_unknown_pocket_cells:
                    diag['rej_pocket'] += 1
                    continue

            # Prefer large frontier regions, penalize long detours, reward open clearance.
            score = (
                min(float(len(cluster)), self.cluster_score_cap)
                - self.distance_score_weight * dist
                + self.clearance_score_weight * clearance
            )
            candidates.append(
                FrontierCandidate(
                    x=wx,
                    y=wy,
                    cluster_size=len(cluster),
                    distance_to_robot=dist,
                    score=score,
                )
            )

        # Highest score first; live mode still verifies planner reachability before send.
        candidates.sort(key=lambda c: c.score, reverse=True)
        return candidates, diag

    @staticmethod
    def _grid_yaw(grid: OccupancyGrid) -> float:
        q = grid.info.origin.orientation
        return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))

    def _cell_center(self, grid: OccupancyGrid, x: int, y: int) -> tuple[float, float]:
        yaw = self._grid_yaw(grid)
        origin = grid.info.origin.position
        dx, dy = (x + 0.5) * grid.info.resolution, (y + 0.5) * grid.info.resolution
        return (
            origin.x + dx * math.cos(yaw) - dy * math.sin(yaw),
            origin.y + dx * math.sin(yaw) + dy * math.cos(yaw),
        )

    def _cost_at_world(self, cm: OccupancyGrid, wx: float, wy: float) -> int | None:
        """Return the cost of the containing cell, or None outside the grid."""
        origin = cm.info.origin.position
        dx, dy = wx - origin.x, wy - origin.y
        yaw = self._grid_yaw(cm)
        res = cm.info.resolution
        if res <= 0:
            return None
        ix = math.floor((dx * math.cos(yaw) + dy * math.sin(yaw)) / res)
        iy = math.floor((-dx * math.sin(yaw) + dy * math.cos(yaw)) / res)
        if not (0 <= ix < cm.info.width and 0 <= iy < cm.info.height):
            return None
        return cm.data[iy * cm.info.width + ix]

    def _min_clearance_to_occupied(
        self,
        cx: int,
        cy: int,
        occupied: set[Cell],
        search_cells: int,
        res: float,
    ) -> float:
        """
        Return the distance in meters to the nearest occupied cell in the search window.

        If the window contains no occupied cell, return the distance to its edge.
        """
        best_sq: int | None = None
        for dy in range(-search_cells, search_cells + 1):
            for dx in range(-search_cells, search_cells + 1):
                if (cx + dx, cy + dy) in occupied:
                    d_sq = dx * dx + dy * dy
                    if best_sq is None or d_sq < best_sq:
                        best_sq = d_sq
        if best_sq is None:
            return float(search_cells) * res  # nothing nearby; report window edge
        return math.sqrt(best_sq) * res

    def _unknown_pocket_size(
        self, cluster: list[Cell], unknown: set[Cell], cap: int
    ) -> int:
        """
        Flood-fill connected unknown cells adjacent to the frontier cluster.

        Returns the count of connected unknown cells, capped at `cap` for speed.
        A small count means the lidar has already characterized the boundary of a
        tiny pocket; a large count means there's real unexplored area behind the
        frontier worth visiting.
        """
        seeds: list[Cell] = []
        for x, y in cluster:
            for n in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if n in unknown:
                    seeds.append(n)
        if not seeds:
            return 0
        visited: set[Cell] = set()
        queue = deque(seeds)
        count = 0
        while queue and count < cap:
            cell = queue.popleft()
            if cell in visited or cell not in unknown:
                continue
            visited.add(cell)
            count += 1
            x, y = cell
            for n in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                if n in unknown and n not in visited:
                    queue.append(n)
        return count

    def _cluster_cells(self, cells: set[Cell]) -> list[list[Cell]]:
        remaining = set(cells)
        clusters: list[list[Cell]] = []

        while remaining:
            seed = next(iter(remaining))
            queue = deque([seed])
            remaining.remove(seed)
            cluster: list[Cell] = [seed]

            while queue:
                x, y = queue.popleft()
                for n in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
                    if n in remaining:
                        remaining.remove(n)
                        queue.append(n)
                        cluster.append(n)

            clusters.append(cluster)

        return clusters

    def _too_close_to_recent(self, x: float, y: float) -> bool:
        for gx, gy in self.recent_goals:
            if math.hypot(x - gx, y - gy) < 0.35:
                return True
        return False

    def _goal_key(self, x: float, y: float) -> tuple[int, int]:
        q = max(self.goal_key_resolution, 0.05)
        return (int(round(x / q)), int(round(y / q)))

    def _evaluate_path(self, robot_xy: tuple[float, float], gx: float, gy: float) -> str:
        """
        Return 'ok', 'detour', 'blocked', or 'no_path'.

        'detour' means the global planner found a path but it is longer than
        max_path_detour_ratio * straight-line distance — i.e. routing the long way
        around (through chair-leg gauntlets, around the whole house, etc.).
        'blocked' means the returned path squeezes through a corridor of the global
        costmap whose cells are at/above path_clearance_max_cost (inflated obstacles).
        """
        assert self.navigator is not None
        start = self._make_goal_pose(robot_xy[0], robot_xy[1])
        goal = self._make_goal_pose(gx, gy)
        path = self.navigator.getPath(start, goal, use_start=True)
        if path is None or len(path.poses) < 2:
            return 'no_path'
        straight = math.hypot(gx - robot_xy[0], gy - robot_xy[1])
        path_len = 0.0
        prev = path.poses[0].pose.position
        for ps in path.poses[1:]:
            p = ps.pose.position
            path_len += math.hypot(p.x - prev.x, p.y - prev.y)
            prev = p
        if self.max_path_detour_ratio > 0.0 and straight >= 0.2:
            ratio = path_len / straight
            if ratio > self.max_path_detour_ratio:
                self.get_logger().info(
                    f'Rejecting candidate x={gx:.2f}, y={gy:.2f}: '
                    f'path {path_len:.2f} m for straight distance {straight:.2f} m '
                    f'(ratio {ratio:.2f} > {self.max_path_detour_ratio:.2f})'
                )
                return 'detour'
        if self.path_clearance_check:
            verdict = self._check_path_clearance(path, gx, gy)
            if verdict == 'blocked':
                return 'blocked'
        return 'ok'

    def _check_path_clearance(self, path, gx: float, gy: float) -> str:
        """
        Sample the global costmap along the path.

        Return 'blocked' when a sample past the start buffer meets or exceeds the cost limit.
        """
        cm = self.global_costmap
        if cm is None:
            return 'ok'
        step = max(self.path_clearance_sample_step_m, cm.info.resolution)
        skip = max(self.path_clearance_skip_start_m, 0.0)
        arc = 0.0
        last_sample_arc = -1.0
        max_cost = -1
        worst_xy = (0.0, 0.0)
        prev = path.poses[0].pose.position
        for ps in path.poses[1:]:
            p = ps.pose.position
            seg = math.hypot(p.x - prev.x, p.y - prev.y)
            arc += seg
            prev = p
            if arc < skip:
                continue
            if last_sample_arc >= 0.0 and (arc - last_sample_arc) < step:
                continue
            last_sample_arc = arc
            cost = self._cost_at_world(cm, p.x, p.y)
            if cost is not None and cost > max_cost:
                max_cost = cost
                worst_xy = (p.x, p.y)
        if max_cost >= self.path_clearance_max_cost:
            self.get_logger().info(
                f'Rejecting candidate x={gx:.2f}, y={gy:.2f}: path squeezes through '
                f'cost={max_cost} at ({worst_xy[0]:.2f},{worst_xy[1]:.2f}) >= '
                f'{self.path_clearance_max_cost}'
            )
            return 'blocked'
        return 'ok'

    def _make_goal_pose(self, x: float, y: float, yaw: float = 0.0) -> PoseStamped:
        assert self.navigator is not None
        pose = PoseStamped()
        pose.header.frame_id = self.global_frame
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        # Quaternion for yaw rotation about Z axis.
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        return pose

    def _get_robot_xy(self) -> tuple[float, float] | None:
        try:
            tf = self.tf_buffer.lookup_transform(self.global_frame, self.robot_base_frame, Time())
            return (tf.transform.translation.x, tf.transform.translation.y)
        except TransformException:
            return None


def main(args: list[str] | None = None) -> None:
    """Run the explorer and cancel navigation before ROS shuts down."""
    exit_requested = False

    def request_exit(signum, frame):
        nonlocal exit_requested
        exit_requested = True

    # Delay context shutdown until Simple Commander has sent the cancellation.
    with rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO):
        previous = {
            sig: signal.signal(sig, request_exit) for sig in (signal.SIGINT, signal.SIGTERM)
        }
        try:
            node = FrontierExplorer()
            try:
                node.run(lambda: exit_requested)
            finally:
                node.close()
        finally:
            for sig, handler in previous.items():
                signal.signal(sig, handler)


if __name__ == '__main__':
    main()

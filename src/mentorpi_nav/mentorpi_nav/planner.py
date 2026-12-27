"""2D occupancy costmap, dynamic lidar obstacle stamping, 8-connected A*, and path smoothing.

Pure Python with an optional NumPy fast path so unit tests and Pi 5 deployment
both run fast without any external Nav2 or C++ dependency.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
from typing import Sequence

try:
    import numpy as np
except ImportError:  # pragma: no cover - pure-Python fallback works too
    np = None


FREE_COST = 0
MAX_SOFT_COST = 252
INSCRIBED_COST = 253
LETHAL_COST = 254
UNKNOWN_COST = 255

DEFAULT_ROBOT_RADIUS_M = 0.17
DEFAULT_INFLATION_RADIUS_M = 0.28
DEFAULT_COST_SCALING_FACTOR = 10.0
DEFAULT_OCCUPIED_THRESHOLD = 65
DEFAULT_SNAP_RADIUS_M = 0.25
DEFAULT_COST_WEIGHT = 4.0
DEFAULT_LIDAR_OFFSET_X_M = -0.012242
DEFAULT_SCAN_IGNORE_RADIUS_M = 0.16
DEFAULT_DYNAMIC_MAX_RANGE_M = 3.5

_SQRT2 = math.sqrt(2.0)
_NEIGHBORS_8: tuple[tuple[int, int, float], ...] = (
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, _SQRT2),
    (1, -1, _SQRT2),
    (-1, 1, _SQRT2),
    (-1, -1, _SQRT2),
)


def normalize_angle(angle_rad: float) -> float:
    """Wrap angle in radians into ``[-pi, pi]``."""
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


@dataclass(frozen=True)
class Pose2D:
    """Planar pose ``(x, y, yaw)`` in meters and radians."""

    x: float
    y: float
    yaw: float = 0.0


@dataclass(frozen=True)
class OccupancyGrid2D:
    """Lightweight representation of ``nav_msgs/msg/OccupancyGrid``."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    data: Sequence[int]
    origin_yaw: float = 0.0
    frame_id: str = 'map'


@dataclass(frozen=True)
class LaserScan2D:
    """Lightweight representation of ``sensor_msgs/msg/LaserScan``."""

    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float
    ranges: Sequence[float]
    stamp: float = 0.0


def build_inflation_kernel(
    resolution: float,
    robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
    inflation_radius_m: float = DEFAULT_INFLATION_RADIUS_M,
    cost_scaling_factor: float = DEFAULT_COST_SCALING_FACTOR,
) -> list[tuple[int, int, int]]:
    """Precompute ``(dy, dx, cost)`` offsets for circular inflation around an obstacle."""
    if resolution <= 0.0:
        raise ValueError(f'resolution must be positive, got {resolution}')
    max_r = max(robot_radius_m, inflation_radius_m)
    cell_r = int(math.ceil(max_r / resolution))
    kernel: list[tuple[int, int, int]] = []
    for dy in range(-cell_r, cell_r + 1):
        for dx in range(-cell_r, cell_r + 1):
            if dx == 0 and dy == 0:
                kernel.append((0, 0, LETHAL_COST))
                continue
            dist = math.hypot(dx, dy) * resolution
            if dist <= robot_radius_m + 1e-9:
                kernel.append((dy, dx, INSCRIBED_COST))
            elif dist <= inflation_radius_m + 1e-9:
                decay = math.exp(-cost_scaling_factor * (dist - robot_radius_m))
                cost = int(round(MAX_SOFT_COST * decay))
                cost = max(1, min(MAX_SOFT_COST, cost))
                kernel.append((dy, dx, cost))
    kernel.sort(key=lambda item: item[2], reverse=True)
    return kernel


class Costmap2D:
    """Inflated 2D costmap built from an ``OccupancyGrid2D`` with optional dynamic layer."""

    def __init__(
        self,
        grid: OccupancyGrid2D,
        *,
        robot_radius_m: float = DEFAULT_ROBOT_RADIUS_M,
        inflation_radius_m: float = DEFAULT_INFLATION_RADIUS_M,
        cost_scaling_factor: float = DEFAULT_COST_SCALING_FACTOR,
        occupied_threshold: int = DEFAULT_OCCUPIED_THRESHOLD,
        allow_unknown: bool = False,
        _precomputed_costs: object | None = None,
        _kernel: list[tuple[int, int, int]] | None = None,
    ) -> None:
        if grid.width <= 0 or grid.height <= 0 or grid.resolution <= 0.0:
            raise ValueError(
                f'invalid grid dimensions: {grid.width}x{grid.height} @ {grid.resolution}'
            )
        self.grid = grid
        self.width = int(grid.width)
        self.height = int(grid.height)
        self.resolution = float(grid.resolution)
        self.origin_x = float(grid.origin_x)
        self.origin_y = float(grid.origin_y)
        self.origin_yaw = float(grid.origin_yaw)
        self._cos_origin = math.cos(self.origin_yaw)
        self._sin_origin = math.sin(self.origin_yaw)
        self.robot_radius_m = float(robot_radius_m)
        self.inflation_radius_m = float(max(robot_radius_m, inflation_radius_m))
        self.cost_scaling_factor = float(cost_scaling_factor)
        self.occupied_threshold = int(occupied_threshold)
        self.allow_unknown = bool(allow_unknown)

        self._kernel = (
            _kernel
            if _kernel is not None
            else build_inflation_kernel(
                self.resolution,
                self.robot_radius_m,
                self.inflation_radius_m,
                self.cost_scaling_factor,
            )
        )

        if _precomputed_costs is not None:
            self._costs = _precomputed_costs
            self._use_numpy = (np is not None) and isinstance(_precomputed_costs, np.ndarray)
        else:
            self._use_numpy = np is not None
            self._costs = self._build_static_costmap()

    def _build_static_costmap(self):
        expected = self.width * self.height
        if self._use_numpy:
            raw = np.asarray(self.grid.data, dtype=np.int16)
            if raw.size < expected:
                padded = np.full(expected, -1, dtype=np.int16)
                padded[: raw.size] = raw
                raw = padded
            else:
                raw = raw[:expected]
            grid2d = raw.reshape(self.height, self.width)

            costs = np.zeros((self.height, self.width), dtype=np.uint8)
            unknown_mask = grid2d < 0
            lethal_mask = grid2d >= self.occupied_threshold
            costs[unknown_mask] = UNKNOWN_COST
            costs[lethal_mask] = LETHAL_COST

            if np.any(lethal_mask):
                h, w = self.height, self.width
                for dy, dx, kcost in self._kernel:
                    if dy == 0 and dx == 0:
                        continue
                    sy0 = max(0, -dy)
                    sy1 = min(h, h - dy)
                    sx0 = max(0, -dx)
                    sx1 = min(w, w - dx)
                    if sy0 >= sy1 or sx0 >= sx1:
                        continue
                    dy0 = sy0 + dy
                    dy1 = sy1 + dy
                    dx0 = sx0 + dx
                    dx1 = sx1 + dx
                    src = lethal_mask[sy0:sy1, sx0:sx1]
                    dst = costs[dy0:dy1, dx0:dx1]
                    # Do not downgrade existing lethal/unknown or higher-cost cells.
                    update = src & (dst < kcost) & (dst != UNKNOWN_COST)
                    dst[update] = kcost
                # Inflated obstacles also overwrite unknown cells inside robot_radius
                # so paths cannot slip along unknown edges adjacent to lethal walls.
                for dy, dx, kcost in self._kernel:
                    if kcost < INSCRIBED_COST or (dy == 0 and dx == 0):
                        continue
                    sy0 = max(0, -dy)
                    sy1 = min(h, h - dy)
                    sx0 = max(0, -dx)
                    sx1 = min(w, w - dx)
                    if sy0 >= sy1 or sx0 >= sx1:
                        continue
                    src = lethal_mask[sy0:sy1, sx0:sx1]
                    dst = costs[sy0 + dy : sy1 + dy, sx0 + dx : sx1 + dx]
                    dst[src & (dst == UNKNOWN_COST)] = kcost
            return costs

        # Pure-Python fallback
        raw = self.grid.data
        costs_py = bytearray(expected)
        lethal_cells: list[tuple[int, int]] = []
        raw_len = len(raw)
        for idx in range(expected):
            val = raw[idx] if idx < raw_len else -1
            if val < 0:
                costs_py[idx] = UNKNOWN_COST
            elif val >= self.occupied_threshold:
                costs_py[idx] = LETHAL_COST
                lethal_cells.append((idx // self.width, idx % self.width))
        w, h = self.width, self.height
        for cy, cx in lethal_cells:
            for dy, dx, kcost in self._kernel:
                if dy == 0 and dx == 0:
                    continue
                ny = cy + dy
                nx = cx + dx
                if 0 <= ny < h and 0 <= nx < w:
                    nidx = ny * w + nx
                    cur = costs_py[nidx]
                    if cur == UNKNOWN_COST:
                        if kcost >= INSCRIBED_COST:
                            costs_py[nidx] = kcost
                    elif kcost > cur:
                        costs_py[nidx] = kcost
        return costs_py

    def copy(self) -> Costmap2D:
        """Create a fast shallow-metadata copy with cloned cost array for dynamic stamping."""
        cloned = self._costs.copy() if self._use_numpy else bytearray(self._costs)
        return Costmap2D(
            self.grid,
            robot_radius_m=self.robot_radius_m,
            inflation_radius_m=self.inflation_radius_m,
            cost_scaling_factor=self.cost_scaling_factor,
            occupied_threshold=self.occupied_threshold,
            allow_unknown=self.allow_unknown,
            _precomputed_costs=cloned,
            _kernel=self._kernel,
        )

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        dx = x - self.origin_x
        dy = y - self.origin_y
        if self.origin_yaw != 0.0:
            lx = self._cos_origin * dx + self._sin_origin * dy
            ly = -self._sin_origin * dx + self._cos_origin * dy
        else:
            lx, ly = dx, dy
        return math.floor(lx / self.resolution), math.floor(ly / self.resolution)

    def grid_to_world(self, gx: int, gy: int) -> tuple[float, float]:
        lx = (gx + 0.5) * self.resolution
        ly = (gy + 0.5) * self.resolution
        if self.origin_yaw != 0.0:
            x = self.origin_x + self._cos_origin * lx - self._sin_origin * ly
            y = self.origin_y + self._sin_origin * lx + self._cos_origin * ly
        else:
            x = self.origin_x + lx
            y = self.origin_y + ly
        return x, y

    def get_cost(self, gx: int, gy: int) -> int:
        if not self.in_bounds(gx, gy):
            return LETHAL_COST
        if self._use_numpy:
            return int(self._costs[gy, gx])
        return int(self._costs[gy * self.width + gx])

    def is_traversable(self, gx: int, gy: int) -> bool:
        cost = self.get_cost(gx, gy)
        if cost == UNKNOWN_COST:
            return self.allow_unknown
        return cost < INSCRIBED_COST

    def traversal_cost(self, gx: int, gy: int) -> int:
        cost = self.get_cost(gx, gy)
        if cost == UNKNOWN_COST:
            return 200 if self.allow_unknown else LETHAL_COST
        return cost

    def stamp_obstacle_cells(self, cells: Sequence[tuple[int, int]]) -> None:
        """Stamp and inflate dynamic obstacle cells in-place on this costmap."""
        if not cells:
            return
        unique = set(cells)
        w, h = self.width, self.height
        if self._use_numpy:
            costs = self._costs
            for gx, gy in unique:
                if not (0 <= gx < w and 0 <= gy < h):
                    continue
                costs[gy, gx] = LETHAL_COST
                for dy, dx, kcost in self._kernel:
                    ny = gy + dy
                    nx = gx + dx
                    if 0 <= ny < h and 0 <= nx < w:
                        cur = int(costs[ny, nx])
                        if cur == UNKNOWN_COST:
                            if kcost >= INSCRIBED_COST:
                                costs[ny, nx] = kcost
                        elif kcost > cur:
                            costs[ny, nx] = kcost
        else:
            costs_py = self._costs
            for gx, gy in unique:
                if not (0 <= gx < w and 0 <= gy < h):
                    continue
                costs_py[gy * w + gx] = LETHAL_COST
                for dy, dx, kcost in self._kernel:
                    ny = gy + dy
                    nx = gx + dx
                    if 0 <= ny < h and 0 <= nx < w:
                        nidx = ny * w + nx
                        cur = costs_py[nidx]
                        if cur == UNKNOWN_COST:
                            if kcost >= INSCRIBED_COST:
                                costs_py[nidx] = kcost
                        elif kcost > cur:
                            costs_py[nidx] = kcost

    def with_dynamic_scan(
        self,
        scan: LaserScan2D | None,
        robot_pose: Pose2D,
        *,
        lidar_offset_x_m: float = DEFAULT_LIDAR_OFFSET_X_M,
        lidar_offset_y_m: float = 0.0,
        lidar_offset_yaw_rad: float = 0.0,
        ignore_radius_m: float = DEFAULT_SCAN_IGNORE_RADIUS_M,
        max_range_m: float = DEFAULT_DYNAMIC_MAX_RANGE_M,
    ) -> Costmap2D:
        """Return a cloned costmap overlaid with live ``/scan`` obstacles in ``map`` frame."""
        if scan is None or not scan.ranges:
            return self.copy()

        dynamic = self.copy()
        hit_cells = project_scan_to_map_cells(
            scan=scan,
            robot_pose=robot_pose,
            costmap=dynamic,
            lidar_offset_x_m=lidar_offset_x_m,
            lidar_offset_y_m=lidar_offset_y_m,
            lidar_offset_yaw_rad=lidar_offset_yaw_rad,
            ignore_radius_m=ignore_radius_m,
            max_range_m=max_range_m,
        )
        if hit_cells:
            dynamic.stamp_obstacle_cells(hit_cells)
        return dynamic


def project_scan_to_map_cells(
    *,
    scan: LaserScan2D,
    robot_pose: Pose2D,
    costmap: Costmap2D,
    lidar_offset_x_m: float = DEFAULT_LIDAR_OFFSET_X_M,
    lidar_offset_y_m: float = 0.0,
    lidar_offset_yaw_rad: float = 0.0,
    ignore_radius_m: float = DEFAULT_SCAN_IGNORE_RADIUS_M,
    max_range_m: float = DEFAULT_DYNAMIC_MAX_RANGE_M,
) -> list[tuple[int, int]]:
    """Project valid ``LaserScan2D`` returns into ``map`` grid cells ``(gx, gy)``."""
    r_min = max(float(scan.range_min), float(ignore_radius_m))
    r_max = min(float(scan.range_max), float(max_range_m))
    if r_max <= r_min:
        return []

    cos_r = math.cos(robot_pose.yaw)
    sin_r = math.sin(robot_pose.yaw)
    angle = float(scan.angle_min) + float(lidar_offset_yaw_rad)
    inc = float(scan.angle_increment)
    seen: set[tuple[int, int]] = set()
    cells: list[tuple[int, int]] = []

    for idx, raw_r in enumerate(scan.ranges):
        if raw_r is None:
            continue
        r = float(raw_r)
        if not math.isfinite(r) or r < r_min or r > r_max:
            continue
        beam_ang = angle + idx * inc
        bx = lidar_offset_x_m + r * math.cos(beam_ang)
        by = lidar_offset_y_m + r * math.sin(beam_ang)
        mx = robot_pose.x + cos_r * bx - sin_r * by
        my = robot_pose.y + sin_r * bx + cos_r * by
        gx, gy = costmap.world_to_grid(mx, my)
        if costmap.in_bounds(gx, gy) and (gx, gy) not in seen:
            seen.add((gx, gy))
            cells.append((gx, gy))
    return cells


def snap_to_free(
    costmap: Costmap2D,
    gx: int,
    gy: int,
    *,
    max_radius_m: float = DEFAULT_SNAP_RADIUS_M,
) -> tuple[int, int] | None:
    """If ``(gx, gy)`` is non-traversable, snap to the closest free cell within ``max_radius_m``."""
    if costmap.in_bounds(gx, gy) and costmap.is_traversable(gx, gy):
        return gx, gy

    max_cells = int(math.ceil(max_radius_m / costmap.resolution))
    best_cell: tuple[int, int] | None = None
    best_key: tuple[float, int] | None = None

    for dy in range(-max_cells, max_cells + 1):
        ny = gy + dy
        if ny < 0 or ny >= costmap.height:
            continue
        for dx in range(-max_cells, max_cells + 1):
            nx = gx + dx
            if nx < 0 or nx >= costmap.width:
                continue
            dist_m = math.hypot(dx, dy) * costmap.resolution
            if dist_m > max_radius_m + 1e-9:
                continue
            if not costmap.is_traversable(nx, ny):
                continue
            key = (dist_m, costmap.traversal_cost(nx, ny))
            if best_key is None or key < best_key:
                best_key = key
                best_cell = (nx, ny)
    return best_cell


def _has_line_of_sight(
    costmap: Costmap2D,
    c0: tuple[int, int],
    c1: tuple[int, int],
    max_soft_cost: int,
) -> bool:
    """Dense line-of-sight check between grid cells ``c0`` and ``c1``."""
    x0, y0 = c0
    x1, y1 = c1
    dx = x1 - x0
    dy = y1 - y0
    steps = max(abs(dx), abs(dy)) * 2
    if steps == 0:
        return costmap.is_traversable(x0, y0)

    for step in range(1, steps):
        t = step / steps
        fx = x0 + dx * t
        fy = y0 + dy * t
        gx = int(round(fx))
        gy = int(round(fy))
        if not costmap.is_traversable(gx, gy):
            return False
        if costmap.traversal_cost(gx, gy) > max_soft_cost:
            return False
        # Prevent diagonal corner grazing by checking floored/ceiled neighbors when near half-cell.
        gx_f = math.floor(fx)
        gy_f = math.floor(fy)
        if not costmap.is_traversable(gx_f, gy_f):
            return False
        if costmap.traversal_cost(gx_f, gy_f) > max_soft_cost:
            return False
    return True


def smooth_grid_path(
    costmap: Costmap2D,
    cells: list[tuple[int, int]],
) -> list[tuple[int, int]]:
    """Shortcut jagged A* grid cells using cost-aware line-of-sight pruning."""
    if len(cells) <= 2:
        return list(cells)

    smoothed = [cells[0]]
    idx = 0
    last = len(cells) - 1
    while idx < last:
        best_next = idx + 1
        c_start = cells[idx]
        start_cost = costmap.traversal_cost(*c_start)
        for cand in range(last, idx + 1, -1):
            c_end = cells[cand]
            # Never pull a path tighter into inflation than its endpoints (or mild soft buffer).
            los_budget = max(start_cost, costmap.traversal_cost(*c_end), 40)
            if _has_line_of_sight(costmap, c_start, c_end, max_soft_cost=los_budget):
                best_next = cand
                break
        smoothed.append(cells[best_next])
        idx = best_next
    return smoothed


def _densify_world_path(
    points: list[tuple[float, float]],
    goal_yaw: float,
    max_segment_m: float = 0.20,
) -> list[Pose2D]:
    """Densify long straight segments and assign tangent yaw + final ``goal_yaw``."""
    if not points:
        return []
    if len(points) == 1:
        return [Pose2D(points[0][0], points[0][1], normalize_angle(goal_yaw))]

    dense: list[tuple[float, float]] = [points[0]]
    for i in range(1, len(points)):
        x0, y0 = dense[-1]
        x1, y1 = points[i]
        seg_len = math.hypot(x1 - x0, y1 - y0)
        if seg_len < 1e-6:
            continue
        if seg_len > max_segment_m:
            n_sub = int(math.ceil(seg_len / max_segment_m))
            for k in range(1, n_sub):
                t = k / n_sub
                dense.append((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t))
        dense.append((x1, y1))

    poses: list[Pose2D] = []
    for i, (px, py) in enumerate(dense):
        if i + 1 < len(dense):
            nx, ny = dense[i + 1]
            yaw = math.atan2(ny - py, nx - px)
        else:
            yaw = normalize_angle(goal_yaw)
        poses.append(Pose2D(px, py, yaw))
    return poses


def plan_path(
    costmap: Costmap2D,
    start: Pose2D,
    goal: Pose2D,
    *,
    snap_radius_m: float = DEFAULT_SNAP_RADIUS_M,
    cost_weight: float = DEFAULT_COST_WEIGHT,
    max_expansions: int = 120_000,
    max_segment_m: float = 0.20,
) -> list[Pose2D] | None:
    """Plan an obstacle-free smoothed 2D path in ``map`` frame using 8-connected A*."""
    raw_start = costmap.world_to_grid(start.x, start.y)
    raw_goal = costmap.world_to_grid(goal.x, goal.y)

    start_cell = snap_to_free(costmap, raw_start[0], raw_start[1], max_radius_m=snap_radius_m)
    if start_cell is None:
        return None
    goal_cell = snap_to_free(costmap, raw_goal[0], raw_goal[1], max_radius_m=snap_radius_m)
    if goal_cell is None:
        return None

    goal_was_snapped = goal_cell != raw_goal
    if start_cell == goal_cell:
        gx_w, gy_w = (goal.x, goal.y) if not goal_was_snapped else costmap.grid_to_world(*goal_cell)
        return _densify_world_path([(start.x, start.y), (gx_w, gy_w)], goal.yaw, max_segment_m)

    gx_target, gy_target = goal_cell

    def _octile(x: int, y: int) -> float:
        dx = abs(x - gx_target)
        dy = abs(y - gy_target)
        return max(dx, dy) + (_SQRT2 - 1.0) * min(dx, dy)

    open_heap: list[tuple[float, float, int, int]] = []
    heapq.heappush(open_heap, (_octile(*start_cell), 0.0, start_cell[0], start_cell[1]))
    g_score: dict[tuple[int, int], float] = {start_cell: 0.0}
    came_from: dict[tuple[int, int], tuple[int, int]] = {}
    closed: set[tuple[int, int]] = set()

    expansions = 0
    found = False
    while open_heap and expansions < max_expansions:
        _, cur_g, cx, cy = heapq.heappop(open_heap)
        cur = (cx, cy)
        if cur in closed:
            continue
        if cur == goal_cell:
            found = True
            break
        closed.add(cur)
        expansions += 1

        for dx, dy, step_len in _NEIGHBORS_8:
            nx = cx + dx
            ny = cy + dy
            if not costmap.is_traversable(nx, ny):
                continue
            # Prevent diagonal corner-cutting between two obstacles.
            if dx != 0 and dy != 0:
                if not (costmap.is_traversable(cx + dx, cy) and costmap.is_traversable(cx, cy + dy)):
                    continue
            nxt = (nx, ny)
            if nxt in closed:
                continue
            cell_cost = costmap.traversal_cost(nx, ny)
            penalty = 1.0 + cost_weight * (cell_cost / float(MAX_SOFT_COST))
            tentative_g = cur_g + step_len * penalty
            prev_g = g_score.get(nxt)
            if prev_g is None or tentative_g < prev_g:
                g_score[nxt] = tentative_g
                came_from[nxt] = cur
                f_val = tentative_g + _octile(nx, ny)
                heapq.heappush(open_heap, (f_val, tentative_g, nx, ny))

    if not found:
        return None

    # Reconstruct grid path.
    cells: list[tuple[int, int]] = [goal_cell]
    node = goal_cell
    while node != start_cell:
        node = came_from[node]
        cells.append(node)
    cells.reverse()

    smoothed_cells = smooth_grid_path(costmap, cells)
    world_pts = [costmap.grid_to_world(gx, gy) for gx, gy in smoothed_cells]

    # Anchor endpoints to exact continuous start/goal coordinates when not snapped.
    if start_cell == raw_start:
        world_pts[0] = (start.x, start.y)
    if not goal_was_snapped:
        world_pts[-1] = (goal.x, goal.y)

    return _densify_world_path(world_pts, goal.yaw, max_segment_m=max_segment_m)


def _is_sample_blocked(
    costmap: Costmap2D,
    px: float,
    py: float,
    robot_pose: Pose2D,
    min_clearance_m: float,
) -> bool:
    gx, gy = costmap.world_to_grid(px, py)
    if costmap.is_traversable(gx, gy):
        return False
    dist_from_robot = math.hypot(px - robot_pose.x, py - robot_pose.y)
    if dist_from_robot >= min_clearance_m:
        return True
    if costmap.get_cost(gx, gy) == LETHAL_COST and dist_from_robot >= costmap.robot_radius_m:
        return True
    return False


def is_path_blocked(
    costmap: Costmap2D,
    path: Sequence[Pose2D],
    robot_pose: Pose2D,
    *,
    lookahead_m: float = 2.0,
    min_clearance_m: float | None = None,
) -> bool:
    """Return True if any point on ``path`` strictly ahead of ``robot_pose`` is blocked.

    Projects ``robot_pose`` onto the polyline so points behind the robot along
    the path are never flagged, and ignores non-lethal inflation cells closer
    than ``min_clearance_m`` (default ``max(robot_radius_m + 0.03, 0.20)``) to
    prevent self-blocking replan loops when starting slightly inside inflation.
    """
    if not path:
        return False

    effective_clearance_m = (
        max(costmap.robot_radius_m + 0.03, 0.20)
        if min_clearance_m is None
        else float(min_clearance_m)
    )

    if len(path) == 1:
        p0 = path[0]
        gx, gy = costmap.world_to_grid(p0.x, p0.y)
        if costmap.is_traversable(gx, gy):
            return False
        if costmap.get_cost(gx, gy) == LETHAL_COST:
            return True
        return math.hypot(p0.x - robot_pose.x, p0.y - robot_pose.y) >= effective_clearance_m

    # Project robot_pose onto path segments to find the closest point along the polyline.
    best_seg = 0
    best_px = path[0].x
    best_py = path[0].y
    best_d2 = float('inf')

    for i in range(len(path) - 1):
        p0 = path[i]
        p1 = path[i + 1]
        dx = p1.x - p0.x
        dy = p1.y - p0.y
        len_sq = dx * dx + dy * dy
        if len_sq < 1e-12:
            px, py = p0.x, p0.y
        else:
            frac = max(
                0.0,
                min(1.0, ((robot_pose.x - p0.x) * dx + (robot_pose.y - p0.y) * dy) / len_sq),
            )
            px = p0.x + dx * frac
            py = p0.y + dy * frac
        d2 = (robot_pose.x - px) ** 2 + (robot_pose.y - py) ** 2
        if d2 < best_d2:
            best_d2 = d2
            best_seg = i
            best_px = px
            best_py = py

    sample_step = max(costmap.resolution * 0.5, 0.02)
    checked_dist = 0.0

    # Walk strictly forward from the projection point along remaining path segments.
    forward_segments: list[tuple[float, float, float, float]] = [
        (best_px, best_py, path[best_seg + 1].x, path[best_seg + 1].y)
    ]
    for i in range(best_seg + 1, len(path) - 1):
        forward_segments.append((path[i].x, path[i].y, path[i + 1].x, path[i + 1].y))

    for sx0, sy0, sx1, sy1 in forward_segments:
        seg_len = math.hypot(sx1 - sx0, sy1 - sy0)
        if seg_len < 1e-6:
            continue
        n_steps = max(1, int(math.ceil(seg_len / sample_step)))
        for k in range(1, n_steps + 1):
            frac = k / n_steps
            dist_here = checked_dist + seg_len * frac
            if dist_here > lookahead_m:
                return False
            px = sx0 + (sx1 - sx0) * frac
            py = sy0 + (sy1 - sy0) * frac
            if _is_sample_blocked(costmap, px, py, robot_pose, effective_clearance_m):
                return True
        checked_dist += seg_len
        if checked_dist >= lookahead_m:
            return False
    return False

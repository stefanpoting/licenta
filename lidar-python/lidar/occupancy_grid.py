"""
Step 4: Robot-centric log-odds occupancy grid.

Each cell stores log-odds:
    > 0  → evidence the cell is occupied
    = 0  → unknown
    < 0  → evidence the cell is free
Values are clamped so cells can change their mind when the world changes
(e.g. a person walks out of frame).

The robot is at the center of the grid. There is no odometry, so this is a
rolling local map — fine for reactive obstacle avoidance, not for SLAM.
"""
from __future__ import annotations

import math

import numpy as np

from .frame_parser import LidarFrame


class OccupancyGrid:
    L_FREE = -0.4
    L_OCC = 0.85
    CLAMP = 5.0

    OCC_THRESHOLD = 2.5
    FREE_THRESHOLD = -1.5

    def __init__(self, size_m: float = 10.0, cell_size_m: float = 0.05):
        self.cell_size = cell_size_m
        self.size_m = size_m
        self.n_cells = int(round(size_m / cell_size_m))
        self.center = self.n_cells // 2

        # Indexed [y, x] so imshow with origin='lower' gives standard math axes.
        self.log_odds = np.zeros((self.n_cells, self.n_cells), dtype=np.float32)

    def _world_to_grid(self, x_m: float, y_m: float) -> tuple[int, int]:
        gx = self.center + int(round(x_m / self.cell_size))
        gy = self.center + int(round(y_m / self.cell_size))
        return gx, gy

    def _in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.n_cells and 0 <= gy < self.n_cells

    @staticmethod
    def _bresenham(x0: int, y0: int, x1: int, y1: int):
        """Yield (x, y) along the line from start to end, EXCLUDING the endpoint."""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        x, y = x0, y0
        while (x, y) != (x1, y1):
            yield x, y
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy

    def update(self, frame: LidarFrame) -> None:
        """Fold one LIDAR frame into the grid."""
        free_xs: list[int] = []
        free_ys: list[int] = []
        occ_xs: list[int] = []
        occ_ys: list[int] = []

        for point in frame.points:
            angle_rad = math.radians(point.angle_deg)
            dist_m = point.distance_mm / 1000.0
            x_m = dist_m * math.cos(angle_rad)
            y_m = dist_m * math.sin(angle_rad)

            end_gx, end_gy = self._world_to_grid(x_m, y_m)

            for gx, gy in self._bresenham(self.center, self.center, end_gx, end_gy):
                if self._in_bounds(gx, gy):
                    free_xs.append(gx)
                    free_ys.append(gy)

            if self._in_bounds(end_gx, end_gy):
                occ_xs.append(end_gx)
                occ_ys.append(end_gy)

        # Vectorised log-odds update — much faster than per-cell Python writes.
        if free_xs:
            self.log_odds[free_ys, free_xs] += self.L_FREE
        if occ_xs:
            self.log_odds[occ_ys, occ_xs] += self.L_OCC

        np.clip(self.log_odds, -self.CLAMP, self.CLAMP, out=self.log_odds)

    def distance_to_obstacle(self, angle_deg: float, max_dist_m: float = 5.0) -> float:
        """
        Cast a ray from the robot along angle_deg. Return the distance to the
        first cell whose log-odds exceeds OCC_THRESHOLD, or max_dist_m if none.
        Useful as a primitive for obstacle avoidance.
        """
        angle_rad = math.radians(angle_deg)
        end_x_m = max_dist_m * math.cos(angle_rad)
        end_y_m = max_dist_m * math.sin(angle_rad)
        end_gx, end_gy = self._world_to_grid(end_x_m, end_y_m)

        for gx, gy in self._bresenham(self.center, self.center, end_gx, end_gy):
            if not self._in_bounds(gx, gy):
                break
            if self.log_odds[gy, gx] > self.OCC_THRESHOLD:
                dx = (gx - self.center) * self.cell_size
                dy = (gy - self.center) * self.cell_size
                return math.hypot(dx, dy)
        return max_dist_m

    def binary_map(self) -> np.ndarray:
        """
        Discretise the grid: 0=unknown, 1=free, 2=occupied.
        Use this when feeding a path planner.
        """
        m = np.zeros_like(self.log_odds, dtype=np.uint8)
        m[self.log_odds < self.FREE_THRESHOLD] = 1
        m[self.log_odds > self.OCC_THRESHOLD] = 2
        return m

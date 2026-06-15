"""
Step 5: Polar scan buffer — the reactive layer's data source.

Keeps the most recent distance reading per 1° bin around the robot. Old
readings time out automatically, so:

  - A new obstacle is visible the instant the LIDAR sweeps across it
    (no multi-hit log-odds lag).
  - An obstacle that was there and is now gone fades away after window_s.
  - Ghost hits from the occupancy grid can't mislead avoidance anymore.

The grid stays for mapping; this buffer is for *decisions*.
"""
from __future__ import annotations

import time

from .frame_parser import LidarFrame


class ScanBuffer:
    N_BINS = 360  # one bin per degree

    def __init__(self, window_s: float = 0.5):
        self.window_s = window_s
        self._dist_m = [0.0] * self.N_BINS
        self._ts = [0.0] * self.N_BINS

    def update(self, frame: LidarFrame) -> None:
        now = time.monotonic()
        for p in frame.points:
            idx = int(round(p.angle_deg)) % self.N_BINS
            self._dist_m[idx] = p.distance_mm / 1000.0
            self._ts[idx] = now

    def min_distance_in_sector(
        self,
        center_deg: float,
        half_width_deg: float,
        max_dist_m: float,
    ) -> float:
        """Smallest recent distance in [center-half, center+half] degrees."""
        now = time.monotonic()
        start = int(round(center_deg - half_width_deg))
        end = int(round(center_deg + half_width_deg))

        min_d = max_dist_m
        for a in range(start, end + 1):
            idx = a % self.N_BINS
            if now - self._ts[idx] > self.window_s:
                continue  # stale — pretend we haven't seen anything here
            d = self._dist_m[idx]
            if 0.0 < d < min_d:
                min_d = d
        return min_d

"""
Step 5: Live occupancy grid + reactive obstacle avoidance.

Streams from the LIDAR, accumulates each scan into a log-odds grid for the
background heatmap, and maintains a polar scan buffer for fast avoidance
decisions. Black = occupied, white = free, grey = unknown.

Overlays on top of the grid:
  - Four sector wedges (front / left / right / back) coloured green when clear
    and red when an obstacle sits inside the safety distance.
  - A warning banner when the avoidance logic decides the robot must turn.
  - A sector-distance readout so the decision is traceable.

The grid is the *mapping* layer (slow, noise-resistant). The scan buffer is
the *reactive* layer (fresh, no lag) — the avoidance logic reads from the
buffer, not the grid, so newly-appeared obstacles are seen immediately.
"""
from __future__ import annotations

import argparse
import sys

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
    import matplotlib.patches as mpatches
except ImportError:
    print("ERROR: matplotlib required (pip install matplotlib numpy)", file=sys.stderr)
    sys.exit(1)

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser
from lidar.occupancy_grid import OccupancyGrid
from lidar.scan_buffer import ScanBuffer
from lidar import avoidance


SECTOR_HALF_WIDTH = 30.0  # degrees — matches avoidance.decide()

# Banner text by action label.
ACTION_BANNERS = {
    "turn_left":   "!! OBSTACLE AVOIDANCE — TURN LEFT !!",
    "turn_right":  "!! OBSTACLE AVOIDANCE — TURN RIGHT !!",
    "turn_around": "!! OBSTACLE AVOIDANCE — TURN AROUND !!",
    "stop":        "!! OBSTACLE AVOIDANCE — STOP, BOXED IN !!",
}


class LiveAvoidanceViewer:
    def __init__(
        self,
        port: str,
        baud: int,
        size_m: float,
        cell_size_m: float,
        heading_deg: float,
        safety_m: float,
    ):
        self.port = port
        self.baud = baud
        self.heading = heading_deg
        self.safety = safety_m

        self.reader = SerialReader(port, baud)
        self.parser = FrameParser()
        self.grid = OccupancyGrid(size_m=size_m, cell_size_m=cell_size_m)
        # Fast reactive layer: latest-per-angle distances, ignores stale bins.
        self.scan = ScanBuffer(window_s=0.5)

        self.frame_count = 0

        self.fig, self.ax = plt.subplots(figsize=(10, 10))
        half = size_m / 2.0
        self.img = self.ax.imshow(
            self.grid.log_odds,
            cmap="gray_r",
            vmin=-self.grid.CLAMP,
            vmax=self.grid.CLAMP,
            origin="lower",
            extent=(-half, half, -half, half),
            interpolation="nearest",
        )
        self.ax.scatter(0, 0, c="red", s=80, marker="^", label="Robot", zorder=5)
        self.ax.set_aspect("equal")
        self.ax.set_xlabel("X (m)")
        self.ax.set_ylabel("Y (m)")
        self.ax.grid(True, alpha=0.2, color="cyan")
        self.ax.legend(loc="upper right")

        # Sector wedges — recreated each tick, tracked here so we can remove them.
        self.wedges: list[mpatches.Wedge] = []

        # Warning banner (hidden until an avoidance action triggers).
        self.banner = self.ax.text(
            0.5, 0.97, "",
            transform=self.ax.transAxes,
            ha="center", va="top",
            fontsize=18, fontweight="bold", color="white",
            bbox=dict(facecolor="red", alpha=0.85, pad=8, edgecolor="white"),
            visible=False, zorder=10,
        )

        # Per-sector distance readout (bottom-left corner).
        self.readout = self.ax.text(
            0.02, 0.02, "",
            transform=self.ax.transAxes,
            ha="left", va="bottom",
            fontsize=10, family="monospace", color="white",
            bbox=dict(facecolor="black", alpha=0.65, pad=5, edgecolor="none"),
            zorder=10,
        )

    def _sector_centers(self) -> list[tuple[str, float]]:
        return [
            ("front", self.heading),
            ("left",  self.heading + 90.0),
            ("right", self.heading - 90.0),
            ("back",  self.heading + 180.0),
        ]

    def _redraw_wedges(self, decision: avoidance.Decision) -> None:
        for w in self.wedges:
            w.remove()
        self.wedges = []

        dists = {
            "front": decision.front_m,
            "left":  decision.left_m,
            "right": decision.right_m,
            "back":  decision.back_m,
        }
        for name, center_deg in self._sector_centers():
            dist = dists[name]
            color = "red" if dist < self.safety else "lime"
            wedge = mpatches.Wedge(
                center=(0, 0),
                r=dist,
                theta1=center_deg - SECTOR_HALF_WIDTH,
                theta2=center_deg + SECTOR_HALF_WIDTH,
                alpha=0.35,
                facecolor=color,
                edgecolor=color,
                linewidth=1.0,
                zorder=3,
            )
            self.ax.add_patch(wedge)
            self.wedges.append(wedge)

    def update(self, _frame_num):
        chunk = self.reader.read(400)
        if chunk:
            for byte_val in chunk:
                frame = self.parser.feed_byte(byte_val)
                if frame:
                    self.grid.update(frame)
                    self.scan.update(frame)
                    self.frame_count += 1

        self.img.set_data(self.grid.log_odds)

        # Avoidance decision uses the fresh scan buffer, NOT the slow grid.
        decision = avoidance.decide(
            self.scan, heading_deg=self.heading, safety_m=self.safety
        )
        self._redraw_wedges(decision)

        if decision.action == "forward":
            self.banner.set_visible(False)
        else:
            self.banner.set_text(ACTION_BANNERS.get(decision.action, decision.action))
            self.banner.set_visible(True)

        self.readout.set_text(
            f"F: {decision.front_m:4.2f} m   L: {decision.left_m:4.2f} m   "
            f"R: {decision.right_m:4.2f} m   B: {decision.back_m:4.2f} m\n"
            f"heading: {self.heading:>5.0f}°   safety: {self.safety:.2f} m\n"
            f"{decision.reason}"
        )

        self.ax.set_title(
            f"Occupancy + Avoidance | Frames: {self.frame_count} | "
            f"cell={self.grid.cell_size * 100:.0f} cm"
        )
        return (self.img,)

    def run(self):
        print(f"Opening {self.port} @ {self.baud} baud", file=sys.stderr)
        self.reader.open()
        try:
            # blit=False because the title, banner, readout, and wedges all change.
            _anim = animation.FuncAnimation(
                self.fig, self.update, interval=50, blit=False, cache_frame_data=False
            )
            plt.show()
        except KeyboardInterrupt:
            print("\nInterrupted", file=sys.stderr)
        finally:
            self.reader.close()
            stats = self.parser.get_stats()
            print(
                f"\n[STATS] Frames: {stats['frames_decoded']} | "
                f"Skipped: {stats['frames_skipped']}",
                file=sys.stderr,
            )


def main() -> int:
    ap = argparse.ArgumentParser(description="Live LIDAR occupancy + avoidance")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument("--size", type=float, default=10.0, help="Grid size in meters (square)")
    ap.add_argument("--cell", type=float, default=0.05, help="Cell size in meters")
    ap.add_argument("--heading", type=float, default=0.0,
                    help="Virtual robot heading in degrees (0 = +X axis)")
    ap.add_argument("--safety", type=float, default=0.4,
                    help="Safety distance in meters — trigger avoidance below this")
    args = ap.parse_args()

    viewer = LiveAvoidanceViewer(
        args.port, args.baud, args.size, args.cell, args.heading, args.safety
    )
    viewer.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())

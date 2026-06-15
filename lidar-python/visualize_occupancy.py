"""
Step 4: Live occupancy-grid visualization.

Streams from the LIDAR, accumulates each scan into a log-odds grid, and
displays the grid as a heatmap. Black = occupied, white = free, grey = unknown.
"""
from __future__ import annotations

import argparse
import sys

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
except ImportError:
    print("ERROR: matplotlib required (pip install matplotlib numpy)", file=sys.stderr)
    sys.exit(1)

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser
from lidar.occupancy_grid import OccupancyGrid


class LiveOccupancyViewer:
    def __init__(self, port: str, baud: int, size_m: float, cell_size_m: float):
        self.port = port
        self.baud = baud

        self.reader = SerialReader(port, baud)
        self.parser = FrameParser()
        self.grid = OccupancyGrid(size_m=size_m, cell_size_m=cell_size_m)

        self.frame_count = 0

        self.fig, self.ax = plt.subplots(figsize=(10, 10))
        half = size_m / 2.0
        # gray_r → high log-odds (occupied) renders dark, low (free) renders white,
        # zero (unknown) sits at mid-grey.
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

    def update(self, _frame_num):
        chunk = self.reader.read(400)
        if chunk:
            for byte_val in chunk:
                frame = self.parser.feed_byte(byte_val)
                if frame:
                    self.grid.update(frame)
                    self.frame_count += 1

        self.img.set_data(self.grid.log_odds)
        self.ax.set_title(
            f"Occupancy Grid | Frames: {self.frame_count} | "
            f"cell={self.grid.cell_size * 100:.0f} cm"
        )
        return (self.img,)

    def run(self):
        print(f"Opening {self.port} @ {self.baud} baud", file=sys.stderr)
        self.reader.open()
        try:
            # blit=False because the title updates every tick.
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
    ap = argparse.ArgumentParser(description="Live LIDAR occupancy-grid visualization")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument("--size", type=float, default=10.0, help="Grid size in meters (square)")
    ap.add_argument("--cell", type=float, default=0.05, help="Cell size in meters")
    args = ap.parse_args()

    viewer = LiveOccupancyViewer(args.port, args.baud, args.size, args.cell)
    viewer.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())

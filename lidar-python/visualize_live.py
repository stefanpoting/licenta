"""
Step 3: Live real-time LIDAR visualization.

Streams data from LIDAR, parses frames, and displays them in real-time.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

try:
    import matplotlib.pyplot as plt
    import matplotlib.animation as animation
    import numpy as np
except ImportError:
    print("ERROR: matplotlib and numpy required", file=sys.stderr)
    print("Install: pip install matplotlib numpy", file=sys.stderr)
    sys.exit(1)

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


class LiveLidarViewer:
    """Real-time LIDAR visualization."""

    def __init__(self, port: str, baud: int, max_distance: float = 5.0):
        self.port = port
        self.baud = baud
        self.max_distance = max_distance
        
        self.reader = SerialReader(port, baud)
        self.parser = FrameParser()
        
        self.xs = []
        self.ys = []
        self.frame_count = 0
        self.point_count = 0
        
        # Matplotlib setup
        self.fig, self.ax = plt.subplots(figsize=(10, 10))
        self.scatter = None

        self._init_plot()

        # One persistent scatter — we mutate its offsets each tick instead of
        # removing and rebuilding. Much faster than remove()+scatter().
        self.scatter = self.ax.scatter(
            [], [], c="blue", s=1, alpha=0.5, label="Points"
        )

    def _init_plot(self):
        """Initialize the plot axes."""
        self.ax.set_aspect("equal")
        self.ax.set_xlabel("X (meters)")
        self.ax.set_ylabel("Y (meters)")
        self.ax.set_title("LIDAR Live Visualization")
        self.ax.grid(True, alpha=0.3)
        
        # Circle at max distance
        circle = plt.Circle(
            (0, 0), self.max_distance, fill=False, 
            color="gray", linestyle="--", alpha=0.5
        )
        self.ax.add_patch(circle)
        
        # Robot at origin
        self.ax.scatter(0, 0, c="red", s=100, marker="^", label="Robot", zorder=10)
        
        # Limits
        margin = 0.5
        self.ax.set_xlim(-self.max_distance - margin, self.max_distance + margin)
        self.ax.set_ylim(-self.max_distance - margin, self.max_distance + margin)
        
        self.ax.legend()

    def _polar_to_cartesian(self, angle_deg: float, distance_mm: float) -> tuple[float, float]:
        """Convert polar to cartesian."""
        angle_rad = math.radians(angle_deg)
        dist_m = distance_mm / 1000.0
        x = dist_m * math.cos(angle_rad)
        y = dist_m * math.sin(angle_rad)
        return x, y

    def update(self, frame_num):
        """Called by animation timer. Read bytes, parse frames, update plot."""
        # Read some bytes from serial
        chunk = self.reader.read(100)
        if not chunk:
            return self.scatter,

        # Feed to parser
        for byte_val in chunk:
            frame = self.parser.feed_byte(byte_val)
            if frame:
                self.frame_count += 1
                
                # Add points to plot
                for point in frame.points:
                    x, y = self._polar_to_cartesian(point.angle_deg, point.distance_mm)
                    dist_m = point.distance_mm / 1000.0
                    
                    if dist_m <= self.max_distance:
                        self.xs.append(x)
                        self.ys.append(y)
                        self.point_count += 1

        # Update scatter plot (limit points for performance)
        max_points = 5000
        if len(self.xs) > max_points:
            self.xs = self.xs[-max_points:]
            self.ys = self.ys[-max_points:]

        if self.xs:
            self.scatter.set_offsets(np.column_stack([self.xs, self.ys]))

        # Update title with stats
        self.ax.set_title(
            f"LIDAR Live | Frames: {self.frame_count} | "
            f"Points: {self.point_count} | Buffer: {len(self.xs)}"
        )

        return self.scatter,

    def run(self):
        """Start live visualization."""
        print(f"Opening {self.port} @ {self.baud} baud", file=sys.stderr)
        self.reader.open()

        try:
            # Animation updates at ~20 FPS
            # blit=False because the title changes every tick; blit only
            # redraws the returned artists, which would leave the title stale.
            anim = animation.FuncAnimation(
                self.fig, self.update, interval=50, blit=False, cache_frame_data=False
            )
            plt.show()
        except KeyboardInterrupt:
            print("\nInterrupted", file=sys.stderr)
        finally:
            self.reader.close()
            stats = self.parser.get_stats()
            print(f"\n[STATS] Frames: {stats['frames_decoded']} | "
                  f"Skipped: {stats['frames_skipped']} | "
                  f"Points: {self.point_count}", file=sys.stderr)


def main() -> int:
    ap = argparse.ArgumentParser(description="Live LIDAR visualization")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument(
        "--max-distance",
        type=float,
        default=5.0,
        help="Maximum distance to display (meters)",
    )
    args = ap.parse_args()

    viewer = LiveLidarViewer(args.port, args.baud, args.max_distance)
    viewer.run()
    return 0


if __name__ == "__main__":
    sys.exit(main())

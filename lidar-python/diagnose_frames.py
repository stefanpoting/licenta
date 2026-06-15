"""
Diagnostic: Check distance decoding and angle convention.

Print sample frames to identify the problem.
"""
from __future__ import annotations

import argparse
import sys
import time

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


def main() -> int:
    ap = argparse.ArgumentParser(description="Diagnose LIDAR frame data")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument(
        "--frames",
        type=int,
        default=5,
        help="Number of frames to print",
    )
    args = ap.parse_args()

    parser = FrameParser()
    frame_count = 0

    print(f"Opening {args.port} @ {args.baud} baud", file=sys.stderr)
    print(f"Collecting {args.frames} frames for analysis...\n", file=sys.stderr)

    with SerialReader(args.port, args.baud) as reader:
        try:
            while frame_count < args.frames:
                byte_data = reader.read(1)
                if not byte_data:
                    continue

                byte_val = byte_data[0]
                frame = parser.feed_byte(byte_val)

                if frame:
                    frame_count += 1
                    print(f"--- FRAME {frame_count} ---")
                    print(f"Start angle: {frame.start_angle_deg:.2f}°")
                    print(f"End angle:   {frame.end_angle_deg:.2f}°")
                    print(f"Points: {len(frame.points)}")
                    print()

                    # Print each point with raw + shifted values
                    for i, point in enumerate(frame.points):
                        raw_mm = point.distance_mm
                        shifted_mm = raw_mm >> 2  # Try bit shift
                        print(
                            f"  [{i:2d}] angle={point.angle_deg:6.2f}° "
                            f"| raw={raw_mm:6d}mm | >>2={shifted_mm:6d}mm"
                        )
                    print()

        except KeyboardInterrupt:
            pass

    print(f"\n✅ Collected {frame_count} frames", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

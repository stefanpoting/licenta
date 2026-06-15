"""
Step 2: Extract distance values from live LIDAR stream.

Reads from serial port, parses AA55 packets, and stores frames to a CSV file
for later visualization.
"""
from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


def main() -> int:
    ap = argparse.ArgumentParser(description="Extract LIDAR frames to CSV")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument(
        "--duration",
        type=int,
        default=10,
        help="Collect for N seconds (default 10)",
    )
    ap.add_argument(
        "--output",
        type=str,
        default="lidar_data.csv",
        help="Output CSV file",
    )
    args = ap.parse_args()

    output_file = Path(args.output)
    
    print(f"Opening {args.port} @ {args.baud} baud", file=sys.stderr)
    print(f"Collecting for {args.duration} seconds...", file=sys.stderr)
    print(f"Output: {output_file}", file=sys.stderr)

    parser = FrameParser()
    all_points = []
    frame_count = 0
    start_time = time.monotonic()

    with SerialReader(args.port, args.baud) as reader:
        try:
            while time.monotonic() - start_time < args.duration:
                byte_data = reader.read(1)
                if not byte_data:
                    continue

                byte_val = byte_data[0]
                frame = parser.feed_byte(byte_val)

                if frame:
                    frame_count += 1
                    all_points.extend(frame.points)
                    # Progress indicator
                    if frame_count % 10 == 0:
                        print(f"  Frame {frame_count}: {len(frame.points)} points", file=sys.stderr)

        except KeyboardInterrupt:
            print("\nInterrupted by user", file=sys.stderr)

    elapsed = time.monotonic() - start_time
    stats = parser.get_stats()

    print(f"\n[DONE] {elapsed:.2f}s elapsed", file=sys.stderr)
    print(f"  Frames decoded: {stats['frames_decoded']}", file=sys.stderr)
    print(f"  Frames skipped: {stats['frames_skipped']}", file=sys.stderr)
    print(f"  Total points: {len(all_points)}", file=sys.stderr)

    # Write CSV
    with open(output_file, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["angle_deg", "distance_mm"])
        writer.writeheader()
        for point in all_points:
            writer.writerow({
                "angle_deg": f"{point.angle_deg:.2f}",
                "distance_mm": point.distance_mm,
            })

    print(f"✅ Saved {len(all_points)} points to {output_file}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())

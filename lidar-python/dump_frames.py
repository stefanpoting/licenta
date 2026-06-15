"""
Dump raw frame bytes to understand packet structure.
"""
from __future__ import annotations

import argparse
import sys

from lidar.serial_reader import SerialReader
from lidar.frame_parser import FrameParser


def hex_dump(data: bytes, label: str = "") -> None:
    """Pretty-print hex data."""
    if label:
        print(f"\n{label}")
    for i in range(0, len(data), 16):
        chunk = data[i : i + 16]
        hex_str = " ".join(f"{b:02X}" for b in chunk)
        ascii_str = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        print(f"  {i:04d}:  {hex_str:<48}  {ascii_str}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Dump raw frame bytes")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument(
        "--frames",
        type=int,
        default=3,
        help="Number of frames to dump",
    )
    args = ap.parse_args()

    parser = FrameParser()
    frame_count = 0

    print(f"Opening {args.port} @ {args.baud} baud", file=sys.stderr)
    print(f"Dumping {args.frames} raw frames...\n", file=sys.stderr)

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
                    hex_dump(frame.raw_bytes, f"--- FRAME {frame_count} (40 bytes) ---")
                    print(f"Angles: {frame.start_angle_deg:.2f}° → {frame.end_angle_deg:.2f}°")
                    print(f"Points extracted: {len(frame.points)}")

        except KeyboardInterrupt:
            pass

    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
Step 1: raw hex dump.

Open the LIDAR serial port and print incoming bytes as hex, in 16-byte rows.
This proves we can read — no parsing yet. Stop with Ctrl+C.
"""
from __future__ import annotations

import argparse
import sys
import time

from lidar.serial_reader import SerialReader


BYTES_PER_ROW = 16


def hex_dump_row(offset: int, chunk: bytes) -> str:
    hex_part = " ".join(f"{b:02X}" for b in chunk)
    ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
    return f"{offset:08X}  {hex_part:<{BYTES_PER_ROW * 3}}  {ascii_part}"


def find_headers(data: bytes, header: bytes) -> list[int]:
    hits = []
    i = 0
    while True:
        j = data.find(header, i)
        if j < 0:
            break
        hits.append(j)
        i = j + 1
    return hits


def main() -> int:
    ap = argparse.ArgumentParser(description="M1C1_Mini raw hex dump")
    ap.add_argument("--port", default="COM14", help="Serial port (default COM14)")
    ap.add_argument("--baud", type=int, default=153600, help="Baud rate")
    ap.add_argument(
        "--max-bytes",
        type=int,
        default=0,
        help="Stop after this many bytes (0 = run until Ctrl+C)",
    )
    ap.add_argument(
        "--find-header",
        default="",
        help="Hex pattern to locate in the capture (e.g. AA55 or A55A). "
             "When set, suppresses per-row printing and reports offsets + a summary.",
    )
    args = ap.parse_args()

    header = bytes.fromhex(args.find_header) if args.find_header else b""
    collecting = bool(header)

    print(f"Opening {args.port} @ {args.baud}", file=sys.stderr)
    if collecting:
        print(f"[mode] scanning for header {header.hex().upper()}", file=sys.stderr)

    offset = 0
    row_buf = bytearray()
    full_capture = bytearray() if collecting else None
    start = time.monotonic()

    with SerialReader(args.port, args.baud) as reader:
        try:
            while True:
                chunk = reader.read(BYTES_PER_ROW)
                if not chunk:
                    continue
                row_buf.extend(chunk)
                if collecting:
                    full_capture.extend(chunk)
                while len(row_buf) >= BYTES_PER_ROW:
                    row = bytes(row_buf[:BYTES_PER_ROW])
                    del row_buf[:BYTES_PER_ROW]
                    if not collecting:
                        print(hex_dump_row(offset, row))
                    offset += BYTES_PER_ROW
                if args.max_bytes and offset >= args.max_bytes:
                    break
        except KeyboardInterrupt:
            pass

    if row_buf:
        if not collecting:
            print(hex_dump_row(offset, bytes(row_buf)))
        offset += len(row_buf)

    if collecting:
        data = bytes(full_capture)
        hits = find_headers(data, header)
        print(f"[scan] {len(hits)} occurrences of {header.hex().upper()} in {len(data)} bytes")
        for idx, pos in enumerate(hits[:20]):
            window = data[pos:pos + 16]
            print(f"  #{idx:02d} @ 0x{pos:06X}  {window.hex(' ').upper()}")
        if len(hits) > 20:
            print(f"  ... {len(hits) - 20} more")
        if len(hits) >= 2:
            gaps = [hits[i + 1] - hits[i] for i in range(len(hits) - 1)]
            gaps.sort()
            print(f"[gaps] min={gaps[0]} median={gaps[len(gaps)//2]} max={gaps[-1]}")

    elapsed = time.monotonic() - start
    rate = offset / elapsed if elapsed > 0 else 0.0
    print(
        f"\n[stats] {offset} bytes in {elapsed:.2f}s → {rate:.0f} B/s",
        file=sys.stderr,
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
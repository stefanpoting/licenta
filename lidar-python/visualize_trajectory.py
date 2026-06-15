"""
Trajectory logger & plotter (TEXT mode).

The STM32 firmware streams human-readable status lines over UART2 (printf),
e.g.:

    Packets=123 Errors=0 | Points=45 | Pos=(176,-698) Heading=265.0°
    F=820 L=1500 R=1200 pts=44 | CMD=FORWARD

This script extracts the dead-reckoning position from the `Pos=(x,y)` lines
(and the current command from the `CMD=` lines), logs them to a CSV, and
plots the path the robot actually drove.

Two modes:
    Live    : python visualize_trajectory.py --port COM6 --baud 115200
              Records until Ctrl+C, saves run_log.csv, then shows the plot.
    Replay  : python visualize_trajectory.py --replay run_log.csv
              Re-plots a previously saved run (no robot needed).

Note: this reads the printf TEXT stream (mission_stream_init(false) in
firmware). No firmware change or reflash is needed.
"""
from __future__ import annotations

import argparse
import csv
import re
import sys

try:
    import matplotlib.pyplot as plt
except ImportError:
    print("ERROR: matplotlib required → pip install matplotlib", file=sys.stderr)
    sys.exit(1)

try:
    import serial
except ImportError:
    print("ERROR: pyserial required → pip install pyserial", file=sys.stderr)
    sys.exit(1)


# Pos=(176,-698)  Heading=265.0
POS_RE = re.compile(
    r"Pos=\(\s*(-?\d+(?:\.\d+)?)\s*,\s*(-?\d+(?:\.\d+)?)\s*\)"
    r"(?:\s*Heading=\s*(-?\d+(?:\.\d+)?))?"
)
CMD_RE = re.compile(r"CMD=([A-Z_]+)")

DEFAULT_CSV = "run_log.csv"


def record_live(port: str, baud: int, csv_path: str) -> list[dict]:
    rows: list[dict] = []
    last_cmd = "FORWARD"
    print(f"Listening on {port} @ {baud}. Drive the robot, then Ctrl+C to stop.",
          file=sys.stderr)
    try:
        with serial.Serial(port, baud, timeout=0.5) as ser:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()

                m_cmd = CMD_RE.search(line)
                if m_cmd:
                    last_cmd = m_cmd.group(1)

                m = POS_RE.search(line)
                if not m:
                    continue

                x = float(m.group(1))
                y = float(m.group(2))
                heading = float(m.group(3)) if m.group(3) is not None else 0.0

                rows.append({
                    "idx": len(rows),
                    "pos_x_mm": x,
                    "pos_y_mm": y,
                    "heading_deg": heading,
                    "command": last_cmd,
                })
                if len(rows) % 10 == 0:
                    print(f"  {len(rows)} samples (last: x={x:.0f} y={y:.0f} "
                          f"hdg={heading:.0f}° cmd={last_cmd})", file=sys.stderr)
    except KeyboardInterrupt:
        print("\nStopped.", file=sys.stderr)
    except serial.SerialException as e:
        print(f"Serial error: {e}", file=sys.stderr)

    if rows:
        with open(csv_path, "w", newline="") as f:
            writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            writer.writeheader()
            writer.writerows(rows)
        print(f"Saved {len(rows)} samples → {csv_path}", file=sys.stderr)
    else:
        print("No 'Pos=(x,y)' lines received. Check that the firmware printf "
              "output is on this port and that the robot was moving.",
              file=sys.stderr)
    return rows


def load_csv(csv_path: str) -> list[dict]:
    rows: list[dict] = []
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({
                "pos_x_mm": float(r["pos_x_mm"]),
                "pos_y_mm": float(r["pos_y_mm"]),
                "heading_deg": float(r.get("heading_deg", 0) or 0),
                "command": r.get("command", "FORWARD"),
            })
    return rows


def plot_trajectory(rows: list[dict], out_png: str = "trajectory.png") -> None:
    if not rows:
        print("Nothing to plot.", file=sys.stderr)
        return

    # Plot relative to the start point: the firmware's absolute position is an
    # un-reset accumulator, so we zero it to the first sample. The SHAPE and
    # SCALE of the path are preserved; only the misleading absolute offset is
    # removed.
    x0 = rows[0]["pos_x_mm"]
    y0 = rows[0]["pos_y_mm"]

    xs = [r["pos_x_mm"] - x0 for r in rows]
    ys = [r["pos_y_mm"] - y0 for r in rows]

    fig, ax = plt.subplots(figsize=(9, 9))
    ax.plot(xs, ys, "-", color="#1976d2", linewidth=1.5, label="Traiectorie")

    av_x = [r["pos_x_mm"] - x0 for r in rows if r["command"] != "FORWARD"]
    av_y = [r["pos_y_mm"] - y0 for r in rows if r["command"] != "FORWARD"]
    if av_x:
        ax.scatter(av_x, av_y, c="#ff9800", s=14, zorder=4,
                   label="Evitare (viraj)")

    ax.scatter([xs[0]], [ys[0]], c="green", s=120, marker="o",
               zorder=5, label="Start")
    ax.scatter([xs[-1]], [ys[-1]], c="red", s=120, marker="s",
               zorder=5, label="Stop")

    ax.set_aspect("equal")
    ax.set_xlabel("X relativ la start (mm)")
    ax.set_ylabel("Y relativ la start (mm)")
    ax.set_title("Traiectoria robotului (dead reckoning, relativ la start)")
    ax.grid(True, alpha=0.3)
    ax.legend()

    fig.tight_layout()
    fig.savefig(out_png, dpi=200)
    print(f"Figure saved → {out_png}", file=sys.stderr)
    plt.show()


def main() -> int:
    ap = argparse.ArgumentParser(description="Robot trajectory logger & plotter (text mode)")
    ap.add_argument("--port", default="COM6", help="UART2 serial port (default COM6)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (UART2)")
    ap.add_argument("--csv", default=DEFAULT_CSV, help="CSV output path (live mode)")
    ap.add_argument("--replay", metavar="CSV", help="Skip serial; plot a saved CSV")
    ap.add_argument("--out", default="trajectory.png", help="Output PNG path")
    args = ap.parse_args()

    if args.replay:
        rows = load_csv(args.replay)
    else:
        rows = record_live(args.port, args.baud, args.csv)

    plot_trajectory(rows, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
Avoidance timeline — front distance vs. time, with FSM state and hysteresis.

The STM32 firmware prints, once per second, a status line over UART2:

    F=820 L=1500 R=1200 pts=44 | CMD=FWD

This script logs those lines, then plots the front distance over time with
the hysteresis thresholds (enter at 1000 mm, exit at 1400 mm) marked, and
shades the intervals where the robot was in an avoidance command
(LEFT/RIGHT/STOP). This demonstrates the hysteresis behaviour on REAL data.

Two modes:
    Live    : python avoidance_timeline.py --port COM6 --baud 115200
              Records until Ctrl+C, saves timeline_log.csv, then plots.
    Replay  : python avoidance_timeline.py --replay timeline_log.csv

Note: the firmware prints this line once per second (g_loop_tick % 20). For
a finer plot, change `% 20` to e.g. `% 5` (every 250 ms) in main.c, recompile.
"""
from __future__ import annotations

import argparse
import csv
import re
import sys
import time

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


# F=820 L=1500 R=1200 pts=44 | CMD=FWD
LINE_RE = re.compile(
    r"F=(-?\d+)\s+L=(-?\d+)\s+R=(-?\d+).*?CMD=([A-Z_]+)"
)

ENTER_MM = 1000   # prag intrare în avoidance
EXIT_MM = 1400    # prag ieșire (hysteresis)
FORWARD_TOKENS = {"FWD", "FORWARD", "FW", "F"}

DEFAULT_CSV = "timeline_log.csv"


def record_live(port: str, baud: int, csv_path: str) -> list[dict]:
    rows: list[dict] = []
    t0 = None
    print(f"Listening on {port} @ {baud}. Run the robot, then Ctrl+C to stop.",
          file=sys.stderr)
    try:
        with serial.Serial(port, baud, timeout=0.5) as ser:
            while True:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("utf-8", errors="ignore").strip()
                m = LINE_RE.search(line)
                if not m:
                    continue
                now = time.monotonic()
                if t0 is None:
                    t0 = now
                rows.append({
                    "t_s": round(now - t0, 3),
                    "front_mm": int(m.group(1)),
                    "left_mm": int(m.group(2)),
                    "right_mm": int(m.group(3)),
                    "cmd": m.group(4),
                })
                if len(rows) % 5 == 0:
                    r = rows[-1]
                    print(f"  t={r['t_s']:.0f}s F={r['front_mm']} CMD={r['cmd']}",
                          file=sys.stderr)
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
        print("No 'F=.. L=.. R=.. | CMD=..' lines received. Check the port.",
              file=sys.stderr)
    return rows


def load_csv(csv_path: str) -> list[dict]:
    rows: list[dict] = []
    with open(csv_path, newline="") as f:
        for r in csv.DictReader(f):
            rows.append({
                "t_s": float(r["t_s"]),
                "front_mm": int(float(r["front_mm"])),
                "left_mm": int(float(r["left_mm"])),
                "right_mm": int(float(r["right_mm"])),
                "cmd": r["cmd"],
            })
    return rows


def plot_timeline(rows: list[dict], out_png: str = "avoidance_timeline.png") -> None:
    if not rows:
        print("Nothing to plot.", file=sys.stderr)
        return

    ts = [r["t_s"] for r in rows]
    front = [r["front_mm"] for r in rows]

    fig, ax = plt.subplots(figsize=(11, 6))

    # Shade intervals where the robot was avoiding (CMD != forward).
    shaded_label_used = False
    i = 0
    n = len(rows)
    while i < n:
        if rows[i]["cmd"].upper() not in FORWARD_TOKENS:
            j = i
            while j < n and rows[j]["cmd"].upper() not in FORWARD_TOKENS:
                j += 1
            t_start = rows[i]["t_s"]
            t_end = rows[j - 1]["t_s"]
            ax.axvspan(t_start, t_end if t_end > t_start else t_start + 0.5,
                       color="#ffcc80", alpha=0.5,
                       label="Avoidance (viraj)" if not shaded_label_used else None)
            shaded_label_used = True
            i = j
        else:
            i += 1

    ax.plot(ts, front, "-o", color="#1565c0", markersize=3,
            linewidth=1.5, label="Distanță frontală")

    ax.axhline(ENTER_MM, color="#c62828", linestyle="--", linewidth=1.3,
               label=f"Prag intrare ({ENTER_MM} mm)")
    ax.axhline(EXIT_MM, color="#2e7d32", linestyle="--", linewidth=1.3,
               label=f"Prag ieșire ({EXIT_MM} mm)")

    ax.set_xlabel("Timp (s)")
    ax.set_ylabel("Distanță frontală (mm)")
    ax.set_title("Distanța frontală și starea FSM în timp (histerezis pe date reale)")
    # Cap pentru lizibilitate în jurul pragurilor; valorile „clear" mari sunt tăiate.
    top = min(2500, max(front) + 200) if max(front) > 0 else 2500
    ax.set_ylim(0, max(top, EXIT_MM + 300))
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(out_png, dpi=200)
    print(f"Figure saved → {out_png}", file=sys.stderr)
    plt.show()


def main() -> int:
    ap = argparse.ArgumentParser(description="Avoidance timeline logger & plotter")
    ap.add_argument("--port", default="COM6", help="UART2 serial port (default COM6)")
    ap.add_argument("--baud", type=int, default=115200, help="Baud rate (UART2)")
    ap.add_argument("--csv", default=DEFAULT_CSV, help="CSV output path (live mode)")
    ap.add_argument("--replay", metavar="CSV", help="Skip serial; plot a saved CSV")
    ap.add_argument("--out", default="avoidance_timeline.png", help="Output PNG path")
    args = ap.parse_args()

    if args.replay:
        rows = load_csv(args.replay)
    else:
        rows = record_live(args.port, args.baud, args.csv)

    plot_timeline(rows, args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""
Bar chart — detection rate by obstacle type.

Visualizes the estimated detection rates reported in the testing chapter
(section 4.4.1). Values are presented as ranges (min–max) with the bar at
the midpoint and an error bar spanning the reported range.

Standalone — no robot/serial needed:
    python detection_rate_chart.py
"""
from __future__ import annotations

import sys

try:
    import matplotlib.pyplot as plt
except ImportError:
    print("ERROR: matplotlib required → pip install matplotlib", file=sys.stderr)
    sys.exit(1)


# (etichetă, min%, max%) — cifrele raportate în 4.4.1
DATA = [
    ("Obstacole mari\n(pereți, cutii >50 mm)", 95, 100),
    ("Obstacole subțiri\n(picioare scaun ~30 mm)", 40, 60),
    ("Suprafețe reflectante\n(oglindă)", 0, 0),
]

COLORS = ["#2e7d32", "#f9a825", "#c62828"]


def main() -> int:
    labels = [d[0] for d in DATA]
    mins = [d[1] for d in DATA]
    maxs = [d[2] for d in DATA]
    mids = [(lo + hi) / 2 for lo, hi in zip(mins, maxs)]
    # asimetric error bars: de la mid la min/max
    err_low = [m - lo for m, lo in zip(mids, mins)]
    err_high = [hi - m for m, hi in zip(mids, maxs)]

    fig, ax = plt.subplots(figsize=(8, 6))
    bars = ax.bar(labels, mids, color=COLORS, width=0.6,
                  yerr=[err_low, err_high], capsize=8,
                  error_kw={"ecolor": "#333", "elinewidth": 1.5})

    # etichete cu valoarea (interval) deasupra fiecărei bare
    for bar, lo, hi in zip(bars, mins, maxs):
        label = f"{lo}–{hi}%" if lo != hi else f"~{lo}%"
        ax.text(bar.get_x() + bar.get_width() / 2,
                max(hi, 3) + 2, label,
                ha="center", va="bottom", fontsize=11, fontweight="bold")

    ax.set_ylabel("Rata de detecție estimată (%)")
    ax.set_title("Rata de detecție în funcție de tipul obstacolului")
    ax.set_ylim(0, 110)
    ax.grid(axis="y", alpha=0.3)

    fig.tight_layout()
    out = "detection_rate.png"
    fig.savefig(out, dpi=200)
    print(f"Figure saved → {out}", file=sys.stderr)
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())

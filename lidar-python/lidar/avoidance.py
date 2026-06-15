"""
Step 5: Reactive obstacle avoidance.

Given a fresh polar scan buffer and a virtual robot heading, this module
decides what the robot *should* do: continue forward, turn left/right,
turn around, or stop.

Uses the scan buffer (latest reading per angular bin) rather than the
occupancy grid — the grid's log-odds accumulation is intentionally slow,
which is great for mapping but terrible for reactive avoidance.
"""
from __future__ import annotations

from dataclasses import dataclass

from .scan_buffer import ScanBuffer


@dataclass
class Decision:
    action: str          # 'forward' | 'turn_left' | 'turn_right' | 'turn_around' | 'stop'
    front_m: float
    left_m: float
    right_m: float
    back_m: float
    reason: str


def decide(
    scan: ScanBuffer,
    heading_deg: float = 0.0,
    safety_m: float = 0.4,
    max_check_m: float = 2.0,
) -> Decision:
    """
    Inspect four sectors around the robot and return a motion command.

    Sector layout relative to heading:
        front   : heading ± 30°
        left    : heading + 90° ± 30°
        right   : heading - 90° ± 30°
        back    : heading + 180° ± 30°
    """
    front = scan.min_distance_in_sector(heading_deg,         30.0, max_check_m)
    left  = scan.min_distance_in_sector(heading_deg + 90.0,  30.0, max_check_m)
    right = scan.min_distance_in_sector(heading_deg - 90.0,  30.0, max_check_m)
    back  = scan.min_distance_in_sector(heading_deg + 180.0, 30.0, max_check_m)

    if front >= safety_m:
        return Decision(
            action="forward",
            front_m=front, left_m=left, right_m=right, back_m=back,
            reason=f"front clear ({front:.2f} m)",
        )

    # Front is blocked — try whichever side has more clearance.
    if max(left, right) >= safety_m:
        if left >= right:
            return Decision(
                action="turn_left",
                front_m=front, left_m=left, right_m=right, back_m=back,
                reason=f"front blocked at {front:.2f} m, left clearer ({left:.2f} m)",
            )
        return Decision(
            action="turn_right",
            front_m=front, left_m=left, right_m=right, back_m=back,
            reason=f"front blocked at {front:.2f} m, right clearer ({right:.2f} m)",
        )

    if back >= safety_m:
        return Decision(
            action="turn_around",
            front_m=front, left_m=left, right_m=right, back_m=back,
            reason=f"front and sides blocked, back clear ({back:.2f} m)",
        )

    return Decision(
        action="stop",
        front_m=front, left_m=left, right_m=right, back_m=back,
        reason="all sectors blocked — robot is boxed in",
    )

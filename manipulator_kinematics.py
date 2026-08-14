"""Analytical kinematics for the small 4-DOF Webots household manipulator.

The Webots arm has one yaw joint followed by three coplanar pitch joints.  This
module is intentionally simulator-independent so the Cartesian waypoints used by
the demo can be unit-tested without importing Webots' controller runtime.
"""

from __future__ import annotations

import math
from typing import Iterable

BASE_X = -9.50
BASE_Y = -4.15
SHOULDER_Z = 0.82
LINK_1 = 0.45
LINK_2 = 0.38
TOOL_LINK = 0.215
TOOL_DOWN_PITCH = math.pi / 2.0

JOINT_LIMITS = (
    (-2.4, 2.4),   # base yaw
    (-1.8, 1.8),   # shoulder pitch
    (-2.2, 2.2),   # elbow pitch
    (-2.2, 2.2),   # wrist pitch
)

# Nominal configuration used only to choose between the two analytical elbow
# branches. The IK layer solves geometric placement independently from the arbitration policy.
_REFERENCE = (0.0, -0.9, 0.7, 1.8)


def _within_limits(pose: Iterable[float]) -> bool:
    return all(low <= value <= high for value, (low, high) in zip(pose, JOINT_LIMITS))


def forward_kinematics(pose: Iterable[float]) -> tuple[float, float, float]:
    """Return the VacuumGripper center in world coordinates for ``pose``."""

    yaw, shoulder, elbow, wrist = tuple(pose)
    a1 = shoulder
    a2 = shoulder + elbow
    a3 = shoulder + elbow + wrist

    radial = (
        LINK_1 * math.cos(a1)
        + LINK_2 * math.cos(a2)
        + TOOL_LINK * math.cos(a3)
    )
    z = SHOULDER_Z - (
        LINK_1 * math.sin(a1)
        + LINK_2 * math.sin(a2)
        + TOOL_LINK * math.sin(a3)
    )
    return (
        BASE_X + radial * math.cos(yaw),
        BASE_Y + radial * math.sin(yaw),
        z,
    )


def solve_cartesian(
    x: float,
    y: float,
    z: float,
    tool_pitch: float = TOOL_DOWN_PITCH,
) -> list[float]:
    """Solve a joint pose for a desired gripper position and tool pitch.

    ``tool_pitch = +pi/2`` points the final tool link downward in Webots' x-z
    convention.  Both elbow branches are evaluated and only in-limit solutions
    are accepted.  The branch nearest a stable nominal manipulation posture is
    returned deterministically.
    """

    dx = x - BASE_X
    dy = y - BASE_Y
    radial = math.hypot(dx, dy)
    yaw = math.atan2(dy, dx)

    # Positive Webots rotation about +Y sends +X toward -Z.  Solving in a
    # down-positive planar coordinate therefore keeps the usual 2-link formula.
    down = -(z - SHOULDER_Z)
    wrist_r = radial - TOOL_LINK * math.cos(tool_pitch)
    wrist_down = down - TOOL_LINK * math.sin(tool_pitch)

    cosine = (
        wrist_r * wrist_r
        + wrist_down * wrist_down
        - LINK_1 * LINK_1
        - LINK_2 * LINK_2
    ) / (2.0 * LINK_1 * LINK_2)

    if cosine < -1.0 - 1e-9 or cosine > 1.0 + 1e-9:
        raise ValueError(f"unreachable Cartesian waypoint: {(x, y, z)}")
    cosine = max(-1.0, min(1.0, cosine))

    solutions: list[list[float]] = []
    elbow_magnitude = math.acos(cosine)
    for elbow in (elbow_magnitude, -elbow_magnitude):
        shoulder = math.atan2(wrist_down, wrist_r) - math.atan2(
            LINK_2 * math.sin(elbow),
            LINK_1 + LINK_2 * math.cos(elbow),
        )
        wrist = tool_pitch - shoulder - elbow
        pose = [yaw, shoulder, elbow, wrist]
        if _within_limits(pose):
            solutions.append(pose)

    if not solutions:
        raise ValueError(f"waypoint has no in-limit IK solution: {(x, y, z)}")

    return min(
        solutions,
        key=lambda pose: sum((value - ref) ** 2 for value, ref in zip(pose, _REFERENCE)),
    )

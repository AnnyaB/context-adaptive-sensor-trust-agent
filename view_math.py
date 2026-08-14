"""Small dependency-free camera geometry helpers for the Webots demo."""

from __future__ import annotations

import math


def _normalise(v: list[float]) -> list[float]:
    norm = math.sqrt(sum(x * x for x in v))
    if norm <= 1e-12:
        raise ValueError("zero-length vector")
    return [x / norm for x in v]


def _cross(a: list[float], b: list[float]) -> list[float]:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def _matrix_to_axis_angle(m: list[list[float]]) -> list[float]:
    """Convert a 3x3 proper rotation matrix to Webots axis-angle."""
    m00, m01, m02 = m[0]
    m10, m11, m12 = m[1]
    m20, m21, m22 = m[2]
    trace = m00 + m11 + m22

    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        qw = 0.25 * s
        qx = (m21 - m12) / s
        qy = (m02 - m20) / s
        qz = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(max(0.0, 1.0 + m00 - m11 - m22)) * 2.0
        qw = (m21 - m12) / s
        qx = 0.25 * s
        qy = (m01 + m10) / s
        qz = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(max(0.0, 1.0 + m11 - m00 - m22)) * 2.0
        qw = (m02 - m20) / s
        qx = (m01 + m10) / s
        qy = 0.25 * s
        qz = (m12 + m21) / s
    else:
        s = math.sqrt(max(0.0, 1.0 + m22 - m00 - m11)) * 2.0
        qw = (m10 - m01) / s
        qx = (m02 + m20) / s
        qy = (m12 + m21) / s
        qz = 0.25 * s

    qnorm = math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz)
    if qnorm <= 1e-12:
        return [0.0, 0.0, 1.0, 0.0]
    qw, qx, qy, qz = [q / qnorm for q in (qw, qx, qy, qz)]
    qw = max(-1.0, min(1.0, qw))
    angle = 2.0 * math.acos(qw)
    sin_half = math.sqrt(max(0.0, 1.0 - qw * qw))
    if sin_half < 1e-9:
        return [0.0, 0.0, 1.0, 0.0]
    return [qx / sin_half, qy / sin_half, qz / sin_half, angle]


def look_at_axis_angle(eye: list[float], target: list[float]) -> list[float]:
    """Orient a Webots Viewpoint at target while keeping world +Z upright.

    Webots' unrotated Viewpoint looks along local +X.  Therefore the first
    column of the rotation matrix is the desired viewing direction; local +Z
    is kept as close as possible to world up.
    """
    forward = _normalise([target[i] - eye[i] for i in range(3)])
    world_up = [0.0, 0.0, 1.0]

    # local +Y points left in the camera frame when +X is forward and +Z is up.
    left_raw = _cross(world_up, forward)
    if math.sqrt(sum(x * x for x in left_raw)) < 1e-9:
        world_up = [0.0, 1.0, 0.0]
        left_raw = _cross(world_up, forward)
    left = _normalise(left_raw)
    up = _normalise(_cross(forward, left))

    # Columns are local +X, +Y, +Z axes expressed in world coordinates.
    matrix = [
        [forward[0], left[0], up[0]],
        [forward[1], left[1], up[1]],
        [forward[2], left[2], up[2]],
    ]
    return _matrix_to_axis_angle(matrix)


def rotate_vector_axis_angle(v: list[float], rotation: list[float]) -> list[float]:
    """Apply axis-angle rotation; used by tests to verify camera geometry."""
    ax, ay, az, angle = rotation
    axis = _normalise([ax, ay, az]) if abs(angle) > 1e-12 else [0.0, 0.0, 1.0]
    c = math.cos(angle)
    s = math.sin(angle)
    dot = sum(axis[i] * v[i] for i in range(3))
    cross = _cross(axis, v)
    return [
        v[i] * c + cross[i] * s + axis[i] * dot * (1.0 - c)
        for i in range(3)
    ]

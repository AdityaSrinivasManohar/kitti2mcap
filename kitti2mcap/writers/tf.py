"""Transform helpers and tf2_msgs/TFMessage builders.

Two transform sources:
  * static  — sensor extrinsics from calibration (written once, latched).
  * dynamic — the ego vehicle pose per frame, from OXTS (``/tf``).
"""

from __future__ import annotations

import numpy as np


def quaternion_from_matrix(R: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix to a (x, y, z, w) quaternion.

    Uses the numerically stable branch-on-trace method.
    """
    m = np.asarray(R, dtype=float)
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    if trace > 0.0:
        s = np.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m[2, 1] - m[1, 2]) / s
        y = (m[0, 2] - m[2, 0]) / s
        z = (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2.0
        w = (m[2, 1] - m[1, 2]) / s
        x = 0.25 * s
        y = (m[0, 1] + m[1, 0]) / s
        z = (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2.0
        w = (m[0, 2] - m[2, 0]) / s
        x = (m[0, 1] + m[1, 0]) / s
        y = 0.25 * s
        z = (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2.0
        w = (m[1, 0] - m[0, 1]) / s
        x = (m[0, 2] + m[2, 0]) / s
        y = (m[1, 2] + m[2, 1]) / s
        z = 0.25 * s
    return (float(x), float(y), float(z), float(w))


def transform_from_matrix(T: np.ndarray) -> dict:
    """4x4 homogeneous transform -> geometry_msgs/Transform dict."""
    T = np.asarray(T, dtype=float)
    tx, ty, tz = T[0, 3], T[1, 3], T[2, 3]
    qx, qy, qz, qw = quaternion_from_matrix(T[:3, :3])
    return {
        "translation": {"x": float(tx), "y": float(ty), "z": float(tz)},
        "rotation": {"x": qx, "y": qy, "z": qz, "w": qw},
    }


def _header(stamp_ns: int, frame_id: str) -> dict:
    return {
        "stamp": {"sec": stamp_ns // 1_000_000_000, "nanosec": stamp_ns % 1_000_000_000},
        "frame_id": frame_id,
    }


def transform_stamped(stamp_ns: int, parent: str, child: str, T: np.ndarray) -> dict:
    return {
        "header": _header(stamp_ns, parent),
        "child_frame_id": child,
        "transform": transform_from_matrix(T),
    }


def tf_message(transforms: list[dict]) -> dict:
    """Wrap a list of TransformStamped dicts in a tf2_msgs/TFMessage dict."""
    return {"transforms": transforms}

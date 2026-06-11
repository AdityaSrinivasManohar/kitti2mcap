"""Velodyne Nx4 array -> sensor_msgs/PointCloud2 dict."""

from __future__ import annotations

import numpy as np

from .tf import _header

_FLOAT32 = 7  # sensor_msgs/PointField datatype constant

_FIELDS = [
    {"name": "x", "offset": 0, "datatype": _FLOAT32, "count": 1},
    {"name": "y", "offset": 4, "datatype": _FLOAT32, "count": 1},
    {"name": "z", "offset": 8, "datatype": _FLOAT32, "count": 1},
    {"name": "intensity", "offset": 12, "datatype": _FLOAT32, "count": 1},
]
_POINT_STEP = 16


def pointcloud2_msg(points: np.ndarray, stamp_ns: int, frame_id: str) -> dict:
    """Build an unorganized (height=1) PointCloud2 with x, y, z, intensity.

    KITTI ``.bin`` data is already packed little-endian float32 in exactly this
    field order, so the byte layout passes through directly.
    """
    pts = np.ascontiguousarray(points, dtype="<f4")
    n = pts.shape[0]
    return {
        "header": _header(stamp_ns, frame_id),
        "height": 1,
        "width": int(n),
        "fields": _FIELDS,
        "is_bigendian": False,
        "point_step": _POINT_STEP,
        "row_step": int(_POINT_STEP * n),
        "data": pts.tobytes(),
        "is_dense": True,
    }

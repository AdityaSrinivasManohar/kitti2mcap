"""PIL image -> sensor_msgs/Image dict."""

from __future__ import annotations

import numpy as np

from .tf import _header


def image_msg(pil_image, stamp_ns: int, frame_id: str, encoding: str) -> dict:
    """Build a sensor_msgs/Image dict from a PIL image.

    ``encoding`` is ``mono8`` (grayscale cameras) or ``rgb8`` (color cameras);
    the channel count drives ``step``.
    """
    arr = np.asarray(pil_image)
    height, width = arr.shape[0], arr.shape[1]
    channels = 1 if arr.ndim == 2 else arr.shape[2]
    return {
        "header": _header(stamp_ns, frame_id),
        "height": int(height),
        "width": int(width),
        "encoding": encoding,
        "is_bigendian": 0,
        "step": int(width * channels),
        "data": np.ascontiguousarray(arr).tobytes(),
    }

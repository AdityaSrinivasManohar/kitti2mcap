"""Turn pykitti's parsed calibration into ROS2 messages:

  * ``camera_info`` — intrinsics/projection for a rectified KITTI camera.
  * ``static_transforms`` — the sensor extrinsic tree, rooted at ``base_link``
    (coincident with the OXTS/IMU unit) so the dynamic ego pose on ``/tf`` has a
    single, conflict-free child to drive.
"""

from __future__ import annotations

import numpy as np

from .reader import BASE_FRAME, CAMERAS, VELO_FRAME
from .writers.tf import _header, transform_stamped

# KITTI sync images are already rectified, so distortion is zero.
_ZERO_DISTORTION = [0.0, 0.0, 0.0, 0.0, 0.0]


def camera_info_msg(calib, cam: int, width: int, height: int, stamp_ns: int, frame_id: str) -> dict:
    """sensor_msgs/CameraInfo for a rectified KITTI camera.

    For rectified images: ``k`` is the rectified intrinsic (== ``P[:3,:3]``),
    ``r`` the rectification rotation, ``p`` the 3x4 projection — all from the
    ``*_rect_*`` calibration entries pykitti exposes.
    """
    suffix = f"{cam}0"  # cam 2 -> P_rect_20 / R_rect_20
    P = np.asarray(getattr(calib, f"P_rect_{suffix}"), dtype=float)  # 3x4
    R = np.asarray(getattr(calib, f"R_rect_{suffix}"), dtype=float)[:3, :3]  # 3x3
    K = np.asarray(getattr(calib, f"K_cam{cam}"), dtype=float)  # 3x3

    return {
        "header": _header(stamp_ns, frame_id),
        "height": int(height),
        "width": int(width),
        "distortion_model": "plumb_bob",
        "d": _ZERO_DISTORTION,
        "k": [float(v) for v in K.reshape(9)],
        "r": [float(v) for v in R.reshape(9)],
        "p": [float(v) for v in P.reshape(12)],
        "binning_x": 0,
        "binning_y": 0,
        "roi": {
            "x_offset": 0,
            "y_offset": 0,
            "height": 0,
            "width": 0,
            "do_rectify": False,
        },
    }


def static_transforms(calib, cameras: list[int], stamp_ns: int) -> list[dict]:
    """Build the latched extrinsic tree as TransformStamped dicts.

    pykitti gives transforms *into* a sensor frame (e.g. ``T_velo_imu`` maps IMU
    -> velo). A tf TransformStamped(parent, child) wants the pose of ``child``
    expressed in ``parent``, i.e. the inverse. Everything is expressed relative
    to ``base_link`` (the IMU), giving the tree::

        base_link -> velodyne
        base_link -> camera_*
    """
    transforms = [
        transform_stamped(
            stamp_ns, BASE_FRAME, VELO_FRAME, np.linalg.inv(calib.T_velo_imu)
        )
    ]
    for cam in cameras:
        frame_id = CAMERAS[cam][0]
        T_cam_imu = getattr(calib, f"T_cam{cam}_imu")  # IMU -> cam
        transforms.append(
            transform_stamped(stamp_ns, BASE_FRAME, frame_id, np.linalg.inv(T_cam_imu))
        )
    return transforms

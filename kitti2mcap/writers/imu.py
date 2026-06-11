"""OXTS packet -> sensor_msgs/Imu dict."""

from __future__ import annotations

from .tf import _header, quaternion_from_matrix

# KITTI gives no covariance estimates; leave them unknown (all zeros). A leading
# -1 would signal "no estimate", but zeros are the conventional KITTI export.
_ZERO_COV = [0.0] * 9


def imu_msg(oxts, stamp_ns: int, frame_id: str) -> dict:
    """Build a sensor_msgs/Imu dict from a pykitti OXTS frame.

    Orientation is taken from the IMU-in-world rotation (``T_w_imu``) so it is
    consistent with the ego pose published on ``/tf``. Angular velocity and
    linear acceleration are the raw body-frame measurements.
    """
    packet = oxts.packet
    qx, qy, qz, qw = quaternion_from_matrix(oxts.T_w_imu[:3, :3])
    return {
        "header": _header(stamp_ns, frame_id),
        "orientation": {"x": qx, "y": qy, "z": qz, "w": qw},
        "orientation_covariance": _ZERO_COV,
        "angular_velocity": {
            "x": float(packet.wx),
            "y": float(packet.wy),
            "z": float(packet.wz),
        },
        "angular_velocity_covariance": _ZERO_COV,
        "linear_acceleration": {
            "x": float(packet.ax),
            "y": float(packet.ay),
            "z": float(packet.az),
        },
        "linear_acceleration_covariance": _ZERO_COV,
    }

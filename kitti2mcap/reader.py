"""Lazy access to a KITTI raw drive via pykitti, plus exact per-sensor
timestamps parsed straight from the KITTI ``timestamps.txt`` files.

pykitti exposes a single ``timestamps`` list truncated to microseconds; KITTI's
files carry nanosecond precision, so we parse each sensor's timestamps
ourselves to keep playback faithful.
"""

from __future__ import annotations

import os
from datetime import datetime, timezone
from typing import NamedTuple

import pykitti


# cam index -> (frame_id, topic_basename, KITTI folder, image encoding)
CAMERAS: dict[int, tuple[str, str, str, str]] = {
    0: ("camera_gray_left", "camera_gray_left", "image_00", "mono8"),
    1: ("camera_gray_right", "camera_gray_right", "image_01", "mono8"),
    2: ("camera_color_left", "camera_color_left", "image_02", "rgb8"),
    3: ("camera_color_right", "camera_color_right", "image_03", "rgb8"),
}

VELO_FRAME = "velodyne"
IMU_FRAME = "imu"
BASE_FRAME = "base_link"  # coincident with the OXTS/IMU unit
WORLD_FRAME = "map"


def _parse_timestamp_ns(line: str) -> int:
    """Parse a KITTI ``timestamps.txt`` line into a UNIX epoch nanosecond count.

    Lines look like ``2011-09-26 13:02:25.961661696`` (9 fractional digits).
    The fractional part is read as integer nanoseconds so no precision is lost
    rounding through a float.
    """
    line = line.strip()
    date_part, _, frac = line.partition(".")
    dt = datetime.strptime(date_part, "%Y-%m-%d %H:%M:%S").replace(tzinfo=timezone.utc)
    seconds = int(dt.timestamp())
    nanos = int(frac.ljust(9, "0")[:9]) if frac else 0
    return seconds * 1_000_000_000 + nanos


def _load_timestamps(path: str) -> list[int]:
    with open(path) as f:
        return [_parse_timestamp_ns(line) for line in f if line.strip()]


class OxtsFrame(NamedTuple):
    packet: object  # pykitti OxtsPacket namedtuple
    T_w_imu: object  # 4x4 numpy array: IMU pose in the world frame


class KittiReader:
    """Wraps ``pykitti.raw`` and resolves per-sensor timestamps.

    Frames are always a prefix ``[0, num_frames)`` of the drive, so a pykitti
    index equals an absolute frame index and lines up with the timestamp lists.
    """

    def __init__(self, kitti_dir: str, date: str, drive: str, num_frames: int | None = None):
        self.kitti_dir = kitti_dir
        self.date = date
        self.drive = drive

        drive_path = os.path.join(kitti_dir, date, f"{date}_drive_{drive}_sync")
        if not os.path.isdir(drive_path):
            raise FileNotFoundError(f"drive directory not found: {drive_path}")
        self._drive_path = drive_path

        # Total available frames (velodyne is present on every raw drive).
        total = len(os.listdir(os.path.join(drive_path, "velodyne_points", "data")))
        self.num_frames = total if num_frames is None else min(num_frames, total)

        self._data = pykitti.raw(
            kitti_dir, date, drive, frames=range(self.num_frames)
        )

        # Exact per-sensor timestamps (nanoseconds).
        self.cam_ts = {
            cam: _load_timestamps(os.path.join(drive_path, folder, "timestamps.txt"))
            for cam, (_, _, folder, _) in CAMERAS.items()
            if os.path.isdir(os.path.join(drive_path, folder))
        }
        self.velo_ts = _load_timestamps(
            os.path.join(drive_path, "velodyne_points", "timestamps.txt")
        )
        oxts_ts_path = os.path.join(drive_path, "oxts", "timestamps.txt")
        self.oxts_ts = _load_timestamps(oxts_ts_path) if os.path.exists(oxts_ts_path) else []

    @property
    def calib(self):
        return self._data.calib

    def frames(self) -> range:
        return range(self.num_frames)

    def get_image(self, idx: int, cam: int):
        """Return the PIL image for camera ``cam`` at frame ``idx``."""
        return getattr(self._data, f"get_cam{cam}")(idx)

    def get_velo(self, idx: int):
        """Return the Nx4 (x, y, z, intensity) float32 point array."""
        return self._data.get_velo(idx)

    def get_oxts(self, idx: int) -> OxtsFrame:
        o = self._data.oxts[idx]  # pykitti exposes oxts as a lazily-loaded list
        return OxtsFrame(packet=o.packet, T_w_imu=o.T_w_imu)

    def has_oxts(self) -> bool:
        return bool(self.oxts_ts)

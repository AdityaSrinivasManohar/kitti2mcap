"""Command-line entrypoint: KITTI raw drive -> ROS2 MCAP."""

from __future__ import annotations

import argparse
import sys

from .calibration import camera_info_msg, static_transforms
from .mcap_writer import McapWriter
from .reader import (
    BASE_FRAME,
    CAMERAS,
    IMU_FRAME,
    VELO_FRAME,
    WORLD_FRAME,
    KittiReader,
)
from .writers.image import image_msg
from .writers.imu import imu_msg
from .writers.pointcloud import pointcloud2_msg
from .writers.tf import tf_message, transform_stamped

VELO_TOPIC = "/kitti/velodyne_points"
IMU_TOPIC = "/kitti/imu"
TF_TOPIC = "/tf"
TF_STATIC_TOPIC = "/tf_static"


def _parse_cameras(spec: str) -> list[int]:
    cams = []
    for part in spec.split(","):
        part = part.strip()
        if not part:
            continue
        cam = int(part)
        if cam not in CAMERAS:
            raise argparse.ArgumentTypeError(f"unknown camera {cam}; valid: 0,1,2,3")
        cams.append(cam)
    return cams


def parse_args(argv=None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        prog="kitti2mcap",
        description="Convert a KITTI raw drive to a self-contained ROS2 MCAP file.",
    )
    p.add_argument("--date", required=True, help="KITTI date folder, e.g. 2011_09_26")
    p.add_argument("--drive", required=True, help="Drive sequence number, e.g. 0001")
    p.add_argument("--kitti-dir", required=True, help="Root dir containing the date folder")
    p.add_argument("--output", required=True, help="Output .mcap path")
    p.add_argument("--frames", type=int, default=None, help="Number of frames (default: all)")
    p.add_argument("--cameras", type=_parse_cameras, default=[2],
                   help="Cameras to include, e.g. 0,1 (default: 2 — left color)")
    p.add_argument("--no-lidar", action="store_true", help="Skip velodyne data")
    p.add_argument("--no-imu", action="store_true", help="Skip IMU/OXTS data")
    return p.parse_args(argv)


def convert(args: argparse.Namespace) -> None:
    reader = KittiReader(args.kitti_dir, args.date, args.drive, args.frames)
    write_imu = not args.no_imu and reader.has_oxts()
    write_lidar = not args.no_lidar

    print(
        f"Converting {args.date} drive {args.drive}: {reader.num_frames} frames, "
        f"cameras={args.cameras}, lidar={write_lidar}, imu={write_imu}"
    )

    with McapWriter(args.output) as writer:
        # Latched static extrinsics, stamped at the first frame's time so the
        # transform tree is available immediately on load.
        t0 = reader.velo_ts[0]
        statics = static_transforms(reader.calib, args.cameras, t0)
        writer.write(TF_STATIC_TOPIC, "tf2_msgs/msg/TFMessage", tf_message(statics), t0)

        # Cache image dimensions per camera for CameraInfo (read from frame 0).
        cam_dims: dict[int, tuple[int, int]] = {}

        for i in reader.frames():
            for cam in args.cameras:
                frame_id, basename, _, encoding = CAMERAS[cam]
                stamp = reader.cam_ts[cam][i]
                img = reader.get_image(i, cam)
                if cam not in cam_dims:
                    cam_dims[cam] = (img.width, img.height)
                width, height = cam_dims[cam]

                writer.write(
                    f"/kitti/{basename}/image_raw",
                    "sensor_msgs/msg/Image",
                    image_msg(img, stamp, frame_id, encoding),
                    stamp,
                )
                writer.write(
                    f"/kitti/{basename}/camera_info",
                    "sensor_msgs/msg/CameraInfo",
                    camera_info_msg(reader.calib, cam, width, height, stamp, frame_id),
                    stamp,
                )

            if write_lidar:
                stamp = reader.velo_ts[i]
                writer.write(
                    VELO_TOPIC,
                    "sensor_msgs/msg/PointCloud2",
                    pointcloud2_msg(reader.get_velo(i), stamp, VELO_FRAME),
                    stamp,
                )

            if write_imu:
                stamp = reader.oxts_ts[i]
                oxts = reader.get_oxts(i)
                writer.write(
                    IMU_TOPIC, "sensor_msgs/msg/Imu", imu_msg(oxts, stamp, IMU_FRAME), stamp
                )
                # Ego pose: world -> base_link (single child keeps the tree valid).
                ego = transform_stamped(stamp, WORLD_FRAME, BASE_FRAME, oxts.T_w_imu)
                writer.write(TF_TOPIC, "tf2_msgs/msg/TFMessage", tf_message([ego]), stamp)

            print(f"\r  frame {i + 1}/{reader.num_frames}", end="", flush=True)

    print(f"\nWrote {args.output}")


def main(argv=None) -> int:
    args = parse_args(argv)
    try:
        convert(args)
    except FileNotFoundError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

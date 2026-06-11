# kitti2mcap

KITTI Raw → ROS2 MCAP converter. No ROS installation required.

Takes a KITTI raw data directory and writes a self-contained MCAP file with all standard sensor topics — compatible with any MCAP-based visualization or calibration tool.

---

## CLI

```
uv run kitti2mcap --date 2011_09_26 --drive 0001 --kitti-dir ./data --output out.mcap [--frames 5]
```

| Flag | Description |
|---|---|
| `--date` | KITTI date folder (e.g. `2011_09_26`) |
| `--drive` | Drive sequence number (e.g. `0002`) |
| `--kitti-dir` | Root directory containing the date folder |
| `--output` | Output `.mcap` path |
| `--frames` | Number of frames to convert (default: all) |
| `--cameras` | Which cameras to include, e.g. `0,1` (default: `2` — left color) |
| `--no-lidar` | Skip velodyne data |
| `--no-imu` | Skip IMU/OXTS data |

---

## Topics Written

| Topic | Type | Notes |
|---|---|---|
| `/kitti/camera_color_left/image_raw` | `sensor_msgs/Image` | Camera 2 (left color) |
| `/kitti/camera_color_left/camera_info` | `sensor_msgs/CameraInfo` | Intrinsics from `calib_cam_to_cam.txt` |
| `/kitti/velodyne_points` | `sensor_msgs/PointCloud2` | x, y, z, intensity fields |
| `/tf_static` | `tf2_msgs/TFMessage` | Velo→cam extrinsic from `calib_velo_to_cam.txt` |
| `/tf` | `tf2_msgs/TFMessage` | Ego pose from OXTS (optional) |
| `/kitti/imu` | `sensor_msgs/Imu` | From OXTS data (optional) |

---

## Project Structure

```
kitti2mcap/
├── cli.py                 # CLI entrypoint, arg parsing, orchestration
├── reader.py              # Wraps pykitti, loads frames lazily + per-sensor ns timestamps
├── calibration.py         # pykitti calib → CameraInfo + tf_static transforms
├── ros2_defs.py           # Concatenated ROS2 .msg schema text (self-contained)
├── writers/
│   ├── pointcloud.py      # .bin → PointCloud2
│   ├── image.py           # PNG → sensor_msgs/Image
│   ├── imu.py             # OXTS → sensor_msgs/Imu
│   └── tf.py              # quaternion/transform helpers, TFMessage builders
└── mcap_writer.py         # Wraps mcap-ros2-support, handles schema reg + writing
```

---

## Design Decisions

**No ROS dependency** — `pykitti` for data access, `mcap` + `mcap-ros2-support` for writing. Pure pip installable.

**Lazy frame loading** — load and write one frame at a time rather than buffering everything in memory, so it works on long sequences without blowing up RAM.

**`tf_static` on first message** — write the velo→cam transform once at timestamp 0 so any player or visualization tool picks it up immediately on load.

**Timestamps from KITTI** — use the actual per-frame timestamps from the `.txt` files rather than synthetic ones, so playback rate is correct.

**Schema registration up front** — register all ROS2 message schemas at the start of the file so the MCAP is fully self-contained and readable without a ROS environment.

---

## Dependencies

Managed via `uv` / `pyproject.toml`:

```
pykitti
mcap
mcap-ros2-support
numpy
Pillow
opencv-python-headless   # required by pykitti's package import (cv2)
```

Install with:

```bash
uv sync
```

---

## Usage Example

Download a small KITTI raw sequence and its calibration:

```bash
wget https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_26_drive_0002/2011_09_26_drive_0002_sync.zip
wget https://s3.eu-central-1.amazonaws.com/avg-kitti/raw_data/2011_09_26_calib.zip
unzip 2011_09_26_drive_0002_sync.zip
unzip 2011_09_26_calib.zip
```

Convert the first 5 frames to MCAP:

```bash
kitti2mcap --date 2011_09_26 --drive 0002 --kitti-dir . --output test.mcap --frames 5
```

Trim further with the mcap CLI if needed:

```bash
mcap filter test.mcap tiny.mcap --start-secs 0 --end-secs 1
```
"""ROS2 message definitions, assembled as the concatenated ``.msg`` text that
MCAP's ROS2 schema encoding expects.

Each entry in :data:`SCHEMAS` maps a fully-qualified type name
(``pkg/msg/Type``) to the concatenated definition text: the primary message
body, followed by ``MSG: pkg/Type`` blocks for every nested type it depends on.
This is the same format ``rosbag2`` stores in an MCAP schema record, so the
resulting file is self-contained and readable without a ROS install.
"""

# --- shared dependency blocks, keyed by "pkg/Type" -------------------------

_DEPS = {
    "builtin_interfaces/Time": (
        "int32 sec\n"
        "uint32 nanosec\n"
    ),
    "std_msgs/Header": (
        "builtin_interfaces/Time stamp\n"
        "string frame_id\n"
    ),
    "geometry_msgs/Vector3": (
        "float64 x\n"
        "float64 y\n"
        "float64 z\n"
    ),
    "geometry_msgs/Quaternion": (
        "float64 x\n"
        "float64 y\n"
        "float64 z\n"
        "float64 w\n"
    ),
    "geometry_msgs/Transform": (
        "geometry_msgs/Vector3 translation\n"
        "geometry_msgs/Quaternion rotation\n"
    ),
    "geometry_msgs/TransformStamped": (
        "std_msgs/Header header\n"
        "string child_frame_id\n"
        "geometry_msgs/Transform transform\n"
    ),
    "sensor_msgs/RegionOfInterest": (
        "uint32 x_offset\n"
        "uint32 y_offset\n"
        "uint32 height\n"
        "uint32 width\n"
        "bool do_rectify\n"
    ),
    "sensor_msgs/PointField": (
        "uint8 INT8=1\n"
        "uint8 UINT8=2\n"
        "uint8 INT16=3\n"
        "uint8 UINT16=4\n"
        "uint8 INT32=5\n"
        "uint8 UINT32=6\n"
        "uint8 FLOAT32=7\n"
        "uint8 FLOAT64=8\n"
        "string name\n"
        "uint32 offset\n"
        "uint8 datatype\n"
        "uint32 count\n"
    ),
}

# --- primary message bodies and their dependency closure -------------------

_PRIMARY = {
    "sensor_msgs/msg/Image": (
        (
            "std_msgs/Header header\n"
            "uint32 height\n"
            "uint32 width\n"
            "string encoding\n"
            "uint8 is_bigendian\n"
            "uint32 step\n"
            "uint8[] data\n"
        ),
        ["std_msgs/Header", "builtin_interfaces/Time"],
    ),
    "sensor_msgs/msg/CameraInfo": (
        (
            "std_msgs/Header header\n"
            "uint32 height\n"
            "uint32 width\n"
            "string distortion_model\n"
            "float64[] d\n"
            "float64[9] k\n"
            "float64[9] r\n"
            "float64[12] p\n"
            "uint32 binning_x\n"
            "uint32 binning_y\n"
            "sensor_msgs/RegionOfInterest roi\n"
        ),
        ["std_msgs/Header", "builtin_interfaces/Time", "sensor_msgs/RegionOfInterest"],
    ),
    "sensor_msgs/msg/PointCloud2": (
        (
            "std_msgs/Header header\n"
            "uint32 height\n"
            "uint32 width\n"
            "sensor_msgs/PointField[] fields\n"
            "bool is_bigendian\n"
            "uint32 point_step\n"
            "uint32 row_step\n"
            "uint8[] data\n"
            "bool is_dense\n"
        ),
        ["std_msgs/Header", "builtin_interfaces/Time", "sensor_msgs/PointField"],
    ),
    "sensor_msgs/msg/Imu": (
        (
            "std_msgs/Header header\n"
            "geometry_msgs/Quaternion orientation\n"
            "float64[9] orientation_covariance\n"
            "geometry_msgs/Vector3 angular_velocity\n"
            "float64[9] angular_velocity_covariance\n"
            "geometry_msgs/Vector3 linear_acceleration\n"
            "float64[9] linear_acceleration_covariance\n"
        ),
        [
            "std_msgs/Header",
            "builtin_interfaces/Time",
            "geometry_msgs/Quaternion",
            "geometry_msgs/Vector3",
        ],
    ),
    "tf2_msgs/msg/TFMessage": (
        ("geometry_msgs/TransformStamped[] transforms\n"),
        [
            "geometry_msgs/TransformStamped",
            "std_msgs/Header",
            "builtin_interfaces/Time",
            "geometry_msgs/Transform",
            "geometry_msgs/Vector3",
            "geometry_msgs/Quaternion",
        ],
    ),
}

_SEPARATOR = "=" * 80 + "\n"


def _assemble(body: str, deps: list[str]) -> str:
    parts = [body]
    for dep in deps:
        parts.append(_SEPARATOR + f"MSG: {dep}\n" + _DEPS[dep])
    return "".join(parts)


# Fully-qualified type name -> concatenated definition text.
SCHEMAS: dict[str, str] = {
    name: _assemble(body, deps) for name, (body, deps) in _PRIMARY.items()
}

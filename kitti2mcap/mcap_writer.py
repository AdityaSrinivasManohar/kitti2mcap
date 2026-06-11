"""Thin wrapper over mcap-ros2-support: registers every ROS2 schema up front so
the output file is self-contained, then routes messages by type name.
"""

from __future__ import annotations

from mcap_ros2.writer import Writer as Ros2Writer

from .ros2_defs import SCHEMAS


class McapWriter:
    """Writes ROS2 messages to an MCAP file.

    All schemas are registered on construction so the file is readable without a
    ROS environment. ``write`` takes a fully-qualified type name and a plain
    message dict; CDR encoding is handled by mcap-ros2-support.
    """

    def __init__(self, path: str):
        self._stream = open(path, "wb")
        self._writer = Ros2Writer(self._stream)
        self._schemas = {
            name: self._writer.register_msgdef(name, text)
            for name, text in SCHEMAS.items()
        }
        self._seq: dict[str, int] = {}

    def write(self, topic: str, type_name: str, message: dict, stamp_ns: int) -> None:
        schema = self._schemas[type_name]
        seq = self._seq.get(topic, 0)
        self._writer.write_message(
            topic=topic,
            schema=schema,
            message=message,
            log_time=stamp_ns,
            publish_time=stamp_ns,
            sequence=seq,
        )
        self._seq[topic] = seq + 1

    def close(self) -> None:
        self._writer.finish()
        self._stream.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

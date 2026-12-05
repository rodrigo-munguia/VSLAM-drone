"""Bag metadata and rosbag2 sequential reader helpers."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

import yaml


@dataclass
class TopicInfo:
    name: str
    message_type: str
    message_count: int


@dataclass
class BagMetadata:
    uri: Path
    storage_identifier: str
    duration_ns: int
    starting_time_ns: int
    message_count: int
    topics: List[TopicInfo] = field(default_factory=list)
    relative_file_paths: List[str] = field(default_factory=list)

    def topic_map(self) -> Dict[str, TopicInfo]:
        return {t.name: t for t in self.topics}


def find_metadata_yaml(bag_path: Path) -> Path:
    if bag_path.is_file():
        bag_path = bag_path.parent
    meta = bag_path / "metadata.yaml"
    if not meta.exists():
        raise FileNotFoundError(f"No metadata.yaml in {bag_path}")
    return meta


def load_bag_metadata(bag_uri: str | Path) -> BagMetadata:
    bag_path = Path(bag_uri)
    if bag_path.is_file():
        bag_dir = bag_path.parent
    else:
        bag_dir = bag_path
    meta_path = find_metadata_yaml(bag_dir)
    with open(meta_path, encoding="utf-8") as f:
        root = yaml.safe_load(f)
    info = root.get("rosbag2_bagfile_information", root)
    topics: List[TopicInfo] = []
    for entry in info.get("topics_with_message_count", []):
        tm = entry.get("topic_metadata", entry)
        topics.append(
            TopicInfo(
                name=str(tm["name"]),
                message_type=str(tm["type"]),
                message_count=int(entry.get("message_count", 0)),
            )
        )
    dur = info.get("duration", {})
    start = info.get("starting_time", {})
    return BagMetadata(
        uri=bag_dir.resolve(),
        storage_identifier=str(info.get("storage_identifier", "mcap")),
        duration_ns=int(dur.get("nanoseconds", 0)),
        starting_time_ns=int(start.get("nanoseconds_since_epoch", 0)),
        message_count=int(info.get("message_count", 0)),
        topics=topics,
        relative_file_paths=list(info.get("relative_file_paths", [])),
    )


def require_rosbag2_py():
    try:
        import rosbag2_py  # noqa: F401
    except ImportError as e:
        raise RuntimeError(
            "rosbag2_py is not installed. Install ROS 2 Jazzy packages:\n"
            "  sudo apt-get install ros-jazzy-rosbag2 ros-jazzy-rosbag2-py "
            "ros-jazzy-rosbag2-storage-mcap ros-jazzy-rosbag2-storage-sqlite3 "
            "ros-jazzy-rosbag2-storage-default-plugins\n"
            "Then: source /opt/ros/jazzy/setup.bash"
        ) from e


def open_sequential_reader(meta: BagMetadata):
    require_rosbag2_py()
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions

    storage_id = meta.storage_identifier
    if storage_id not in ("mcap", "sqlite3"):
        storage_id = "mcap" if any(
            p.endswith(".mcap") for p in meta.relative_file_paths
        ) else "sqlite3"

    storage_options = StorageOptions(uri=str(meta.uri), storage_id=storage_id)
    converter_options = ConverterOptions(
        input_serialization_format="cdr",
        output_serialization_format="cdr",
    )
    reader = SequentialReader()
    reader.open(storage_options, converter_options)
    return reader


def stamp_to_ns(stamp) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def stamp_valid(stamp) -> bool:
    if stamp.sec < 0:
        return False
    if stamp.nanosec < 0 or stamp.nanosec >= 1_000_000_000:
        return False
    if stamp.sec == 0 and stamp.nanosec == 0:
        return False
    return True
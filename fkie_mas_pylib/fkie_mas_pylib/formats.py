# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

from datetime import datetime, tzinfo
from typing import Protocol


class RosStamp(Protocol):
    """Time object with seconds and nanoseconds, e.g. rospy.Time (ROS 1)."""

    secs: int
    nsecs: int


def sizeof_fmt(num: float, suffix: str = "B") -> str:
    """Return a human readable size, e.g. '12KiB'."""
    value = float(num)
    for unit in ("", "Ki", "Mi", "Gi", "Ti", "Pi", "Ei", "Zi"):
        if abs(value) < 1024.0:
            return f"{value:.0f}{unit}{suffix}"
        value /= 1024.0
    return f"{value:.0f}Yi{suffix}"


def timestamp_fmt(
    stamp: float | RosStamp,
    with_date: bool = True,
    with_nanosecs: bool = True,
    tz: tzinfo | None = None,
) -> str:
    """Return the formatted time of a POSIX timestamp or a ROS 1 time object."""
    ts = float(stamp) if isinstance(stamp, float | int) else stamp.secs + stamp.nsecs / 1000000000.0
    str_format = "%H:%M:%S"
    if with_nanosecs:
        str_format += ".%f"
    if with_date:
        str_format += " (%d.%m.%Y)"
    return datetime.fromtimestamp(ts, tz).strftime(str_format)

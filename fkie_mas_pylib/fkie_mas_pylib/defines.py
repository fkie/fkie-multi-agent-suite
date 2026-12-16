# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import os
import re
from typing import cast

from fkie_mas_pylib.system.host import ros_host_suffix

# a single assignment per constant avoids reportConstantRedefinition
_IS_ROS1 = os.environ.get("ROS_VERSION") == "1"

SCREEN_SLASH_SEP = "_" if _IS_ROS1 else "."
"""this character is used to replace the slashes in ROS-Names (ROS1: "_", ROS2: ".")."""

RESPAWN_SCRIPT = "rosrun fkie_mas_daemon mas-respawn" if _IS_ROS1 else "ros2 run fkie_mas_daemon mas-respawn"
""":var RESPAWN_SCRIPT: start prefix to launch ROS-Nodes with respawn script"""

SEP = "/"
PRIV_NAME = "~"
NM_NAMESPACE = "/mas"
# ros_distro = f"_{os.environ['ROS_DISTRO']}" if 'ROS_DISTRO' in os.environ else ''
_host_suffix = ros_host_suffix()
nm_name_suffix = f"_{_host_suffix}" if _host_suffix else _host_suffix
ROS_DOMAIN_ID = os.environ.get("ROS_DOMAIN_ID", "0")
NM_DISCOVERY_NAME = f"_discovery_{ROS_DOMAIN_ID}{nm_name_suffix}"
NM_DAEMON_NAME = f"_daemon_{ROS_DOMAIN_ID}{nm_name_suffix}"
NM_PUBLISHER_NAME = f"_publisher_{ROS_DOMAIN_ID}{nm_name_suffix}"
NM_SUBSCRIBER_NAME = f"_subscriber_{ROS_DOMAIN_ID}{nm_name_suffix}"
NM_ACTION_NAME = f"_action_{ROS_DOMAIN_ID}{nm_name_suffix}"
NM_ACTION_INTROSPECTION_NAME = f"_action_introspection_{ROS_DOMAIN_ID}{nm_name_suffix}"
# note: "\b" is the backspace character here, not a regex word boundary (behavior unchanged)
EMPTY_PATTERN = re.compile("\b", re.IGNORECASE)
SEARCH_IN_EXT = [
    ".launch",
    ".yaml",
    ".conf",
    ".cfg",
    ".py",
    ".iface",
    ".nmprofile",
    ".sync",
    ".test",
    ".xml",
    ".xacro",
]

PACKAGE_FILE = "package.xml"


def _get_log_path() -> str:
    """Return the ROS log directory, with rospkg if available."""
    try:
        import rospkg

        # rospkg has no type stubs
        return cast("str", rospkg.get_log_dir())  # pyright: ignore[reportUnknownMemberType]
    except ImportError:
        env_log_dir = os.environ.get("ROS_LOG_DIR")
        if env_log_dir:
            return f"{env_log_dir}{os.path.sep}"
        return os.path.join(os.path.expanduser("~"), ".ros/log/")


LOG_PATH: str = _get_log_path()
""":var LOG_PATH: logging path where all screen configuration and log files are stored."""

SETTINGS_PATH = os.path.expanduser("~/.config/ros.fkie/")

SCREEN = "/usr/bin/screen"
""":var SCREEN: Defines the path to screen binary."""

SCREEN_NAME_MAX_CHARS = 74

MAX_ROS1_NETWORKS = 101

NMD_DEFAULT_PORT = 35430
""":var NMD_DEFAULT_PORT: default port of node manager daemon."""


def _nodename_tuple(base_name: str, name: str, replace_dots: bool = False) -> tuple[str, str]:
    """Return a (namespace, name) tuple for a node below NM_NAMESPACE/base_name."""
    # ROS names always use "/", independent of the operating system
    namespace = os.path.join(NM_NAMESPACE, base_name)
    if replace_dots:
        name = name.replace(".", "/")
    name_parts = name.strip("/").split("/")
    node_name = name_parts[-1]
    name_ns = "/".join(name_parts[:-1])
    if name_ns:
        namespace = os.path.join(namespace, name_ns)
    return (namespace, node_name)


def ros2_publisher_nodename_tuple(topic: str) -> tuple[str, str]:
    """Returns (namespace, name) tuple for a publisher node."""
    return _nodename_tuple(NM_PUBLISHER_NAME, topic)


def ros2_subscriber_nodename_tuple(topic: str) -> tuple[str, str]:
    """Returns (namespace, name) tuple for a subscriber node."""
    return _nodename_tuple(NM_SUBSCRIBER_NAME, topic)


def ros2_action_nodename_tuple(action_name: str) -> tuple[str, str]:
    """Returns (namespace, name) tuple for an action client node."""
    return _nodename_tuple(NM_ACTION_NAME, action_name, replace_dots=True)


def ros2_action_introspection_nodename_tuple(action_name: str) -> tuple[str, str]:
    """Returns (namespace, name) tuple for an action introspection node."""
    return _nodename_tuple(NM_ACTION_INTROSPECTION_NAME, action_name, replace_dots=True)


def ros2_service_introspection_nodename_tuple(service_name: str) -> tuple[str, str]:
    """Returns (namespace, name) tuple for a service introspection node."""
    return _nodename_tuple(f"_service_introspection_{ROS_DOMAIN_ID}{nm_name_suffix}", service_name, replace_dots=True)

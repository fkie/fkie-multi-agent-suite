# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import contextlib
import importlib.util
import os
from collections.abc import Callable
from typing import cast

from fkie_mas_pylib.defines import PACKAGE_FILE
from fkie_mas_pylib.logging.logging import Log

# single assignment, so the name is a real constant
AMENT_SUPPORTED = importlib.util.find_spec("ament_index_python") is not None
CATKIN_SUPPORTED = importlib.util.find_spec("catkin") is not None and importlib.util.find_spec("catkin_pkg") is not None

# cached resolver for the package path, set on first use
_get_pkg_path_var: Callable[[str], str] | None = None

PACKAGE_CACHE: dict[str, tuple[str, str]] = {}
SOURCE_PATH_TO_PACKAGES: dict[str, str] = {}


def get_cwd(cwd: str, binary: str = "") -> str:
    """Return the working directory for the given type and create it if it does not exist."""
    result = ""
    if cwd == "node":
        result = os.path.dirname(binary)
    elif cwd == "cwd":
        result = os.getcwd()
    elif cwd == "ros-root":
        try:
            import rospkg

            # rospkg has no type stubs and may return None
            ros_root = cast("str | None", rospkg.get_ros_root())  # pyright: ignore[reportUnknownMemberType]
            result = ros_root or ""
        except Exception:
            # rospkg missing or ROS root not available
            pass
    else:
        try:
            import rospkg

            ros_home = cast("str | None", rospkg.get_ros_home())  # pyright: ignore[reportUnknownMemberType]
            result = ros_home or ""
        except Exception:
            # rospkg missing or ROS home not available
            pass

    if result:
        # directory may already exist or may not be writable, both are ignored
        with contextlib.suppress(OSError):
            os.makedirs(result, exist_ok=True)
    return result


def get_packages(path: str | None) -> dict[str, str]:
    """Return a mapping of package names to their paths (or prefixes when using ament)."""
    if path is None:
        if not AMENT_SUPPORTED:
            # without ament there is no path to search
            return {}
        # local import, so the type checker sees the name as always bound
        from ament_index_python import get_packages_with_prefixes

        # we use ament to get the list of all packages
        return get_packages_with_prefixes()

    # TODO: this is old style code
    result: dict[str, str] = {}
    if not os.path.isdir(path):
        return result

    try:
        file_list = os.listdir(path)
    except OSError:
        # directory is not readable
        return result

    if CATKIN_SUPPORTED and PACKAGE_FILE in file_list:
        # local import for the same reason as above
        from catkin_pkg.package import parse_package

        try:
            pkg = parse_package(path)
        except Exception:
            # invalid package.xml, the directory is not searched further
            return {}
        return {pkg.name: path}

    for file_name in file_list:
        result.update(get_packages(os.path.join(path, file_name)))
    return result


def get_name(path: str) -> tuple[str, str]:
    """
    The results are cached!

    :return: Returns for given directory a tuple of package name and package path.
    :rtype: tuple(str, str), empty strings if no package was found
    """
    if path and path != os.path.sep:
        dir_path = path if os.path.isdir(path) else os.path.dirname(path)
        if dir_path in PACKAGE_CACHE:
            return PACKAGE_CACHE[dir_path]
        try:
            file_list = os.listdir(dir_path)
        except OSError:
            # directory is not readable or does not exist
            return ("", "")

        if CATKIN_SUPPORTED and PACKAGE_FILE in file_list:
            from catkin_pkg.package import parse_package

            try:
                pkg = parse_package(os.path.join(dir_path, PACKAGE_FILE))
                pkg_name = cast("str", pkg.name)
            except Exception:
                # invalid package.xml
                return ("", "")
            PACKAGE_CACHE[dir_path] = (pkg_name, dir_path)
            return (pkg_name, dir_path)

        parent_dir = os.path.dirname(dir_path)
        # stop at the filesystem root (e.g. "C:\\" on Windows), otherwise the recursion never ends
        if parent_dir != dir_path:
            pname, pdir = get_name(parent_dir)
            if pname:
                PACKAGE_CACHE[dir_path] = (pname, pdir)
                return (pname, pdir)
    PACKAGE_CACHE[path] = ("", "")
    return ("", "")


def is_package(file_list: list[str]) -> bool:
    """Return True if the file list contains a package file and catkin is available."""
    return CATKIN_SUPPORTED and PACKAGE_FILE in file_list


def get_path(package_name: str) -> str:
    """:noindex:"""
    global _get_pkg_path_var
    if AMENT_SUPPORTED:
        from ament_index_python import get_resource

        _, package_path = get_resource("packages", package_name)
        return package_path

    if _get_pkg_path_var is None:
        try:
            import rospkg

            rp = rospkg.RosPack()
            # rospkg has no type stubs, so the type is set explicitly
            _get_pkg_path_var = cast("Callable[[str], str]", rp.get_path)
        except ImportError:
            import roslib.packages

            _get_pkg_path_var = cast("Callable[[str], str]", roslib.packages.get_pkg_dir)  # pyright: ignore[reportUnknownMemberType]
    return _get_pkg_path_var(package_name)


def get_ros_resource_from_package(path: str, path_suffix: str) -> str | list[str]:
    """Return the first resource found in the package or an empty list if nothing is found."""
    try:
        import roslib.packages

        # roslib has no type stubs, _find_resource is the only API for this lookup
        paths = cast("list[str]", roslib.packages._find_resource(path, path_suffix))  # pyright: ignore[reportUnknownMemberType]
        Log.debug(f" search for resource with roslib.packages._find_resource, suffix '{path_suffix}': {paths}")
        if len(paths) > 0:
            # if more then one launch file is found, take the first one
            return paths[0]
    except Exception:
        # roslib missing or lookup failed
        pass
    return []


def get_package_share_directory(package_name: str) -> str:
    if AMENT_SUPPORTED:
        from ament_index_python.packages import get_package_share_directory

        return get_package_share_directory(package_name)
    return ""


def get_share_files_path_from_package(package_name: str, file_name: str) -> list[str]:
    """
    Return the full path to a file in the share directory of a package.
    For ROS2 functionality.

    :raises: PackageNotFoundError if package is not found
    :raises: FileNotFoundError if the file is not found in the package
    :raises: MultipleLaunchFilesError if the file is found in multiple places
    """
    matching_file_paths: list[str] = []
    if AMENT_SUPPORTED:
        from ament_index_python.packages import get_package_share_directory

        package_share_directory = get_package_share_directory(package_name)
        if os.path.basename(file_name) != file_name:
            merged_file_name = os.path.join(package_share_directory, file_name)
            if os.path.exists(merged_file_name):
                matching_file_paths.append(merged_file_name)
        else:
            for root, _dirs, files in os.walk(package_share_directory):
                matching_file_paths.extend(os.path.join(root, name) for name in files if name == file_name)
    elif CATKIN_SUPPORTED:
        from catkin.find_in_workspaces import find_in_workspaces

        # we try to find the specific path in share via catkin
        # which will search in install/devel space and the source folder of the package
        matching_file_paths = cast(
            "list[str]",
            find_in_workspaces(
                ["share"],
                project=package_name,
                path=file_name,
                first_matching_workspace_only=True,
                first_match_only=True,
                source_path_to_packages=SOURCE_PATH_TO_PACKAGES,
            ),
        )
    return matching_file_paths


def reset_cache() -> None:
    """Clear all cached package information."""
    global _get_pkg_path_var
    _get_pkg_path_var = None
    # clear in place, so the constants are not redefined
    PACKAGE_CACHE.clear()
    SOURCE_PATH_TO_PACKAGES.clear()

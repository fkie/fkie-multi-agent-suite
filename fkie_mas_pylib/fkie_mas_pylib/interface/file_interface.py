# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

import os
from pathlib import Path

from fkie_mas_pylib.interface import JsonStrMixin


class RosPackage(JsonStrMixin):
    def __init__(self, name: str, path: str) -> None:
        self.name = name
        self.path = path


class PathItem(JsonStrMixin):
    """
    :param str path: absolute path of the file or directory
    :param float mtime: time of last modification of path.
        The return value is a number giving the number of seconds since the epoch
    :param int size: size, in bytes, of path
    :param str path_type: one of types {file, dir, symlink, package}
    """

    def __init__(self, path: str, mtime: float, size: int, path_type: str) -> None:
        self.path = path
        self.mtime = mtime
        self.size = size
        self.type = path_type


class LogPathItem(JsonStrMixin):
    """
    :param str node: complete node name
    :param str screen_log: the absolute path to the screen log file.
    :param bool screen_log_exists: False if the file does not exists.
    :param str ros_log: the absolute path to the ros log file.
    :param bool ros_log_exists: False if the file does not exists.
    """

    def __init__(
        self,
        node: str,
        screen_log: str = "",
        screen_log_exists: bool = False,
        ros_log: str = "",
        ros_log_exists: bool = False,
    ) -> None:
        self.node = node
        self.screen_log = screen_log
        self.screen_log_exists = screen_log_exists
        self.ros_log = ros_log
        self.ros_log_exists = ros_log_exists


class LogPathClearResult(JsonStrMixin):
    """
    :param str node: complete node name
    :param bool result: Clear result.
    :param str message: Message on error.
    """

    def __init__(
        self,
        node: str,
        result: bool = False,
        message: str = "",
    ) -> None:
        self.node = node
        self.result = result
        self.message = message


class FileItem(JsonStrMixin):
    """
    :param str path: absolute path of the file or directory
    :param float mtime: time of last modification of path.
        The return value is a number giving the number of seconds since the epoch
    :param int size: size, in bytes, of path
    :param bool readonly: True if the file must not be modified
    :param str value: content of the file
    :param str encoding: encoding of the content
    """

    def __init__(
        self,
        path: str,
        *,
        mtime: float = 0,
        size: int = 0,
        readonly: bool = True,
        value: str = "",
        encoding: str = "utf-8",
    ) -> None:
        self.path = path
        # only set if the path differs (e.g. symlink), otherwise None
        realpath = os.path.realpath(path)
        self.realpath: str | None = realpath if realpath != path else None
        file_name = Path(path).name
        self.fileName = file_name
        self.mtime = mtime
        self.size = size
        # extension of the file name only, empty if the name has no dot
        self.extension = file_name.rpartition(".")[2] if "." in file_name else ""
        self.readonly = readonly
        self.value = value
        self.encoding = encoding

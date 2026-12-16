# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************


from fkie_mas_pylib.logging.logging import Log

VERSION = "unknown"
DATE = ""


def detect_version(package: str = "fkie_mas_daemon") -> tuple[str, str]:
    """
    Try to detect the current version from git, installed VERSION/DATE files or package.xml from file created while build.
    """
    global VERSION
    global DATE
    if VERSION != "unknown":
        return VERSION, DATE

    try:
        import xml.etree.ElementTree as ET

        from fkie_mas_pylib import ros_pkg

        paths = ros_pkg.get_share_files_path_from_package(package, "package.xml")
        if paths:
            tree = ET.parse(paths[0])
            root = tree.getroot()
            for vers in root.findall("version"):
                VERSION = vers.text or "unknown"
                Log.info(f"detected version: {VERSION} {DATE}")
                return VERSION, DATE
    except Exception:
        import traceback

        print(traceback.format_exc())
    return "unknown", ""

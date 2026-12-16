import os
import xml.etree.ElementTree as ET
from pathlib import Path

from setuptools import setup

PACKAGE_NAME = "fkie_mas_daemon"
DEFAULT_VERSION = "0.0.0"

TEST_LAUNCH_DIR = "tests/launch"
TEST_LAUNCH_FILES = [
    "autostart.launch.xml",
    "capability_included.launch.py",
    "capability_included.launch.xml",
    "capability.launch.xml",
    "included.launch.xml",
    "params.yaml",
    "test_composable_launch.py",
    "test_included_launch.py",
]


def get_version() -> str:
    """Read the version from package.xml (next to this file), fall back to DEFAULT_VERSION."""
    package_xml = Path(__file__).parent / "package.xml"
    root = ET.parse(package_xml).getroot()  # noqa: S314
    version = root.findtext("version")
    return version.strip() if version else DEFAULT_VERSION


def strip_dirty_vers(vers: str) -> str:
    """Remove a leading 'v' and a suffix like '-3-gabcdef', e.g. 'v1.2.3-4-gabc' becomes '1.2.3'."""
    return vers.lstrip("v").split("-", 1)[0]


if os.environ.get("ROS_VERSION") == "1":
    # ROS1
    # catkin_pkg is only available with ROS 1
    from catkin_pkg.python_setup import generate_distutils_setup  # pyright: ignore[reportUnknownVariableType]

    distutils_setup = generate_distutils_setup(  # pyright: ignore[reportUnknownVariableType]
        packages=[PACKAGE_NAME, f"{PACKAGE_NAME}.monitor"],
        package_dir={"": "src"},
    )

    setup(**distutils_setup)  # pyright: ignore[reportUnknownArgumentType]
else:
    # ROS2
    setup(
        name=PACKAGE_NAME,
        version=strip_dirty_vers(get_version()),
        packages=[PACKAGE_NAME, f"{PACKAGE_NAME}.launch", f"{PACKAGE_NAME}.monitor"],
        data_files=[
            ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
            (f"share/{PACKAGE_NAME}", ["package.xml"]),
            (f"share/{PACKAGE_NAME}/test/launch", [f"{TEST_LAUNCH_DIR}/{name}" for name in TEST_LAUNCH_FILES]),
            (
                f"lib/{PACKAGE_NAME}",
                [
                    "scripts/mas-remote-node.py",
                    "scripts/mas-respawn",
                    "scripts/mas-restart.py",
                    "scripts/mas-rosout-to-diag.py",
                ],
            ),
        ],
        install_requires=["setuptools", "ruamel.yaml", "launch-xml"],
        zip_safe=True,
        maintainer="Alexander Tiderko",
        maintainer_email="Alexander.Tiderko@fkie.fraunhofer.de",
        description="A daemon node to manage ROS launch files and launch nodes from loaded files.",
        license="MIT",
        url="https://github.com/fkie/ros_node_manager",
        entry_points={
            "console_scripts": [
                "mas-daemon = fkie_mas_daemon:main",
                "mas-subscriber = fkie_mas_daemon:subscriber",
                "mas-action-client = fkie_mas_daemon:action_client",
                "mas-action-introspection = fkie_mas_daemon:action_introspection",
                "mas-service-introspection = fkie_mas_daemon:service_introspection",
            ],
        },
    )

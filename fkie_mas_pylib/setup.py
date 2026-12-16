import os
import xml.etree.ElementTree as ET
from pathlib import Path

from setuptools import setup

PACKAGE_NAME = "fkie_mas_pylib"
DEFAULT_VERSION = "0.0.0"

# the packages are the same for ROS 1 and ROS 2
SUBPACKAGES = ("interface", "launch", "logging", "parameters", "service", "system", "websocket")
PACKAGES = [PACKAGE_NAME, *(f"{PACKAGE_NAME}.{sub}" for sub in SUBPACKAGES)]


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
        # don't do this unless you want a globally visible script
        scripts=[],
        packages=PACKAGES,
        package_dir={"": "."},
    )

    setup(**distutils_setup)  # pyright: ignore[reportUnknownArgumentType]
else:
    # ROS2
    setup(
        name=PACKAGE_NAME,
        version=strip_dirty_vers(get_version()),
        packages=PACKAGES,
        data_files=[
            ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE_NAME}"]),
            (f"share/{PACKAGE_NAME}", ["package.xml"]),
        ],
        install_requires=["setuptools"],
        zip_safe=True,
        maintainer="Alexander Tiderko",
        maintainer_email="Alexander.Tiderko@fkie.fraunhofer.de",
        description="Python helpers required by multi agent suite packages.",
        license="MIT",
        url="https://github.com/fkie/multimaster_fkie",
    )

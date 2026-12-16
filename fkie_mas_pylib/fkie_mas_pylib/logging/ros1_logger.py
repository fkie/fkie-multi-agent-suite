"""ROS 1 logging backend (rospy) with a generic fallback."""

import importlib
import logging
from typing import ClassVar, Protocol, cast

from .generic_logger import GenericLogger, LoggingLevel


class _RospyCore(Protocol):
    def is_initialized(self) -> bool: ...


class _RospyModule(Protocol):
    """Minimal typed view of the rospy module."""

    core: _RospyCore

    def is_shutdown(self) -> bool: ...


def _load_rospy() -> _RospyModule | None:
    """Import rospy lazily; return None if it is not installed."""
    try:
        return cast("_RospyModule", importlib.import_module("rospy"))  # pyright: ignore[reportInvalidCast]
    except ImportError:
        return None


class ROS1Logger:
    """
    Logger compatible with ROS 1.

    rospy logs through the stdlib logger "rosout". Named loggers use the
    children "rosout.<name>", which propagate to the rosout handlers.
    Before init_node() / after shutdown the generic fallback is used.
    """

    ROSOUT_NAME: ClassVar[str] = "rosout"
    FALLBACK_NAME: ClassVar[str] = "default"

    def __init__(
        self,
        name: str | None = None,
        level: int | LoggingLevel | None = None,
    ) -> None:
        self._name: str = name or self.FALLBACK_NAME
        self._rospy: _RospyModule | None = _load_rospy()
        rosout_name = f"{self.ROSOUT_NAME}.{name}" if name else self.ROSOUT_NAME
        self._logger: logging.Logger = logging.getLogger(rosout_name)
        # None -> inherit the level from the rosout configuration.
        self._level: int | None = None if level is None else int(level)
        self._generic_logger: GenericLogger = GenericLogger(
            self._name,
            level=LoggingLevel.INFO if level is None else level,
        )

    @property
    def name(self) -> str:
        """Return the logger name."""
        return self._name

    def ros_usable(self) -> bool:
        """Return True while rospy is initialized and not shut down."""
        rospy = self._rospy
        if rospy is None:
            return False
        try:
            return rospy.core.is_initialized() and not rospy.is_shutdown()
        except Exception:
            return False

    def _sync_level(self) -> None:
        """Re-apply the configured level (init_node() may reset 'rosout')."""
        if self._level is not None and self._logger.level != self._level:
            self._logger.setLevel(self._level)

    def set_level(self, level: int | LoggingLevel) -> None:
        """Set the severity threshold for the ROS and the fallback logger."""
        self._level = int(level)
        self._generic_logger.set_level(self._level)
        if self.ros_usable():
            self._sync_level()

    def get_level(self) -> int:
        """Return the currently effective severity threshold."""
        if not self.ros_usable():
            return self._generic_logger.get_level()
        self._sync_level()
        return self._logger.getEffectiveLevel()

    def is_enabled(self, level: LoggingLevel) -> bool:
        """Return True if the given level is currently enabled."""
        if not self.ros_usable():
            return self._generic_logger.is_enabled(level)
        self._sync_level()
        return self._logger.isEnabledFor(int(level))

    def log(self, level: LoggingLevel, message: str) -> None:
        """Emit via rosout, or via the fallback if ROS 1 is not usable."""
        if not self.ros_usable():
            self._generic_logger.log(level, message)
            return
        try:
            self._sync_level()
            self._logger.log(int(level), message)
        except Exception:
            # Never lose the message.
            self._generic_logger.log(level, message)

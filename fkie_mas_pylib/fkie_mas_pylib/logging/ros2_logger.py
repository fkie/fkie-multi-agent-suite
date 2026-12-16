"""ROS 2 logging backend (rclpy) with a generic fallback."""

from __future__ import annotations

import contextlib
from typing import TYPE_CHECKING, ClassVar

from .generic_logger import GenericLogger, LoggingLevel

if TYPE_CHECKING:
    from rclpy.impl.rcutils_logger import RcutilsLogger
    from rclpy.node import Node as RosNode


def _rclpy_ok() -> bool:
    """Return True if rclpy is installed and its global context is ok."""
    try:
        import rclpy  # imported lazily: rclpy is missing on ROS 1 systems
    except ImportError:
        return False
    return bool(rclpy.ok())


class ROS2Logger:
    """
    Logger compatible with ROS 2 (rclpy).

    Delegates to an rclpy logger when available, otherwise falls back to
    a GenericLogger instance.

    The level is only pushed into rclpy if it was set explicitly (via the
    constructor or set_level()). Otherwise the level configured by ROS
    (e.g. --ros-args --log-level) stays untouched.
    """

    # Level of the stdout fallback while no explicit level is configured.
    FALLBACK_LEVEL: ClassVar[LoggingLevel] = LoggingLevel.INFO

    def __init__(
        self,
        logger: RcutilsLogger | None = None,
        level: int | LoggingLevel | None = None,
        name: str = GenericLogger.DEFAULT_NAME,
    ) -> None:
        self._name: str = name
        # None -> not configured explicitly, ROS decides.
        self._level: int | None = None if level is None else int(level)
        self._node: RosNode | None = None  # kept to check context validity
        self._logger: RcutilsLogger | None = logger
        self._generic_logger: GenericLogger = GenericLogger(name, level=self._fallback_level())
        if self._logger is not None:
            self._apply_ros_level()

    # -------- Accessors --------

    @property
    def name(self) -> str:
        """Return the logger name."""
        return self._name

    @property
    def level(self) -> int | None:
        """Return the explicitly configured level, None if ROS decides."""
        return self._level

    @property
    def node(self) -> RosNode | None:
        """Return the attached rclpy node, if any."""
        return self._node

    @property
    def ros_logger(self) -> RcutilsLogger | None:
        """Return the attached rclpy logger, if any."""
        return self._logger

    def _fallback_level(self) -> int:
        """Return the level used by the stdout fallback."""
        return int(self.FALLBACK_LEVEL) if self._level is None else self._level

    def attach_logger(self, logger: RcutilsLogger) -> None:
        """Attach an rclpy logger which will be used from now on."""
        self._logger = logger
        self._apply_ros_level()

    def attach_node(self, node: RosNode) -> None:
        """Attach an rclpy node; its context is used to detect shutdown."""
        self._node = node
        ros_logger = node.get_logger()
        name: str = self._name
        with contextlib.suppress(Exception):
            name = node.get_name()
        if name and name != self._name:
            self._name = name
            self._generic_logger = GenericLogger(name, level=self._fallback_level())
        self.attach_logger(ros_logger)

    def attach_node_context(self, node: RosNode | None) -> None:
        """Share a node only for context validity checks (no logger swap)."""
        self._node = node

    def try_attach_ros_logger(self) -> bool:
        """Attach an rclpy logger for this name if rcl is initialized."""
        try:
            import rclpy
            import rclpy.logging

            if not rclpy.ok():
                return False
            ros_logger: RcutilsLogger = rclpy.logging.get_logger(self._name)
        except Exception:
            # rcl not initialized, rclpy missing or name rejected -> keep fallback.
            return False
        self.attach_logger(ros_logger)
        return True

    @staticmethod
    def set_rcl_logger_level(name: str, level: int | LoggingLevel) -> None:
        """Set the level of a named rcl logger (works before it is attached)."""
        with contextlib.suppress(Exception):
            import rclpy.logging

            rclpy.logging.set_logger_level(name, level=int(level))

    def setLogger(self, logger: RcutilsLogger) -> None:  # noqa: N802
        """Deprecated alias for attach_logger()."""
        self.attach_logger(logger)

    def setNode(self, node: RosNode) -> None:  # noqa: N802
        """Deprecated alias for attach_node()."""
        self.attach_node(node)

    # -------- Level handling --------

    def ros_usable(self) -> bool:
        """Return True while the rclpy logger can still publish safely."""
        if self._logger is None:
            return False
        node = self._node
        if node is None:
            return _rclpy_ok()
        try:
            return bool(node.context.ok())
        except Exception:
            # Node or context already finalized.
            return False

    def _apply_ros_level(self) -> None:
        """Push the level into rclpy, but only if it was set explicitly."""
        logger = self._logger
        if logger is None or self._level is None or not self.ros_usable():
            return
        with contextlib.suppress(Exception):
            logger.set_level(self._level)

    def _effective_ros_level(self) -> int:
        """Return the effective rcl level, falling back to the cached one."""
        logger = self._logger
        if logger is not None:
            with contextlib.suppress(Exception):
                return int(logger.get_effective_level())
        return self._fallback_level()

    def set_level(self, level: int | LoggingLevel) -> None:
        """Set the severity threshold explicitly for ROS and the fallback."""
        self._level = int(level)
        self._apply_ros_level()
        self._generic_logger.set_level(self._level)

    def get_level(self) -> int:
        """Return the currently effective severity threshold."""
        if not self.ros_usable():
            return self._generic_logger.get_level()
        return self._effective_ros_level()

    def is_enabled(self, level: LoggingLevel) -> bool:
        """Return True if the given level is currently enabled."""
        if not self.ros_usable():
            return self._generic_logger.is_enabled(level)
        return int(level) >= self._effective_ros_level()

    # -------- Emitting --------

    def log(self, level: LoggingLevel, message: str) -> None:
        """Emit via rclpy, or via the fallback if ROS 2 is not usable."""
        logger = self._logger
        if logger is None or not self.ros_usable():
            # Context gone -> avoid rosout publish errors.
            self._generic_logger.log(level, message)
            return

        try:
            if level == LoggingLevel.DEBUG:
                _ = logger.debug(message)
            elif level == LoggingLevel.INFO:
                _ = logger.info(message)
            elif level == LoggingLevel.WARN:
                _ = logger.warning(message)
            elif level == LoggingLevel.ERROR:
                _ = logger.error(message)
            elif level == LoggingLevel.FATAL:
                _ = logger.fatal(message)
        except Exception:
            # Shutdown race -> never lose the message.
            self._generic_logger.log(level, message)

"""Thread-safe logging facade for ROS 1, ROS 2 and a stdlib fallback."""

from __future__ import annotations

import functools
import importlib.util
import json
import os
import re
import threading
import types
from typing import TYPE_CHECKING, ClassVar, Protocol, cast, runtime_checkable

from .generic_logger import GenericLogger, LoggerBackend, LoggingLevel
from .ros1_logger import ROS1Logger
from .ros2_logger import ROS2Logger

if TYPE_CHECKING:
    from rclpy.node import Node as RosNode

# Valid rcutils / stdlib logger name: no spaces, brackets or format markers.
_LOGGER_NAME_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9_.-]*$")

# Types that must never be interpreted as a logger source object.
_NON_NAME_TYPES: tuple[type[object], ...] = (
    bool,
    int,
    float,
    complex,
    bytes,
    bytearray,
    list,
    tuple,
    set,
    frozenset,
    dict,
)


@runtime_checkable
class MessageFactory(Protocol):
    """Callable that lazily produces a log message."""

    def __call__(self) -> object: ...


def json_default(value: object) -> object:
    """Serialize unknown objects for json.dumps() (vars(), then repr())."""
    try:
        return cast("dict[str, object]", vars(value))
    except TypeError:
        # No __dict__ (slots, builtins, ...).
        return repr(value)


def get_ros_version() -> int:
    """Return the current ROS version (1 or 2), -1 if no valid ROS is found."""
    env_version = os.environ.get("ROS_VERSION", "").strip()
    if env_version.isdecimal():
        return int(env_version)

    # Check without importing the packages.
    if importlib.util.find_spec("rospy") is not None:
        return 1
    if importlib.util.find_spec("rclpy") is not None:
        return 2
    return -1


ROS_VERSION = get_ros_version()

_lock = threading.RLock()


def _create_backend(name: str | None, level: int | LoggingLevel | None) -> LoggerBackend:
    """Create the backend matching the ROS version (name None = default logger)."""
    if ROS_VERSION == 1:
        return ROS1Logger(name=name, level=level)
    if ROS_VERSION == 2:
        return ROS2Logger(name=name or "default", level=level)
    return GenericLogger(name or "default", level=level)


# Default logger and cache for named loggers.
_default_logger: LoggerBackend = _create_backend(None, None)
_named_loggers: dict[str, LoggerBackend] = {}


class Log:
    """
    Static wrapper for logging events in ROS 1 and ROS 2.

    The log level is checked BEFORE the message is built, so expensive
    message construction is skipped when the level is disabled. Pass a
    lambda to defer evaluation.

    Supported call variants:
        Log.info("message")
        Log.info("message %s", value)
        Log.info(lambda: f"expensive {computation()}")
        Log.info("logger_name", "message")
        Log.info("logger_name", "message %s", value)
        Log.info(self, "message")
    """

    # Level last set for all loggers (None = backend default).
    _configured_level: ClassVar[int | None] = None

    # -------- Logger resolution --------

    @staticmethod
    def _default_ros2_logger() -> ROS2Logger | None:
        """Return the default logger if it is a ROS 2 backend."""
        return _default_logger if isinstance(_default_logger, ROS2Logger) else None

    @staticmethod
    def _get_logger(name: str | None) -> LoggerBackend:
        """Return the default logger or a lazily created, cached named logger."""
        if name is None:
            return _default_logger

        with _lock:
            logger = _named_loggers.get(name)
            if logger is None:
                logger = _create_backend(name, Log._configured_level)
                _named_loggers[name] = logger
                Log._upgrade_ros2(logger)
            elif isinstance(logger, ROS2Logger) and logger.ros_logger is None:
                # ROS became available after creation -> upgrade the wrapper.
                Log._upgrade_ros2(logger)
            return logger

    @staticmethod
    def _upgrade_ros2(logger: LoggerBackend) -> None:
        """Share the default node and attach a real rclpy logger (ROS 2 only)."""
        if not isinstance(logger, ROS2Logger):
            return
        default = Log._default_ros2_logger()
        logger.attach_node_context(default.node if default is not None else None)
        logger.try_attach_ros_logger()

    @staticmethod
    def _is_lazy_message(value: object) -> bool:
        """Return True only for real zero-arg message factories."""
        return isinstance(
            value,
            (
                types.FunctionType,  # def / lambda
                types.MethodType,  # bound method
                types.BuiltinFunctionType,
                functools.partial,
            ),
        )

    @staticmethod
    def _looks_like_logger_name(value: object) -> bool:
        """Heuristic for the first argument being a logger identifier."""
        if value is None:
            return False
        if isinstance(value, str):
            return bool(_LOGGER_NAME_RE.match(value))
        if isinstance(value, type):
            return True
        if Log._is_lazy_message(value):
            return False
        return not isinstance(value, _NON_NAME_TYPES)

    @staticmethod
    def _logger_name_of(source: object) -> str:
        """Derive a sanitized logger name from a name or logger source."""
        if isinstance(source, str):
            raw = source
        elif isinstance(source, type):
            raw = source.__name__
        else:
            raw = getattr(source, "name", None) or type(source).__name__
        name = re.sub(r"[^A-Za-z0-9_.-]", "_", str(raw)).strip("_")
        return name or "default"

    @staticmethod
    def _parse_args(
        args: tuple[object, ...],
    ) -> tuple[str | None, object, tuple[object, ...]]:
        """Split call arguments into (logger name, message, format args)."""
        if not args:
            return None, "", ()
        # A single argument is always the message - never a logger name.
        if len(args) == 1:
            return None, args[0], ()
        first = args[0]
        if Log._looks_like_logger_name(first):
            return Log._logger_name_of(first), args[1], args[2:]
        return None, first, args[1:]

    # -------- Public API --------

    @staticmethod
    def debug(*args: object) -> None:
        """Log a message with DEBUG severity."""
        Log._log(LoggingLevel.DEBUG, args)

    @staticmethod
    def info(*args: object) -> None:
        """Log a message with INFO severity."""
        Log._log(LoggingLevel.INFO, args)

    @staticmethod
    def warning(*args: object) -> None:
        """Log a message with WARN severity."""
        Log._log(LoggingLevel.WARN, args)

    @staticmethod
    def warn(*args: object) -> None:
        """Alias for warning() (backwards compatibility)."""
        Log._log(LoggingLevel.WARN, args)

    @staticmethod
    def error(*args: object) -> None:
        """Log a message with ERROR severity."""
        Log._log(LoggingLevel.ERROR, args)

    @staticmethod
    def fatal(*args: object) -> None:
        """Log a message with FATAL severity."""
        Log._log(LoggingLevel.FATAL, args)

    @staticmethod
    def set_ros2_logging_node(node: RosNode) -> None:
        """Register an rclpy node with the default logger (no-op on ROS 1)."""
        default = Log._default_ros2_logger()
        if default is None:
            return
        default.attach_node(node)

        # Named loggers share the node and get a real rclpy logger now.
        with _lock:
            for logger in _named_loggers.values():
                if isinstance(logger, ROS2Logger):
                    logger.attach_node_context(node)
                    if logger.ros_logger is None:
                        logger.try_attach_ros_logger()

    @staticmethod
    def set_logger_level(name: str | None, level: int | LoggingLevel) -> None:
        """Set the level of one named logger, or of all loggers if name is empty."""
        value = int(level)
        with _lock:
            if name:
                key = Log._logger_name_of(name)
                if ROS_VERSION == 2:
                    ROS2Logger.set_rcl_logger_level(key, value)
                # Creates the logger if needed, so the level is not lost.
                Log._get_logger(key).set_level(value)
                return

            Log._configured_level = value
            _default_logger.set_level(value)
            # Iterate over a copy: loggers may be created concurrently.
            for logger in list(_named_loggers.values()):
                logger.set_level(value)

    @staticmethod
    def set_ros2_logger_level(name: str | None, level: int | LoggingLevel) -> None:
        """Alias for set_logger_level() (backwards compatibility)."""
        Log.set_logger_level(name, level)

    # -------- Internal processing --------

    @staticmethod
    def _log(level: LoggingLevel, args: tuple[object, ...]) -> None:
        """Check the level FIRST, then build and emit the message."""
        name, message, fmt_args = Log._parse_args(args)
        target = Log._get_logger(name)

        if not target.is_enabled(level):
            return
        target.log(level, Log._build_message(message, fmt_args))

    @staticmethod
    def _build_message(message: object, fmt_args: tuple[object, ...]) -> str:
        """Build the final string; evaluate lazies and apply %-formatting."""
        text = Log._clear_text(message)

        if fmt_args:
            try:
                text = text % fmt_args
            except Exception:
                # Formatting failed -> append raw arguments instead.
                extra = " ".join(Log._clear_text(item) for item in fmt_args)
                text = f"{text} {extra}"

        return text

    @staticmethod
    def _resolve_callable(value: object) -> object:
        """Evaluate a lazy message factory; classes are left untouched."""
        if not Log._is_lazy_message(value):
            return value
        try:
            return cast("MessageFactory", value)()
        except Exception as exc:
            # Logging must never raise into the caller.
            return f"<message callable failed: {exc!r}>"

    @staticmethod
    def _clear_text(value: object) -> str:
        """Convert any value to a string (lazy, JSON, then str())."""
        if value is None:
            return ""

        resolved = Log._resolve_callable(value)
        if resolved is None:
            return ""
        if isinstance(resolved, str):
            return resolved

        try:
            return json.dumps(resolved, default=json_default, ensure_ascii=False)
        except Exception:
            return str(resolved)

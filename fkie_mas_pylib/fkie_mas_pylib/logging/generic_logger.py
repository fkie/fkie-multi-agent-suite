"""Generic logging backend based on Python's stdlib logging."""

import logging
from enum import IntEnum
from typing import ClassVar, Protocol


class LoggingLevel(IntEnum):
    """
    Logging severity levels.

    Values match Python's built-in logging levels AND rcl's
    LoggingSeverity, so they can be passed to all backends directly.
    """

    DEBUG = logging.DEBUG  # 10
    INFO = logging.INFO  # 20
    WARN = logging.WARNING  # 30
    ERROR = logging.ERROR  # 40
    FATAL = logging.CRITICAL  # 50


class LoggerBackend(Protocol):
    """Interface implemented by all logging backends."""

    def set_level(self, level: int | LoggingLevel) -> None: ...

    def get_level(self) -> int: ...

    def is_enabled(self, level: LoggingLevel) -> bool: ...

    def log(self, level: LoggingLevel, message: str) -> None: ...


class GenericLogger:
    """
    Generic logger based on Python's built-in logging module.

    Used as default backend without ROS and as fallback for the
    ROS backends while ROS is not (or no longer) usable.
    """

    DEFAULT_NAME: ClassVar[str] = "GenericLogger"

    def __init__(
        self,
        name: str = DEFAULT_NAME,
        level: int | LoggingLevel | None = None,
    ) -> None:
        self._name: str = name
        self._logger: logging.Logger = logging.getLogger(name)

        # Add a handler only if neither this logger nor the root logger has
        # one yet, otherwise messages would be printed twice.
        if not self._logger.handlers and not logging.getLogger().handlers:
            handler: logging.Handler = logging.StreamHandler()
            handler.setFormatter(logging.Formatter("[%(levelname)s] [%(name)s] %(message)s"))
            self._logger.addHandler(handler)
            self._logger.propagate = False

        if level is not None:
            self._logger.setLevel(int(level))
        elif self._logger.level == logging.NOTSET:
            # Explicit level, otherwise the root default (WARNING) hides INFO/DEBUG.
            self._logger.setLevel(logging.DEBUG)

    @property
    def name(self) -> str:
        """Return the name of the underlying stdlib logger."""
        return self._name

    def set_level(self, level: int | LoggingLevel) -> None:
        """Set the severity threshold."""
        self._logger.setLevel(int(level))

    def get_level(self) -> int:
        """Return the effective severity threshold."""
        return self._logger.getEffectiveLevel()

    def is_enabled(self, level: LoggingLevel) -> bool:
        """Return True if the given level is enabled."""
        return self._logger.isEnabledFor(int(level))

    def log(self, level: LoggingLevel, message: str) -> None:
        """Emit a message (level check is done by the caller)."""
        self._logger.log(int(level), message)

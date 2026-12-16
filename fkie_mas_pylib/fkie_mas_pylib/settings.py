# pyright: reportExplicitAny=false, reportAny=false, reportUnknownArgumentType=false, reportUnknownMemberType=false, reportUnknownVariableType=false
# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

from __future__ import annotations

import io
import os
import threading
from collections.abc import Callable
from pathlib import Path
from typing import Any

import ruamel.yaml
from ruamel.yaml.error import YAMLError

from fkie_mas_pylib.defines import LOG_PATH, SETTINGS_PATH
from fkie_mas_pylib.logging.logging import Log

# Tags which are metadata only and must never be overwritten by new data
_READONLY_TAGS = frozenset({":hint", ":default", ":ro", ":min", ":max", ":alt", ":type", ":path", ":need_restart"})


class Settings:
    def __init__(self, filename: str = "", version: str = "") -> None:
        self._mutex = threading.RLock()
        self.version = version
        self.filename = filename
        if not self.filename:
            self.filename = f"{SETTINGS_PATH}mas-daemon.yaml"
        # Directory may be empty if only a file name was given
        cfg_path = os.path.dirname(self.filename)
        if cfg_path:
            os.makedirs(cfg_path, exist_ok=True)
        self._reload_callbacks: list[Callable[[Settings], None]] = []
        self._cfg: dict[str, Any] = {}
        self.reload()

    def default(self) -> dict[str, Any]:
        """
        Creates a new default configuration.
        Value supports follow tags: {:value, :min, :max, :default, :hint(str), :ro(bool), :alt([]), :need_restart(bool)}
        """
        result: dict[str, Any] = {
            "global": {
                "version": {":value": self.version, ":ro": True},
                "file": {":value": self.filename, ":ro": True},
                "use_diagnostics_agg": {
                    ":value": True,
                    ":hint": "subscribes to '/diagnostics_agg' topic instead of '/diagnostics'",
                },
                "reset": {":value": False, ":hint": "if this flag is set to True the configuration will be reseted"},
                "log_viewer": {":value": "/usr/bin/less -fKLnQrSU"},
            },
            "sysmon": {
                "CPU": {
                    "load_warn_level": {
                        ":value": 0.9,
                        ":type": "float",
                        ":min": 0,
                        ":max": 1.0,
                        ":hint": "warn if more than one CPU core exceeds this percentage",
                    },
                },
                "Disk": {
                    "usage_warn_level": {
                        ":value": 0.95,
                        ":type": "float",
                        ":min": 0,
                        ":max": 1.0,
                        ":hint": "warn if used space exceeds this percentage",
                    },
                    "path": {":value": LOG_PATH, ":hint": "Directory to observe", ":path": "dir"},
                },
                "Memory": {
                    "usage_warn_level": {
                        ":value": 0.95,
                        ":type": "float",
                        ":min": 0,
                        ":max": 1.0,
                        ":hint": "warn if used memory exceeds this percentage",
                    },
                },
                "Network": {
                    "load_warn_level": {
                        ":value": 0.9,
                        ":type": "float",
                        ":min": 0,
                        ":max": 1.0,
                        ":default": 0.9,
                        ":hint": "warn if load exceeds the percentage of the maximum speed",
                    },
                    "speed": {
                        ":value": 6,
                        ":default": 6,
                        ":type": "float",
                        ":min": 0,
                        ":hint": "Maximal speed in MBit",
                    },
                    "interface": {":value": "", ":default": "", ":hint": "interface to observe", ":alt": []},
                },
            },
        }
        # TODO: 'paths': {':type': 'path[]', ':value': {'path': {':type': 'string', ':value': ''}}}
        return result

    def param(self, param_name: str, default_value: Any = None, extract_value: bool = True) -> Any:
        """
        Returns parameter value for given param_name.

        :param str param_name: name of the parameter. Namespace is separated by '/'.
        :param default_value: returns this value if parameter was not found (Default: None)
        :param bool extract_value: Since value is a dictionary with additional informations,
            try to extract value by default on True or return all options by False (Default: True).
        """
        result = default_value
        with self._mutex:
            try:
                value: Any = self._cfg
                for item in param_name.split("/"):
                    value = value[item]
                if isinstance(value, dict) and extract_value and ":value" in value:
                    result = value[":value"]
                else:
                    result = value
            except (KeyError, IndexError, TypeError) as exc:
                Log.debug(f"Can't get parameter '{param_name}': {exc!r}; return default: {result}")
        return result

    def set_param(self, param_name: str, value: Any, tag: str = ":value") -> None:
        """
        Sets new value to a parameter. The parameter can contain namespaces separated by '/'.
        Since a value can contain different tags, you can change the tag value
        by specifying the tag parameter.

        :param: str param_name: parameter name with namespaces.
        :param: value: new value.
        :param: str tag: tag name of parameter. It should begin with ':'.
        """
        val_tag = tag if tag else ":value"
        *path, base_name = param_name.split("/")
        with self._mutex:
            try:
                cfg_item: dict[str, Any] = self._cfg
                changed = False
                for item in path:
                    if not item:
                        continue
                    if item not in cfg_item:
                        cfg_item[item] = {}
                        changed = True
                    cfg_item = cfg_item[item]
                if base_name in cfg_item:
                    entry = cfg_item[base_name]
                    if isinstance(entry, dict):
                        if not self._is_writable(entry):
                            Log.warn(f"Can't set parameter '{param_name}': it is a read only parameter!")
                            return
                        changed = changed or entry.get(val_tag) != value
                        entry[val_tag] = value
                    else:
                        changed = changed or entry != value
                        cfg_item[base_name] = value
                else:
                    # create new parameter entry
                    cfg_item[base_name] = {val_tag: value}
                    changed = True
                if changed:
                    self.save()
            except (KeyError, TypeError, AttributeError) as exc:
                Log.debug(f"Can't set parameter '{param_name}': {exc!r}")

    def reload(self) -> None:
        """
        Load the configuration from file. If file does not exists default configuration will be used.
        After configuration is loaded all subscribers are notified.
        """
        with self._mutex:
            self._cfg = self.default()
            try:
                with Path(self.filename).open(encoding="utf-8") as stream:
                    result = ruamel.yaml.YAML(typ="rt").load(stream)
            except (OSError, YAMLError) as exc:
                Log.info(f"{exc}: use default configuration!")
            else:
                if result is None:
                    Log.info(f"reset configuration file {self.filename}")
                    self.save()
                else:
                    Log.info(f"loaded configuration from {self.filename}")
                    self._cfg = self._apply_recursive(result, self._cfg)
            self._notify_reload_callbacks()

    def save(self) -> None:
        """
        Saves current configuration to file.
        """
        with self._mutex:
            try:
                # Serialize first, so the file is not truncated if dumping fails
                buffer = io.StringIO()
                ruamel.yaml.YAML(typ="rt").dump(self._cfg, buffer)
                Path(self.filename).write_text(buffer.getvalue(), encoding="utf-8")
                Log.debug(f"Configuration saved to '{self.filename}'")
            except (OSError, YAMLError) as exc:
                Log.warn(f"Can't save configuration to '{self.filename}': {exc}")

    def fromString(self, data: str) -> Any:  # noqa: N802 (public API, keep name)
        """
        Parses a YAML string and returns the resulting data.
        """
        return ruamel.yaml.YAML(typ="rt").load(io.StringIO(data))

    def apply(self, data: dict[str, Any]) -> None:
        """
        Applies new configuration data (already parsed YAML, see fromString()).
        After new data are set the configuration will be saved to file.
        All subscribers are notified.

        :param dict data: parsed YAML data.
        """
        with self._mutex:
            self._cfg = self._apply_recursive(data, self._cfg)
            if self.param("global/reset", False):
                Log.info("Reset configuration requested!")
                self._cfg = self.default()
            else:
                Log.debug("new configuration applied, save now.")
            self.save()
            self._notify_reload_callbacks()

    def _apply_recursive(self, new_data: Any, curr_value: dict[str, Any]) -> dict[str, Any]:
        new_cfg: dict[str, Any] = {}
        for key, value in curr_value.items():
            if isinstance(value, dict):
                if not self._is_writable(value):
                    # keep read only entries untouched
                    new_cfg[key] = value
                elif isinstance(new_data, dict) and key in new_data:
                    new_cfg[key] = self._apply_recursive(new_data[key], value)
                else:
                    Log.debug(f"No new data for '{key}', use old value")
                    new_cfg[key] = value
            elif key in _READONLY_TAGS:
                new_cfg[key] = value
            elif isinstance(new_data, dict):
                new_cfg[key] = new_data.get(key, value)
            elif key == ":value":
                # plain value instead of a dictionary with tags
                new_cfg[key] = new_data
            else:
                new_cfg[key] = value
        return new_cfg

    def _is_writable(self, value: dict[str, Any]) -> bool:
        return not bool(value.get(":ro", False))

    def add_reload_listener(self, callback: Callable[[Settings], None], call: bool = True) -> None:
        """
        Adds a subscriber to change notifications. All subscribers are notified on any changes.

        :param callback: Method of type callback(Settings)
        :param call: if True the callback is called after adding. (Default: True)
        """
        with self._mutex:
            if callback not in self._reload_callbacks:
                self._reload_callbacks.append(callback)
                if call:
                    callback(self)

    def _notify_reload_callbacks(self) -> None:
        with self._mutex:
            # Iterate over a copy: callbacks may add/remove listeners
            for callback in list(self._reload_callbacks):
                try:
                    callback(self)
                except Exception as exc:  # noqa: BLE001
                    Log.warn(f"Reload callback {callback} failed: {exc!r}")

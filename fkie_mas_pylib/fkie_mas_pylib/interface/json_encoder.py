import json
from collections.abc import Sized

from typing_extensions import override

from fkie_mas_pylib.logging.logging import Log


class SelfEncoder(json.JSONEncoder):
    """Encodes objects by their public attributes, skips None and empty containers."""

    @override
    def default(self, o: object) -> object:
        result: dict[str, object] = {}
        try:
            for key, value in vars(o).items():
                if key.startswith("_"):
                    continue
                if isinstance(value, Sized) and len(value) == 0:
                    continue
                if value is not None:
                    result[key] = value
        except Exception as err:  # noqa: BLE001
            Log.warn(f"[SelfEncoder] skipped {o}: {err}")
        return result


class SelfAllEncoder(json.JSONEncoder):
    """Encodes objects by all their public attributes."""

    @override
    def default(self, o: object) -> object:
        result: dict[str, object] = {}
        try:
            for key, value in vars(o).items():
                if not key.startswith("_"):
                    result[key] = value
        except Exception as err:  # noqa: BLE001
            Log.warn(f"[SelfAllEncoder] skipped {o}: {err}")
        return result


class JsonStrMixin:
    """Provides a JSON representation of the public instance attributes as __str__."""

    @override
    def __str__(self) -> str:
        return json.dumps(self, cls=SelfAllEncoder, ensure_ascii=False)


class CompactJsonStrMixin:
    """Provides a compact JSON representation (without None and empty containers) as __str__."""

    @override
    def __str__(self) -> str:
        return json.dumps(self, cls=SelfEncoder, ensure_ascii=False)

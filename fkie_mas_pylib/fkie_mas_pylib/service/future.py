from __future__ import annotations

import time
from collections.abc import Callable
from typing import Protocol

from rclpy.callback_groups import CallbackGroup, ReentrantCallbackGroup
from rclpy.client import SrvType, SrvTypeRequest
from rclpy.node import Node

from fkie_mas_pylib.logging.logging import Log

DEFAULT_FEATURE_GROUP = ReentrantCallbackGroup()


class FutureLike(Protocol):
    """Subset of rclpy.task.Future used here, valid for Humble (not generic) and Jazzy (generic)."""

    def done(self) -> bool: ...

    # the result type depends on the service, callers cast it to the expected response type
    def result(self) -> object: ...

    # the return value differs between ROS distributions, it is not used here
    def cancel(self) -> object: ...

    def add_done_callback(self, callback: Callable[..., None]) -> None: ...


class ClientLike(Protocol):
    """Subset of rclpy.client.Client used here, valid for Humble (not generic) and Jazzy (generic)."""

    # the return value differs between ROS distributions, it is not used here
    def destroy(self) -> object: ...


class WaitFuture:
    """Holds a pending service call together with its client."""

    def __init__(
        self,
        type: str,
        node_id: str,
        node_name: str,
        service_name: str,
        future: FutureLike,
        client: ClientLike,
    ) -> None:
        # the name "type" is kept for compatibility with existing callers
        self.type = type
        self.node_id = node_id
        self.node_name = node_name
        self.service_name = service_name
        self.future = future
        self.client = client
        self.finished = False
        future.add_done_callback(self.done_callback)

    def done_callback(self, future: FutureLike) -> None:
        """Mark this entry as finished when the service call is done."""
        self.finished = future.done()


def create_service_future(
    node: Node,
    *,
    wait_futures: list[WaitFuture],
    type: str,
    node_id: str,
    node_name: str,
    service_name: str,
    srv_type: SrvType,
    request: SrvTypeRequest,
    callback_group: CallbackGroup | None = None,
) -> bool:
    """
    Call the service asynchronously and append the future to wait_futures.

    :return: False if the service is not ready, True if the call was started.
    """
    # no annotation: the type is inferred (generic on Jazzy, not generic on Humble)
    client = node.create_client(
        srv_type,
        service_name,
        callback_group=callback_group if callback_group is not None else DEFAULT_FEATURE_GROUP,
    )
    if not client.service_is_ready():
        _ = client.destroy()
        return False
    try:
        ros_future = client.call_async(request)
    except Exception:
        # do not leak the client if the call could not be started
        _ = client.destroy()
        raise
    wait_futures.append(WaitFuture(type, node_id, node_name, service_name, ros_future, client))
    return True


def wait_until_futures_done(futures: list[WaitFuture], timeout: float = 5.0) -> None:
    """Wait until all futures are finished or the timeout is reached, then clean up."""
    # monotonic is not affected by changes of the system clock
    start_ts = time.monotonic()
    while not all(future.finished for future in futures) and time.monotonic() - start_ts < timeout:
        time.sleep(0.04)
    for future in futures:
        try:
            if not future.finished:
                _ = future.future.cancel()
            _ = future.client.destroy()
        except Exception as err:
            # one failing cleanup must not leave the remaining clients alive
            Log.debug(f"error while cleanup of service {future.service_name}: {err}")

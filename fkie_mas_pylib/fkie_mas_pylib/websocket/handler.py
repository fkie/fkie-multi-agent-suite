# ****************************************************************************
#
# Copyright (c) 2014-2024 Fraunhofer FKIE
# Author: Alexander Tiderko
# License: MIT
#
# ****************************************************************************

from __future__ import annotations

import json
import threading
import traceback
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from inspect import signature
from types import SimpleNamespace
from typing import Protocol, TypeAlias, cast

from websockets.exceptions import ConnectionClosed, ConnectionClosedError
from websockets.sync.server import ServerConnection

from fkie_mas_pylib.interface import SelfAllEncoder
from fkie_mas_pylib.logging.logging import Log
from fkie_mas_pylib.websocket.queue import Full, PQueue, QueueItem

RpcCallback: TypeAlias = Callable[..., object]


def _to_namespace(value: object) -> object:
    """Convert parsed json dicts recursively to SimpleNamespace objects."""
    if isinstance(value, dict):
        items = cast("dict[str, object]", value)
        return SimpleNamespace(**{key: _to_namespace(item) for key, item in items.items()})
    if isinstance(value, list):
        return [_to_namespace(item) for item in cast("list[object]", value)]
    return value


def _params_of(msg: dict[str, object]) -> list[object]:
    """Return the params of a message, or an empty list if they are missing or not a list."""
    params = msg.get("params", [])
    return cast("list[object]", params) if isinstance(params, list) else []


class RpcServer(Protocol):
    """Methods of the websocket server used by the handler."""

    def register_rpc(self, uri: str, handler: WebSocketHandler, /) -> None: ...

    def unregister_rpc(self, uri: str, handler: WebSocketHandler, /) -> None: ...

    def get_callback(self, uri: str, /) -> tuple[RpcCallback | WebSocketHandler | None, bool]:
        """Return the callback and True if it is a local method, False for a remote handler."""
        ...

    def publish(self, uri: str, message: object, /) -> bool:
        """Publish the message to all subscribers. Return True if it was delivered to all destinations."""
        ...


@dataclass
class RemoteCallInfo:
    origin_id: object
    handler: WebSocketHandler


class WebSocketHandler:
    def __init__(
        self,
        server: RpcServer,
        connection: ServerConnection,
        callback_on_sub: Callable[[str], None] | None,
    ):
        self._lock = threading.RLock()
        self.server = server
        self.connection = connection
        self._callback_on_sub = callback_on_sub
        # fallback address, the remote address may be unavailable already
        self.address = "unknown"
        try:
            remote = cast("tuple[object, ...] | None", self.connection.remote_address)
            if remote is not None and len(remote) >= 2:
                self.address = f"{remote[0]}:{remote[1]}"
        except Exception:
            Log.debug(f"could not determine remote address: {traceback.format_exc()}")
        Log.info(f"{self.address}: connected")
        self._executor = ThreadPoolExecutor(max_workers=8, thread_name_prefix=f"ws-{self.address}")
        self._shutdown = False
        self.queue = PQueue(100, f"queue[{self.address}]")
        self._subscriptions: set[str] = set()
        self._registrations: set[str] = set()
        self._remote_calls_id = 0
        self._remote_calls_map: dict[int, RemoteCallInfo] = {}
        self._send_thread = threading.Thread(target=self._send_handler, daemon=True)
        self._send_thread.start()

    def shutdown(self) -> None:
        """Stops the executor, closes the connection and wakes up the send thread."""
        self._shutdown = True
        self._executor.shutdown(wait=False)
        try:
            self.connection.close()
        except Exception as err:
            Log.debug(f"{self.address}: error while closing connection: {err}")
        self._wake_up_sender()

    def subscriptions(self) -> list[str]:
        # return a copy to avoid 'set changed size during iteration'
        with self._lock:
            return list(self._subscriptions)

    def has_subscription(self, uri: str) -> bool:
        """
        :return: True if this client subscribed the given uri.
        """
        with self._lock:
            return uri in self._subscriptions

    def _notify_subs_changed(self, uri: str) -> None:
        """
        Informs the server about a changed subscription. Called without holding
        the handler lock to avoid deadlocks with other handlers.
        """
        if self._callback_on_sub is None:
            return
        try:
            self._callback_on_sub(uri)
        except Exception as err:
            Log.warn(f"{self.address}: subscription callback for {uri} failed: {err}")

    # ------------------------------------------------------------------ #
    # queue helpers
    # ------------------------------------------------------------------ #

    def _enqueue(self, data: str, priority: int = 0) -> bool:
        """Puts a message into the send queue. Returns False if the queue is full."""
        try:
            self.queue.put(QueueItem(data, priority=priority))
        except Full as err:
            Log.warn(f"{self.address}: {err}, message dropped")
            return False
        return True

    def send_json(self, data: dict[str, object], priority: int = 0) -> bool:
        """Serializes the data and puts it into the send queue. Returns False if the queue is full."""
        return self._enqueue(json.dumps(data, cls=SelfAllEncoder), priority)

    def _wake_up_sender(self) -> None:
        """Puts an empty item into the queue to unblock the send thread."""
        try:
            self.queue.put(QueueItem("", priority=0))
        except Full:
            Log.debug(f"{self.address}: queue full, could not enqueue wake up item")

    # ------------------------------------------------------------------ #
    # receiving
    # ------------------------------------------------------------------ #

    def spin(self) -> None:
        """Receives messages until the connection is closed (blocking call)."""
        try:
            for message in self.connection:
                try:
                    self._handle_message(message)
                except Exception as error:
                    Log.warn(f"[{self.address}]: {error}: {traceback.format_exc()}")
        except ConnectionClosedError as close_error:
            Log.debug(f"{self.address}: {close_error}")
        except Exception:
            Log.warn(f"{self.address}: {traceback.format_exc()}")
        finally:
            self._shutdown = True
            self._executor.shutdown(wait=False)
            Log.info(f"{self.address}: client removed")
            # copy the registrations to unregister them without holding the lock
            with self._lock:
                registrations = list(self._registrations)
            for reg in registrations:
                try:
                    self.server.unregister_rpc(reg, self)
                except Exception as err:
                    Log.debug(f"{self.address}: error while unregister {reg}: {err}")
            # wake up the send thread waiting on the queue
            self._wake_up_sender()

    def _handle_message(self, message: str | bytes) -> None:
        """Parses one message and dispatches it."""
        data: object = json.loads(message)
        if not isinstance(data, dict):
            Log.warn(f"[{self.address}]: received message is not a json object: {message!r}")
            _ = self.send_json({"error": "malformed message, should be a json object"})
            return
        msg = cast("dict[str, object]", data)
        uri = msg.get("uri")
        if "uri" not in msg:
            self._handle_without_uri(msg, message)
        elif not isinstance(uri, str):
            Log.warn(f"[{self.address}]: received message with invalid uri {message!r}")
            reply: dict[str, object] = {"error": "malformed message, uri should be a string"}
            if "id" in msg:
                reply["id"] = msg["id"]
            _ = self.send_json(reply)
        elif "id" in msg:
            self._handle_rpc(uri, msg)
        elif "message" in msg:
            self.server.publish(uri, _to_namespace(msg["message"]))

    def _handle_without_uri(self, msg: dict[str, object], raw: str | bytes) -> None:
        """Forwards a response of a remote call to the origin or reports a malformed message."""
        msg_id = msg.get("id")
        rci: RemoteCallInfo | None = None
        if isinstance(msg_id, int):
            with self._lock:
                # remove the entry, the call is finished
                rci = self._remote_calls_map.pop(msg_id, None)
        reply: dict[str, object]
        if rci is not None:
            Log.info(f"forward response {rci.origin_id} to {rci.handler.address}")
            if "result" in msg:
                reply = {"id": rci.origin_id, "result": msg["result"]}
            elif "error" in msg:
                reply = {"id": rci.origin_id, "error": msg["error"]}
            else:
                # neither result nor error, report a protocol error
                reply = {"id": rci.origin_id, "error": "malformed response, neither result nor error"}
            _ = rci.handler.send_json(reply)
            return
        Log.warn(f"[{self.address}]: received malformed message (without uri) {raw!r}")
        reply = {"error": "malformed message, should contain uri"}
        if "id" in msg:
            reply["id"] = msg_id
        _ = self.send_json(reply)

    def _update_subscriptions(self, uris: list[str], subscribe: bool) -> list[str]:
        """Adds or removes subscriptions. Returns the uris that were changed."""
        changed: list[str] = []
        for uri in uris:
            if subscribe:
                Log.info(f"[{self.address}]: add subscription to '{uri}'")
            else:
                Log.info(f"[{self.address}]: remove subscription to '{uri}'")
            with self._lock:
                if subscribe:
                    self._subscriptions.add(uri)
                    changed.append(uri)
                elif uri in self._subscriptions:
                    self._subscriptions.discard(uri)
                    changed.append(uri)
        return changed

    def _handle_rpc(self, uri: str, msg: dict[str, object]) -> None:
        """Handles a message with uri and id: subscription management, registration or rpc call."""
        msg_id = msg["id"]
        params = _params_of(msg)
        if uri in ("sub", "unsub"):
            changed = self._update_subscriptions(
                [param for param in params if isinstance(param, str)], subscribe=(uri == "sub")
            )
            _ = self.send_json({"id": msg_id, "result": True})
            # notify outside of the lock
            for changed_uri in changed:
                self._notify_subs_changed(changed_uri)
        elif uri == "reg":
            # register a method
            for reg_uri in (param for param in params if isinstance(param, str)):
                self.server.register_rpc(reg_uri, self)
                with self._lock:
                    self._registrations.add(reg_uri)
            _ = self.send_json({"id": msg_id, "result": True})
        else:
            self._dispatch_call(uri, msg_id, msg, params)

    def _dispatch_call(self, uri: str, msg_id: object, msg: dict[str, object], params: list[object]) -> None:
        """Calls a local method or forwards the call to the registered remote client."""
        callback, local = self.server.get_callback(uri)
        if callback is None:
            Log.info(f"RPC-URI not found {uri}, params: {params}")
            _ = self.send_json({"id": msg_id, "error": f"no method for {uri} registered"})
        elif local:
            # call local method
            _ = self._executor.submit(
                self.handle_callback, msg_id, cast("RpcCallback", callback), [_to_namespace(p) for p in params]
            )
        else:
            # call rpc of a registered connected client
            Log.info(f"{self.address}: handle rpc for uri {uri}, params: {params}")
            cast("WebSocketHandler", callback).remote_call(msg, self)

    def handle_callback(self, msg_id: object, callback: RpcCallback, args: Sequence[object] | None = None) -> None:
        """Calls a local method and enqueues the reply."""
        Log.debug(f"{self.address}: handle callback {msg_id}: {args}")
        # avoid a mutable default argument
        call_args = list(args) if args is not None else []
        try:
            kwargs = {"requester": self.address} if "requester" in signature(callback).parameters else {}
            result = callback(*call_args, **kwargs)
            # a str result is expected to contain valid json already
            result_json = result if isinstance(result, str) else json.dumps(result, cls=SelfAllEncoder)
            reply = f'{{"id": {json.dumps(msg_id)}, "result": {result_json}}}'
        except Exception as err:
            Log.warn(f"{self.address}: callback {msg_id} failed: {traceback.format_exc()}")
            # use json.dumps to escape quotes and newlines in the error message
            reply = f'{{"id": {json.dumps(msg_id)}, "error": {json.dumps(str(err))}}}'
        _ = self._enqueue(reply)

    # ------------------------------------------------------------------ #
    # sending
    # ------------------------------------------------------------------ #

    def publish(self, uri: str, message: str) -> None:
        """Enqueues the message if this client subscribed the uri. The message must be valid json."""
        # check the subscription under the lock, but queue without it
        if not self.has_subscription(uri):
            return
        _ = self._enqueue(f'{{"uri": {json.dumps(uri)}, "message": {message}}}', priority=1)

    def remote_call(self, msg: dict[str, object], handler: WebSocketHandler) -> None:
        """Forwards a call of another client to this client, which registered the uri."""
        uri = msg.get("uri")
        origin_id = msg.get("id")
        new_id = -1
        with self._lock:
            registered = isinstance(uri, str) and uri in self._registrations
            if registered:
                new_id = self._remote_calls_id
                self._remote_calls_id += 1
                self._remote_calls_map[new_id] = RemoteCallInfo(origin_id, handler)
        if not registered:
            _ = handler.send_json({"id": origin_id, "error": f"no method for {uri} registered"})
            return
        Log.info(f"forward call {uri} to {self.address}, new id: {new_id}")
        if not self.send_json({**msg, "id": new_id}):
            with self._lock:
                _ = self._remote_calls_map.pop(new_id, None)
            _ = handler.send_json({"id": origin_id, "error": f"queue of {self.address} is full"})

    # blocking call
    def _send_handler(self) -> None:
        """Sends the queued messages until the handler is shut down."""
        try:
            while not self._shutdown:
                try:
                    item = self.queue.get()
                    if item is None or not item.data:
                        # empty item used as wake up signal on shutdown
                        continue
                    self.connection.send(item.data)
                except ConnectionClosed:
                    # includes ConnectionClosedOK, stop the loop to avoid a busy loop on a broken connection
                    self._shutdown = True
                except Exception:
                    Log.info(traceback.format_exc())
        finally:
            Log.debug(f"{self.address}: send handler stopped")

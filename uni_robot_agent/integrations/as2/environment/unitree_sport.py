"""Publish Unitree sport requests in order without reserving the writer for an ACK."""

from __future__ import annotations

from concurrent.futures import Future
from concurrent.futures import TimeoutError as FutureTimeout
from contextlib import ExitStack
import json
from threading import Event, Lock
from time import monotonic, monotonic_ns
from typing import TYPE_CHECKING, Any, Protocol

if TYPE_CHECKING:
    from unitree_sdk2py.idl.unitree_api.msg.dds_ import Response_


_WRITE_BUDGET_S = 0.005


class SportRPCError(RuntimeError):
    def __init__(self, message: str, *, reason: str, uncertain: bool) -> None:
        super().__init__(message)
        self.reason = reason
        self.uncertain = uncertain


class UnitreeSportClient(Protocol):
    def get_state(self, *, timeout_s: float) -> tuple[int, dict[str, Any]]: ...
    def move(self, vx: float, vy: float, yaw_rate: float, *, deadline: float, cancellation: Event) -> int: ...
    def stop_move(self, *, timeout_s: float) -> int: ...
    def close(self) -> None: ...


class UnitreeSportRPC:
    """Use the pinned SDK's sport IDs, DDS channels and request/response types."""

    def __init__(self) -> None:
        from cyclonedds.qos import Policy, Qos
        from cyclonedds.util import duration
        from unitree_sdk2py.as2.sport.sport_api import (
            ROBOT_SPORT_API_ID_GETSTATE, ROBOT_SPORT_API_ID_MOVE, ROBOT_SPORT_API_ID_STOPMOVE,
            ROBOT_SPORT_SERVICE_NAME,
        )
        from unitree_sdk2py.core.channel import ChannelFactory
        from unitree_sdk2py.core.channel_name import ChannelType, GetClientChannelName
        from unitree_sdk2py.idl.unitree_api.msg.dds_ import (
            Request_, RequestHeader_, RequestIdentity_, RequestLease_, RequestPolicy_, Response_,
        )

        def packet(request_id: int, api_id: int, body: dict[str, float]) -> Request_:
            header = RequestHeader_(RequestIdentity_(request_id, api_id), RequestLease_(0),
                                    RequestPolicy_(0, False))
            return Request_(header, json.dumps(body), [])

        self._packet = packet
        self._get_state_api = ROBOT_SPORT_API_ID_GETSTATE
        self._move_api = ROBOT_SPORT_API_ID_MOVE
        self._stop_api = ROBOT_SPORT_API_ID_STOPMOVE
        self._writer_lock = Lock()
        self._reply_lock = Lock()
        self._pending: dict[int, tuple[int, Future[tuple[Response_, float]]]] = {}
        self._closed = False
        factory = ChannelFactory()
        self._writer = factory.CreateChannel(GetClientChannelName(ROBOT_SPORT_SERVICE_NAME, ChannelType.SEND), Request_)
        self._reader = factory.CreateChannel(GetClientChannelName(ROBOT_SPORT_SERVICE_NAME, ChannelType.RECV), Response_)
        with ExitStack() as cleanup:
            # Initialize the response reader before the writer so CycloneDDS
            # matches both endpoints during SetWriter's startup discovery window.
            cleanup.callback(self._reader.CloseReader)
            self._reader.SetReader(handler=self._receive)
            cleanup.callback(self._writer.CloseWriter)
            self._writer.SetWriter(Qos(Policy.Reliability.Reliable(max_blocking_time=duration(seconds=_WRITE_BUDGET_S))))
            cleanup.pop_all()

    def _receive(self, response: Response_) -> None:
        received_at = monotonic()
        identity = response.header.identity
        with self._reply_lock:
            request = self._pending.get(identity.id)
            if request is not None and identity.api_id == request[0] and not request[1].done():
                request[1].set_result((response, received_at))

    def _request(self, api_id: int, body: dict[str, float], *, deadline: float,
                 cancellation: Event | None = None) -> tuple[int, str]:
        request_id = monotonic_ns()
        packet = self._packet(request_id, api_id, body)
        pending: Future[tuple[Response_, float]] = Future()
        try:
            with self._writer_lock:
                if self._closed:
                    raise SportRPCError("AS2 sport channel is closed", reason="closed", uncertain=False)
                if cancellation is not None and cancellation.is_set():
                    raise SportRPCError("AS2 motion was cancelled before publication", reason="cancelled", uncertain=False)
                if deadline - monotonic() <= _WRITE_BUDGET_S:
                    raise SportRPCError("AS2 sport request ran out of time before publication", reason="deadline", uncertain=False)
                with self._reply_lock:
                    self._pending[request_id] = (api_id, pending)
                # Use the same DDS writer for Move and StopMove. A stop can publish
                # while an earlier Move waits for its response, with no late send
                # from that response wait. Do not wait for DDS discovery here.
                if not self._writer.Write(packet):
                    raise SportRPCError("AS2 sport request publication failed", reason="write_failed", uncertain=True)
            try:
                response, received_at = pending.result(timeout=max(0.0, deadline - monotonic()))
            except FutureTimeout as error:
                raise SportRPCError("AS2 sport response deadline expired", reason="rpc_timeout", uncertain=True) from error
            if received_at > deadline:
                raise SportRPCError("AS2 sport response arrived after its deadline", reason="rpc_timeout", uncertain=True)
            return int(response.header.status.code), response.data
        finally:
            with self._reply_lock:
                self._pending.pop(request_id, None)

    def get_state(self, *, timeout_s: float) -> tuple[int, dict[str, Any]]:
        code, data = self._request(self._get_state_api, {}, deadline=monotonic() + timeout_s)
        return code, json.loads(data) if code == 0 and data else {}

    def move(self, vx: float, vy: float, yaw_rate: float, *, deadline: float, cancellation: Event) -> int:
        code, _ = self._request(self._move_api, {"x": vx, "y": vy, "z": yaw_rate},
                                deadline=deadline, cancellation=cancellation)
        return code

    def stop_move(self, *, timeout_s: float) -> int:
        code, _ = self._request(self._stop_api, {}, deadline=monotonic() + timeout_s)
        return code

    def close(self) -> None:
        with self._writer_lock:
            if self._closed:
                return
            self._closed = True
        with ExitStack() as cleanup:
            cleanup.callback(self._writer.CloseWriter)
            cleanup.callback(self._reader.CloseReader)

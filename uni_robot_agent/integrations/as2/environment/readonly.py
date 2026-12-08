"""Read-only native measurements for an AS2 device episode."""

from contextlib import ExitStack
from dataclasses import dataclass
from math import isfinite
from threading import Lock
from time import monotonic, time
from typing import Any, Protocol

import numpy as np

from uni_robot_agent.services.environment.contracts import CameraDescription, RequestRejected
from uni_robot_agent.services.environment.device_contracts import DeviceDescription, DeviceEnvironmentDescription, DeviceState
from uni_robot_agent.services.environment.service import ServiceError
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from .adapter import BASE, FINISH_STATUSES
from .odometry import ObservationUnavailable, OdometryConvention, SportStateSubscriber, TOPIC


@dataclass(frozen=True)
class RGBSample:
    rgb: np.ndarray
    captured_at_unix: float
    received_at_unix: float


class RGBSource(Protocol):
    """Supply RGB8 with acquisition and first host receipt on the host Unix timebase.

    The source owns its decoder and must enforce the read deadline. Map a
    synchronized device clock to Unix time before constructing a sample.
    """

    name: str
    provenance: str

    def read(self, *, timeout_s: float) -> RGBSample: ...
    def close(self) -> None: ...


class ReadOnlyAS2Adapter:
    """An observation adapter with no control driver or control methods."""

    def __init__(self, odometry: SportStateSubscriber, convention: OdometryConvention, *, episode_id: str,
                 timeout_s: float, max_odom_age_s: float, max_rgb_age_s: float, camera: RGBSource | None = None):
        self.odometry, self.convention, self.camera = odometry, convention, camera
        self.episode_id = episode_id
        self.timeout_s, self.max_odom_age_s, self.max_rgb_age_s = timeout_s, max_odom_age_s, max_rgb_age_s
        self._lock = Lock()
        self._state_lock = Lock()
        self._last_state: DeviceState | None = None
        self._closed = False
        cameras, sources = [], {}
        if camera is not None:
            if not camera.name.strip() or not camera.provenance.strip():
                raise ValueError("The configured AS2 RGB source needs a camera name and provenance")
            cameras.append(CameraDescription(name=camera.name, has_depth=False, has_calibration=False))
            sources[camera.name] = camera.provenance
        self.description = DeviceEnvironmentDescription(
            world_frame="odom", devices=[DeviceDescription(name=BASE, kind="base")], cameras=cameras,
            metadata={"physical_hardware": True, "read_only": True, "finish_statuses": list(FINISH_STATUSES),
                      "odometry_topic": TOPIC, "odometry_convention": convention.model_dump(mode="json"),
                      "rgb_sources": sources},
        )

    def read_state(self) -> DeviceState:
        with self._state_lock:
            if self._last_state is not None and self._last_state.ended:
                return self._last_state.model_copy(deep=True)
            try:
                sample = self.odometry.read(timeout_s=self.timeout_s, max_age_s=self.max_odom_age_s)
                pose = self.convention.planar_state(sample)
            except ObservationUnavailable as error:
                raise ServiceError("odometry_unavailable", str(error), status=503) from error
            self._last_state = DeviceState(
                devices={BASE: pose}, state_version=sample.sequence, completed_commands=0,
                measured_at=sample.received_at, metadata={"odometry": {
                    "source_stamp": {"sec": sample.stamp_sec, "nanosec": sample.stamp_nanosec},
                    "stamp_clock": self.convention.stamp_clock, "received_at_unix": sample.received_at,
                    "imu_rpy_raw": sample.rpy,
                }},
            )
            return self._last_state.model_copy(deep=True)

    def _read_rgb(self, camera: RGBSource) -> RGBSample:
        deadline = monotonic() + self.timeout_s
        try:
            sample = camera.read(timeout_s=self.timeout_s)
        except TimeoutError as error:
            raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} timed out", status=503) from error
        except Exception as error:
            raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} failed: {error}", status=503) from error
        if monotonic() > deadline:
            raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} exceeded its read deadline", status=503)
        if not isinstance(sample, RGBSample) or not isinstance(sample.rgb, np.ndarray) or (
            sample.rgb.dtype != np.uint8 or sample.rgb.ndim != 3 or sample.rgb.shape[2] != 3 or not sample.rgb.size
        ):
            raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} did not return a nonempty RGB8 frame",
                               status=503)
        return sample

    def capture(self, cameras: list[str] | None = None, *, high_resolution: bool = False) -> CapturedObservation:
        with self._lock:
            if self._closed:
                raise RequestRejected("The AS2 episode is closed")
            available = [camera.name for camera in self.description.cameras]
            if cameras is not None and (not available or cameras != available):
                raise RequestRejected(f"Requested camera is unavailable; configured cameras: {available}")
            # Establish odometry at startup before touching an optional image source.
            state = self.read_state()
            if state.ended:
                raise RequestRejected("The AS2 episode has ended")
            captured_at = state.measured_at
            frames = {}
            if self.camera is not None:
                sample = self._read_rgb(self.camera)
                state = self.read_state()
                captured_at, received_at = sample.captured_at_unix, sample.received_at_unix
                now = time()
                if not (isinstance(captured_at, (int, float)) and isinstance(received_at, (int, float)) and
                        isfinite(captured_at) and isfinite(received_at) and 0 < captured_at <= received_at <= now):
                    raise ServiceError("rgb_unavailable", "RGB timestamps are invalid or use an incompatible clock",
                                       status=503)
                if now - captured_at > self.max_rgb_age_s:
                    raise ServiceError("rgb_unavailable", "RGB frame is stale by acquisition time", status=503)
                frames[self.camera.name] = CameraFrame(rgb=sample.rgb, calibration={
                    "status": "unavailable", "source": self.camera.provenance,
                    "rgb_timestamp_unix": captured_at, "received_at_unix": received_at,
                }).freeze()
            return CapturedObservation(self.episode_id, state.state_version, captured_at,
                                       state.model_dump(mode="json"), frames)

    def finish(self, reason: str, status: str | None = None) -> dict[str, Any]:
        if status is not None and status not in FINISH_STATUSES:
            raise RequestRejected("Unsupported AS2 finish status")
        with self._lock, self._state_lock:
            if self._last_state is not None:
                self._last_state = self._last_state.model_copy(update={"ended": True})
        return {"reason": reason, "status": status, "task_success": None,
                "total_steps": 0, "native_steps": 0, "completed_commands": 0}

    def close(self) -> None:
        with self._lock:
            if self._closed:
                return
            self._closed = True
            with ExitStack() as cleanup:
                if self.camera is not None:
                    cleanup.callback(self.camera.close)
                cleanup.callback(self.odometry.close)

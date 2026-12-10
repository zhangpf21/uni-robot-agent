"""Read-only native measurements for an AS2 device episode."""

from contextlib import ExitStack
from threading import Lock
from typing import Any

from uni_robot_agent.services.environment.contracts import RequestRejected
from uni_robot_agent.services.environment.device_contracts import DeviceDescription, DeviceEnvironmentDescription, DeviceState
from uni_robot_agent.services.environment.service import ServiceError
from uni_robot_agent.services.environment.snapshots import CapturedObservation

from .adapter import BASE, FINISH_STATUSES
from .camera import RGBSample as RGBSample
from .camera import RGBSource as RGBSource
from .camera import read_rgb_sample, validate_rgb_frame, validate_rgb_source
from .odometry import ObservationUnavailable, OdometryConvention, SportStateSubscriber, TOPIC, odometry_metadata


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
            description, source_map = validate_rgb_source(camera)
            cameras.append(description)
            sources.update(source_map)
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
            timing = odometry_metadata(sample, self.convention)
            self._last_state = DeviceState(
                devices={BASE: pose}, state_version=sample.sequence, completed_commands=0,
                measured_at=sample.received_at, metadata={"odometry": timing},
            )
            return self._last_state.model_copy(deep=True)

    def _read_rgb(self, camera: RGBSource) -> RGBSample:
        return read_rgb_sample(camera, timeout_s=self.timeout_s)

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
                frame, exposure_at = validate_rgb_frame(self.camera, sample, max_rgb_age_s=self.max_rgb_age_s)
                captured_at = state.measured_at if exposure_at is None else exposure_at
                frames[self.camera.name] = frame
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

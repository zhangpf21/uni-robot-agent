"""Unitree SDK2 motion driver and VideoClient RGB source for physical AS2."""

from __future__ import annotations

from contextlib import ExitStack, suppress
from io import BytesIO
from math import hypot, isfinite
from threading import Event, Lock
from time import monotonic, sleep, time
from typing import Any, Protocol

import numpy as np
from PIL import Image

from uni_robot_agent.services.environment.contracts import RequestRejected

from .driver import BaseMeasurement, MeasuredBaseSnapshot, OdometryCutoff
from .odometry import ObservationUnavailable, OdometryConvention, SportState, SportStateSubscriber, odometry_metadata
from .unitree_sport import SportRPCError, UnitreeSportClient, UnitreeSportRPC

DEFAULT_ALLOWED_FSM_IDS: tuple[int, ...] = (3,)
DEFAULT_STOP_LINEAR_THRESHOLD_M_S = 0.035
DEFAULT_STOP_YAW_THRESHOLD_RAD_S = 0.08
DEFAULT_STOP_TIMEOUT_S = 2.0
DEFAULT_STOP_POLL_INTERVAL_S = 0.05
DEFAULT_STOP_RPC_ATTEMPTS = 3
DEFAULT_RPC_TIMEOUT_S = 1.0
STOP_STATIONARY_SAMPLES = 2


class UnitreeVideoClient(Protocol):
    """Minimal Unitree SDK2 VideoClient surface used for JPEG RGB snapshots."""

    def GetImageSample(self) -> tuple[int, bytes | bytearray | list[int] | None]: ...


class UnitreeAS2MotionError(RuntimeError):
    """Raised when a physical AS2 motion RPC fails or telemetry drops mid-motion."""

    def __init__(self, message: str, *, code: int | None = None, uncertain: bool = True,
                 details: dict[str, Any] | None = None) -> None:
        super().__init__(message)
        self.code = code
        self.uncertain = uncertain
        self.details = dict(details or {})


def _parse_fsm_id(raw: Any) -> int:
    if isinstance(raw, bool):
        raise ValueError(f"invalid fsm_id {raw!r}")
    if isinstance(raw, int):
        return raw
    if isinstance(raw, str) and raw.strip():
        return int(raw.strip())
    raise ValueError(f"invalid fsm_id {raw!r}")


def _odometry_metadata(sample: SportState, convention: OdometryConvention) -> dict[str, Any]:
    return {"odometry": odometry_metadata(sample, convention)}


def _create_video_client(rpc_timeout_s: float) -> UnitreeVideoClient:
    from unitree_sdk2py.go2.video.video_client import VideoClient

    client = VideoClient()
    client.SetTimeout(rpc_timeout_s)
    client.Init()
    return client


class UnitreeVideoSource:
    """Front camera RGBSource backed by Unitree SDK2 VideoClient.GetImageSample().

    The JPEG RPC reports neither exposure time nor whether the image is cached.
    Record the host receipt only. The pinned SDK has no public client close,
    so close() prevents any further reads through this source.
    """

    def __init__(
        self,
        *,
        rpc_timeout_s: float = 2.0,
        name: str = "front",
        provenance: str = "unitree_video_client:jpeg_rpc",
        client: UnitreeVideoClient | None = None,
    ) -> None:
        if not isfinite(rpc_timeout_s) or rpc_timeout_s <= 0:
            raise ValueError("VideoClient rpc_timeout_s must be finite and positive")
        self.name = name
        self.provenance = provenance
        self._rpc_timeout_s = rpc_timeout_s
        self._client = _create_video_client(rpc_timeout_s) if client is None else client
        self._lock = Lock()
        self._closed = False

    def read(self, *, timeout_s: float):
        from .camera import RGBSample

        if not isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("RGB read timeout_s must be finite and positive")
        with self._lock:
            if self._closed:
                raise RuntimeError("Unitree VideoClient source is closed")
            deadline = monotonic() + timeout_s
            code, data = self._client.GetImageSample()
            received_at = time()
            if monotonic() > deadline:
                raise TimeoutError("Unitree VideoClient GetImageSample exceeded read deadline")
            if code != 0 or not data:
                raise RuntimeError(f"Unitree VideoClient GetImageSample failed with code {code}")
            raw_bytes = bytes(data)
            try:
                with Image.open(BytesIO(raw_bytes)) as image:
                    rgb = np.asarray(image.convert("RGB"), dtype=np.uint8)
            except Exception as error:
                raise RuntimeError(f"Failed to decode Unitree JPEG frame: {error}") from error
            return RGBSample(rgb=rgb, captured_at_unix=None, received_at_unix=received_at)

    def close(self) -> None:
        with self._lock:
            self._closed = True


class UnitreeAS2Driver:
    """Physical AS2 motion driver using Unitree sport RPCs and DDS odometry.

    Preflight checks verify GetState reports an operator-prepared
    walkable FSM (default: FSM 3 / NORMAL_WALK). This driver never sends
    BalanceStand(), StandUp(), StandDown(), or Damp() automatically.
    """

    supports_velocity_leases = False

    def __init__(
        self,
        odometry: SportStateSubscriber,
        convention: OdometryConvention,
        *,
        sport_client: UnitreeSportClient | None = None,
        sensor_timeout_s: float = 2.0,
        max_odom_age_s: float = 1.0,
        rpc_timeout_s: float = DEFAULT_RPC_TIMEOUT_S,
        stop_timeout_s: float = DEFAULT_STOP_TIMEOUT_S,
        stop_linear_threshold_m_s: float = DEFAULT_STOP_LINEAR_THRESHOLD_M_S,
        stop_yaw_threshold_rad_s: float = DEFAULT_STOP_YAW_THRESHOLD_RAD_S,
        stop_poll_interval_s: float = DEFAULT_STOP_POLL_INTERVAL_S,
        stop_rpc_attempts: int = DEFAULT_STOP_RPC_ATTEMPTS,
        allowed_fsm_ids: tuple[int, ...] = DEFAULT_ALLOWED_FSM_IDS,
    ) -> None:
        if not allowed_fsm_ids:
            raise ValueError("allowed_fsm_ids must contain at least one walkable AS2 FSM ID")
        for label, value in (
            ("sensor_timeout_s", sensor_timeout_s),
            ("max_odom_age_s", max_odom_age_s),
            ("rpc_timeout_s", rpc_timeout_s),
            ("stop_timeout_s", stop_timeout_s),
            ("stop_linear_threshold_m_s", stop_linear_threshold_m_s),
            ("stop_yaw_threshold_rad_s", stop_yaw_threshold_rad_s),
            ("stop_poll_interval_s", stop_poll_interval_s),
        ):
            if not isfinite(value) or value <= 0:
                raise ValueError(f"{label} must be finite and positive")
        if stop_rpc_attempts < 1:
            raise ValueError("stop_rpc_attempts must be at least 1")
        self.odometry = odometry
        self.convention = convention
        self.sensor_timeout_s = sensor_timeout_s
        self.max_odom_age_s = max_odom_age_s
        self.rpc_timeout_s = rpc_timeout_s
        self.stop_timeout_s = stop_timeout_s
        self.stop_linear_threshold_m_s = stop_linear_threshold_m_s
        self.stop_yaw_threshold_rad_s = stop_yaw_threshold_rad_s
        self.stop_poll_interval_s = stop_poll_interval_s
        self.stop_rpc_attempts = stop_rpc_attempts
        self.allowed_fsm_ids = tuple(dict.fromkeys(allowed_fsm_ids))
        self._sport = UnitreeSportRPC() if sport_client is None else sport_client
        self._stop_lock = Lock()
        self._closed = False
        self._motion_attempted = False
        self._last_fsm: dict[str, Any] = {}
        self._last_stop_diagnostics: dict[str, Any] = {}

    @property
    def last_stop_diagnostics(self) -> dict[str, Any]:
        return dict(self._last_stop_diagnostics)

    def _is_stationary(self, vx: float, vy: float, yaw_rate: float) -> bool:
        return (
            hypot(vx, vy) < self.stop_linear_threshold_m_s
            and abs(yaw_rate) < self.stop_yaw_threshold_rad_s
        )

    def measured_snapshot(
        self, *, timeout_s: float | None = None, after: OdometryCutoff | None = None,
    ) -> MeasuredBaseSnapshot:
        sample = self.odometry.read(
            timeout_s=self.sensor_timeout_s if timeout_s is None else timeout_s,
            max_age_s=self.max_odom_age_s,
        )
        if after is not None and not self._observed_after(sample, after):
            raise ObservationUnavailable("AS2 odometry predates the requested measurement interval")
        metadata = _odometry_metadata(sample, self.convention)
        if self._last_fsm:
            metadata["sport_state"] = dict(self._last_fsm)
        return MeasuredBaseSnapshot(measurement=self._measurement(sample), received_at=sample.received_at,
                                    metadata=metadata)

    def _observed_after(self, sample: SportState, cutoff: OdometryCutoff) -> bool:
        source_at = sample.stamp_sec + sample.stamp_nanosec / 1e9
        return sample.received_monotonic > cutoff.monotonic_at and (
            self.convention.stamp_clock != "unix" or source_at > cutoff.unix_at
        )

    def _measurement(self, sample: SportState) -> BaseMeasurement:
        if self.convention.stamp_clock == "dds_writer":
            if sample.dds_writer_timestamp_ns is None:
                raise ObservationUnavailable("AS2 dds_writer odometry requires DDS writer timestamps")
        elif sample.dds_writer_timestamp_ns is not None or sample.stamp == (0, 0):
            raise ObservationUnavailable("AS2 physical motion requires payload-stamped odometry")
        pose = self.convention.planar_state(sample)
        return BaseMeasurement(
            x=pose["x"],
            y=pose["y"],
            yaw=pose["yaw"],
            vx=pose["vx"],
            vy=pose["vy"],
            yaw_rate=pose["yaw_rate"],
            stopped=self._is_stationary(pose["vx"], pose["vy"], pose["yaw_rate"]),
        )

    def measured_state(self) -> BaseMeasurement:
        return self.measured_snapshot().measurement

    def preflight_motion(self) -> dict[str, Any]:
        """Confirm fresh odometry and an operator-prepared walkable FSM before moving."""
        if self._closed:
            raise RequestRejected("The AS2 hardware driver is closed")
        try:
            self.measured_snapshot()
        except ObservationUnavailable as error:
            raise RequestRejected(f"AS2 odometry preflight failed: {error}") from error
        try:
            code, state_map = self._sport.get_state(timeout_s=self.rpc_timeout_s)
        except Exception as error:
            raise RequestRejected(f"AS2 SportClient.GetState failed: {error}") from error
        if code != 0:
            raise RequestRejected(f"AS2 SportClient.GetState returned error code {code}")
        if "fsm_id" not in state_map:
            raise RequestRejected("AS2 SportClient.GetState did not report fsm_id")
        try:
            fsm_id = _parse_fsm_id(state_map["fsm_id"])
        except ValueError as error:
            raise RequestRejected(f"AS2 SportClient.GetState reported invalid fsm_id: {error}") from error
        fsm_name = str(state_map.get("fsm_name", ""))
        snapshot = {
            "fsm_id": fsm_id,
            "fsm_name": fsm_name,
            **{key: state_map[key] for key in ("speed_level", "auto_recovery_switch", "process_state")
               if key in state_map},
        }
        self._last_fsm = snapshot
        if fsm_id not in self.allowed_fsm_ids:
            allowed = ", ".join(str(item) for item in self.allowed_fsm_ids)
            raise RequestRejected(
                f"AS2 is in FSM {fsm_id} ({fsm_name or 'unknown'}); put the robot in an allowed walkable FSM "
                f"({allowed}) before sending motion commands"
            )
        return snapshot

    def move_velocity(self, vx: float, vy: float, yaw_rate: float, *, deadline: float, cancellation: Event) -> None:
        if self._closed:
            raise UnitreeAS2MotionError("AS2 hardware driver is closed", uncertain=False)
        try:
            self.measured_snapshot(timeout_s=min(self.sensor_timeout_s, max(0.0, deadline - monotonic())))
        except ObservationUnavailable as error:
            raise UnitreeAS2MotionError(
                f"AS2 odometry became unavailable before Move(): {error}",
                uncertain=False,
                details={"reason": "odometry_unavailable"},
            ) from error
        try:
            self._motion_attempted = True
            code = self._sport.move(vx, vy, yaw_rate, deadline=min(deadline, monotonic() + self.rpc_timeout_s),
                                    cancellation=cancellation)
        except SportRPCError as error:
            raise UnitreeAS2MotionError(str(error), uncertain=error.uncertain,
                                       details={"reason": error.reason}) from error
        except Exception as error:
            raise UnitreeAS2MotionError(
                f"AS2 SportClient.Move raised {type(error).__name__}: {error}",
                uncertain=True,
                details={"exception": type(error).__name__},
            ) from error
        if code != 0:
            raise UnitreeAS2MotionError(
                f"AS2 SportClient.Move returned non-zero code {code}",
                code=code,
                uncertain=True,
                details={"sport_move_code": code},
            )

    def stop(self) -> bool:
        with self._stop_lock:
            return self._stop_and_confirm()

    def _stop_and_confirm(self) -> bool:
        rpc_codes: list[int | str] = []
        for attempt in range(self.stop_rpc_attempts):
            try:
                code = self._sport.stop_move(timeout_s=self.rpc_timeout_s)
            except Exception as error:
                rpc_codes.append(f"{type(error).__name__}: {error}")
            else:
                rpc_codes.append(code)
                if code == 0:
                    acknowledged_at = OdometryCutoff(monotonic_at=monotonic(), unix_at=time())
                    return self._confirm_stop(acknowledged_at, rpc_codes)
            if attempt + 1 < self.stop_rpc_attempts:
                sleep(self.stop_poll_interval_s)

        self._last_stop_diagnostics = {
            "stop_move_rpc_ok": False, "stop_move_codes": rpc_codes, "odometry_stationary": False,
        }
        return False

    def _confirm_stop(self, acknowledged_at: OdometryCutoff, rpc_codes: list[int | str]) -> bool:
        deadline = acknowledged_at.monotonic_at + self.stop_timeout_s
        last_measurement: BaseMeasurement | None = None
        last_odom_error: str | None = "No odometry sample after the stop acknowledgement"
        last_sequence = 0
        stationary_samples = 0
        while (remaining := deadline - monotonic()) > 0:
            try:
                sample = self.odometry.read(timeout_s=min(self.stop_poll_interval_s, remaining),
                                            max_age_s=self.max_odom_age_s)
                if (sample.sequence > last_sequence and sample.received_monotonic <= deadline
                        and self._observed_after(sample, acknowledged_at)):
                    last_measurement = self._measurement(sample)
                    last_odom_error = None
                    last_sequence = sample.sequence
                    stationary_samples = stationary_samples + 1 if last_measurement.stopped else 0
                    if stationary_samples >= STOP_STATIONARY_SAMPLES:
                        break
            except ObservationUnavailable as error:
                last_odom_error = str(error)
                stationary_samples = 0
            sleep(min(self.stop_poll_interval_s, max(0.0, deadline - monotonic())))

        confirmed = stationary_samples >= STOP_STATIONARY_SAMPLES
        self._last_stop_diagnostics = {
            "stop_move_rpc_ok": True,
            "stop_move_codes": rpc_codes,
            "odometry_stationary": confirmed,
            "stationary_samples_after_stop": stationary_samples,
            "odometry_error": last_odom_error,
            **({} if last_measurement is None else {
                "final_vx": last_measurement.vx,
                "final_vy": last_measurement.vy,
                "final_yaw_rate": last_measurement.yaw_rate,
            }),
        }
        return confirmed

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        with self._stop_lock, ExitStack() as cleanup:
            cleanup.callback(self.odometry.close)
            cleanup.callback(self._sport.close)
            if self._motion_attempted:
                with suppress(Exception):
                    self._sport.stop_move(timeout_s=self.rpc_timeout_s)

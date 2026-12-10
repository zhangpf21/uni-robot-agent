"""Validate and execute bounded AS2 device commands behind the shared service."""

from contextlib import ExitStack, suppress
from dataclasses import asdict, dataclass
from math import ceil, isfinite
from threading import Condition, Event, RLock, Thread
from time import monotonic, time
from typing import Any, cast

from uni_robot_agent.services.environment.contracts import CameraDescription, RequestRejected
from uni_robot_agent.services.environment.device_contracts import (
    BASE_VELOCITY_LEASE,
    BaseVelocityLease,
    CoordinatedControlStep,
    DeviceCommand,
    DeviceDescription,
    DeviceEnvironmentDescription,
    DeviceOperation,
    DeviceState,
)
from uni_robot_agent.services.environment.service import ServiceError
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from .camera import RGBSource, read_rgb_sample, validate_rgb_frame, validate_rgb_source
from .driver import (
    AS2RobotDriver, BaseMeasurement, OdometryCutoff, PhysicalAS2Driver, SimulatedAS2Driver, SimulatedFrame,
    SynchronizedSimulatedCamera,
)
from .odometry import ObservationUnavailable

BASE = "base"
FRONT = "front"
MIN_VX = -0.3
MAX_VX = 0.5
MAX_VY = 0.3
MAX_YAW_RATE = 0.6
MAX_DURATION_S = 2.0
CONTROL_DT_S = 0.05
MAX_LEASE_S = 15.0
FINISH_STATUSES = ("success", "failure", "give_up")
POSE_FIELDS = ("x", "y", "yaw")
ODOMETRY_FIELDS = (*POSE_FIELDS, "vx", "vy", "yaw_rate", "stopped")


@dataclass(frozen=True)
class BaseMotionLimits:
    """Bounded body-frame velocity and segment-duration limits for AS2 control."""

    min_vx: float = MIN_VX
    max_vx: float = MAX_VX
    max_vy: float = MAX_VY
    max_yaw_rate: float = MAX_YAW_RATE
    max_duration_s: float = MAX_DURATION_S
    control_dt_s: float = CONTROL_DT_S

    def __post_init__(self) -> None:
        values = (self.min_vx, self.max_vx, self.max_vy, self.max_yaw_rate, self.max_duration_s, self.control_dt_s)
        if not all(map(isfinite, values)):
            raise ValueError("AS2 motion limits must be finite")
        if self.min_vx > 0 or self.max_vx <= 0 or self.min_vx > self.max_vx:
            raise ValueError("AS2 linear x limits must satisfy min_vx <= 0 < max_vx")
        if self.max_vy <= 0 or self.max_yaw_rate <= 0 or self.max_duration_s <= 0 or self.control_dt_s <= 0:
            raise ValueError("AS2 lateral, yaw, duration and control_dt limits must be positive")
        if self.control_dt_s > self.max_duration_s:
            raise ValueError("AS2 control_dt_s must not exceed max_duration_s")


SIMULATION_LIMITS = BaseMotionLimits()
PHYSICAL_DEFAULT_LIMITS = BaseMotionLimits(
    min_vx=-0.20,
    max_vx=0.30,
    max_vy=0.20,
    max_yaw_rate=0.50,
    max_duration_s=1.5,
    control_dt_s=CONTROL_DT_S,
)


def _pose(measurement: BaseMeasurement) -> dict[str, float]:
    return {"x": measurement.x, "y": measurement.y, "yaw": measurement.yaw}


@dataclass(frozen=True)
class _VelocityLease:
    forward_m_s: float
    yaw_rate_rad_s: float
    turn_until: float
    expires_at: float


class AS2Adapter:
    """Own AS2 limits and receipt data while the driver owns measured odometry."""

    def __init__(
        self,
        driver: AS2RobotDriver,
        *,
        episode_id: str,
        physical_hardware: bool = False,
        continuous_motion: bool = False,
        limits: BaseMotionLimits | None = None,
        camera: "RGBSource | None" = None,
        camera_timeout_s: float = 2.0,
        max_rgb_age_s: float = 1.0,
        description_metadata: dict[str, Any] | None = None,
    ) -> None:
        if continuous_motion and (physical_hardware or not getattr(driver, "supports_velocity_leases", False)):
            raise ValueError("AS2 velocity leases require a supported simulation driver")
        if physical_hardware and not isinstance(driver, PhysicalAS2Driver):
            raise ValueError("Physical AS2 control requires a driver with bounded velocity and independent stop")
        if not isfinite(camera_timeout_s) or camera_timeout_s <= 0:
            raise ValueError("camera_timeout_s must be finite and positive")
        if not isfinite(max_rgb_age_s) or max_rgb_age_s <= 0:
            raise ValueError("max_rgb_age_s must be finite and positive")
        self.driver = driver
        self._hardware = cast(PhysicalAS2Driver, driver) if physical_hardware else None
        self.episode_id = episode_id
        self.physical_hardware = physical_hardware
        self.limits = limits or (PHYSICAL_DEFAULT_LIMITS if physical_hardware else SIMULATION_LIMITS)
        self._camera = camera
        self._camera_timeout_s = camera_timeout_s
        self._max_rgb_age_s = max_rgb_age_s
        capabilities = ["body_velocity", "hold"]
        lease_limits = {"max_velocity_lease_s": MAX_LEASE_S} if continuous_motion else {}
        if continuous_motion:
            capabilities.append(BASE_VELOCITY_LEASE)
        cameras: list[CameraDescription] = []
        rgb_sources: dict[str, str] = {}
        if camera is not None:
            cam_desc, source_map = validate_rgb_source(camera)
            cameras.append(cam_desc)
            rgb_sources.update(source_map)
        elif hasattr(driver, "capture_rgb"):
            cameras.append(CameraDescription(name=FRONT, has_depth=False, has_calibration=False))
        extra_metadata = dict(description_metadata or {})
        if physical_hardware:
            extra_metadata.setdefault("rgb_sources", rgb_sources)
        self.description = DeviceEnvironmentDescription(
            world_frame="odom",
            devices=[DeviceDescription(
                name=BASE, kind="base", control_frame="body", capabilities=capabilities,
                metadata={
                    "max_linear_x_m_s": self.limits.max_vx,
                    "min_linear_x_m_s": self.limits.min_vx,
                    "max_linear_y_m_s": self.limits.max_vy,
                    "max_yaw_rad_s": self.limits.max_yaw_rate,
                    "max_segment_duration_s": self.limits.max_duration_s,
                    "control_dt_s": self.limits.control_dt_s,
                    **lease_limits,
                },
            )],
            cameras=cameras,
            metadata={
                "finish_statuses": list(FINISH_STATUSES),
                "physical_hardware": physical_hardware,
                **({"simulator": driver.simulator} if hasattr(driver, "simulator") else {}),
                **extra_metadata,
            },
        )
        # Serialize simulation calls and protect episode bookkeeping.
        self._lock = RLock()
        self._state_version = self._steps = self._completed_commands = 0
        self._closed = False
        self._motion_fault: str | None = None
        self._last_state: DeviceState | None = None
        self._terminal_state: DeviceState | None = None
        self._outcome: dict[str, Any] | None = None
        self._lease_condition = Condition(self._lock)
        self._lease: _VelocityLease | None = None
        self._lease_error: str | None = None
        self._lease_worker: Thread | None = None
        if continuous_motion:
            self._lease_worker = Thread(target=self._drive_velocity_lease, name="as2-sim-velocity", daemon=True)
            self._lease_worker.start()

    def _sample_driver(self, *, after: OdometryCutoff | None) -> tuple[BaseMeasurement, float, dict[str, Any]]:
        if self._hardware is not None:
            snapshot = self._hardware.measured_snapshot(after=after)
            return snapshot.measurement, snapshot.received_at, dict(snapshot.metadata)
        return self.driver.measured_state(), time(), {}

    def _read_current_state(self, *, ended: bool = False, observation: SimulatedFrame | None = None,
                            after: OdometryCutoff | None = None) -> DeviceState:
        if observation is not None:
            measurement = observation.measurement
            measured_at = observation.received_at
            metadata: dict[str, Any] = {"simulation_time_s": observation.simulation_time_s}
        else:
            try:
                measurement, measured_at, metadata = self._sample_driver(after=after)
            except ObservationUnavailable as error:
                raise ServiceError("odometry_unavailable", str(error), status=503) from error
        base = {**asdict(measurement), "steps": self._steps}
        if self._motion_fault is not None:
            base.update(requires_operator_recovery=True, motion_fault=self._motion_fault)
        if self._lease_worker is not None:
            base["velocity_lease_active"] = self._lease is not None
            if self._lease_error is not None:
                base["velocity_lease_error"] = self._lease_error
        state = DeviceState(
            devices={BASE: base},
            state_version=self._state_version,
            completed_commands=self._completed_commands,
            measured_at=measured_at,
            ended=ended,
            metadata=metadata,
        )
        self._last_state = state
        return state

    def read_state(self) -> DeviceState:
        with self._lock:
            if self._terminal_state is not None:
                return self._terminal_state.model_copy(deep=True)
            if self._outcome is not None or self._closed:
                raise ServiceError("odometry_unavailable", "No AS2 odometry was recorded before the episode ended",
                                   status=503)
            return self._read_current_state()

    def validate_device(self, command: DeviceCommand) -> None:
        with self._lock:
            if isinstance(command, BaseVelocityLease):
                self._validate_lease(command)
            else:
                self._validated_velocity(command)
        # Preflight is a read-only RPC. A stop may publish before it returns.
        if isinstance(command, CoordinatedControlStep) and self._hardware is not None:
            self._hardware.preflight_motion()

    def _validate_lease(self, command: BaseVelocityLease) -> None:
        if self._closed or self._outcome is not None:
            raise RequestRejected("The AS2 episode has ended")
        if command.device != BASE or self._lease_worker is None:
            raise RequestRejected("AS2 velocity leases require an enabled simulated base")
        if self._lease_error is not None:
            raise RequestRejected(self._lease_error)
        if not (
            command.forward_m_s <= self.limits.max_vx
            and abs(command.yaw_rate_rad_s) <= self.limits.max_yaw_rate
            and self.limits.control_dt_s <= command.lease_s <= MAX_LEASE_S
        ):
            raise RequestRejected("Velocity lease exceeds the declared AS2 limits")

    def _validated_velocity(self, command: DeviceCommand) -> tuple[float, float, float]:
        if self._closed or self._outcome is not None:
            raise RequestRejected("The AS2 episode has ended")
        if command.device != BASE:
            raise RequestRejected(f"Unknown AS2 device {command.device!r}")
        if self._lease is not None:
            raise RequestRejected("Stop the active velocity lease before running a bounded segment")
        if isinstance(command, DeviceOperation) and command.operation == "hold":
            velocity = (0.0, 0.0, 0.0)
        elif isinstance(command, CoordinatedControlStep):
            if self._motion_fault is not None:
                raise ServiceError("operator_recovery_required", self._motion_fault,
                                   details={"requires_operator_recovery": True})
            if command.joints or command.heights or set(command.velocities) != {BASE}:
                raise RequestRejected("AS2 accepts one velocity target for base")
            target = command.velocities[BASE]
            vx, vy, vz = target.linear_m_s
            roll_rate, pitch_rate, yaw_rate = target.angular_rad_s
            if target.frame != "body" or vz != 0.0 or roll_rate != 0.0 or pitch_rate != 0.0:
                raise RequestRejected("AS2 requires planar body-frame velocity")
            if not (
                self.limits.min_vx <= vx <= self.limits.max_vx
                and abs(vy) <= self.limits.max_vy
                and abs(yaw_rate) <= self.limits.max_yaw_rate
            ):
                raise RequestRejected("AS2 velocity exceeds the declared base limits")
            velocity = (vx, vy, yaw_rate)
        else:
            raise RequestRejected("AS2 supports coordinated body velocity and hold")
        if not 0 < command.duration_s <= self.limits.max_duration_s:
            raise RequestRejected(f"AS2 segment duration must be in (0, {self.limits.max_duration_s}] seconds")
        return velocity

    def preview_device(self, command: DeviceCommand) -> dict[str, Any]:
        with self._lock:
            if isinstance(command, BaseVelocityLease):
                self._validate_lease(command)
                return {"accepted": True, **command.model_dump(mode="json")}
            vx, vy, yaw_rate = self._validated_velocity(command)
        if isinstance(command, CoordinatedControlStep) and self._hardware is not None:
            self._hardware.preflight_motion()
        return {"accepted": True, "device": BASE, "frame": "body", "duration_s": command.duration_s,
                "vx": vx, "vy": vy, "yaw_rate": yaw_rate}

    def _stop(self) -> bool:
        if self._hardware is None:
            with self._lock:
                return self._stop_simulation()
        try:
            confirmed = self._hardware.stop()
        except Exception:
            self._latch_motion_fault("AS2 stop failed; operator recovery is required")
            raise
        if not confirmed:
            self._latch_motion_fault("AS2 stop was not confirmed; operator recovery is required")
        return confirmed

    def _latch_motion_fault(self, reason: str) -> None:
        with self._lock:
            if self._motion_fault is None:
                self._motion_fault = reason

    def _stop_simulation(self) -> bool:
        had_lease = self._lease is not None
        self._lease = None
        self._lease_condition.notify_all()
        before: BaseMeasurement | None = None
        try:
            with suppress(ObservationUnavailable):
                before = self.driver.measured_state()
        finally:
            # Loss of odometry must still allow the driver to attempt a stop.
            confirmed = self.driver.stop()
        after: BaseMeasurement | None = None
        with suppress(ObservationUnavailable):
            after = self.driver.measured_state()
        if after != before or had_lease or after is None:
            self._state_version += 1
        return bool(confirmed and after is not None and after.stopped)

    def _stop_diagnostics(self) -> dict[str, Any]:
        return {} if self._hardware is None else self._hardware.last_stop_diagnostics

    def _stop_from_lease_worker(self) -> None:
        try:
            if not self._stop():
                self._lease_error = self._lease_error or "AS2 simulated base stop was not confirmed"
        except Exception as error:
            self._lease_error = self._lease_error or f"AS2 simulated base stop failed: {error}"

    def _drive_velocity_lease(self) -> None:
        next_tick = 0.0
        with self._lease_condition:
            while not self._closed:
                self._lease_condition.wait_for(lambda: self._closed or self._lease is not None)
                lease = self._lease
                if lease is None:
                    continue
                now = monotonic()
                if now >= lease.expires_at:
                    self._stop_from_lease_worker()
                    continue
                wake_at = min(next_tick, lease.expires_at)
                if now < wake_at:
                    self._lease_condition.wait(wake_at - now)
                    continue
                turning = now < lease.turn_until
                phase_end = lease.turn_until if turning else lease.expires_at
                dt = min(self.limits.control_dt_s, phase_end - now)
                try:
                    self._advance((lease.forward_m_s, 0.0, lease.yaw_rate_rad_s if turning else 0.0), dt)
                except Exception as error:
                    self._lease_error = f"AS2 simulated velocity controller failed: {error}"
                    self._stop_from_lease_worker()
                next_tick = now + dt

    def _advance(self, velocity: tuple[float, float, float], dt: float) -> None:
        cast(SimulatedAS2Driver, self.driver).step_velocity(*velocity, dt)
        self._steps += 1
        self._state_version += 1

    def _set_velocity_lease(self, command: BaseVelocityLease, cancellation: Event) -> dict[str, Any]:
        with self._lease_condition:
            self._validate_lease(command)
            if cancellation.is_set():
                stopped = self._stop()
                return {"execution_status": "partial", "stop_reason": "cancelled",
                        "no_execution": True, "stop_confirmed": stopped}
            now = monotonic()
            self._lease = _VelocityLease(command.forward_m_s, command.yaw_rate_rad_s,
                                         now + command.turn_duration_s, now + command.lease_s)
            self._completed_commands += 1
            self._state_version += 1
            self._lease_condition.notify_all()
            return {"execution_status": "completed", "velocity_lease_accepted": True,
                    "forward_m_s": command.forward_m_s, "lease_s": command.lease_s,
                    "yaw_rate_rad_s": command.yaw_rate_rad_s, "turn_duration_s": command.turn_duration_s}

    def execute_device(self, command: DeviceCommand, *, cancellation: Event) -> dict[str, Any]:
        if isinstance(command, BaseVelocityLease):
            return self._set_velocity_lease(command, cancellation)
        with self._lock:
            if self._hardware is not None and cancellation.is_set():
                return {"execution_status": "rejected", "no_execution": True, "stop_reason": "cancelled",
                        "requires_operator_recovery": self._motion_fault is not None}
            velocity = self._validated_velocity(command)
        try:
            start = self.driver.measured_state()
        except ObservationUnavailable as error:
            raise ServiceError("odometry_unavailable", str(error), status=503) from error
        elapsed = 0.0
        steps = 0
        hold_confirmed = True
        motion_error: Exception | None = None
        control_dt = self.limits.control_dt_s
        try:
            if isinstance(command, DeviceOperation):
                hold_confirmed = self._stop()
                if hold_confirmed:
                    started = monotonic()
                    interrupted = cancellation.wait(command.duration_s)
                    elapsed = min(monotonic() - started, command.duration_s) if interrupted else command.duration_s
            elif self._hardware is not None:
                steps, elapsed, motion_error = self._drive_physical_segment(
                    self._hardware, velocity, command.duration_s, cancellation,
                )
            else:
                for index in range(ceil(command.duration_s / control_dt)):
                    dt = min(control_dt, command.duration_s - index * control_dt)
                    if dt <= 0.0:
                        break
                    with self._lock:
                        if cancellation.is_set():
                            break
                        try:
                            self._advance(velocity, dt)
                        except Exception as error:
                            motion_error = error
                            break
                    steps += 1
                    elapsed += dt
                    if cancellation.wait(dt):
                        break
        finally:
            stopped = False
            stop_exception: Exception | None = None
            end: BaseMeasurement | None = None
            try:
                stopped = self._stop()
            except Exception as error:
                stop_exception = error
            with self._lock:
                with suppress(ObservationUnavailable):
                    end = self.driver.measured_state()
                stop_diagnostics = self._stop_diagnostics()
        with self._lock:
            cancelled = cancellation.is_set()
            uncertain_attempt = bool(getattr(motion_error, "uncertain", motion_error is not None))
            no_execution = (
                steps == 0 and not isinstance(command, DeviceOperation) and not uncertain_attempt
                and (cancelled or motion_error is not None or self._hardware is not None)
            )
            completed = (not cancelled and not no_execution and hold_confirmed
                         and motion_error is None and stop_exception is None
                         and (self._hardware is None or stopped))
            if completed:
                self._completed_commands += 1
                self._state_version += 1
        motion_details = dict(getattr(motion_error, "details", {}) or {})
        if uncertain_attempt and (steps == 0 or (self._hardware is not None and "sport_move_code" not in motion_details)):
            execution_status = "unknown"
        elif completed:
            execution_status = "completed"
        else:
            execution_status = "partial"
        if stop_exception is not None:
            stop_reason: str | None = f"stop_failed: {stop_exception}"
        elif cancelled and not uncertain_attempt:
            stop_reason = "cancelled"
        elif motion_error is not None:
            stop_reason = str(motion_error)
        elif not hold_confirmed:
            stop_reason = "hold_unconfirmed"
        elif self._hardware is not None and not stopped:
            stop_reason = "stop_unconfirmed"
        elif no_execution:
            stop_reason = "segment_deadline_expired_before_move"
        else:
            stop_reason = None
        if self._hardware is not None and execution_status == "unknown":
            self._latch_motion_fault("AS2 motion acknowledgement is uncertain; operator recovery is required")
        diagnostics: dict[str, Any] = {}
        if stop_diagnostics:
            diagnostics["stop"] = stop_diagnostics
        if motion_error is not None:
            diagnostics["motion_error"] = {
                "message": str(motion_error),
                "code": getattr(motion_error, "code", None),
                **motion_details,
            }
        if stop_exception is not None:
            diagnostics["stop_exception"] = f"{type(stop_exception).__name__}: {stop_exception}"
        feedback: dict[str, Any] = {
            "execution_status": execution_status,
            "stop_reason": stop_reason,
            "stop_confirmed": stopped,
            "no_execution": no_execution,
            "steps_executed": steps,
            "duration_executed_s": 0.0 if no_execution else elapsed,
            "start_pose": _pose(start),
            "end_pose": None if end is None else _pose(end),
        }
        if self.physical_hardware:
            with self._lock:
                feedback["requires_operator_recovery"] = self._motion_fault is not None
            feedback["duration_requested_s"] = command.duration_s
            feedback["duration_overrun_s"] = max(0.0, elapsed - command.duration_s)
        if diagnostics:
            feedback["diagnostics"] = diagnostics
        return feedback

    def _drive_physical_segment(
        self, driver: PhysicalAS2Driver, velocity: tuple[float, float, float], duration_s: float, cancellation: Event,
    ) -> tuple[int, float, Exception | None]:
        started = monotonic()
        deadline = started + duration_s
        next_tick = started
        steps = 0
        while not cancellation.wait(max(0.0, next_tick - monotonic())):
            tick = monotonic()
            if tick >= deadline:
                break
            try:
                driver.move_velocity(*velocity, deadline=deadline, cancellation=cancellation)
            except Exception as error:
                # A sub-tick remainder may be too short to publish another
                # update. Let the last acknowledged update run to the deadline.
                if steps and getattr(error, "details", {}).get("reason") == "deadline":
                    cancellation.wait(max(0.0, deadline - monotonic()))
                    break
                return steps, monotonic() - started, error
            with self._lock:
                self._steps += 1
                self._state_version += 1
            steps += 1
            next_tick = min(deadline, tick + self.limits.control_dt_s)
        return steps, monotonic() - started, None

    def interrupt_device(self, device: str) -> dict[str, Any]:
        with self._lock:
            if device != BASE:
                raise RequestRejected(f"Unknown AS2 device {device!r}")
            if self._closed or self._outcome is not None:
                raise RequestRejected("The AS2 episode has ended")
        stopped = self._stop()
        with self._lock:
            result: dict[str, Any] = {"accepted": True, "stop_confirmed": stopped}
            if self.physical_hardware:
                result["requires_operator_recovery"] = self._motion_fault is not None
                if diagnostics := self._stop_diagnostics():
                    result["diagnostics"] = {"stop": diagnostics}
            return result

    def capture(self, cameras: list[str] | None = None, *, high_resolution: bool = False) -> CapturedObservation:
        """Capture configured camera views and live base state."""
        available = [camera.name for camera in self.description.cameras]
        if cameras is not None and (not available or cameras != available):
            if not self.physical_hardware and available == [FRONT]:
                raise RequestRejected("AS2 capture supports the front camera")
            raise RequestRejected(f"Requested camera is unavailable; configured cameras: {available}")
        with self._lock:
            if self._closed:
                raise RequestRejected("The AS2 episode is closed")
            if self._camera is not None:
                state = self.read_state()
                if state.ended:
                    raise RequestRejected("The AS2 episode has ended")
                sample = read_rgb_sample(self._camera, timeout_s=self._camera_timeout_s)
                state = self.read_state()
                frame, exposure_at = validate_rgb_frame(self._camera, sample, max_rgb_age_s=self._max_rgb_age_s)
                return CapturedObservation(
                    episode_id=self.episode_id,
                    state_version=state.state_version,
                    captured_at=state.measured_at if exposure_at is None else exposure_at,
                    state=state.model_dump(mode="json"),
                    cameras={self._camera.name: frame},
                    terminated=state.ended,
                )
            if not available:
                state = self.read_state()
                if state.ended:
                    raise RequestRejected("The AS2 episode has ended")
                return CapturedObservation(
                    episode_id=self.episode_id,
                    state_version=state.state_version,
                    captured_at=state.measured_at,
                    state=state.model_dump(mode="json"),
                    cameras={},
                    terminated=state.ended,
                )
            if self._terminal_state is None and isinstance(self.driver, SynchronizedSimulatedCamera):
                observation = self.driver.capture_frame()
                state = self._read_current_state(observation=observation)
                frame = CameraFrame(rgb=observation.rgb)
            else:
                state = self.read_state()
                frame = CameraFrame(rgb=cast(SimulatedAS2Driver, self.driver).capture_rgb())
        return CapturedObservation(
            episode_id=self.episode_id, state_version=state.state_version, captured_at=state.measured_at,
            state=state.model_dump(mode="json"), cameras={FRONT: frame}, terminated=state.ended,
        )

    def _terminal_snapshot(self, *, stop_confirmed: bool, stop_requested_at: OdometryCutoff) -> DeviceState | None:
        try:
            state = self._read_current_state(ended=True, after=stop_requested_at)
        except ServiceError as error:
            previous = self._last_state
            if previous is None:
                return None
            base = dict(previous.devices[BASE], **dict.fromkeys(ODOMETRY_FIELDS), steps=self._steps,
                        stop_confirmed=stop_confirmed, odometry_status="stale")
            if self._motion_fault is not None:
                base.update(requires_operator_recovery=True, motion_fault=self._motion_fault)
            last_known_pose = {axis: previous.devices[BASE][axis] for axis in POSE_FIELDS}
            last_known_pose["measured_at"] = previous.measured_at
            return DeviceState(
                devices={BASE: base},
                state_version=self._state_version,
                completed_commands=self._completed_commands,
                measured_at=previous.measured_at,
                ended=True,
                metadata=dict(previous.metadata, odometry_error=str(error), last_known_pose=last_known_pose),
            )
        if self.physical_hardware:
            base = dict(state.devices[BASE], stop_confirmed=stop_confirmed, odometry_status="measured")
            if not stop_confirmed and base["stopped"] is True:
                base["stopped"] = None
            state = state.model_copy(update={"devices": {BASE: base}})
        return state

    def finish(self, reason: str, status: str | None = None) -> dict[str, Any]:
        with self._lock:
            if self._outcome is not None:
                return self._outcome.copy()
            if self._closed:
                raise RequestRejected("The AS2 episode is closed")
            if status is not None and status not in FINISH_STATUSES:
                raise RequestRejected("Unsupported AS2 finish status")
            stop_requested_at = OdometryCutoff(monotonic_at=monotonic(), unix_at=time())
            stopped = self._stop()
            self._state_version += 1
            state = self._terminal_snapshot(stop_confirmed=stopped, stop_requested_at=stop_requested_at)
            self._terminal_state = state
            pose_status = "unavailable" if state is None else state.devices[BASE].get("odometry_status", "measured")
            final_pose = ({axis: state.devices[BASE][axis] for axis in POSE_FIELDS}
                          if state is not None and pose_status == "measured" else None)
            self._outcome = {
                "reason": reason, "status": status, "task_success": None, "stop_confirmed": stopped,
                "final_pose": final_pose,
                "total_steps": self._steps, "native_steps": self._steps,
                "completed_commands": self._completed_commands,
            }
            if self.physical_hardware or final_pose is None:
                self._outcome["final_pose_status"] = pose_status
            if state is not None and pose_status == "stale":
                self._outcome["last_known_pose"] = state.metadata["last_known_pose"]
            return self._outcome.copy()

    def close(self) -> None:
        try:
            with self._lock:
                if self._closed:
                    return
                try:
                    if self._terminal_state is None or not self._terminal_state.devices[BASE].get("stopped"):
                        stop_requested_at = OdometryCutoff(monotonic_at=monotonic(), unix_at=time())
                        stopped = False
                        with suppress(Exception):
                            stopped = self._stop()
                        if self._outcome is None:
                            self._state_version += 1
                            self._terminal_state = self._terminal_snapshot(stop_confirmed=stopped,
                                                                           stop_requested_at=stop_requested_at)
                finally:
                    self._closed = True
                    self._lease_condition.notify_all()
                    with ExitStack() as cleanup:
                        if self._camera is not None:
                            cleanup.callback(self._camera.close)
                        cleanup.callback(self.driver.close)
        finally:
            if self._lease_worker is not None:
                self._lease_worker.join()

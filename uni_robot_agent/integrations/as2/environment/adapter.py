"""Validate and execute bounded AS2 device commands behind the shared service."""

from dataclasses import asdict, dataclass
from math import ceil
from threading import Condition, Event, RLock, Thread
from time import monotonic, time
from typing import Any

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
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from .driver import AS2RobotDriver, BaseMeasurement, SimulatedFrame, SynchronizedSimulatedCamera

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

    def __init__(self, driver: AS2RobotDriver, *, episode_id: str, physical_hardware: bool = False,
                 continuous_motion: bool = False) -> None:
        if continuous_motion and (physical_hardware or not getattr(driver, "supports_velocity_leases", False)):
            raise ValueError("AS2 velocity leases require a supported simulation driver")
        self.driver = driver
        self.episode_id = episode_id
        capabilities = ["body_velocity", "hold"]
        lease_limits = {"max_velocity_lease_s": MAX_LEASE_S} if continuous_motion else {}
        if continuous_motion:
            capabilities.append(BASE_VELOCITY_LEASE)
        self.description = DeviceEnvironmentDescription(
            world_frame="odom",
            devices=[DeviceDescription(
                name=BASE, kind="base", control_frame="body", capabilities=capabilities,
                metadata={
                    "max_linear_x_m_s": MAX_VX, "min_linear_x_m_s": MIN_VX, "max_linear_y_m_s": MAX_VY,
                    "max_yaw_rad_s": MAX_YAW_RATE, "max_segment_duration_s": MAX_DURATION_S,
                    "control_dt_s": CONTROL_DT_S,
                    **lease_limits,
                },
            )],
            cameras=[CameraDescription(name=FRONT, has_depth=False, has_calibration=False)],
            metadata={"finish_statuses": list(FINISH_STATUSES), "physical_hardware": physical_hardware,
                      **({"simulator": driver.simulator} if hasattr(driver, "simulator") else {})},
        )
        # Guard individual driver calls, never the pacing wait between control ticks.
        self._lock = RLock()
        self._state_version = self._steps = self._completed_commands = 0
        self._closed = False
        self._terminal_state: DeviceState | None = None
        self._outcome: dict[str, Any] | None = None
        self._lease_condition = Condition(self._lock)
        self._lease: _VelocityLease | None = None
        self._lease_error: str | None = None
        self._lease_worker: Thread | None = None
        if continuous_motion:
            self._lease_worker = Thread(target=self._drive_velocity_lease, name="as2-sim-velocity", daemon=True)
            self._lease_worker.start()

    def _read_current_state(self, *, ended: bool = False, observation: SimulatedFrame | None = None) -> DeviceState:
        measurement = self.driver.measured_state() if observation is None else observation.measurement
        base = {**asdict(measurement), "steps": self._steps}
        if self._lease_worker is not None:
            base["velocity_lease_active"] = self._lease is not None
            if self._lease_error is not None:
                base["velocity_lease_error"] = self._lease_error
        return DeviceState(
            devices={BASE: base},
            state_version=self._state_version,
            completed_commands=self._completed_commands,
            measured_at=time() if observation is None else observation.received_at,
            ended=ended,
            metadata={} if observation is None else {"simulation_time_s": observation.simulation_time_s},
        )

    def read_state(self) -> DeviceState:
        with self._lock:
            if self._terminal_state is not None:
                return self._terminal_state.model_copy(deep=True)
            return self._read_current_state()

    def validate_device(self, command: DeviceCommand) -> None:
        with self._lock:
            if isinstance(command, BaseVelocityLease):
                self._validate_lease(command)
            else:
                self._validated_velocity(command)

    def _validate_lease(self, command: BaseVelocityLease) -> None:
        if self._closed or self._terminal_state is not None:
            raise RequestRejected("The AS2 episode has ended")
        if command.device != BASE or self._lease_worker is None:
            raise RequestRejected("AS2 velocity leases require an enabled simulated base")
        if self._lease_error is not None:
            raise RequestRejected(self._lease_error)
        if not (
            command.forward_m_s <= MAX_VX and abs(command.yaw_rate_rad_s) <= MAX_YAW_RATE
            and CONTROL_DT_S <= command.lease_s <= MAX_LEASE_S
        ):
            raise RequestRejected("Velocity lease exceeds the declared AS2 limits")

    def _validated_velocity(self, command: DeviceCommand) -> tuple[float, float, float]:
        if self._closed or self._terminal_state is not None:
            raise RequestRejected("The AS2 episode has ended")
        if command.device != BASE:
            raise RequestRejected(f"Unknown AS2 device {command.device!r}")
        if self._lease is not None:
            raise RequestRejected("Stop the active velocity lease before running a bounded segment")
        if isinstance(command, DeviceOperation) and command.operation == "hold":
            velocity = (0.0, 0.0, 0.0)
        elif isinstance(command, CoordinatedControlStep):
            if command.joints or command.heights or set(command.velocities) != {BASE}:
                raise RequestRejected("AS2 accepts one velocity target for base")
            target = command.velocities[BASE]
            vx, vy, vz = target.linear_m_s
            roll_rate, pitch_rate, yaw_rate = target.angular_rad_s
            if target.frame != "body" or vz != 0.0 or roll_rate != 0.0 or pitch_rate != 0.0:
                raise RequestRejected("AS2 requires planar body-frame velocity")
            if not (MIN_VX <= vx <= MAX_VX and abs(vy) <= MAX_VY and abs(yaw_rate) <= MAX_YAW_RATE):
                raise RequestRejected("AS2 velocity exceeds the declared base limits")
            velocity = (vx, vy, yaw_rate)
        else:
            raise RequestRejected("AS2 supports coordinated body velocity and hold")
        if not 0 < command.duration_s <= MAX_DURATION_S:
            raise RequestRejected(f"AS2 segment duration must be in (0, {MAX_DURATION_S}] seconds")
        return velocity

    def preview_device(self, command: DeviceCommand) -> dict[str, Any]:
        with self._lock:
            if isinstance(command, BaseVelocityLease):
                self._validate_lease(command)
                return {"accepted": True, **command.model_dump(mode="json")}
            vx, vy, yaw_rate = self._validated_velocity(command)
        return {"accepted": True, "device": BASE, "frame": "body", "duration_s": command.duration_s,
                "vx": vx, "vy": vy, "yaw_rate": yaw_rate}

    def _stop(self) -> bool:
        had_lease = self._lease is not None
        self._lease = None
        self._lease_condition.notify_all()
        try:
            before = self.driver.measured_state()
        finally:
            # Loss of odometry must still allow the driver to attempt a stop.
            confirmed = self.driver.stop()
        after = self.driver.measured_state()
        if after != before or had_lease:
            self._state_version += 1
        return confirmed and after.stopped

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
                dt = min(CONTROL_DT_S, phase_end - now)
                try:
                    self._advance((lease.forward_m_s, 0.0, lease.yaw_rate_rad_s if turning else 0.0), dt)
                except Exception as error:
                    self._lease_error = f"AS2 simulated velocity controller failed: {error}"
                    self._stop_from_lease_worker()
                next_tick = now + dt

    def _advance(self, velocity: tuple[float, float, float], dt: float) -> None:
        self.driver.step_velocity(*velocity, dt)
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
            velocity = self._validated_velocity(command)
            start = self.driver.measured_state()
        elapsed = 0.0
        steps = 0
        hold_confirmed = True
        try:
            if isinstance(command, DeviceOperation):
                with self._lock:
                    hold_confirmed = self._stop()
                if hold_confirmed:
                    started = monotonic()
                    interrupted = cancellation.wait(command.duration_s)
                    elapsed = min(monotonic() - started, command.duration_s) if interrupted else command.duration_s
            else:
                for index in range(ceil(command.duration_s / CONTROL_DT_S)):
                    dt = min(CONTROL_DT_S, command.duration_s - index * CONTROL_DT_S)
                    if dt <= 0.0:
                        break
                    with self._lock:
                        if cancellation.is_set():
                            break
                        self._advance(velocity, dt)
                    elapsed += dt
                    steps += 1
                    if cancellation.wait(dt):
                        break
        finally:
            with self._lock:
                stopped = self._stop()
                end = self.driver.measured_state()
        with self._lock:
            cancelled = cancellation.is_set()
            completed = not cancelled and hold_confirmed
            if completed:
                self._completed_commands += 1
                self._state_version += 1
        return {
            "execution_status": "completed" if completed else "partial",
            "stop_reason": "cancelled" if cancelled else None if completed else "hold_unconfirmed",
            "stop_confirmed": stopped,
            "no_execution": cancelled and steps == 0 and not isinstance(command, DeviceOperation),
            "steps_executed": steps,
            "duration_executed_s": elapsed,
            "start_pose": _pose(start),
            "end_pose": _pose(end),
        }

    def interrupt_device(self, device: str) -> dict[str, bool]:
        with self._lock:
            if device != BASE:
                raise RequestRejected(f"Unknown AS2 device {device!r}")
            if self._closed or self._terminal_state is not None:
                raise RequestRejected("The AS2 episode has ended")
            return {"accepted": True, "stop_confirmed": self._stop()}

    def capture(self, cameras: list[str] | None = None, *, high_resolution: bool = False) -> CapturedObservation:
        """Capture the front stream at its fixed driver resolution."""
        if cameras is not None and cameras != [FRONT]:
            raise RequestRejected("AS2 capture supports the front camera")
        with self._lock:
            if self._closed:
                raise RequestRejected("The AS2 episode is closed")
            if self._terminal_state is None and isinstance(self.driver, SynchronizedSimulatedCamera):
                observation = self.driver.capture_frame()
                state = self._read_current_state(observation=observation)
                frame = CameraFrame(rgb=observation.rgb)
            else:
                state = self.read_state()
                frame = CameraFrame(rgb=self.driver.capture_rgb())
        return CapturedObservation(
            episode_id=self.episode_id, state_version=state.state_version, captured_at=state.measured_at,
            state=state.model_dump(mode="json"), cameras={FRONT: frame}, terminated=state.ended,
        )

    def finish(self, reason: str, status: str | None = None) -> dict[str, Any]:
        with self._lock:
            if self._outcome is not None:
                return self._outcome.copy()
            if self._closed:
                raise RequestRejected("The AS2 episode is closed")
            if status is not None and status not in FINISH_STATUSES:
                raise RequestRejected("Unsupported AS2 finish status")
            stopped = self._stop()
            self._state_version += 1
            self._terminal_state = self._read_current_state(ended=True)
            self._outcome = {
                "reason": reason, "status": status, "task_success": None, "stop_confirmed": stopped,
                "final_pose": {axis: self._terminal_state.devices[BASE][axis] for axis in ("x", "y", "yaw")},
                "total_steps": self._steps, "native_steps": self._steps,
                "completed_commands": self._completed_commands,
            }
            return self._outcome.copy()

    def close(self) -> None:
        try:
            with self._lock:
                if self._closed:
                    return
                try:
                    if self._terminal_state is None or not self._terminal_state.devices[BASE]["stopped"]:
                        self._stop()
                        self._state_version += 1
                        self._terminal_state = self._read_current_state(ended=True)
                finally:
                    self._closed = True
                    self._lease_condition.notify_all()
                    self.driver.close()
        finally:
            if self._lease_worker is not None:
                self._lease_worker.join()

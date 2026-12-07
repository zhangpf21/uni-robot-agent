"""Validate and execute bounded AS2 device commands behind the shared service."""

from dataclasses import asdict
from math import ceil
from threading import Event, RLock
from time import monotonic, time
from typing import Any

from uni_robot_agent.services.environment.contracts import CameraDescription, RequestRejected
from uni_robot_agent.services.environment.device_contracts import (
    CoordinatedControlStep,
    DeviceCommand,
    DeviceDescription,
    DeviceEnvironmentDescription,
    DeviceOperation,
    DeviceState,
)
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from .mock_robot import AS2RobotDriver, BaseMeasurement

BASE = "base"
FRONT = "front"
MIN_VX = -0.3
MAX_VX = 0.5
MAX_VY = 0.3
MAX_YAW_RATE = 0.6
MAX_DURATION_S = 2.0
CONTROL_DT_S = 0.05
FINISH_STATUSES = ("success", "failure", "give_up")


def _pose(measurement: BaseMeasurement) -> dict[str, float]:
    return {"x": measurement.x, "y": measurement.y, "yaw": measurement.yaw}


class AS2Adapter:
    """Own AS2 limits and receipt data while the driver owns measured odometry."""

    def __init__(self, driver: AS2RobotDriver, *, episode_id: str, physical_hardware: bool = False) -> None:
        self.driver = driver
        self.episode_id = episode_id
        self.description = DeviceEnvironmentDescription(
            world_frame="odom",
            devices=[DeviceDescription(
                name=BASE, kind="base", control_frame="body", capabilities=["body_velocity", "hold"],
                metadata={
                    "max_linear_x_m_s": MAX_VX, "min_linear_x_m_s": MIN_VX, "max_linear_y_m_s": MAX_VY,
                    "max_yaw_rad_s": MAX_YAW_RATE, "max_segment_duration_s": MAX_DURATION_S,
                    "control_dt_s": CONTROL_DT_S,
                },
            )],
            cameras=[CameraDescription(name=FRONT, has_depth=False, has_calibration=False)],
            metadata={"finish_statuses": list(FINISH_STATUSES), "physical_hardware": physical_hardware},
        )
        # Guard individual driver calls, never the pacing wait between control ticks.
        self._lock = RLock()
        self._state_version = self._steps = self._completed_commands = 0
        self._closed = False
        self._terminal_state: DeviceState | None = None
        self._outcome: dict[str, Any] | None = None

    def _read_current_state(self, *, ended: bool = False) -> DeviceState:
        return DeviceState(
            devices={BASE: {**asdict(self.driver.measured_state()), "steps": self._steps}},
            state_version=self._state_version,
            completed_commands=self._completed_commands,
            measured_at=time(),
            ended=ended,
        )

    def read_state(self) -> DeviceState:
        with self._lock:
            if self._terminal_state is not None:
                return self._terminal_state.model_copy(deep=True)
            return self._read_current_state()

    def validate_device(self, command: DeviceCommand) -> None:
        with self._lock:
            self._validated_velocity(command)

    def _validated_velocity(self, command: DeviceCommand) -> tuple[float, float, float]:
        if self._closed or self._terminal_state is not None:
            raise RequestRejected("The AS2 episode has ended")
        if command.device != BASE:
            raise RequestRejected(f"Unknown AS2 device {command.device!r}")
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
            vx, vy, yaw_rate = self._validated_velocity(command)
        return {"accepted": True, "device": BASE, "frame": "body", "duration_s": command.duration_s,
                "vx": vx, "vy": vy, "yaw_rate": yaw_rate}

    def _stop(self) -> bool:
        try:
            before = self.driver.measured_state()
        finally:
            # Loss of odometry must still allow the driver to attempt a stop.
            confirmed = self.driver.stop()
        after = self.driver.measured_state()
        if after != before:
            self._state_version += 1
        return confirmed and after.stopped

    def execute_device(self, command: DeviceCommand, *, cancellation: Event) -> dict[str, Any]:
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
                        self.driver.step_velocity(*velocity, dt)
                        self._steps += 1
                        self._state_version += 1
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
                self.driver.close()

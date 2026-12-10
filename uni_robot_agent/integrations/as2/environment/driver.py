"""Native AS2 base and camera contracts."""

from dataclasses import dataclass
from threading import Event
from typing import Any, Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True)
class BaseMeasurement:
    """Odometry pose and measured body-frame velocity, in metres and radians."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    yaw_rate: float = 0.0
    stopped: bool = True


@dataclass(frozen=True)
class SimulatedFrame:
    measurement: BaseMeasurement
    rgb: np.ndarray
    received_at: float
    simulation_time_s: float


@dataclass(frozen=True)
class MeasuredBaseSnapshot:
    measurement: BaseMeasurement
    received_at: float
    metadata: dict[str, Any]


@dataclass(frozen=True)
class OdometryCutoff:
    """The time of a host event on the clocks used to check odometry."""

    monotonic_at: float
    unix_at: float


class AS2RobotDriver(Protocol):
    """A base with measured odometry and an independent stop."""

    def measured_state(self) -> BaseMeasurement: ...
    def stop(self) -> bool: ...
    def close(self) -> None: ...


class SimulatedAS2Driver(AS2RobotDriver, Protocol):
    def step_velocity(self, vx: float, vy: float, yaw_rate: float, dt: float) -> None: ...
    def capture_rgb(self) -> np.ndarray: ...


@runtime_checkable
class PhysicalAS2Driver(AS2RobotDriver, Protocol):
    """Observations and stop can overlap a bounded velocity request's ACK wait."""

    @property
    def last_stop_diagnostics(self) -> dict[str, Any]: ...
    def measured_snapshot(self, *, after: OdometryCutoff | None = None) -> MeasuredBaseSnapshot: ...
    def preflight_motion(self) -> dict[str, Any]: ...
    def move_velocity(self, vx: float, vy: float, yaw_rate: float, *, deadline: float, cancellation: Event) -> None: ...


@runtime_checkable
class SynchronizedSimulatedCamera(Protocol):
    """An asynchronous simulator supplies imagery and pose from the same tick."""

    def capture_frame(self) -> SimulatedFrame: ...

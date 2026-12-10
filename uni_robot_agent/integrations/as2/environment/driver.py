"""Native AS2 base and camera contracts."""

from dataclasses import dataclass
from typing import Protocol, runtime_checkable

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


class AS2RobotDriver(Protocol):
    """The adapter serializes commands and owns control pacing and cancellation.

    A velocity update must return promptly. Stop reports measured stationarity.
    """

    def measured_state(self) -> BaseMeasurement: ...
    def step_velocity(self, vx: float, vy: float, yaw_rate: float, dt: float) -> None: ...
    def stop(self) -> bool: ...
    def capture_rgb(self) -> np.ndarray: ...
    def close(self) -> None: ...


@runtime_checkable
class SynchronizedSimulatedCamera(Protocol):
    """An asynchronous simulator supplies imagery and pose from the same tick."""

    def capture_frame(self) -> SimulatedFrame: ...

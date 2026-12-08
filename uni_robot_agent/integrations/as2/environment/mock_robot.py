"""Driver boundary and a planar AS2 mock with a rendered front camera."""

from dataclasses import dataclass, replace
import math
from typing import Protocol

import numpy as np
from PIL import Image, ImageDraw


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


class AS2RobotDriver(Protocol):
    """The adapter serializes calls and owns control pacing and cancellation.

    Each velocity update must return promptly. Stop is idempotent and reports
    whether the driver confirmed a stationary base from measured feedback.
    """

    def measured_state(self) -> BaseMeasurement: ...
    def step_velocity(self, vx: float, vy: float, yaw_rate: float, dt: float) -> None: ...
    def stop(self) -> bool: ...
    def capture_rgb(self) -> np.ndarray: ...
    def close(self) -> None: ...


ROOM_X = (-2.0, 5.0)
ROOM_Y = (-2.5, 2.5)
LANDMARKS = (
    (2.0, 0.4, 0.38, "ORANGE", "#ed9950"),
    (3.5, -0.9, 0.5, "BLUE", "#60b4d9"),
)


class MockAS2Driver:
    def __init__(self, *, initial_yaw_rad: float = 0.0) -> None:
        self._state = BaseMeasurement(yaw=math.remainder(initial_yaw_rad, math.tau))

    def measured_state(self) -> BaseMeasurement:
        return self._state

    def step_velocity(self, vx: float, vy: float, yaw_rate: float, dt: float) -> None:
        old = self._state
        half_turn = yaw_rate * dt / 2
        heading = old.yaw + half_turn
        c, s = math.cos(heading), math.sin(heading)
        scale = math.sin(half_turn) / half_turn if half_turn else 1.0
        x = min(max(old.x + (c * vx - s * vy) * dt * scale, ROOM_X[0]), ROOM_X[1])
        y = min(max(old.y + (s * vx + c * vy) * dt * scale, ROOM_Y[0]), ROOM_Y[1])
        dx, dy = (x - old.x) / dt, (y - old.y) / dt
        self._state = BaseMeasurement(
            x=x, y=y, yaw=math.remainder(old.yaw + yaw_rate * dt, math.tau),
            vx=c * dx + s * dy, vy=-s * dx + c * dy, yaw_rate=yaw_rate,
            stopped=dx == dy == yaw_rate == 0.0,
        )

    def stop(self) -> bool:
        self._state = replace(self._state, vx=0.0, vy=0.0, yaw_rate=0.0, stopped=True)
        return True

    def capture_rgb(self) -> np.ndarray:
        state = self._state
        image = Image.new("RGB", (320, 240), "#25364a")
        draw = ImageDraw.Draw(image)
        draw.rectangle((0, 100, 319, 239), fill="#3c494d")
        c, s = math.cos(state.yaw), math.sin(state.yaw)
        near = 0.12

        def camera_point(x: float, y: float) -> tuple[float, float]:
            dx, dy = x - state.x, y - state.y
            return c * dx + s * dy, -s * dx + c * dy

        def pixel(forward: float, left: float, height: float) -> tuple[float, float]:
            return 160 - 145 * left / forward, 100 + 145 * (0.55 - height) / forward

        def room_line(start, end, height, color, width=1):
            a, left_a = camera_point(*start)
            b, left_b = camera_point(*end)
            if a < near and b < near:
                return
            if a < near:
                left_a += (left_b - left_a) * (near - a) / (b - a)
                a = near
            if b < near:
                left_b += (left_a - left_b) * (near - b) / (a - b)
                b = near
            draw.line((pixel(a, left_a, height), pixel(b, left_b, height)), fill=color, width=width)

        for x in range(-1, 5):
            room_line((x, ROOM_Y[0]), (x, ROOM_Y[1]), 0.0, "#566a70")
        for y in range(-2, 3):
            room_line((ROOM_X[0], y), (ROOM_X[1], y), 0.0, "#566a70")
        for x in ROOM_X:
            room_line((x, ROOM_Y[0]), (x, ROOM_Y[1]), 0.0, "#a0b6c4", 2)
            room_line((x, ROOM_Y[0]), (x, ROOM_Y[1]), 1.1, "#526b80", 2)
        for y in ROOM_Y:
            room_line((ROOM_X[0], y), (ROOM_X[1], y), 0.0, "#a0b6c4", 2)
            room_line((ROOM_X[0], y), (ROOM_X[1], y), 1.1, "#526b80", 2)

        for x, y, size, label, color in sorted(LANDMARKS, key=lambda item: camera_point(*item[:2])[0], reverse=True):
            forward, left = camera_point(x, y)
            if forward < near:
                continue
            x0, y0 = pixel(forward, left + size / 2, size)
            x1, y1 = pixel(forward, left - size / 2, 0.0)
            draw.rectangle((x0, y0, x1, y1), fill=color, outline="#e6eef2", width=2)
            draw.text(((x0 + x1) / 2, y0 - 3), label, anchor="mb", fill="#f5f7fa")

        draw.rectangle((0, 0, 319, 24), fill="#19232e")
        draw.text((8, 7), f"FRONT   x {state.x:+.2f}   y {state.y:+.2f}   yaw {state.yaw:+.2f}", fill="#f5f7fa")
        draw.rectangle((0, 218, 319, 239), fill="#19232e")
        draw.text((8, 222), f"MOCK   {'STOPPED' if state.stopped else 'MOVING'}", fill="#f5f7fa")
        return np.asarray(image)

    def close(self) -> None:
        self.stop()

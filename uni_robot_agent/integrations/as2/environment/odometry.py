"""Read AS2 SportModeState through the Unitree SDK2 Python DDS subscriber."""

from contextlib import suppress
from dataclasses import dataclass
from math import cos, isfinite, radians, remainder, sin, tau
from threading import Condition
from time import monotonic, time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, model_validator

TOPIC = "rt/lf/sportmodestate"
StampClock = Literal["unix", "unsynchronized"]
Vector3 = tuple[float, float, float]


class ObservationUnavailable(RuntimeError):
    """The sensor cannot provide a usable measurement."""


class OdometryConvention(BaseModel):
    """Deployment-confirmed interpretation of the firmware's raw fields."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    position_scale_to_m: FiniteFloat = Field(gt=0)
    velocity_scale_to_m_s: FiniteFloat = Field(gt=0)
    velocity_frame: Literal["odom", "body"]
    odom_y_sign: Literal[-1, 1]
    body_velocity_y_sign: Literal[-1, 1] | None = None
    yaw_unit: Literal["rad", "deg"]
    yaw_sign: Literal[-1, 1]
    yaw_offset_rad: FiniteFloat
    yaw_rate_unit: Literal["rad/s", "deg/s"]
    yaw_rate_sign: Literal[-1, 1]
    stamp_clock: StampClock

    @model_validator(mode="after")
    def check_body_axes(self):
        if (self.velocity_frame == "body") != (self.body_velocity_y_sign is not None):
            raise ValueError("Specify body_velocity_y_sign exactly when velocity_frame is body")
        return self

    def planar_state(self, sample: "SportState") -> dict[str, float]:
        x, y, _ = sample.position
        yaw = sample.rpy[2]
        yaw_rate = sample.yaw_speed
        yaw = radians(yaw) if self.yaw_unit == "deg" else yaw
        yaw = remainder(self.yaw_sign * remainder(yaw, tau) + remainder(self.yaw_offset_rad, tau), tau)
        yaw_rate = radians(yaw_rate) if self.yaw_rate_unit == "deg/s" else yaw_rate
        vx, vy, _ = sample.velocity
        vx *= self.velocity_scale_to_m_s
        vy *= self.velocity_scale_to_m_s
        if self.velocity_frame == "odom":
            vy *= self.odom_y_sign
            c, s = cos(yaw), sin(yaw)
            vx, vy = c * vx + s * vy, -s * vx + c * vy
        else:
            vy *= self.body_velocity_y_sign or 1
        result = {"x": x * self.position_scale_to_m, "y": y * self.position_scale_to_m * self.odom_y_sign,
                  "yaw": yaw, "vx": vx, "vy": vy, "yaw_rate": self.yaw_rate_sign * yaw_rate}
        if not all(map(isfinite, result.values())):
            raise ObservationUnavailable("AS2 odometry conversion produced a non-finite value")
        return result


@dataclass(frozen=True)
class SportState:
    position: Vector3
    velocity: Vector3
    rpy: Vector3
    yaw_speed: float
    stamp_sec: int
    stamp_nanosec: int
    received_at: float
    received_monotonic: float
    sequence: int

    @property
    def stamp(self) -> tuple[int, int]:
        return self.stamp_sec, self.stamp_nanosec


def _vector3(raw: Any) -> Vector3:
    x, y, z = map(float, raw)
    if not all(map(isfinite, (x, y, z))):
        raise ValueError("expected three finite components")
    return x, y, z


class SportStateSubscriber:
    """Keep one copied DDS sample and release the subscriber on close."""

    def __init__(self, interface: str, domain: int, *, stamp_clock: StampClock) -> None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

        self._condition = Condition()
        self._stamp_clock = stamp_clock
        self._sample: SportState | None = None
        self._error: str | None = None
        self._closed = False

        ChannelFactoryInitialize(domain, interface)
        self._subscriber = ChannelSubscriber(TOPIC, SportModeState_)
        try:
            # Parse on arrival rather than adding a second queued DDS consumer.
            self._subscriber.Init(self._receive)
        except BaseException:
            with suppress(Exception):
                self.close()
            raise

    def _receive(self, message: Any) -> None:
        received_monotonic, received_at = monotonic(), time()
        with self._condition:
            if self._closed:
                return
            try:
                sec, nanosec = message.stamp.sec, message.stamp.nanosec
                if type(sec) is not int or type(nanosec) is not int or not (
                    0 <= sec < 2**31 and 0 <= nanosec < 10**9
                ) or (sec, nanosec) == (0, 0):
                    raise ValueError("invalid source stamp")
                if self._stamp_clock == "unix" and sec + nanosec / 1e9 > received_at:
                    raise ValueError("source stamp is ahead of the host clock")
                previous = self._sample
                if previous is not None and (sec, nanosec) <= previous.stamp:
                    return
                yaw_speed = float(message.yaw_speed)
                if not isfinite(yaw_speed):
                    raise ValueError("non-finite yaw_speed")
                self._sample = SportState(
                    _vector3(message.position), _vector3(message.velocity), _vector3(message.imu_state.rpy),
                    yaw_speed, sec, nanosec, received_at, received_monotonic,
                    1 if previous is None else previous.sequence + 1,
                )
                self._error = None
            except (AttributeError, TypeError, ValueError, OverflowError) as error:
                self._error = f"Invalid AS2 DDS state: {error}"
            self._condition.notify_all()

    def read(self, *, timeout_s: float, max_age_s: float) -> SportState:
        with self._condition:
            self._condition.wait_for(
                lambda: self._closed or self._sample is not None or self._error is not None, timeout=timeout_s,
            )
            if self._closed:
                raise ObservationUnavailable("AS2 DDS subscriber is closed")
            if self._error is not None:
                raise ObservationUnavailable(self._error)
            if self._sample is None:
                raise ObservationUnavailable(f"No AS2 DDS state on {TOPIC} within {timeout_s:g}s")
            sample = self._sample
            if monotonic() - sample.received_monotonic > max_age_s:
                raise ObservationUnavailable("AS2 DDS state is stale by host receipt time")
            if self._stamp_clock == "unix":
                age = time() - (sample.stamp_sec + sample.stamp_nanosec / 1e9)
                if not 0 <= age <= max_age_s:
                    raise ObservationUnavailable("AS2 DDS source stamp is stale or ahead of the host clock")
            return sample

    def close(self) -> None:
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._condition.notify_all()
        # DDS may be waiting for an in-flight callback, so release the lock first.
        self._subscriber.Close()

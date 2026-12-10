"""Read AS2 SportModeState through the Unitree SDK2 Python DDS subscriber."""

from contextlib import suppress
from dataclasses import dataclass
from math import cos, isfinite, radians, remainder, sin, tau
from threading import Condition
from time import monotonic, time
from typing import Any, Literal

from pydantic import BaseModel, ConfigDict, Field, FiniteFloat, model_validator

TOPIC = "rt/lf/sportmodestate"
StampClock = Literal["unix", "unsynchronized", "dds_writer"]
YawRateSource = Literal["yaw_speed", "imu_gyro_z"]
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
    yaw_rate_source: YawRateSource = "yaw_speed"
    stamp_clock: StampClock

    @model_validator(mode="after")
    def check_body_axes(self):
        if (self.velocity_frame == "body") != (self.body_velocity_y_sign is not None):
            raise ValueError("Specify body_velocity_y_sign exactly when velocity_frame is body")
        return self

    def planar_state(self, sample: "SportState") -> dict[str, float]:
        x, y, _ = sample.position
        yaw = sample.rpy[2]
        if self.yaw_rate_source == "imu_gyro_z":
            if sample.imu_gyroscope is None:
                raise ObservationUnavailable("AS2 odometry sample is missing imu_state.gyroscope")
            yaw_rate = sample.imu_gyroscope[2]
        else:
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
    dds_writer_timestamp_ns: int | None = None
    imu_gyroscope: Vector3 | None = None

    @property
    def stamp(self) -> tuple[int, int]:
        return self.stamp_sec, self.stamp_nanosec

    @property
    def ordering_timestamp_ns(self) -> int:
        return self.dds_writer_timestamp_ns or (self.stamp_sec * 10**9 + self.stamp_nanosec)


def _vector3(raw: Any) -> Vector3:
    x, y, z = map(float, raw)
    if not all(map(isfinite, (x, y, z))):
        raise ValueError("expected three finite components")
    return x, y, z


def odometry_metadata(sample: SportState, convention: OdometryConvention) -> dict[str, Any]:
    """Build structured timing and raw IMU metadata for one odometry sample."""
    timing: dict[str, Any] = {
        "source_stamp": None if sample.stamp == (0, 0) else {
            "sec": sample.stamp_sec, "nanosec": sample.stamp_nanosec,
        },
        "stamp_clock": convention.stamp_clock,
        "received_at_unix": sample.received_at,
        "imu_rpy_raw": sample.rpy,
        "yaw_rate_source": convention.yaw_rate_source,
    }
    if sample.dds_writer_timestamp_ns is not None:
        timing["dds_writer_timestamp_ns"] = sample.dds_writer_timestamp_ns
    if sample.imu_gyroscope is not None:
        timing["imu_gyroscope_raw"] = sample.imu_gyroscope
    return timing


class SportStateSubscriber:
    """Keep one copied DDS sample and release the subscriber on close."""

    def __init__(
        self,
        interface: str,
        domain: int,
        *,
        stamp_clock: StampClock,
        yaw_rate_source: YawRateSource = "yaw_speed",
    ) -> None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

        self._condition = Condition()
        self._stamp_clock = stamp_clock
        self._yaw_rate_source = yaw_rate_source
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
                ):
                    raise ValueError("invalid source stamp")
                dds_writer_timestamp_ns: int | None = None
                if self._stamp_clock == "dds_writer":
                    info = getattr(message, "sample_info", None)
                    dds_writer_timestamp_ns = getattr(info, "source_timestamp", None)
                    if type(dds_writer_timestamp_ns) is not int or dds_writer_timestamp_ns <= 0:
                        raise ValueError("missing or invalid DDS writer timestamp")
                elif (sec, nanosec) == (0, 0):
                    raise ValueError("invalid source stamp")
                if self._stamp_clock == "unix" and sec + nanosec / 1e9 > received_at:
                    raise ValueError("source stamp is ahead of the host clock")
                previous = self._sample
                timestamp_ns = dds_writer_timestamp_ns or (sec * 10**9 + nanosec)
                if previous is not None and timestamp_ns <= previous.ordering_timestamp_ns:
                    return
                yaw_speed = float(message.yaw_speed)
                if not isfinite(yaw_speed):
                    raise ValueError("non-finite yaw_speed")
                raw_gyroscope = getattr(message.imu_state, "gyroscope", None)
                if self._yaw_rate_source == "imu_gyro_z":
                    if raw_gyroscope is None:
                        raise ValueError("missing imu_state.gyroscope")
                    imu_gyroscope: Vector3 | None = _vector3(raw_gyroscope)
                else:
                    imu_gyroscope = None if raw_gyroscope is None else _vector3(raw_gyroscope)
                self._sample = SportState(
                    _vector3(message.position), _vector3(message.velocity), _vector3(message.imu_state.rpy),
                    yaw_speed, sec, nanosec, received_at, received_monotonic,
                    1 if previous is None else previous.sequence + 1,
                    dds_writer_timestamp_ns=dds_writer_timestamp_ns,
                    imu_gyroscope=imu_gyroscope,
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

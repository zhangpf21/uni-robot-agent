"""Timestamped RGB source protocol and validation shared by AS2 adapters."""

from dataclasses import dataclass
from math import isfinite
from time import monotonic, time
from typing import Protocol

import numpy as np

from uni_robot_agent.services.environment.contracts import CameraDescription
from uni_robot_agent.services.environment.service import ServiceError
from uni_robot_agent.services.environment.snapshots import CameraFrame


@dataclass(frozen=True)
class RGBSample:
    rgb: np.ndarray
    captured_at_unix: float | None
    received_at_unix: float


class RGBSource(Protocol):
    """Supply RGB8 with first host receipt and, when available, exposure time.

    The source owns its decoder and must enforce the read deadline. Report
    exposure in Unix seconds using a synchronized clock, or use None for a
    diagnostic image of unknown age.
    """

    name: str
    provenance: str

    def read(self, *, timeout_s: float) -> RGBSample: ...
    def close(self) -> None: ...


def validate_rgb_source(camera: RGBSource) -> tuple[CameraDescription, dict[str, str]]:
    if not camera.name.strip() or not camera.provenance.strip():
        raise ValueError("The configured AS2 RGB source needs a camera name and provenance")
    return CameraDescription(name=camera.name, has_depth=False, has_calibration=False), {camera.name: camera.provenance}


def read_rgb_sample(camera: RGBSource, *, timeout_s: float) -> RGBSample:
    deadline = monotonic() + timeout_s
    try:
        sample = camera.read(timeout_s=timeout_s)
    except TimeoutError as error:
        raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} timed out", status=503) from error
    except Exception as error:
        raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} failed: {error}", status=503) from error
    if monotonic() > deadline:
        raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} exceeded its read deadline", status=503)
    if not isinstance(sample, RGBSample) or not isinstance(sample.rgb, np.ndarray) or (
        sample.rgb.dtype != np.uint8 or sample.rgb.ndim != 3 or sample.rgb.shape[2] != 3 or not sample.rgb.size
    ):
        raise ServiceError("rgb_unavailable", f"RGB source {camera.name!r} did not return a nonempty RGB8 frame",
                           status=503)
    return sample


def validate_rgb_frame(camera: RGBSource, sample: RGBSample, *, max_rgb_age_s: float) -> tuple[CameraFrame, float | None]:
    captured_at, received_at = sample.captured_at_unix, sample.received_at_unix
    now = time()
    if not (isinstance(received_at, (int, float)) and isfinite(received_at) and 0 < received_at <= now):
        raise ServiceError("rgb_unavailable", "RGB host receipt timestamp is invalid", status=503)
    if captured_at is None:
        if now - received_at > max_rgb_age_s:
            raise ServiceError("rgb_unavailable", "RGB frame is stale by host receipt time", status=503)
    else:
        if not (isinstance(captured_at, (int, float)) and isfinite(captured_at) and 0 < captured_at <= received_at):
            raise ServiceError("rgb_unavailable", "RGB acquisition timestamp is invalid", status=503)
        if now - captured_at > max_rgb_age_s:
            raise ServiceError("rgb_unavailable", "RGB frame is stale by acquisition time", status=503)
    frame = CameraFrame(rgb=sample.rgb, calibration={
        "status": "unavailable", "source": camera.provenance,
        "rgb_timestamp_unix": captured_at, "received_at_unix": received_at,
        "rgb_freshness": "unverified" if captured_at is None else "age_checked",
    }).freeze()
    return frame, captured_at

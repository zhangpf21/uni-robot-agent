"""AS2 physics and NORMAL_WALK through a local unitree-mujoco-web service."""

from base64 import b64decode
from concurrent.futures import ThreadPoolExecutor
from contextlib import ExitStack, suppress
from io import BytesIO
from importlib.resources import files
import json
from pathlib import Path
from urllib.parse import urlsplit
from zipfile import ZipFile

import numpy as np
from PIL import Image

from .driver import BaseMeasurement, SimulatedFrame

_PAGE = """<!doctype html>
<html lang="en">
<meta charset="utf-8">
<title>AS2 simulated front camera</title>
<div id="front" style="width: 640px; height: 360px"></div>
<script type="module" src="./camera.js"></script>
</html>
"""
_ISOLATION_HEADERS = {
    "Cross-Origin-Opener-Policy": "same-origin",
    "Cross-Origin-Embedder-Policy": "require-corp",
}


def _validate_inputs(url: str, pack: Path) -> str:
    parsed = urlsplit(url)
    if (
        parsed.scheme != "http" or parsed.hostname not in {"localhost", "127.0.0.1", "::1"}
        or parsed.username is not None or parsed.password is not None
        or parsed.path not in {"", "/"} or parsed.query or parsed.fragment
    ):
        raise ValueError("The MuJoCo web service must be a loopback HTTP origin")
    with ZipFile(pack) as archive:
        manifest = json.loads(archive.read("pack.json"))
        if manifest.get("robot") != "as2" or manifest.get("baseName") != "normal_walk/3_normal_walk":
            raise ValueError("Use the individual AS2 NORMAL_WALK policy pack")
    return url.rstrip("/") + "/__uni_robot_agent_as2/"


class MuJoCoWebAS2Driver:
    """Own an isolated Chrome session and serialize its browser API calls."""

    simulator = "mujoco"
    supports_velocity_leases = True

    def __init__(self, *, url: str, policy_pack: Path) -> None:
        self._url = _validate_inputs(url, policy_pack)
        self._owner = ThreadPoolExecutor(max_workers=1, thread_name_prefix="as2-mujoco-web")
        self._closed = False
        try:
            self._owner.submit(self._start, policy_pack.resolve()).result()
        except BaseException:
            self._owner.shutdown(wait=True, cancel_futures=True)
            raise

    def _start(self, policy_pack: Path) -> None:
        from playwright.sync_api import TimeoutError as PlaywrightTimeout
        from playwright.sync_api import sync_playwright

        script = files(__package__).joinpath("mujoco_web.js").read_text(encoding="utf-8")
        with ExitStack() as cleanup:
            browser_host = cleanup.enter_context(sync_playwright())
            browser = browser_host.chromium.launch(
                channel="chrome", headless=True, args=["--use-angle=swiftshader", "--enable-unsafe-swiftshader"],
            )
            cleanup.callback(browser.close)
            context = browser.new_context(viewport={"width": 640, "height": 360}, device_scale_factor=1)
            cleanup.callback(context.close)
            self._page = page = context.new_page()
            page.route(self._url, lambda route: route.fulfill(
                status=200, content_type="text/html", body=_PAGE, headers=_ISOLATION_HEADERS,
            ))
            page.route(self._url + "camera.js", lambda route: route.fulfill(
                status=200, content_type="text/javascript", body=script, headers=_ISOLATION_HEADERS,
            ))
            page.route(self._url + "normal-walk.zip", lambda route: route.fulfill(
                status=200, content_type="application/zip", path=policy_pack, headers=_ISOLATION_HEADERS,
            ))
            page.goto(self._url, wait_until="domcontentloaded", timeout=30_000)
            try:
                page.wait_for_function("() => window.as2Mujoco?.ready || window.as2Mujoco?.failure", timeout=35_000)
            except PlaywrightTimeout as error:
                raise RuntimeError("The AS2 MuJoCo worker did not provide a live NORMAL_WALK pose") from error
            if failure := page.evaluate("() => window.as2Mujoco.failure"):
                raise RuntimeError(f"MuJoCo startup failed: {failure}")
            self._timeout_error = PlaywrightTimeout
            self._cleanup = cleanup.pop_all()

    def measured_state(self) -> BaseMeasurement:
        measurement = self._owner.submit(self._page.evaluate, "() => window.as2Mujoco.state()").result()
        return BaseMeasurement(**measurement["base"])

    def step_velocity(self, vx: float, vy: float, yaw_rate: float, dt: float) -> None:
        # The MuJoCo worker advances its own physics clock.
        self._owner.submit(self._page.evaluate, "(v) => window.as2Mujoco.velocity(v)", [vx, vy, yaw_rate]).result()

    def stop(self) -> bool:
        return self._owner.submit(self._stop_on_owner).result()

    def _stop_on_owner(self) -> bool:
        sent_at = self._page.evaluate("() => window.as2Mujoco.stop()")
        if sent_at is None:
            return False
        try:
            self._page.wait_for_function("(t) => window.as2Mujoco.stoppedAfter(t)", arg=sent_at, timeout=4_000)
        except self._timeout_error:
            return False
        return True

    def capture_frame(self) -> SimulatedFrame:
        frame = self._owner.submit(self._page.evaluate, "() => window.as2Mujoco.capture()").result()
        prefix, payload = frame["image"].split(",", 1)
        if prefix != "data:image/png;base64":
            raise RuntimeError("The MuJoCo front camera did not return PNG")
        with Image.open(BytesIO(b64decode(payload, validate=True))) as image:
            rgb = np.array(image.convert("RGB"))
        return SimulatedFrame(BaseMeasurement(**frame["base"]), rgb, frame["received_at"], frame["simulation_time_s"])

    def capture_rgb(self) -> np.ndarray:
        return self.capture_frame().rgb

    def _close_on_owner(self) -> None:
        try:
            with suppress(Exception):
                self._page.evaluate("() => window.as2Mujoco.stop()")
        finally:
            self._cleanup.close()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._owner.submit(self._close_on_owner).result()
        finally:
            self._owner.shutdown(wait=True, cancel_futures=True)

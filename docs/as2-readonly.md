# AS2 read-only bring-up on Ubuntu

[简体中文](as2-readonly.zh-CN.md)

The `unitree` AS2 environment backend subscribes to high-level odometry. Run
the planner with `--tool-profile readonly`. The service rejects primitive and
device commands, previews and interrupts before reaching the backend. Finish
and shutdown release the subscriber and any configured camera. The SDK's DDS
factory is process-global, so run one service per robot/interface and stop the
process before changing DDS interface or domain. The default `mock` backend
still supports the original direct navigation and rendered front camera.

## Continuous visual search in Mock

Start a Mock service with velocity leases enabled. The initial heading below
keeps the orange marker out of the first frame.

```bash
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend mock --continuous-motion --mock-start-yaw -1 \
  --run-id as2-continuous --robot-id as2-mock \
  --task 'Find the ORANGE marker by inspecting fresh frames while moving. Stop when it is visible, then finish.' \
  --output-dir runs/as2-continuous-service
```

In another terminal, use a model with image input and tool calling.

```bash
python -m uni_robot_agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile continuous --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --run-id as2-continuous --robot-id as2-mock \
  --output-dir runs/as2-continuous-planner
```

`set_base_velocity` starts or updates a forward velocity lease. A turn takes
effect for `turn_duration_s`, then the base continues straight until the lease
expires unless renewed. The Mock controller runs independently of service
requests, so `capture_scene` can render fresh RGB with a matching moving pose.
The lease is limited to 15 seconds. `stop_base`, `finish`, shutdown and expiry
stop the base. The lease receipt acknowledges the velocity update.

For acceptance, check the initial frame, a moving frame that shows the target,
and a successful `stop_base` result with `vx: 0` and `stop_confirmed: true`
in `trajectory.jsonl`. Use a fresh output directory for each run. This profile
is available on simulation backends with `--continuous-motion`.

## Run the same search in MuJoCo

Start the [unitree-mujoco-web](https://github.com/legion1581/unitree-mujoco-web)
development server on loopback. The adapter was validated against commit
`d0dc356b9f2e216577eba19049fdf71ec0c9a3c4` with `npm install` and
`npm run dev -- --host 127.0.0.1 --port 5173` in that checkout. Install the
`as2-mujoco` extra in the service's Python environment and make Google Chrome
available. Extract the individual `normal_walk_3_normal_walk.zip` from the AS2
bundle linked in the project's README and set `AS2_POLICY_PACK` to that file.
The Python service starts an isolated Chrome session and reuses the upstream
MuJoCo worker and its [NORMAL_WALK controller](https://github.com/legion1581/unitree-mujoco-web/blob/d0dc356b9f2e216577eba19049fdf71ec0c9a3c4/docs/AS2_FIRMWARE_POLICIES.md).

```bash
python -m pip install -e '.[as2-mujoco]'
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend mujoco --continuous-motion --mujoco-web-url http://127.0.0.1:5173 \
  --mujoco-policy-pack "$AS2_POLICY_PACK" --run-id as2-mujoco --robot-id as2-mujoco \
  --task 'Capture a resting front frame, then crawl forward at 0.12 m/s during a 2 s left sweep at 0.55 rad/s. Inspect fresh moving front frames and continue the sweep if needed. Stop, confirm the stop, and finish when you see ORANGE.' \
  --output-dir runs/as2-mujoco-service
```

```bash
python -m uni_robot_agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile continuous --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --run-id as2-mujoco --robot-id as2-mujoco \
  --output-dir runs/as2-mujoco-planner
```

The task uses two fixed visual signs and a forward camera attached to the
simulated base pose. Each PNG and its odometry use the same physics tick,
recorded as `state.metadata.simulation_time_s`. Commands are tracked by the
walking policy. `stop_base` zeros the setpoint and checks measured planar
speed below 0.035 m/s and yaw rate magnitude below 0.08 rad/s before
confirming the stop. A browser-side timeout zeros the setpoint if updates
from the adapter stop arriving. For acceptance, compare the two camera
frames and the measured state in `trajectory.jsonl`. Use `GET /device-state`
for the terminal state because `/snapshots/latest` returns the last saved
observation, which can be a moving frame.

## Runtime flow

```text
AS2 odometry → Unitree SDK2 / DDS → AS2 environment service
Configured camera → RGB frame   → AS2 environment service
Codex → capture_scene → AS2 environment service → snapshot → Codex
```

1. **Start the service.** With `--backend unitree`, the service opens the DDS
   subscriber on the selected interface. It waits for valid odometry, captures
   an initial observation and saves it as record `0` before serving requests.
2. **Receive and normalize odometry.** While the service is open, it keeps the
   latest valid DDS sample. Reads check its age and convert the position,
   heading and velocities using the confirmed firmware settings. Duplicate
   or older source stamps leave the latest sample and its receipt time intact.
3. **Connect the agent.** Start Codex with `--integration as2`,
   `--tool-profile readonly` and the service URL. The agent gets the environment
   description and initial state with the task.
4. **Capture or review an observation.** `capture_scene` takes and saves a new
   snapshot using recent odometry and, when configured, a fresh RGB frame.
   The tool delivers the RGB image to Codex as an image attachment. Without a
   camera, the snapshot contains state only. A stale reading or frame causes
   the capture to fail. `view_env_state` reads an existing record. `step=0`
   selects the initial record and `step=-1` selects the most recent saved record.
5. **Answer and finish.** Codex reports what it observed and invokes `finish`.
   The service saves the outcome and closes the DDS subscriber and any camera
   connection. The read-only backend ends the episode without sending a stop
   command to the robot.

## Ethernet and SDK

1. Use an AS2 variant and firmware with secondary development enabled. Connect
   the Ubuntu host's dedicated Ethernet interface to the AS2 RJ45 port marked
   `[3]`. Set the host's IPv4 address and subnet using the AS2 setup guide and
   the actual station configuration. Use a free host address. The guide uses
   `192.168.123.161` as the robot address. Check `ip -br addr` and then run
   `ping -I "$AS2_IFACE" -c 5 "$AS2_IP"` with both variables set for your station.
   Confirm that DDS discovery and multicast can pass on that interface.
   [Unitree AS2 Quick Development](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/quick_development)
2. Use a Python 3.11+ virtual environment for the harness. Install the harness
   and the firmware-compatible Unitree SDK2 Python checkout in that environment.
   The reviewed SDK revision is `814556d15970dd2ecf1c9984e845ca02ab07e206`.
   If Cyclone DDS cannot be located during installation, build the native
   Cyclone DDS release per the SDK README and set `CYCLONEDDS_HOME` before
   installing. Record the selected SDK commit, Cyclone DDS version and robot
   firmware in your acceptance notes. [Unitree SDK2 Python installation](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/README.md)

```bash
python -m pip install -e .
python -m pip install -e "$UNITREE_SDK2_PYTHON_DIR"
```

## Probe DDS without sending motions

Set `AS2_IFACE` and run the probe below from the harness environment. The
vendor Python example and AS2 high-level documentation identify
`rt/lf/sportmodestate` as the 20 Hz state topic, carried as
`unitree_go.msg.dds_.SportModeState_`. Use the deployment's DDS domain if it
differs from the vendor example's `0`. Check that source stamps advance and
the readings are finite. If discovery works but state is absent, confirm the
firmware's telemetry availability with Unitree. [AS2 high-level states](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/sport_client_interface), [SDK2 Python AS2 subscriber](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/example/as2/sport/as2_sport_state.py)

```bash
python - "$AS2_IFACE" <<'PY'
import sys
from time import sleep
from uni_robot_agent.integrations.as2.environment.odometry import SportStateSubscriber

reader = SportStateSubscriber(sys.argv[1], 0, stamp_clock="unsynchronized")
try:
    for _ in range(5):
        print(reader.read(timeout_s=3, max_age_s=1))
        sleep(0.25)
finally:
    reader.close()
PY
```

## Confirm the firmware's odometry convention

The AS2 guide identifies `position` as odometry XYZ and `velocity` as XYZ
velocity. SDK2 IDL also defines `imu_state.rpy`, `yaw_speed`, and
`stamp.sec`/`stamp.nanosec`. Before publishing normalized state, obtain the
frame and units for these specific **feedback** fields from Unitree for your
firmware. The guide's body-frame `Move` argument units describe command
inputs. [AS2 high-level states](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/sport_client_interface), [SportModeState IDL](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/idl/unitree_go/msg/dds_/_SportModeState_.py)

Create a JSON file with the confirmed fields below. There are no firmware
defaults for this file. The supported mapping requires raw component 0 to
be the relevant positive X, and component 1 to be Y with the configured
sign. Confirm that `rpy[2]` represents heading of the base in the position
frame up to the configured sign and fixed offset. Field order or mounting
differences outside that mapping require a conversion change before use.

| JSON field | Deployment value |
| --- | --- |
| `position_scale_to_m`, `velocity_scale_to_m_s` | Positive multipliers from the raw distance/speed units to metres and m/s |
| `velocity_frame` | `"odom"` if expressed in the same axes as position, or `"body"` if expressed in the base axes |
| `odom_y_sign` | `1` to preserve source odometry Y, `-1` to flip it into the right-handed odom frame |
| `body_velocity_y_sign` | For `"body"`, `1` for raw left-positive, `-1` for raw right-positive. Omit for `"odom"` |
| `yaw_unit`, `yaw_sign`, `yaw_offset_rad` | `"rad"` or `"deg"`, `1` or `-1`, and the additive offset after sign conversion. Normalized heading is CCW from odom +X |
| `yaw_rate_unit`, `yaw_rate_sign`, `yaw_rate_source` | `"rad/s"` or `"deg/s"`, `1` or `-1` to produce CCW-positive `yaw_rate`, and optional source `"yaw_speed"` (default) or `"imu_gyro_z"` (reads `imu_state.gyroscope[2]` when `SportModeState.yaw_speed` stays zero) |
| `stamp_clock` | `"unix"` for a source acquisition clock verified to align with the host Unix clock, `"unsynchronized"` for an advancing payload stamp without alignment, or [`"dds_writer"`](#dds-writer-timestamps) when payload `stamp` is always zero |

The service publishes `x/y/yaw` in odom and `vx/vy` along body forward/left.
For odom-frame velocity it applies the inverse planar heading rotation.
`measured_at` records host receipt, with the raw source stamp and IMU RPY in
state metadata. Duplicate or older stamps never renew freshness. A firmware
clock reset requires a new backend process. Unsynchronized mode can detect
loss of recent receipt and lack of stamp progress, while buffered samples with
advancing stamps may still be delayed upstream. Synchronized acquisition time
enables an end-to-end DDS age check. A stamp ahead of the host clock is rejected
without advancing the last accepted stamp, so live polling can resume when
a valid newer sample arrives. Confirm stamp progression and semantics,
position origin/reset behavior, yaw alignment and velocity frame before
accepting normalized telemetry. A stationary probe alone cannot establish
axis direction, rotation sign or moving speed scale.

### DDS writer timestamps

For firmware that leaves `SportModeState.stamp` at zero, verify that the DDS
writer timestamps advance steadily and set `stamp_clock` to `"dds_writer"` in
the odometry configuration. The subscriber uses DDS writer timestamps to reject
duplicate and older publications, with the host receipt age limit still in
effect. `/device-state` exposes `dds_writer_timestamp_ns` in the odometry
metadata and shows `source_stamp` as `null` for a zero payload stamp. The writer
clock can differ from the host clock and measures publication timing rather than
synchronized sensor acquisition age, so in `--enable-motion` mode stop
confirmation relies on two distinct advancing publications received after the
`StopMove` acknowledgement (the same host-receipt cutoff as `"unsynchronized"`).

## Start the episode and check observations

```bash
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend unitree --network-interface "$AS2_IFACE" \
  --odometry-convention "$AS2_ODOMETRY_JSON" \
  --run-id as2-odom --robot-id "$AS2_ROBOT_ID" --task 'Report measured odometry and its source.' \
  --output-dir runs/as2-odom-service
```

The server binds to loopback on port `18795` by default and writes the first
observation before accepting requests. Use a fresh output directory per episode.
Defaults are a two-second first-sample/read timeout and one-second age limits.
Inspect `GET /info` for the declared capabilities and use repeated
`GET /device-state` requests for live odometry. Verify `state_version` and the
selected timestamp in `metadata.odometry` advance. An unavailable live measurement
returns HTTP 503. After `finish`, `GET /device-state` returns the last
successfully read odometry with `ended: true` and its original measurement time.
`GET /records?index=0` and `/snapshots/latest` are archived
records and retain their original timestamps. With no RGB source the planner's
`capture_scene` publishes fresh state and `view_env_state` reads archived state.

```bash
curl -fsS http://127.0.0.1:18795/info | python -m json.tool
curl -fsS http://127.0.0.1:18795/device-state | python -m json.tool
curl -fsS 'http://127.0.0.1:18795/records?index=0' | python -m json.tool
```

## Camera and visual acceptance

Unitree documents a head camera for video and publishes an AS2 multimedia
chapter with a receive-only H.264 UDP/RTP example and a JPEG snapshot RPC.
Its AS2-specific C++ JPEG example explicitly uses `go2::VideoClient`; the
SDK2 Python implementation with that namespace returns a status and image
bytes. The examples do not establish capture timestamps, caching behavior or
clock synchronization on this firmware. The reviewed Python RPC client has no
public close method. Use the built-in JPEG source for diagnostics and a
timestamped source for visual acceptance. App video availability is independent
of this service. [AS2 camera hardware](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/about_as2), [AS2 multimedia interfaces](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/Multimedia_Services), [SDK2 Python VideoClient](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/go2/video/video_client.py)

With the Unitree-documented GStreamer plugins installed, a separate
receive-only visual probe can check for the documented stream. Confirm
the multicast group and port for your firmware. This probe checks video
availability and orientation. It does not establish when a frame was acquired.

```bash
timeout --signal=INT 12s gst-launch-1.0 \
  udpsrc address=230.1.1.1 port=1720 multicast-iface="$AS2_IFACE" \
  ! 'application/x-rtp,media=video,encoding-name=H264' \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink
```

To run model acceptance, configure a site-provided source by adding
`--rgb-source "$AS2_RGB_SOURCE"` to the server command. Set the variable to
the installed Python `module:factory` for the verified source. Its zero-argument
factory returns an [`RGBSource`](../uni_robot_agent/integrations/as2/environment/camera.py)
with a descriptive camera `name`, actual `provenance`, bounded `read(timeout_s=…)`
and `close()`. Return `RGBSample` with an H×W×3 `uint8` RGB image, synchronized
acquisition time and first host receipt time, both Unix seconds. An external
camera requires an external name and provenance. The frame is uncalibrated RGB
only. The backend rejects missing, malformed, timed-out or stale frames and
publishes the two timestamps separately. It does not establish sensor pairing
between an RGB image and nearby odometry.

With the robot stationary, place a conspicuous marker on the **image left**,
then the **image right**, then remove it. For each case start a new service
episode with a unique run ID and output directory. Use the same `AS2_RUN_ID`
for the environment service and its planner invocation. Run the same instruction
each time and keep the expected result out of the prompt. The planner invocation
requires an authorized Codex model account and is for later acceptance.

```bash
uni-robot-agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile readonly --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --robot-id "$AS2_ROBOT_ID" \
  --run-id "$AS2_RUN_ID" --output-dir "runs/$AS2_RUN_ID-planner" \
  --instruction 'Call capture_scene. Based on the new image, report whether the marker is on image left, image right, or absent. Then finish.'
```

Expect `left`, `right`, and `absent` in the respective trials. Check the
attached image and its provenance, acquisition time, and receipt time in the
snapshot manifest. Save the host server log, `config.json`, `artifacts/`,
planner `trajectory.jsonl` and `result.json`, and the raw DDS probe output.
Check that the episode finished with no commands and `task_success: null`.
The side/absence comparison is human acceptance evidence. Built-in-camera
source availability, fresh acquisition timing, orientation, shutdown and live
DDS behavior remain to be tested on the actual hardware.

## Physical bounded direct motion (`--enable-motion`)

`--backend unitree` stays read-only by default. Pass `--enable-motion` to opt
in to bounded physical `direct` navigation (`move_base`, `stop_base`,
`get_base_state`, `capture_scene`, `finish`) using the Unitree SDK2 AS2 sport
RPCs and DDS request and response types.

Safety boundaries and operator preconditions:

- **No automatic posture changes.** Startup and every `move_base` command run a
  preflight check via the `GetState` RPC and fresh DDS odometry. Startup also
  requires stationary odometry. The service never sends `BalanceStand()`,
  `StandUp()`, `StandDown()`, or `Damp()`.
  Put the AS2 into an allowed walkable FSM (default: FSM `3` / `NORMAL_WALK`;
  override with `--allowed-fsm-ids`) using the physical controller before
  starting the service, and keep the physical remote controller ready to take
  over or E-stop at all times.
- **Conservative physical clamps.** Defaults are `min_vx = -0.20 m/s`,
  `max_vx = 0.30 m/s`, `max_vy = 0.20 m/s`, `max_yaw_rate = 0.50 rad/s`, and
  `max_segment_duration_s = 1.5 s` (configurable via `--min-vx`, `--max-vx`,
  `--max-vy`, `--max-yaw-rate`, `--max-segment-duration-s`, up to the hard
  adapter ceilings). Continuous `--continuous-motion` velocity leases remain
  simulation-only.
- See [timing, stop confirmation and operator recovery](#physical-timing-stop-confirmation-and-operator-recovery)
  for the physical execution and receipt contract.
- Use a timestamped `--rgb-source` for visual navigation. The optional
  `--video-client` provides [diagnostic JPEG images](#jpeg-timing) and is
  mutually exclusive with `--rgb-source`. With neither flag, the service
  runs odometry-only without advertising a camera.

```bash
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend unitree --enable-motion --rgb-source "$AS2_RGB_SOURCE" \
  --network-interface "$AS2_IFACE" \
  --odometry-convention "$AS2_ODOMETRY_JSON" \
  --run-id as2-real-direct --robot-id "$AS2_ROBOT_ID" \
  --task 'Inspect the front camera, make one slow 0.15 m/s forward step for 1.0 s only if the path ahead is clear, verify stop confirmation, then finish.' \
  --output-dir runs/as2-real-direct-service
```

```bash
uni-robot-agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile direct --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --robot-id "$AS2_ROBOT_ID" \
  --run-id as2-real-direct --output-dir runs/as2-real-direct-planner
```

CPU tests with injected fakes verify protocol receipts, preflight refusal,
limit clamping, interruption, and failure handling; they are not evidence of
physical-hardware behavior. Validate on-robot odometry axes, command signs,
stopping thresholds, and clear workspace before running an autonomous planner.

### Physical timing, stop confirmation and operator recovery

The service targets 20 Hz for `Move`. Each write and reply wait uses the
remaining segment time, capped by `--rpc-timeout-s` for each reply. On deadline
or interruption, `StopMove` uses the same DDS writer and can publish while a
`Move` reply is pending. An interrupt also cancels requests still in preflight.
`duration_executed_s` records the host motion loop's elapsed time. The receipt
also records the requested duration and any overrun. A missing movement reply
reports uncertain execution and leaves the request receipt available for
inspection. The deadlines govern host commands. Physical deceleration depends
on firmware, transport, and the robot.

After a successful `StopMove` acknowledgement, the service requires two distinct
new odometry samples below `0.035 m/s` planar speed and `0.08 rad/s` absolute yaw
rate within `--stop-timeout-s` (default `2.0 s`). With a synchronized clock it also
requires a source timestamp after the acknowledgement. There are up to three
`StopMove` attempts for RPC failures. If the stop is unconfirmed or execution is
uncertain, the service rejects further motion with operator recovery required.
An unconfirmed stop allows repeat stop and read-only queries. With usable odometry
and a live episode, fresh capture also remains available. Even a successful
repeat stop leaves motion locked. After verifying the robot is stopped and in an
allowed walkable FSM, an operator must start a fresh motion service.

### Terminal odometry

After `finish`, the physical motion service reports a measured `final_pose`
only when DDS odometry was received after the final stop request. For a
synchronized Unix source clock, acquisition must also follow that request.
If a current measurement is unavailable, `final_pose` is `null`. In this case,
`final_pose_status` is `stale` when a previous observation exists and
`unavailable` when there is no odometry history.
For stale odometry, `last_known_pose` preserves the previous pose and its
original `measured_at`. The terminal `/device-state` marks the base's
`odometry_status` as `stale` and sets current pose, velocity and `stopped` to
`null`. `stop_confirmed` reports the separate result of the stop procedure.
Shutdown retries leave the published terminal record intact.

### JPEG timing

On `--backend unitree`, `--video-client` requests front JPEG images through
`VideoClient.GetImageSample()`. The RPC supplies bytes and a status. The
service records `received_at_unix` after receipt, leaves `rgb_timestamp_unix`
as `null`, and reports `rgb_freshness: unverified` in the camera metadata of
both snapshots and scene-tool results. The snapshot's `captured_at` then
records odometry receipt time. This metadata distinguishes a responsive JPEG
RPC from an exposure of known age, including when the RPC returns a cached
image. Closing the source prevents further reads.

For a source with known exposure time, `--max-rgb-age-s` checks that time and
the camera reports `rgb_freshness: age_checked` at snapshot publication. For a
diagnostic frame without an exposure timestamp, the age limit applies only to
host receipt. Use a source with verified exposure timestamps for current
clearance decisions. Older JPEG records from before this contract may report
the RPC start time in `rgb_timestamp_unix` and should be read as diagnostics.

## Local regression

Run `python -m pytest -q tests/test_as2_readonly.py` in the development
worktree containing the ignored local test file. It injects shaped DDS messages
and PNG-derived fixture frames through the existing service, artifact mirror,
scene tool and MCP image encoder. It requires no SDK, robot, or model API.

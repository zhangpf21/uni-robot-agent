# AS2 在 Ubuntu 上的只读接入指南

[English](as2-readonly.md)

AS2 环境服务的 `unitree` 后端订阅宇树的高层里程计。运行 Agent 时使用
`--tool-profile readonly`。环境服务会在调用底层驱动前拒绝运动、预览和中断
请求。会话结束或服务关闭时，程序释放 DDS 订阅和已配置的相机连接。

SDK 的 DDS 工厂在进程内共享。每台机器人及其网卡使用独立的服务进程，
更换 DDS 网卡或域之前先关闭该进程。默认的 `mock` 后端支持原有的直接
导航和模拟前摄。

## 在 Mock 中连续移动并搜索目标

用下面的命令启动启用了速度租约的 Mock 服务。示例的初始朝向会让橙色目标
处于第一帧的画面外。

```bash
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend mock --continuous-motion --mock-start-yaw -1 \
  --run-id as2-continuous --robot-id as2-mock \
  --task 'Find the ORANGE marker by inspecting fresh frames while moving. Stop when it is visible, then finish.' \
  --output-dir runs/as2-continuous-service
```

在另一个终端连接 Agent，把 `AS2_MODEL` 设为支持图像输入和工具调用的模型。

```bash
python -m uni_robot_agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile continuous --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --run-id as2-continuous --robot-id as2-mock \
  --output-dir runs/as2-continuous-planner
```

`set_base_velocity` 启动或更新限时前进指令。转向持续 `turn_duration_s`，
然后底盘继续直行，直到租约到期或收到新指令。Mock 控制器独立于服务请求
运行，因此 `capture_scene` 可以在移动中生成新图，并保存与画面对应的位姿。
租约最长 15 秒。调用 `stop_base`、调用 `finish`、关闭服务或租约到期都会
使底盘停下。租约回执确认速度指令已被接受。

验收时对照初始画面、找到目标时的移动帧，以及 `trajectory.jsonl` 中
`stop_base` 返回的 `vx: 0` 和 `stop_confirmed: true`。每次使用新的输出目录。
这个配置在启用了 `--continuous-motion` 的仿真后端上可用。

## 在 MuJoCo 中运行同一个搜索任务

先在本机回环地址启动 [unitree-mujoco-web](https://github.com/legion1581/unitree-mujoco-web)
开发服务。适配器在提交 `d0dc356b9f2e216577eba19049fdf71ec0c9a3c4` 上通过验证。
在该检出目录运行 `npm install` 和 `npm run dev -- --host 127.0.0.1 --port 5173`。
在服务的 Python 环境安装 `as2-mujoco` 扩展，并安装 Google Chrome。将项目
README 所链接的 AS2 策略包里的 `normal_walk_3_normal_walk.zip` 单独提取，
把 `AS2_POLICY_PACK` 设为这个文件的路径。Python 服务会启动独立的 Chrome
会话，复用上游 MuJoCo 运行器和
[NORMAL_WALK 步态控制器](https://github.com/legion1581/unitree-mujoco-web/blob/d0dc356b9f2e216577eba19049fdf71ec0c9a3c4/docs/AS2_FIRMWARE_POLICIES.md)。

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

场景有两块固定的视觉标志牌，以及一个随仿真机身运动的前摄。每张 PNG 和
里程计取自同一个物理仿真时刻，记录在 `state.metadata.simulation_time_s`。
步态控制器跟踪上层给的速度指令。`stop_base` 清零目标速度后，会在实测
平面速度低于 0.035 m/s、偏航角速度绝对值低于 0.08 rad/s 时确认停车。
浏览器端在收不到速度更新时也会自动把目标速度清零。验收时对照两张
前摄图和 `trajectory.jsonl` 中的实测状态。用 `GET /device-state` 获取终态，
`/snapshots/latest` 返回上次保存的观测，可能仍是移动中的一帧。

## 完整运行流程

```text
AS2 里程计 → 宇树 SDK2 / DDS → AS2 环境服务
已配置的相机 → RGB 帧        → AS2 环境服务
Codex → capture_scene → AS2 环境服务 → 观测快照 → Codex
```

1. **启动环境服务。** 使用 `--backend unitree` 后，服务在选定的网卡上建立 DDS
   订阅。收到有效的里程计后，服务采集初始观测并保存为第 `0` 条记录，再开始接受请求。
2. **接收并转换里程计。** 服务运行时持续接收 DDS 报文，保留最新的有效样本。
   每次读取会检查数据是否过期，并按已确认的固件约定转换位置、航向和速度。
   重复或乱序的源时间戳不会覆盖最新样本，也不会刷新它的接收时间。
3. **连接 Agent。** 通过 `--integration as2`、`--tool-profile readonly` 和服务地址
   启动 Codex。Agent 会收到任务、环境说明和初始状态。
4. **采集或查看观测。** `capture_scene` 用最新有效的里程计生成并保存新快照。
   已配置相机时，服务还会取一帧新鲜的 RGB 图像，工具将图像以附件形式交给
   Codex。只接里程计时，快照只包含状态。里程计或图像过期时，采集会报错。
   `view_env_state` 读取已保存的记录。`step=0` 查看初始记录，`step=-1`
   查看最近一次保存的记录。
5. **回答并结束。** Codex 报告它观察到的结果，再调用 `finish`。服务保存结果，
   关闭 DDS 订阅和相机连接。只读后端的结束流程只处理会话和资源释放，
   不向机器人发送停车指令。

## 网口和 SDK

1. 使用开放了二次开发的 AS2 版本和固件。用网线连接 Ubuntu 主机的专用网卡
   和 AS2 上标记为 `[3]` 的 RJ45 接口。根据 AS2 接入指南和现场网络配置给
   主机设置 IPv4 地址及子网，选择一个未使用的主机地址。指南中的机器人
   地址示例为 `192.168.123.161`。用 `ip -br addr` 检查网卡，设置
   `AS2_IFACE` 和 `AS2_IP` 后运行 `ping -I "$AS2_IFACE" -c 5 "$AS2_IP"`。
   确认该网卡支持当前配置下的 DDS 发现和组播。
   [宇树 AS2 快速开发指南](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/quick_development)
2. 用 Python 3.11 或更新版本创建虚拟环境。在同一个环境安装
   `uni-robot-agent` 和与实机固件兼容的宇树 SDK2 Python。代码核对时采用的 SDK
   提交是 `814556d15970dd2ecf1c9984e845ca02ab07e206`。如果安装时找不到
   Cyclone DDS，请按 SDK 的 README 编译对应的 Cyclone DDS 原生库，并在安装前
   设置 `CYCLONEDDS_HOME`。验收时记录 SDK 提交、Cyclone DDS 版本和机器人固件版本。
   [宇树 SDK2 Python 安装说明](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/README.md)

```bash
python -m pip install -e .
python -m pip install -e "$UNITREE_SDK2_PYTHON_DIR"
```

## 只读探测 DDS

设置 `AS2_IFACE` 后，在项目的 Python 环境运行下方探测。宇树 Python 示例和
AS2 高层状态文档列出的 20 Hz 状态主题是 `rt/lf/sportmodestate`，消息类型为
`unitree_go.msg.dds_.SportModeState_`。现场 DDS 域与示例的 `0` 不同时，把
探测脚本里的域替换成实际值。查看源时间戳是否递增，读数是否为有限数值。
如果能发现设备但收不到状态，请向宇树确认该固件是否发布此主题。
[AS2 高层状态文档](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/sport_client_interface) ·
[SDK2 Python AS2 订阅示例](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/example/as2/sport/as2_sport_state.py)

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

## 确认固件的里程计约定

AS2 指南将 `position` 描述为里程计 XYZ 坐标，将 `velocity` 描述为 XYZ 速度。
SDK2 消息定义还包含 `imu_state.rpy`、`yaw_speed` 和
`stamp.sec`、`stamp.nanosec`。启动归一化服务前，向宇树确认对应固件的
**反馈字段**使用什么坐标系和单位。指南中 `Move` 的机身坐标系参数描述的是
命令输入。
[AS2 高层状态文档](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/sport_client_interface) ·
[SportModeState 消息定义](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/idl/unitree_go/msg/dds_/_SportModeState_.py)

把实机确认的值写进 JSON 文件。这个文件需要按固件填写。当前转换要求原始
第 0 个分量对应所需的正 X 轴，第 1 个分量对应 Y 轴且符号可配置。还要确认
`rpy[2]` 经过配置的符号和固定偏移转换后，表示底盘在位置坐标系里的航向。
如果原始字段顺序或安装方向超出了这个映射范围，需要先调整转换实现。

| JSON 字段 | 应填写的值 |
| --- | --- |
| `position_scale_to_m`、`velocity_scale_to_m_s` | 两个正比例系数，将原始距离和速度分别换算为米和米每秒。 |
| `velocity_frame` | 速度与位置采用同一坐标轴时填 `"odom"`，速度沿底盘坐标轴表达时填 `"body"`。 |
| `odom_y_sign` | 保持源里程计的 Y 方向填 `1`，需要翻转 Y 轴以符合右手里程计坐标系时填 `-1`。 |
| `body_velocity_y_sign` | 仅在 `velocity_frame` 为 `"body"` 时填写。原始速度向左为正填 `1`，向右为正填 `-1`。 |
| `yaw_unit`、`yaw_sign`、`yaw_offset_rad` | 分别填写 `"rad"` 或 `"deg"`、`1` 或 `-1`，以及符号转换后加上的固定偏移（弧度）。转换后的航向以里程计正 X 轴为零，逆时针为正。 |
| `yaw_rate_unit`、`yaw_rate_sign`、`yaw_rate_source` | 分别填写 `"rad/s"` 或 `"deg/s"`、`1` 或 `-1`，使转换后的 `yaw_rate` 以逆时针为正；可选字段 `yaw_rate_source` 默认 `"yaw_speed"`，若固件 `yaw_speed` 恒为 0，可设为 `"imu_gyro_z"` 读取 `imu_state.gyroscope[2]`。 |
| `stamp_clock` | 源采集时钟与主机 Unix 时钟确认对齐时填 `"unix"`；源时间戳递增但未同步时填 `"unsynchronized"`；若固件报文 `stamp` 恒为 0 且 DDS 发布时戳稳定递增，可填 `"dds_writer"`（只读与 `--enable-motion` 均按主机接收时间做新鲜度与停稳校验）。 |

服务按里程计坐标系发布 `x/y/yaw`，按机身向前、向左的方向发布 `vx/vy`。
原始速度在里程计坐标系下表达时，服务按航向进行逆向平面旋转。`measured_at`
记录主机接收时间，状态元数据保留原始源时间戳和 IMU 的 RPY。重复或较早的
时间戳不会刷新数据有效期。固件时钟重置后需重新启动后端进程。

时钟未同步时，程序能发现持续收不到新报文或源时间戳停滞。上游积压的报文
仍可能带着递增的时间戳到达。用已同步的源采集时钟才能校验 DDS 数据的端到端
时效。报文的时间戳晚于主机接收时间时，服务会拒绝该报文并保留上一次有效的
时间戳。收到新的有效报文后，实时读数即可恢复。验收归一化里程计前，要核实
源时间戳的递增情况和含义，以及位置原点与重置行为、航向对齐和速度坐标系。
静止探测只能验证通信和部分数值表现，
测定轴向、转动正负号和运动速度比例需要另外核实。
[DDS writer timestamps](as2-readonly.md#dds-writer-timestamps)

## 启动服务并检查观测

```bash
python -m uni_robot_agent.integrations.as2.environment.server \
  --backend unitree --network-interface "$AS2_IFACE" \
  --odometry-convention "$AS2_ODOMETRY_JSON" \
  --run-id as2-odom --robot-id "$AS2_ROBOT_ID" --task 'Report measured odometry and its source.' \
  --output-dir runs/as2-odom-service
```

服务默认只监听本机的 `18795` 端口，并在接受请求前保存第一条观测。每轮使用
新的输出目录。默认的首次采样和读取超时是两秒，数据有效期是一秒。

通过 `GET /info` 查服务声明的能力，重复请求 `GET /device-state` 读最新的
里程计。检查 `state_version` 和 `metadata.odometry` 中当前配置使用的时间戳是否递增。
当前读数不可用时会返回 HTTP 503。调用 `finish` 后，`GET /device-state`
返回最后一次成功读取的里程计，标记为 `ended: true`，并保留原始测量时间。
`GET /records?index=0` 返回初始记录，
`GET /snapshots/latest` 返回最新已保存的快照，二者都保留对应观测的原始时间戳。
未配置 RGB 源时，`capture_scene` 仍可采集新状态，`view_env_state` 可读取历史记录。

```bash
curl -fsS http://127.0.0.1:18795/info | python -m json.tool
curl -fsS http://127.0.0.1:18795/device-state | python -m json.tool
curl -fsS 'http://127.0.0.1:18795/records?index=0' | python -m json.tool
```

## 相机接入与视觉验收

宇树为头部相机提供了图传说明。AS2 多媒体章节给出了接收 H.264 UDP/RTP
视频流的示例和 JPEG 单帧 RPC。AS2 的 C++ JPEG 示例使用 `go2::VideoClient`，
同命名空间下的 SDK2 Python 实现返回状态码和图像字节。这些示例尚未明确对应
固件的采集时间戳、缓存行为和时钟对齐方式。已核对的 Python RPC 客户端也尚未
提供公开的关闭方法。App 图传是单独的一条链路。
[AS2 相机硬件](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/about_as2) ·
[AS2 多媒体接口](https://support.unitree.com/home/zh/AS2_SDK_Development_Guide/Multimedia_Services) ·
[SDK2 Python VideoClient](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/go2/video/video_client.py) ·
[JPEG timing and diagnostics](as2-readonly.md#jpeg-timing)

安装宇树文档列出的 GStreamer 插件后，可以用下方命令单独探测视频流。
先核对实机固件使用的组播地址和端口。这一步用来确认能收到视频、画面方向正确。
采集时间要另外核实。

```bash
timeout --signal=INT 12s gst-launch-1.0 \
  udpsrc address=230.1.1.1 port=1720 multicast-iface="$AS2_IFACE" \
  ! 'application/x-rtp,media=video,encoding-name=H264' \
  ! rtph264depay ! h264parse ! avdec_h264 ! videoconvert ! autovideosink
```

做模型验收时，在服务命令里加上 `--rgb-source "$AS2_RGB_SOURCE"`。把变量设为
已验证图像源的 Python `module:factory`。这个工厂函数无需传参，返回一个
[`RGBSource`](../uni_robot_agent/integrations/as2/environment/camera.py)，提供清晰的
相机 `name`、实际来源 `provenance`、有超时限制的 `read(timeout_s=…)` 和
`close()`。返回的 `RGBSample` 包含形状为 H×W×3、类型为 `uint8` 的 RGB 图像，
以及已对齐的采集时间和主机首次收到帧的时间，二者均用 Unix 秒表示。
外接相机要按实际名称和来源填写。当前只采集未标定的 RGB。遇到缺帧、
格式错误、超时或过期时，服务会报错。图像和附近的里程计读数分别带时间信息，
本流程尚未做传感器同步配对。

让机器人保持静止，先把明显的标记放在**画面左侧**，再换到**右侧**，最后
移出画面。每种情况都用独立的服务会话、运行 ID 和输出目录。环境服务的运行 ID
要与对应 Agent 的 `AS2_RUN_ID` 相同。三轮使用同一条模型指令，指令里保留
问题，预期答案用于事后对照。以下模型命令供后续验收，运行时需有授权的
Codex 模型账户。

```bash
uni-robot-agent run --integration as2 --agent codex --model "$AS2_MODEL" \
  --tool-profile readonly --tool-return-mode immediate --no-sam3 \
  --env-url http://127.0.0.1:18795 --robot-id "$AS2_ROBOT_ID" \
  --run-id "$AS2_RUN_ID" --output-dir "runs/$AS2_RUN_ID-planner" \
  --instruction 'Call capture_scene. Based on the new image, report whether the marker is on image left, image right, or absent. Then finish.'
```

预期的三次结果依次为 `left`、`right`、`absent`。核对图片附件，并在
快照清单里查看来源、采集时间和接收时间。保留主机服务日志、`config.json`、
`artifacts/`、Agent 的 `trajectory.jsonl` 和 `result.json`，以及原始的 DDS
探测输出。检查会话结束时执行命令数为零，且 `task_success: null`。由人工
对照画面验证位置或缺失判断。原装前摄能否取帧、画面时效、方向、连接关闭
以及实际 DDS 表现，仍需在实机上验证。

## 实机有界分段运动控制（`--enable-motion`）

`--backend unitree` 默认仍保持只读。显式传入 `--enable-motion` 后，服务才
通过宇树 SDK2 的 `unitree_sdk2py.as2.sport.sport_client.SportClient` 开放
实机有界 `direct` 控制（`move_base`、`stop_base`、`get_base_state`、
`capture_scene`、`finish`）。

安全边界与上机前提：

- **绝不自动切换姿态。** 服务启动时及每次 `move_base` 执行前，都会检查新鲜
  DDS 里程计并调用 `SportClient.GetState()` 做 FSM 预检。程序不会自动调用
  `BalanceStand()`、`StandUp()`、`StandDown()` 或 `Damp()`。请先由人工通过
  遥控器让 AS2 进入可步行的 FSM（默认仅允许 `3` / `NORMAL_WALK`，可通过
  `--allowed-fsm-ids` 调整），并全程手持实体遥控器随时准备接管或急停。
- **保守的实机限幅。** 实机默认限幅为 `min_vx = -0.20 m/s`、
  `max_vx = 0.30 m/s`、`max_vy = 0.20 m/s`、`max_yaw_rate = 0.50 rad/s`、
  `max_segment_duration_s = 1.5 s`（可通过 `--min-vx`、`--max-vx`、`--max-vy`、
  `--max-yaw-rate`、`--max-segment-duration-s` 在硬上限内收紧或调整）。
  连续速度租约 `--continuous-motion` 仍仅限仿真后端。
- [Physical timing, stop confirmation and operator recovery](as2-readonly.md#physical-timing-stop-confirmation-and-operator-recovery)
- [Terminal odometry and last known pose](as2-readonly.md#terminal-odometry)
- [Built-in JPEG diagnostics and timestamped sources for visual navigation](as2-readonly.md#jpeg-timing)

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

基于注入假对象的 CPU 回归测试只能验证协议回执、FSM 预检拒绝、限幅、中断与
故障处理逻辑，**不能**作为实机通过的证据。接入自主规划前，请先在空旷场地
实测确认里程计轴向、速度指令正负号与停稳阈值。

## 本地回归测试

在含有已被 Git 忽略的本地测试文件的开发工作树中运行
`python -m pytest -q tests/test_as2_readonly.py`。测试注入结构与 DDS 报文
一致的样本和从 PNG 解码得到的测试帧，检查现有环境服务、产物镜像、
场景工具和 MCP 图像编码链路。可以在没有 SDK、机器人和模型 API 连接的环境运行。

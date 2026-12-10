"""Serve one simulated, read-only, or motion-enabled physical AS2 episode through the device protocol."""

import argparse
from contextlib import ExitStack
from importlib import import_module
import json
from math import isfinite, pi
from pathlib import Path
from typing import TYPE_CHECKING, Any

if TYPE_CHECKING:
    from uni_robot_agent.services.environment.service import EnvironmentService

    from .adapter import AS2Adapter, BaseMotionLimits
    from .driver import AS2RobotDriver
    from .odometry import OdometryConvention
    from .readonly import ReadOnlyAS2Adapter, RGBSource

_HARD_MIN_VX = -0.3
_HARD_MAX_VX = 0.5
_HARD_MAX_VY = 0.3
_HARD_MAX_YAW_RATE = 0.6
_HARD_MAX_DURATION_S = 2.0


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--backend", choices=("mock", "mujoco", "unitree"), default="mock")
    result.add_argument("--host", default="127.0.0.1")
    result.add_argument("--port", type=int, default=18795)
    result.add_argument("--run-id", required=True)
    result.add_argument("--robot-id", required=True)
    result.add_argument("--task", required=True)
    result.add_argument("--output-dir", type=Path, required=True)
    result.add_argument("--continuous-motion", action="store_true", help="Enable bounded forward velocity leases in simulation")
    mock = result.add_argument_group("Mock backend")
    mock.add_argument("--mock-start-yaw", type=float, help="Set the initial Mock heading in radians")
    mujoco = result.add_argument_group("MuJoCo web backend")
    mujoco.add_argument("--mujoco-web-url", help="Local unitree-mujoco-web development server URL")
    mujoco.add_argument("--mujoco-policy-pack", type=Path, help="Individual AS2 NORMAL_WALK policy ZIP")
    unitree = result.add_argument_group("Unitree physical AS2 backend")
    unitree.add_argument("--network-interface", help="Robot-facing Ethernet interface")
    unitree.add_argument("--dds-domain", type=int, default=0)
    unitree.add_argument("--odometry-convention", type=Path, help="JSON with firmware-confirmed frame and unit conventions")
    unitree.add_argument("--sensor-timeout-s", type=float, default=2.0)
    unitree.add_argument("--max-odom-age-s", type=float, default=1.0)
    unitree.add_argument("--max-rgb-age-s", type=float, default=1.0)
    unitree.add_argument("--rgb-source", help="Optional module:factory returning a timestamped RGBSource")
    unitree.add_argument("--video-client", action="store_true",
                         help="Use Unitree SDK2 VideoClient.GetImageSample() as the front RGB source")
    unitree.add_argument("--enable-motion", action="store_true",
                         help="Opt in to bounded physical direct motion via Unitree sport RPCs "
                              "(default is read-only; requires a stationary AS2 in an allowed walkable FSM)")
    unitree.add_argument("--rpc-timeout-s", type=float, default=None,
                         help="Unitree sport reply timeout in seconds, capped by the motion deadline for Move "
                              "(motion mode default: 1.0)")
    unitree.add_argument("--stop-timeout-s", type=float, default=None,
                         help="Seconds to wait for odometry to confirm StopMove() (motion mode default: 2.0)")
    unitree.add_argument("--min-vx", type=float, default=None,
                         help="Physical backward speed limit in m/s (default: -0.20, floor: -0.30)")
    unitree.add_argument("--max-vx", type=float, default=None,
                         help="Physical forward speed limit in m/s (default: 0.30, ceiling: 0.50)")
    unitree.add_argument("--max-vy", type=float, default=None,
                         help="Physical lateral speed limit in m/s (default: 0.20, ceiling: 0.30)")
    unitree.add_argument("--max-yaw-rate", type=float, default=None,
                         help="Physical yaw-rate limit in rad/s (default: 0.50, ceiling: 0.60)")
    unitree.add_argument("--max-segment-duration-s", type=float, default=None,
                         help="Physical move_base max segment duration in seconds (default: 1.5, ceiling: 2.0)")
    unitree.add_argument("--allowed-fsm-ids", default=None,
                         help="Comma-separated walkable AS2 FSM IDs accepted by preflight (default: 3)")
    return result


def parse_allowed_fsm_ids(raw: str | None) -> tuple[int, ...]:
    if raw is None:
        return (3,)
    parts = [part.strip() for part in raw.split(",")]
    if not parts or any(not part for part in parts):
        raise ValueError("--allowed-fsm-ids must be a comma-separated list of non-negative integers")
    ids: list[int] = []
    for part in parts:
        try:
            value = int(part)
        except ValueError as error:
            raise ValueError(f"Invalid FSM ID {part!r} in --allowed-fsm-ids") from error
        if value < 0:
            raise ValueError("--allowed-fsm-ids entries must be non-negative")
        if value not in ids:
            ids.append(value)
    return tuple(ids)


def create_service(
    driver: "AS2RobotDriver", *, run_id: str, robot_id: str, task: str, output_dir: Path,
    physical_hardware: bool = False, continuous_motion: bool = False,
    limits: "BaseMotionLimits | None" = None, camera: "RGBSource | None" = None,
    camera_timeout_s: float = 2.0, max_rgb_age_s: float = 1.0,
    description_metadata: dict[str, Any] | None = None,
) -> "EnvironmentService":
    """Prepare a control-capable AS2 episode."""
    from .adapter import AS2Adapter

    adapter = AS2Adapter(
        driver, episode_id=run_id, physical_hardware=physical_hardware,
        continuous_motion=continuous_motion, limits=limits, camera=camera,
        camera_timeout_s=camera_timeout_s, max_rgb_age_s=max_rgb_age_s,
        description_metadata=description_metadata,
    )
    with ExitStack() as cleanup:
        cleanup.callback(adapter.close)
        service = _prepare_service(adapter, run_id=run_id, robot_id=robot_id, task=task, output_dir=output_dir)
        cleanup.pop_all()
    return service


def _prepare_service(
    adapter: "AS2Adapter | ReadOnlyAS2Adapter", *, run_id: str, robot_id: str, task: str, output_dir: Path,
) -> "EnvironmentService":
    from uni_robot_agent.artifacts.store import ArtifactStore
    from uni_robot_agent.services.environment.device_contracts import BASE_VELOCITY_LEASE, DeviceEpisodeInfo
    from uni_robot_agent.services.environment.service import EnvironmentService

    capabilities = ["published_observations"]
    if not adapter.description.metadata.get("read_only"):
        capabilities = ["coordinated_control", "interrupt_device", *capabilities]
    if any(BASE_VELOCITY_LEASE in device.capabilities for device in adapter.description.devices):
        capabilities.append(BASE_VELOCITY_LEASE)
    with ExitStack() as cleanup:
        artifacts = ArtifactStore(output_dir / "artifacts")
        cleanup.callback(artifacts.close)
        info = DeviceEpisodeInfo(
            protocol_version="devices-2", tool_schema_version="devices-2", integration="as2",
            episode_id=run_id, task=task, metadata={"robot_id": robot_id},
            environment=adapter.description,
            capabilities=capabilities,
        )
        service = EnvironmentService(adapter, info, artifacts)
        service.initialize()
        cleanup.pop_all()
    return service


def _build_unitree_camera(args: argparse.Namespace) -> "RGBSource | None":
    if args.video_client:
        from .unitree_robot import UnitreeVideoSource

        return UnitreeVideoSource(rpc_timeout_s=args.sensor_timeout_s)
    if args.rgb_source:
        module, factory = args.rgb_source.split(":")
        return getattr(import_module(module), factory)()
    return None


def _resolve_physical_limits(args: argparse.Namespace) -> "BaseMotionLimits":
    from .adapter import PHYSICAL_DEFAULT_LIMITS, BaseMotionLimits

    min_vx = PHYSICAL_DEFAULT_LIMITS.min_vx if args.min_vx is None else args.min_vx
    max_vx = PHYSICAL_DEFAULT_LIMITS.max_vx if args.max_vx is None else args.max_vx
    max_vy = PHYSICAL_DEFAULT_LIMITS.max_vy if args.max_vy is None else args.max_vy
    max_yaw = PHYSICAL_DEFAULT_LIMITS.max_yaw_rate if args.max_yaw_rate is None else args.max_yaw_rate
    max_dur = PHYSICAL_DEFAULT_LIMITS.max_duration_s if args.max_segment_duration_s is None else args.max_segment_duration_s
    if not (_HARD_MIN_VX <= min_vx <= 0.0):
        raise ValueError(f"--min-vx must be in [{_HARD_MIN_VX}, 0]")
    if not (0.0 < max_vx <= _HARD_MAX_VX):
        raise ValueError(f"--max-vx must be in (0, {_HARD_MAX_VX}]")
    if not (0.0 < max_vy <= _HARD_MAX_VY):
        raise ValueError(f"--max-vy must be in (0, {_HARD_MAX_VY}]")
    if not (0.0 < max_yaw <= _HARD_MAX_YAW_RATE):
        raise ValueError(f"--max-yaw-rate must be in (0, {_HARD_MAX_YAW_RATE}]")
    if not (0.0 < max_dur <= _HARD_MAX_DURATION_S):
        raise ValueError(f"--max-segment-duration-s must be in (0, {_HARD_MAX_DURATION_S}]")
    return BaseMotionLimits(
        min_vx=min_vx, max_vx=max_vx, max_vy=max_vy, max_yaw_rate=max_yaw, max_duration_s=max_dur,
    )


def _unitree_service(
    args: argparse.Namespace,
    convention: "OdometryConvention",
    output: Path,
    *,
    limits: "BaseMotionLimits | None" = None,
    allowed_fsm_ids: tuple[int, ...] = (3,),
) -> "EnvironmentService":
    from .odometry import TOPIC, SportStateSubscriber
    from .readonly import ReadOnlyAS2Adapter

    with ExitStack() as cleanup:
        odometry = SportStateSubscriber(
            args.network_interface,
            args.dds_domain,
            stamp_clock=convention.stamp_clock,
            yaw_rate_source=convention.yaw_rate_source,
        )
        cleanup.callback(odometry.close)
        camera = _build_unitree_camera(args)
        if camera is not None:
            cleanup.callback(camera.close)
        if not args.enable_motion:
            adapter = ReadOnlyAS2Adapter(
                odometry, convention, episode_id=args.run_id, camera=camera,
                timeout_s=args.sensor_timeout_s, max_odom_age_s=args.max_odom_age_s,
                max_rgb_age_s=args.max_rgb_age_s,
            )
            service = _prepare_service(
                adapter, run_id=args.run_id, robot_id=args.robot_id, task=args.task, output_dir=output,
            )
            cleanup.pop_all()
            return service

        from .adapter import AS2Adapter
        from .unitree_robot import DEFAULT_RPC_TIMEOUT_S, DEFAULT_STOP_TIMEOUT_S, UnitreeAS2Driver

        driver = UnitreeAS2Driver(
            odometry, convention,
            sensor_timeout_s=args.sensor_timeout_s,
            max_odom_age_s=args.max_odom_age_s,
            rpc_timeout_s=DEFAULT_RPC_TIMEOUT_S if args.rpc_timeout_s is None else args.rpc_timeout_s,
            stop_timeout_s=DEFAULT_STOP_TIMEOUT_S if args.stop_timeout_s is None else args.stop_timeout_s,
            allowed_fsm_ids=allowed_fsm_ids,
        )
        cleanup.callback(driver.close)
        # Verify fresh odometry and an operator-prepared walkable FSM before accepting requests.
        startup_sport_state = driver.preflight_motion()
        if not driver.measured_state().stopped:
            raise ValueError("AS2 must be stationary before starting a physical motion service")
        adapter = AS2Adapter(
            driver, episode_id=args.run_id, physical_hardware=True, continuous_motion=False,
            limits=limits, camera=camera, camera_timeout_s=args.sensor_timeout_s, max_rgb_age_s=args.max_rgb_age_s,
            description_metadata={
                "odometry_topic": TOPIC,
                "odometry_convention": convention.model_dump(mode="json"),
                "allowed_fsm_ids": list(allowed_fsm_ids),
                "startup_sport_state": startup_sport_state,
            },
        )
        cleanup.pop_all()
        cleanup.callback(adapter.close)
        service = _prepare_service(
            adapter, run_id=args.run_id, robot_id=args.robot_id, task=args.task, output_dir=output,
        )
        cleanup.pop_all()
    return service


_MOTION_ONLY_FLAGS = (
    "rpc_timeout_s", "stop_timeout_s", "min_vx", "max_vx", "max_vy",
    "max_yaw_rate", "max_segment_duration_s", "allowed_fsm_ids",
)


def validate_args(
    cli: argparse.ArgumentParser, args: argparse.Namespace,
) -> tuple["OdometryConvention | None", "BaseMotionLimits | None", tuple[int, ...]]:
    if not all(value.strip() for value in (args.run_id, args.robot_id, args.task)):
        cli.error("--run-id, --robot-id and --task must not be blank")
    if args.mock_start_yaw is not None and not -pi <= args.mock_start_yaw <= pi:
        cli.error("--mock-start-yaw must be in [-pi, pi] radians")
    if args.backend != "mock" and args.mock_start_yaw is not None:
        cli.error("--mock-start-yaw requires the mock backend")
    if args.backend == "mujoco" and not (args.mujoco_web_url and args.mujoco_policy_pack):
        cli.error("--backend mujoco requires --mujoco-web-url and --mujoco-policy-pack")
    if args.backend != "mujoco" and (args.mujoco_web_url or args.mujoco_policy_pack):
        cli.error("MuJoCo URL and policy options require --backend mujoco")

    if args.backend != "unitree":
        if args.enable_motion:
            cli.error("--enable-motion requires --backend unitree")
        if args.video_client:
            cli.error("--video-client requires --backend unitree")
        for flag in _MOTION_ONLY_FLAGS:
            if getattr(args, flag) is not None:
                cli.error(f"--{flag.replace('_', '-')} requires --backend unitree --enable-motion")
        return None, None, (3,)

    if args.continuous_motion:
        cli.error("--continuous-motion requires a simulation backend")
    if args.video_client and args.rgb_source:
        cli.error("--video-client and --rgb-source are mutually exclusive")
    if not args.enable_motion:
        for flag in _MOTION_ONLY_FLAGS:
            if getattr(args, flag) is not None:
                cli.error(f"--{flag.replace('_', '-')} requires --enable-motion")

    from .odometry import OdometryConvention

    if not (args.network_interface and args.network_interface.strip() and args.odometry_convention):
        cli.error("--backend unitree requires --network-interface and --odometry-convention")
    if args.dds_domain < 0:
        cli.error("--dds-domain must be nonnegative")
    for name in ("sensor_timeout_s", "max_odom_age_s", "max_rgb_age_s"):
        if not isfinite(getattr(args, name)) or getattr(args, name) <= 0:
            cli.error(f"--{name.replace('_', '-')} must be finite and positive")
    if args.rgb_source and (args.rgb_source.count(":") != 1 or not all(args.rgb_source.split(":"))):
        cli.error("--rgb-source must use module:factory syntax")
    try:
        convention = OdometryConvention.model_validate_json(args.odometry_convention.expanduser().read_text())
    except (OSError, ValueError) as error:
        cli.error(f"Invalid --odometry-convention: {error}")

    limits = None
    allowed_fsm_ids = (3,)
    if args.enable_motion:
        for name in ("rpc_timeout_s", "stop_timeout_s"):
            val = getattr(args, name)
            if val is not None and (not isfinite(val) or val <= 0):
                cli.error(f"--{name.replace('_', '-')} must be finite and positive")
        try:
            limits = _resolve_physical_limits(args)
            allowed_fsm_ids = parse_allowed_fsm_ids(args.allowed_fsm_ids)
        except ValueError as error:
            cli.error(str(error))
    return convention, limits, allowed_fsm_ids


def main() -> None:
    cli = parser()
    args = cli.parse_args()
    convention, limits, allowed_fsm_ids = validate_args(cli, args)

    from uni_robot_agent.services.environment.routes import build_router
    from uni_robot_agent.services.hosting import create_app, serve

    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    config = dict(vars(args))
    if convention is not None:
        config["resolved_odometry_convention"] = convention.model_dump(mode="json")
    if limits is not None:
        config["resolved_motion_limits"] = {
            "min_vx": limits.min_vx,
            "max_vx": limits.max_vx,
            "max_vy": limits.max_vy,
            "max_yaw_rate": limits.max_yaw_rate,
            "max_duration_s": limits.max_duration_s,
            "control_dt_s": limits.control_dt_s,
        }
        config["resolved_allowed_fsm_ids"] = list(allowed_fsm_ids)
    (output / "config.json").write_text(json.dumps(config, default=str, indent=2) + "\n", encoding="utf-8")
    if args.backend == "mujoco":
        from .mujoco_web import MuJoCoWebAS2Driver

        driver = MuJoCoWebAS2Driver(url=args.mujoco_web_url, policy_pack=args.mujoco_policy_pack.expanduser())
        service = create_service(driver, run_id=args.run_id, robot_id=args.robot_id, task=args.task,
                                 output_dir=output, continuous_motion=args.continuous_motion)
    elif args.backend == "mock":
        from .mock_robot import MockAS2Driver

        service = create_service(MockAS2Driver(initial_yaw_rad=args.mock_start_yaw or 0.0), run_id=args.run_id,
                                 robot_id=args.robot_id, task=args.task, output_dir=output,
                                 continuous_motion=args.continuous_motion)
    else:
        assert convention is not None
        service = _unitree_service(
            args, convention, output, limits=limits, allowed_fsm_ids=allowed_fsm_ids,
        )
    try:
        serve(create_app(build_router(service)), host=args.host, port=args.port)
    finally:
        service.close()


if __name__ == "__main__":
    main()

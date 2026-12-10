"""Serve one simulated or read-only physical AS2 episode through the device protocol."""

import argparse
from contextlib import ExitStack
from importlib import import_module
import json
from math import isfinite, pi
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from uni_robot_agent.services.environment.service import EnvironmentService

    from .adapter import AS2Adapter
    from .driver import AS2RobotDriver
    from .odometry import OdometryConvention
    from .readonly import ReadOnlyAS2Adapter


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
    unitree = result.add_argument_group("Read-only Unitree backend")
    unitree.add_argument("--network-interface", help="Robot-facing Ethernet interface")
    unitree.add_argument("--dds-domain", type=int, default=0)
    unitree.add_argument("--odometry-convention", type=Path, help="JSON with firmware-confirmed frame and unit conventions")
    unitree.add_argument("--sensor-timeout-s", type=float, default=2.0)
    unitree.add_argument("--max-odom-age-s", type=float, default=1.0)
    unitree.add_argument("--max-rgb-age-s", type=float, default=1.0)
    unitree.add_argument("--rgb-source", help="Optional module:factory returning a timestamped RGBSource")
    return result


def create_service(
    driver: "AS2RobotDriver", *, run_id: str, robot_id: str, task: str, output_dir: Path,
    physical_hardware: bool = False, continuous_motion: bool = False,
) -> "EnvironmentService":
    """Prepare a control-capable AS2 episode."""
    from .adapter import AS2Adapter

    adapter = AS2Adapter(driver, episode_id=run_id, physical_hardware=physical_hardware,
                         continuous_motion=continuous_motion)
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


def _unitree_service(args: argparse.Namespace, convention: "OdometryConvention", output: Path) -> "EnvironmentService":
    from .odometry import SportStateSubscriber
    from .readonly import ReadOnlyAS2Adapter

    with ExitStack() as cleanup:
        odometry = SportStateSubscriber(args.network_interface, args.dds_domain, stamp_clock=convention.stamp_clock)
        cleanup.callback(odometry.close)
        camera = None
        if args.rgb_source:
            module, factory = args.rgb_source.split(":")
            camera = getattr(import_module(module), factory)()
            cleanup.callback(camera.close)
        adapter = ReadOnlyAS2Adapter(odometry, convention, episode_id=args.run_id, camera=camera,
                                     timeout_s=args.sensor_timeout_s, max_odom_age_s=args.max_odom_age_s,
                                     max_rgb_age_s=args.max_rgb_age_s)
        service = _prepare_service(adapter, run_id=args.run_id, robot_id=args.robot_id, task=args.task, output_dir=output)
        cleanup.pop_all()
    return service


def main() -> None:
    cli = parser()
    args = cli.parse_args()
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
    convention = None
    if args.backend == "unitree":
        if args.continuous_motion:
            cli.error("--continuous-motion requires a simulation backend")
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

    from uni_robot_agent.services.environment.routes import build_router
    from uni_robot_agent.services.hosting import create_app, serve

    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    config = dict(vars(args))
    if convention is not None:
        config["resolved_odometry_convention"] = convention.model_dump(mode="json")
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
        service = _unitree_service(args, convention, output)
    try:
        serve(create_app(build_router(service)), host=args.host, port=args.port)
    finally:
        service.close()


if __name__ == "__main__":
    main()

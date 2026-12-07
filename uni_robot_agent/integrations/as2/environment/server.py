"""Serve one AS2 mock episode through the device environment HTTP protocol."""

import argparse
from contextlib import ExitStack
import json
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from uni_robot_agent.services.environment.service import EnvironmentService

    from .mock_robot import AS2RobotDriver


def parser() -> argparse.ArgumentParser:
    result = argparse.ArgumentParser(description=__doc__)
    result.add_argument("--backend", choices=("mock",), default="mock")
    result.add_argument("--host", default="127.0.0.1")
    result.add_argument("--port", type=int, default=18795)
    result.add_argument("--run-id", required=True)
    result.add_argument("--robot-id", required=True)
    result.add_argument("--task", required=True)
    result.add_argument("--output-dir", type=Path, required=True)
    return result


def create_service(
    driver: "AS2RobotDriver", *, run_id: str, robot_id: str, task: str, output_dir: Path,
    physical_hardware: bool = False,
) -> "EnvironmentService":
    """Prepare one episode around an owned driver before accepting HTTP calls."""
    from uni_robot_agent.artifacts.store import ArtifactStore
    from uni_robot_agent.services.environment.device_contracts import DeviceEpisodeInfo
    from uni_robot_agent.services.environment.service import EnvironmentService

    from .adapter import AS2Adapter

    with ExitStack() as cleanup:
        adapter = AS2Adapter(driver, episode_id=run_id, physical_hardware=physical_hardware)
        cleanup.callback(adapter.close)
        artifacts = ArtifactStore(output_dir / "artifacts")
        cleanup.callback(artifacts.close)
        info = DeviceEpisodeInfo(
            protocol_version="devices-2", tool_schema_version="devices-2", integration="as2",
            episode_id=run_id, task=task, metadata={"robot_id": robot_id},
            environment=adapter.description,
            capabilities=["coordinated_control", "interrupt_device", "published_observations"],
        )
        service = EnvironmentService(adapter, info, artifacts)
        service.initialize()
        cleanup.pop_all()
    return service


def main() -> None:
    from uni_robot_agent.services.environment.routes import build_router
    from uni_robot_agent.services.hosting import create_app, serve

    from .mock_robot import MockAS2Driver

    cli = parser()
    args = cli.parse_args()
    if not all(value.strip() for value in (args.run_id, args.robot_id, args.task)):
        cli.error("--run-id, --robot-id and --task must not be blank")
    output = args.output_dir.expanduser().resolve()
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.json").write_text(json.dumps(vars(args), default=str, indent=2) + "\n", encoding="utf-8")
    service = create_service(MockAS2Driver(), run_id=args.run_id, robot_id=args.robot_id, task=args.task,
                             output_dir=output)
    try:
        serve(create_app(build_router(service)), host=args.host, port=args.port)
    finally:
        service.close()


if __name__ == "__main__":
    main()

"""AS2 prepared episodes with direct navigation and read-only observation profiles."""

import argparse

from uni_robot_agent.integrations.base import IntegrationOptions, IntegrationSpec
from uni_robot_agent.integrations.composition import ToolModule
from uni_robot_agent.integrations.episode_tools import EPISODE_MODULE, SCENE_MODULE
from uni_robot_agent.tools.navigation import NavigationTools, tool_policies


class AS2Options(IntegrationOptions):
    run_id: str | None = None
    task: str | None = None
    robot_id: str | None = None


NAVIGATION_MODULE = ToolModule("navigation", lambda session: NavigationTools(session.episode), tool_policies())
CONTINUOUS_NAVIGATION_MODULE = ToolModule(
    "navigation", lambda session: NavigationTools(session.episode, continuous=True), tool_policies(continuous=True),
)


def add_cli_args(parser: argparse.ArgumentParser) -> None:
    group = parser.add_argument_group("AS2 prepared episode")
    group.add_argument("--run-id", help="Expected episode ID")
    group.add_argument("--task", help="Expected prepared task")
    group.add_argument("--robot-id", help="Expected robot identity")


def validate_cli(args: argparse.Namespace) -> None:
    for name in ("action_model_url", "sam3_url", "skill_writing"):
        if getattr(args, name, None):
            raise ValueError(f"AS2 does not support --{name.replace('_', '-')}")
    for name in ("run_id", "task", "robot_id"):
        value = getattr(args, name, None)
        if value is not None and not value.strip():
            raise ValueError(f"--{name.replace('_', '-')} must not be blank")


def get_integration_spec() -> IntegrationSpec:
    from . import prompt  # noqa: F401 - register context without loading a driver.
    from .session import create_session

    return IntegrationSpec(
        name="as2",
        create_session=create_session,
        add_cli_args=add_cli_args,
        validate_cli=validate_cli,
        config_model=AS2Options,
        tool_profiles={
            "direct": (SCENE_MODULE, NAVIGATION_MODULE, EPISODE_MODULE),
            "continuous": (SCENE_MODULE, CONTINUOUS_NAVIGATION_MODULE, EPISODE_MODULE),
            "readonly": (SCENE_MODULE, EPISODE_MODULE),
        },
        default_tool_profile="direct",
        execution_mode="replanning",
        allow_automatic_retry=False,
    )

"""Verify the prepared AS2 episode before assembling tools."""

from uni_robot_agent.integrations.base import IntegrationContext
from uni_robot_agent.integrations.prepared_episode import PreparedEpisodeSession
from uni_robot_agent.services.environment.device_contracts import DeviceEpisodeInfo


def validate_episode(session: PreparedEpisodeSession) -> None:
    info = session.episode.description
    if not isinstance(info, DeviceEpisodeInfo) or info.integration != "as2" or info.protocol_version != "devices-2":
        raise ValueError("Expected an AS2 devices-2 environment service")
    robot_id = session.args.robot_id
    if robot_id is not None and info.metadata.get("robot_id") != robot_id:
        raise ValueError("AS2 environment robot_id does not match --robot-id")


def create_session(context: IntegrationContext) -> PreparedEpisodeSession:
    return PreparedEpisodeSession(context, validate_episode=validate_episode)

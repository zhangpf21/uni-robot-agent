"""Express navigation actions through the shared device episode protocol."""

from typing import Any

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.device_contracts import (
    BodyVelocityTarget,
    CoordinatedControlStep,
    DeviceEpisodeInfo,
    DeviceRequest,
    DeviceState,
)
from uni_robot_agent.tools.toolkit import (
    ActionOutcome,
    ToolDef,
    ToolOutput,
    ToolProvider,
    ToolSpec,
    bind_tools,
    schema,
)

NAMES = ("get_base_state", "move_base", "stop_base")
LIMIT_KEYS = (
    "min_linear_x_m_s", "max_linear_x_m_s", "max_linear_y_m_s",
    "max_yaw_rad_s", "max_segment_duration_s", "control_dt_s",
)


def tool_policies() -> dict[str, ToolExecutionPolicy]:
    return {
        "get_base_state": ToolExecutionPolicy(resource_key="episode", concurrency="parallel"),
        "move_base": ToolExecutionPolicy(resource_key="base", concurrency="exclusive", mutates_world=True),
        "stop_base": ToolExecutionPolicy(resource_key="episode", concurrency="parallel", mutates_world=True),
    }


class NavigationTools(ToolProvider):
    provider_id = "navigation"

    def __init__(self, episode):
        info = episode.description
        if not isinstance(info, DeviceEpisodeInfo) or info.protocol_version != "devices-2":
            raise ValueError("Navigation requires a devices-2 episode")
        bases = [device for device in info.environment.devices if device.kind == "base"]
        if len(bases) != 1 or bases[0].control_frame != "body" or "body_velocity" not in bases[0].capabilities:
            raise ValueError("Navigation requires one base that supports body-frame velocity")
        self.episode = episode
        self.base = bases[0]
        self.limits = {key: self.base.metadata[key] for key in LIMIT_KEYS if key in self.base.metadata}

    def get_tools(self) -> list[ToolDef]:
        limits = self.limits
        vx = {"type": "number", "description": "Forward velocity in m/s. Negative values move backward."}
        vy = {"type": "number", "default": 0.0, "description": "Leftward velocity in m/s."}
        yaw = {"type": "number", "description": "Yaw rate in rad/s. Positive values turn left."}
        duration = {"type": "number", "exclusiveMinimum": 0, "description": "Segment duration in seconds."}
        if "min_linear_x_m_s" in limits:
            vx["minimum"] = limits["min_linear_x_m_s"]
        if "max_linear_x_m_s" in limits:
            vx["maximum"] = limits["max_linear_x_m_s"]
        if "max_linear_y_m_s" in limits:
            vy.update(minimum=-limits["max_linear_y_m_s"], maximum=limits["max_linear_y_m_s"])
        if "max_yaw_rad_s" in limits:
            yaw.update(minimum=-limits["max_yaw_rad_s"], maximum=limits["max_yaw_rad_s"])
        if "max_segment_duration_s" in limits:
            duration["maximum"] = limits["max_segment_duration_s"]
        specs = [
            ToolSpec("get_base_state", "Read live base odometry, velocity, stop status and motion limits.",
                     schema({}), readonly=True),
            ToolSpec("move_base", "Apply one bounded body-frame velocity segment. Inspect the measured pose and "
                     "stop status before planning another movement.",
                     schema({"vx": vx, "vy": vy, "yaw_rate": yaw, "duration_s": duration},
                            ("vx", "yaw_rate", "duration_s"))),
            ToolSpec("stop_base", "Send an independent stop that can interrupt a running base command. "
                     "Read the stop confirmation and latest measured pose.", schema({})),
        ]
        return bind_tools(specs, provider_id=self.provider_id,
                          handlers={name: getattr(self, name) for name in NAMES}, invoke=self.episode.invoke)

    def _state_fields(self, state: DeviceState) -> dict[str, Any]:
        return {
            **state.devices[self.base.name],
            "device": self.base.name,
            "world_frame": self.episode.description.environment.world_frame,
            "control_frame": self.base.control_frame,
            "state_version": state.state_version,
            "completed_commands": state.completed_commands,
            "ended": state.ended,
            "safety_limits": self.limits,
        }

    def get_base_state(self) -> ToolOutput:
        return ToolOutput(extra=self._state_fields(self.episode.env.device_state()))

    def move_base(self, vx: float, yaw_rate: float, duration_s: float, vy: float = 0.0) -> ToolOutput:
        self.episode.require_active()
        name = self.base.name
        request = DeviceRequest(
            command=CoordinatedControlStep(
                device=name, duration_s=duration_s,
                velocities={name: BodyVelocityTarget(
                    frame="body", linear_m_s=(vx, vy, 0.0), angular_rad_s=(0.0, 0.0, yaw_rate),
                )},
            ),
            expected_state_version=self.episode.state.state_version,
        )
        reply = self.episode.publish(self.episode.env.device_step(request))
        feedback = reply.feedback
        status = reply.execution_status
        complete = status == "completed"
        no_execution = feedback.get("no_execution", status == "rejected")
        stopped = feedback.get("stop_confirmed") is True
        error = None
        if not complete:
            error = str(feedback.get("stop_reason") or f"Base movement returned {status}")
        elif not stopped:
            error = "Base stop was not confirmed"
        return ToolOutput(
            success=complete and stopped,
            error=error,
            extra={
                **self._state_fields(reply.state_after),
                "execution_status": status,
                "no_execution": no_execution,
                "stop_confirmed": stopped,
                "feedback": feedback,
                "snapshot_id": None if reply.snapshot is None else reply.snapshot["snapshot_id"],
                "artifact_error": reply.artifact_error,
            },
            action=ActionOutcome(
                complete=complete and stopped,
                executed="unknown" if status == "unknown" else "none" if no_execution else "some",
                stopped=stopped,
                operator_required=feedback.get("requires_operator_recovery") is True,
            ),
        )

    def stop_base(self) -> ToolOutput:
        receipt = self.episode.env.interrupt_device(self.base.name)
        state = self.episode.env.device_state()
        feedback = receipt["feedback"]
        stopped = feedback.get("stop_confirmed") is True and state.devices[self.base.name].get("stopped") is True
        success = feedback.get("accepted") is True and stopped
        return ToolOutput(
            success=success,
            error=None if success else "Base stop was not confirmed",
            extra={**self._state_fields(state), "stop_confirmed": stopped, "interrupt": receipt},
        )

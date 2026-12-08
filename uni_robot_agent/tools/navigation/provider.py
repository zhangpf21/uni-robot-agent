"""Express navigation actions through the shared device episode protocol."""

from typing import Any

from uni_robot_agent.execution.scheduler import ToolExecutionPolicy
from uni_robot_agent.services.environment.device_contracts import (
    BASE_VELOCITY_LEASE,
    BaseVelocityLease,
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


def tool_policies(*, continuous: bool = False) -> dict[str, ToolExecutionPolicy]:
    motion_tool = "set_base_velocity" if continuous else "move_base"
    return {
        "get_base_state": ToolExecutionPolicy(resource_key="episode", concurrency="parallel"),
        motion_tool: ToolExecutionPolicy(resource_key="base", concurrency="exclusive", mutates_world=True),
        "stop_base": ToolExecutionPolicy(resource_key="episode", concurrency="parallel", mutates_world=True),
    }


class NavigationTools(ToolProvider):
    provider_id = "navigation"

    def __init__(self, episode, *, continuous: bool = False):
        info = episode.description
        if not isinstance(info, DeviceEpisodeInfo) or info.protocol_version != "devices-2":
            raise ValueError("Navigation requires a devices-2 episode")
        bases = [device for device in info.environment.devices if device.kind == "base"]
        if len(bases) != 1 or bases[0].control_frame != "body" or "body_velocity" not in bases[0].capabilities:
            raise ValueError("Navigation requires one base that supports body-frame velocity")
        self.episode = episode
        self.base = bases[0]
        self.continuous = continuous
        self.limits = {key: self.base.metadata[key] for key in LIMIT_KEYS if key in self.base.metadata}
        if continuous:
            if BASE_VELOCITY_LEASE not in self.base.capabilities:
                raise ValueError("Continuous navigation requires a base with velocity leases")
            self.limits["max_velocity_lease_s"] = self.base.metadata["max_velocity_lease_s"]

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
        motion = ToolSpec(
            "move_base", "Apply one bounded body-frame velocity segment. Inspect the measured pose and "
            "stop status before planning another movement.",
            schema({"vx": vx, "vy": vy, "yaw_rate": yaw, "duration_s": duration},
                   ("vx", "yaw_rate", "duration_s")),
        )
        if self.continuous:
            lease_limits = {
                "type": "number", "minimum": limits["control_dt_s"], "maximum": limits["max_velocity_lease_s"],
                "description": "Seconds of forward motion before automatic stop unless renewed.",
            }
            motion = ToolSpec(
                "set_base_velocity",
                "Start or update a bounded forward-motion lease. The call acknowledges the velocity update "
                "while the base continues moving. A turn applies only for turn_duration_s, then forward "
                "motion continues. Use capture_scene for a fresh image and stop_base to stop immediately.",
                schema({
                    "vx": {"type": "number", "exclusiveMinimum": 0, "maximum": limits["max_linear_x_m_s"],
                           "description": "Positive forward velocity in m/s."},
                    "lease_s": lease_limits,
                    "yaw_rate": {**yaw, "default": 0.0},
                    "turn_duration_s": {"type": "number", "minimum": 0, "default": 0.0,
                                        "description": "Seconds to turn, within the lease duration."},
                }, ("vx", "lease_s")),
            )
        specs = [
            ToolSpec("get_base_state", "Read live base odometry, velocity, stop status and motion limits.",
                     schema({}), readonly=True),
            motion,
            ToolSpec("stop_base", "Send an independent stop that can interrupt a running base command. "
                     "Read the stop confirmation and latest measured pose.", schema({})),
        ]
        return bind_tools(specs, provider_id=self.provider_id,
                          handlers={spec.name: getattr(self, spec.name) for spec in specs}, invoke=self.episode.invoke)

    def _state_fields(self, state: DeviceState) -> dict[str, Any]:
        return {
            **state.devices[self.base.name],
            "device": self.base.name,
            "world_frame": self.episode.description.environment.world_frame,
            "control_frame": self.base.control_frame,
            "state_version": state.state_version,
            "completed_commands": state.completed_commands,
            "ended": state.ended,
            **({"measured_at": state.measured_at} if self.continuous else {}),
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

    def set_base_velocity(self, vx: float, lease_s: float, yaw_rate: float = 0.0,
                          turn_duration_s: float = 0.0) -> ToolOutput:
        self.episode.require_active()
        request = DeviceRequest(
            command=BaseVelocityLease(device=self.base.name, forward_m_s=vx, lease_s=lease_s,
                                      yaw_rate_rad_s=yaw_rate, turn_duration_s=turn_duration_s),
            expected_state_version=None,
        )
        reply = self.episode.publish(self.episode.env.device_step(request))
        feedback = reply.feedback
        accepted = reply.execution_status == "completed" and feedback.get("velocity_lease_accepted") is True
        return ToolOutput(
            success=accepted,
            error=None if accepted else feedback.get("stop_reason", "Velocity lease was not accepted"),
            extra={**self._state_fields(reply.state_after), "execution_status": reply.execution_status,
                   "no_execution": feedback.get("no_execution", False), "feedback": feedback,
                   "snapshot_id": None if reply.snapshot is None else reply.snapshot["snapshot_id"],
                   "artifact_error": reply.artifact_error},
            action=ActionOutcome(
                complete=accepted,
                executed="some" if accepted else "none" if feedback.get("no_execution") else "unknown",
                stopped=feedback.get("stop_confirmed"),
            ),
        )

"""Assemble AS2 task instructions, device descriptors, and initial measurements."""

from importlib.resources import files

from uni_robot_agent.context.prompt import Prompt, PromptContext, register_prompt_builder


@register_prompt_builder("as2")
def build(context: PromptContext) -> Prompt:
    episode = context.episode
    if context.tool_profile == "readonly":
        evidence = (
            "Report the evidence you can verify from the camera and measured state."
            if episode is None or episode.description.environment.cameras else
            "Report the measured odometry. This episode has no camera source."
        )
        system = (
            f"Observe the AS2 with capture_scene and view_env_state. {evidence} Submit the result with finish."
        )
        sources = ("integrations/as2/prompt.py",)
    else:
        mode = "continuous" if context.tool_profile == "continuous" else "direct"
        source = f"prompts/as2/{mode}.md"
        system = files("uni_robot_agent.resources").joinpath(source).read_text(encoding="utf-8")
        sources = (source,)
    prompt = Prompt(user=context.task or (episode.instruction if episode else ""), system=system, sources=sources)
    if episode is not None:
        prompt = prompt.append(
            system="Environment description:\n" + episode.description.environment.model_dump_json(),
            user="Initial measured state:\n" + episode.state.model_dump_json(),
        )
    return prompt

"""Runtime profile/context/URDF command interface."""

from robot_sim_bringup.robot_domain.smoke_models import SmokeCommandRequest
from robot_sim_bringup.robot_domain.validation_executor import (
    command_profile_json,
    command_render_urdf,
    command_shell_env,
)


_COMMANDS = {
    "shell-env": command_shell_env,
    "profile-json": command_profile_json,
    "render-urdf": command_render_urdf,
}


def execute(request: SmokeCommandRequest) -> int:
    try:
        command = _COMMANDS[request.command]
    except KeyError as exc:
        raise RuntimeError(f"unsupported runtime profile command: {request.command}") from exc
    return int(command(request.to_namespace()))


__all__ = ["execute"]

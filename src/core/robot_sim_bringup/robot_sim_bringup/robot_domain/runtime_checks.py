"""Controller, sensor, TF, and MoveIt runtime-check interface."""

from robot_sim_bringup.robot_domain.smoke_models import SmokeCommandRequest
from robot_sim_bringup.robot_domain.validation_executor import (
    command_check_sensors,
    command_check_tf,
    command_moveit,
    command_send_trajectory,
    command_wait_controllers,
    command_wait_joint_state,
)

_COMMANDS = {
    "wait-joint-state": command_wait_joint_state,
    "wait-controllers": command_wait_controllers,
    "send-trajectory": command_send_trajectory,
    "check-sensors": command_check_sensors,
    "check-tf": command_check_tf,
    "moveit": command_moveit,
}


def execute(request: SmokeCommandRequest) -> int:
    try:
        command = _COMMANDS[request.command]
    except KeyError as exc:
        raise RuntimeError(f"unsupported runtime check command: {request.command}") from exc
    return int(command(request.to_namespace()))


def message_stamp_seconds(message):
    return _message_stamp_seconds(message)


def frequency_from_stamps(stamps):
    return _frequency_from_stamps(stamps)


from robot_sim_bringup.robot_domain.validation_executor import (
    _frequency_from_stamps,
    _message_stamp_seconds,
)

__all__ = ["execute", "frequency_from_stamps", "message_stamp_seconds"]

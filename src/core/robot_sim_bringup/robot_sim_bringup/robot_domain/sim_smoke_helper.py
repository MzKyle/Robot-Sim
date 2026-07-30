"""Thin CLI adapter for robot_sim runtime and validation modules."""

from __future__ import annotations

import argparse
import sys

from robot_sim_bringup.robot_domain.runtime_checks import execute as execute_check
from robot_sim_bringup.robot_domain.runtime_profile import execute as execute_profile
from robot_sim_bringup.robot_domain.smoke_models import SmokeCommandRequest
from robot_sim_bringup.robot_domain.validation_executor import execute_command


SUCCESS = 0
FAILURE = 1


def _add_common_args(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--profile", default="panda")
    parser.add_argument("--profile-file", default="")
    parser.add_argument("--mode", default="full", choices=("full", "light", "mock"))
    parser.add_argument("--sensor-overrides", default="")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description="robot_sim smoke test helper")
    subparsers = parser.add_subparsers(dest="command", required=True)

    shell_env = subparsers.add_parser("shell-env")
    _add_common_args(shell_env)
    shell_env.add_argument("--with-moveit", action="store_true")
    shell_env.set_defaults(handler=execute_profile)

    profile_json = subparsers.add_parser("profile-json")
    _add_common_args(profile_json)
    profile_json.add_argument("--with-moveit", action="store_true")
    profile_json.set_defaults(handler=execute_profile)

    render_urdf = subparsers.add_parser("render-urdf")
    _add_common_args(render_urdf)
    render_urdf.add_argument("--output", required=True)
    render_urdf.set_defaults(handler=execute_profile)

    wait_joint_state = subparsers.add_parser("wait-joint-state")
    _add_common_args(wait_joint_state)
    wait_joint_state.add_argument("--timeout", type=float, default=60.0)
    wait_joint_state.set_defaults(handler=execute_check)

    wait_controllers = subparsers.add_parser("wait-controllers")
    _add_common_args(wait_controllers)
    wait_controllers.add_argument("--timeout", type=float, default=60.0)
    wait_controllers.set_defaults(handler=execute_check)

    send_trajectory = subparsers.add_parser("send-trajectory")
    _add_common_args(send_trajectory)
    send_trajectory.add_argument("--timeout", type=float, default=60.0)
    send_trajectory.add_argument("--duration", type=float, default=1.0)
    send_trajectory.set_defaults(handler=execute_check)

    check_sensors = subparsers.add_parser("check-sensors")
    _add_common_args(check_sensors)
    check_sensors.add_argument("--topic-timeout", type=float, default=None)
    check_sensors.add_argument("--min-hz", type=float, default=None)
    check_sensors.add_argument("--min-samples", type=int, default=None)
    check_sensors.set_defaults(handler=execute_check)

    check_tf = subparsers.add_parser("check-tf")
    _add_common_args(check_tf)
    check_tf.add_argument("--urdf", required=True)
    check_tf.add_argument("--wait-time", type=float, default=5.0)
    check_tf.set_defaults(handler=execute_check)

    moveit = subparsers.add_parser("moveit")
    _add_common_args(moveit)
    moveit.add_argument("--timeout", type=float, default=90.0)
    moveit.add_argument("--tolerance", type=float, default=0.02)
    moveit.set_defaults(handler=execute_check)

    validation_case_env = subparsers.add_parser("validation-case-env")
    validation_case_env.add_argument("--validation-case", required=True)
    validation_case_env.set_defaults(handler=execute_command)

    validation_case_json = subparsers.add_parser("validation-case-json")
    validation_case_json.add_argument("--validation-case", required=True)
    validation_case_json.set_defaults(handler=execute_command)

    prepare_detachable = subparsers.add_parser("prepare-detachable-joint")
    prepare_detachable.add_argument("--validation-case", required=True)
    prepare_detachable.add_argument("--timeout", type=float, default=120.0)
    prepare_detachable.set_defaults(handler=execute_command)

    validate_case = subparsers.add_parser("validate-case")
    _add_common_args(validate_case)
    validate_case.add_argument("--validation-case", required=True)
    validate_case.add_argument("--metrics-output", required=True)
    validate_case.add_argument("--timeout", type=float, default=120.0)
    validate_case.set_defaults(handler=execute_command)

    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return int(args.handler(SmokeCommandRequest.from_namespace(args)))
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return FAILURE


if __name__ == "__main__":
    sys.exit(main())

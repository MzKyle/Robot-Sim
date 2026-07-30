"""Compatibility CLI adapter for the validation pipeline."""

from __future__ import annotations

import argparse
import sys

from robot_sim_bringup.robot_domain.models import ValidationRequest
from robot_sim_bringup.robot_domain.validation_pipeline import (
    FAILURE,
    SUCCESS,
    SubprocessProcessAdapter,
    ValidationPipeline,
    _render_html_report,
    _render_markdown_report,
    _write_effective_profile,
    _write_events,
)


class CommandRunner(SubprocessProcessAdapter):
    """Backward-compatible name for the production process adapter."""


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run one robot_sim validation case and write artifacts."
    )
    parser.add_argument("--case", required=True, help="Validation case name or YAML path.")
    parser.add_argument(
        "--case-package",
        default="",
        help="ROS package containing robot_sim/validation_cases/<case>.yaml.",
    )
    parser.add_argument(
        "--output-dir",
        default="robot_sim_runs",
        help="Parent directory for run artifacts.",
    )
    parser.add_argument("--profile", default="", help="Override case launch.profile.")
    parser.add_argument(
        "--profile-file",
        default="",
        help="Override or provide an external sim_profile YAML.",
    )
    parser.add_argument(
        "--profile-package",
        default="",
        help="ROS package containing robot_sim/profiles/<profile>.yaml.",
    )
    parser.add_argument("--scene", default="", help="Override case scene by name or YAML path.")
    parser.add_argument(
        "--scene-package",
        default="",
        help="ROS package containing robot_sim/scenes/<scene>.yaml.",
    )
    parser.add_argument("--scene-variant", default="", help="Scene variant to apply.")
    parser.add_argument(
        "--scene-param",
        action="append",
        default=[],
        help="Scene parameter override as name=value. Repeatable.",
    )
    parser.add_argument(
        "--mode",
        default=None,
        choices=("full", "light", "mock"),
        help="Override case launch.mode.",
    )
    parser.add_argument(
        "--sensor-overrides",
        default=None,
        help="Override case launch.sensor_overrides.",
    )
    parser.add_argument(
        "--timeout",
        type=float,
        default=None,
        help="Override case launch.timeout_sec.",
    )
    parser.add_argument(
        "--rosbag-duration",
        type=float,
        default=8.0,
        help="Seconds to record rosbag when enabled.",
    )
    parser.add_argument(
        "--no-rosbag",
        action="store_true",
        help="Disable rosbag recording for this run.",
    )
    parser.add_argument(
        "--keep-sim",
        action="store_true",
        help="Leave the launched simulation process running.",
    )
    return parser


def run_case(args, runner) -> int:
    """Compatibility adapter retaining the historical function contract."""

    result = ValidationPipeline(process_adapter=runner).execute(
        ValidationRequest.from_namespace(args)
    )
    return result.exit_code


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    try:
        return run_case(args, CommandRunner())
    except KeyboardInterrupt:
        print("Interrupted", file=sys.stderr)
        return FAILURE


if __name__ == "__main__":
    sys.exit(main())

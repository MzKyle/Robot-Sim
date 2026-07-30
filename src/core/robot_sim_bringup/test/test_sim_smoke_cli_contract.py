import json
from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PACKAGE_ROOT.parents[0]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_scenarios"))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_config"))

import robot_sim_bringup.robot_domain.sim_smoke_helper as cli
from robot_sim_bringup.robot_domain.smoke_models import SmokeCommandRequest


COMMANDS = {
    "shell-env": [],
    "profile-json": ["--with-moveit"],
    "render-urdf": ["--output", "/tmp/robot.urdf"],
    "wait-joint-state": ["--timeout", "3"],
    "wait-controllers": ["--timeout", "3"],
    "send-trajectory": ["--timeout", "3", "--duration", "0.5"],
    "check-sensors": ["--topic-timeout", "3", "--min-hz", "2", "--min-samples", "2"],
    "check-tf": ["--urdf", "/tmp/robot.urdf", "--wait-time", "1"],
    "moveit": ["--timeout", "3", "--tolerance", "0.02"],
    "validation-case-env": ["--validation-case", "/tmp/case.yaml"],
    "validation-case-json": ["--validation-case", "/tmp/case.yaml"],
    "prepare-detachable-joint": ["--validation-case", "/tmp/case.yaml", "--timeout", "3"],
    "validate-case": [
        "--validation-case",
        "/tmp/case.yaml",
        "--metrics-output",
        "/tmp/metrics.json",
        "--timeout",
        "3",
    ],
}


@pytest.mark.parametrize(("command", "arguments"), COMMANDS.items())
def test_all_thirteen_commands_preserve_parser_stdout_and_exit_contract(
    monkeypatch,
    capsys,
    command,
    arguments,
):
    observed = []

    def execute(request: SmokeCommandRequest):
        observed.append(request)
        print(json.dumps({"command": request.command, "profile": request.profile}))
        return 0

    monkeypatch.setattr(cli, "execute_profile", execute)
    monkeypatch.setattr(cli, "execute_check", execute)
    monkeypatch.setattr(cli, "execute_command", execute)

    exit_code = cli.main([command, *arguments])

    assert exit_code == 0
    assert observed[0].command == command
    output = json.loads(capsys.readouterr().out)
    assert output["command"] == command
    assert output["profile"] == "panda"


def test_cli_maps_internal_error_to_failure_exit_and_error_prefix(monkeypatch, capsys):
    def fail(request):
        raise RuntimeError(f"{request.command} failed")

    monkeypatch.setattr(cli, "execute_profile", fail)

    assert cli.main(["profile-json"]) == 1
    assert "ERROR: profile-json failed" in capsys.readouterr().err


def test_cli_common_overrides_become_typed_request(monkeypatch):
    observed = []

    def execute(request):
        observed.append(request)
        return 0

    monkeypatch.setattr(cli, "execute_check", execute)

    assert cli.main([
        "moveit",
        "--profile",
        "fanuc_m20id12l",
        "--profile-file",
        "/tmp/profile.yaml",
        "--mode",
        "light",
        "--sensor-overrides",
        "camera=false",
        "--timeout",
        "9",
    ]) == 0
    request = observed[0]
    assert isinstance(request, SmokeCommandRequest)
    assert request.profile == "fanuc_m20id12l"
    assert request.profile_file == "/tmp/profile.yaml"
    assert request.mode == "light"
    assert request.sensor_overrides == "camera=false"
    assert request.timeout == pytest.approx(9.0)

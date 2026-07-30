import json
from pathlib import Path
import sys

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PACKAGE_ROOT.parents[0]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_scenarios"))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_config"))

from robot_sim_bringup.common import schema_validation as bringup_validation
from robot_sim_bringup.robot_domain.models import (
    Outcome,
    RunManifest,
    RunMetrics,
    RunStep,
    TaskEvent,
    ValidationRequest,
)
from robot_sim_bringup.robot_domain.sim_config_loader import (
    load_sim_profile,
    load_sim_profile_model,
)
from robot_sim_bringup.robot_domain.validation_cases import (
    load_validation_case,
    load_validation_case_model,
)
from robot_sim_scenarios import schema_validation as scenario_validation


def test_typed_profile_round_trips_legacy_mapping():
    legacy = load_sim_profile(profile_name="panda", include_optional_moveit=True)
    typed = load_sim_profile_model(profile_name="panda", include_optional_moveit=True)

    assert typed.name == "panda"
    assert typed.to_legacy_dict() == legacy


def test_typed_validation_case_round_trips_legacy_mapping():
    legacy = load_validation_case("panda_pick_place")
    typed = load_validation_case_model("panda_pick_place")

    assert typed.task_type == "pick_place"
    assert typed.scene == legacy["scene"]
    assert typed.to_legacy_dict() == legacy


def test_task_event_step_metrics_and_manifest_are_deterministic(tmp_path):
    event = TaskEvent(
        name="attach_object",
        status=Outcome.PASS,
        detail="state transitioned",
        data={"attempt": 1},
    )
    step = RunStep(
        name="validation_case:pick_place",
        status=Outcome.PASS,
        duration_sec=1.25,
        returncode=0,
    )
    metrics = RunMetrics("pick_place", "panda", "full", "tabletop_pick_place")
    metrics.add_step(step)
    metrics.add_task_event(event)
    metrics.passed = True
    metrics.values["artifacts"] = {"run_dir": tmp_path}

    mapping = metrics.to_mapping()
    assert mapping == RunMetrics.from_mapping(mapping).to_mapping()
    assert mapping["artifacts"]["run_dir"] == str(tmp_path)

    manifest_mapping = {
        "schema": 1,
        "case": {"name": "pick_place", "path": "case.yaml", "description": ""},
        "launch": {"profile": "panda"},
        "scene": {"name": "tabletop_pick_place"},
        "task": {"type": "pick_place", "regions": []},
        "module": {},
        "adapters": [],
        "external_packages": [],
        "external_launches": [],
        "command": ["run_case"],
        "git_commit": "abc",
        "started_at": "2026-01-01T00:00:00Z",
        "finished_at": None,
        "run_dir": str(tmp_path),
        "passed": False,
        "exit_code": None,
        "artifacts": {},
    }
    assert RunManifest.from_mapping(manifest_mapping).to_mapping() == manifest_mapping


def test_validation_request_preserves_cli_overrides(tmp_path):
    args = type(
        "Args",
        (),
        {
            "case": "empty_motion",
            "case_package": "",
            "output_dir": str(tmp_path),
            "profile": "panda",
            "profile_file": "",
            "profile_package": "",
            "scene": "",
            "scene_package": "",
            "scene_variant": "dense",
            "scene_param": ["count=3"],
            "mode": "mock",
            "sensor_overrides": "camera=false",
            "timeout": 12.0,
            "rosbag_duration": 3.0,
            "no_rosbag": True,
            "keep_sim": False,
        },
    )()

    request = ValidationRequest.from_namespace(args)

    assert request.output_dir == tmp_path
    assert request.scene_params == ("count=3",)
    assert request.no_rosbag is True


def test_schema_wrappers_delegate_to_identical_canonical_validation(tmp_path, monkeypatch):
    schema_dir = tmp_path / "schemas"
    schema_dir.mkdir()
    schema = {
        "$schema": "https://json-schema.org/draft/2020-12/schema",
        "type": "object",
        "required": ["schema", "kind", "value"],
        "additionalProperties": False,
        "properties": {
            "schema": {"const": 3},
            "kind": {"const": "sample"},
            "value": {"type": "string"},
        },
    }
    (schema_dir / "sample.schema.json").write_text(json.dumps(schema), encoding="utf-8")
    monkeypatch.setattr(bringup_validation, "_schema_dir", lambda: schema_dir)
    monkeypatch.setattr(scenario_validation, "_schema_dir", lambda: schema_dir)

    valid = {"schema": 3, "kind": "sample", "value": "ok"}
    for wrapper in (
        bringup_validation.validate_config_schema,
        scenario_validation.validate_config_schema,
    ):
        wrapper(valid, "sample.schema.json", "sample", tmp_path / "sample.yaml")

    invalid = {**valid, "value": 3}
    errors = []
    for wrapper in (
        bringup_validation.validate_config_schema,
        scenario_validation.validate_config_schema,
    ):
        with pytest.raises(RuntimeError) as caught:
            wrapper(invalid, "sample.schema.json", "sample", tmp_path / "sample.yaml")
        errors.append(str(caught.value))
    assert errors[0] == errors[1]

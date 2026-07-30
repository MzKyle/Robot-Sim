import json
from pathlib import Path
import sys

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PACKAGE_ROOT.parents[0]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_scenarios"))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_config"))

from robot_sim_bringup.common.registry import resolve_validation_case_path
from robot_sim_bringup.robot_domain.models import ValidationRequest
from robot_sim_bringup.robot_domain.reporting import ReportModel
from robot_sim_bringup.robot_domain.validation_pipeline import (
    ScriptedProcessAdapter,
    ValidationPipeline,
)
import robot_sim_bringup.robot_domain.validation_pipeline as pipeline_module


def _validation_metrics():
    return {
        "case_name": "empty_motion",
        "task_type": "empty_motion",
        "profile": "panda",
        "scene": "debug_empty",
        "seed": 7,
        "business_actions": [],
        "task_events": [],
        "task_event_summary": {"PASS": 0, "FAIL": 0, "SKIPPED": 0},
        "planning_scene": {
            "applied_collision_objects": 0,
            "collision_object_ids": [],
        },
        "phases": [{"region": "home", "success": True, "moveit_error_code": 1}],
        "start": {"region": "home", "success": True},
        "goal": {"region": "home", "success": True},
        "moveit_error_code": 1,
        "plan_success_rate": 1.0,
        "planning_time_sec": 0.2,
        "execution_time_sec": 0.4,
        "moveit_execute": True,
        "goal_position_error_m": 0.0,
        "object_position_error_m": None,
        "object_settled": None,
        "final_object_pose": {},
        "min_tcp_clearance_m": None,
        "max_controller_error_rad": 0.0,
        "peak_controller_error_rad": 0.0,
        "sensor_hz": {},
        "expected_topics": {},
        "tf_ok": True,
        "passed": True,
        "failures": [],
    }


def _adapter(*, fail_log_name=""):
    def on_run(command, log_path, timeout, env):
        del timeout, env
        if "profile-json" in command:
            log_path.write_text(
                json.dumps({"use_gazebo": False, "spawn_name": "panda"}),
                encoding="utf-8",
            )
        if "render-urdf" in command:
            output = Path(command[command.index("--output") + 1])
            output.write_text("<robot name=\"panda\"/>", encoding="utf-8")
        if "validate-case" in command:
            output = Path(command[command.index("--metrics-output") + 1])
            output.write_text(json.dumps(_validation_metrics()), encoding="utf-8")
        return {"returncode": 1 if log_path.name == fail_log_name else 0}

    return ScriptedProcessAdapter(run_handler=on_run)


def _request(tmp_path, **overrides):
    values = {
        "case": "empty_motion",
        "output_dir": tmp_path,
        "mode": "mock",
        "no_rosbag": True,
        "timeout": 0.01,
    }
    values.update(overrides)
    return ValidationRequest(**values)


@pytest.fixture(autouse=True)
def no_pipeline_sleep(monkeypatch):
    monkeypatch.setattr(pipeline_module.time, "sleep", lambda _: None)


def test_pipeline_success_returns_typed_result_and_complete_artifacts(tmp_path):
    adapter = _adapter()

    result = ValidationPipeline(adapter).execute(_request(tmp_path))

    assert result.passed is True
    assert result.exit_code == 0
    assert result.run_dir is not None
    assert result.manifest is not None
    assert result.metrics is not None
    assert result.metrics.values["plan_success_rate"] == pytest.approx(1.0)
    assert [
        step.name for step in result.metrics.steps
    ] == [
        "preflight",
        "profile_lint",
        "profile_summary",
        "render_urdf",
        "validate_urdf",
        "simulation_start",
        "gazebo_spawn",
        "joint_states",
        "controllers_active",
        "trajectory_action",
        "sensor_hz",
        "tf_tree",
        "moveit_plan_execute",
        "media_record",
        "validation_case:empty_motion",
        "rosbag_record",
    ]
    for artifact in (
        "manifest.json",
        "metrics.json",
        "validation_metrics.json",
        "events.ndjson",
        "report.md",
        "report.html",
    ):
        assert (result.run_dir / artifact).exists()
    assert [item[0] for item in adapter.trace].count("terminate") == 1


def test_pipeline_stage_failure_still_cleans_up_and_writes_reports(tmp_path):
    adapter = _adapter(fail_log_name="sensor_hz.log")

    result = ValidationPipeline(adapter).execute(_request(tmp_path))

    assert result.passed is False
    assert "sensor_hz" in result.error
    assert result.run_dir is not None
    assert (result.run_dir / "manifest.json").exists()
    assert (result.run_dir / "metrics.json").exists()
    assert (result.run_dir / "events.ndjson").exists()
    assert (result.run_dir / "report.md").exists()
    assert (result.run_dir / "report.html").exists()
    assert [item[0] for item in adapter.trace].count("terminate") == 1


def test_pipeline_keep_sim_leaves_simulation_process_running(tmp_path):
    adapter = _adapter()

    result = ValidationPipeline(adapter).execute(
        _request(tmp_path, keep_sim=True)
    )

    assert result.passed is True
    assert not [item for item in adapter.trace if item[0] == "terminate"]


def test_pipeline_rosbag_failure_is_finalized_and_process_is_stopped(tmp_path):
    adapter = _adapter()

    result = ValidationPipeline(adapter).execute(
        _request(tmp_path, no_rosbag=False, rosbag_duration=0.0)
    )

    assert result.passed is False
    assert "rosbag metadata was not created" in result.error
    assert result.run_dir is not None
    assert (result.run_dir / "report.html").exists()
    terminated = [item for item in adapter.trace if item[0] == "terminate"]
    assert len(terminated) >= 2


def test_pipeline_media_failure_cleans_media_before_simulation(tmp_path):
    raw = yaml.safe_load(
        resolve_validation_case_path("empty_motion").read_text(encoding="utf-8")
    )
    raw["artifacts"]["media"] = {
        "enabled": True,
        "source_topic": "/camera/image",
        "screenshot": True,
        "video": True,
        "fps": 10.0,
        "required": True,
    }
    case_path = tmp_path / "media_failure.yaml"
    case_path.write_text(yaml.safe_dump(raw, sort_keys=False), encoding="utf-8")
    adapter = _adapter()

    result = ValidationPipeline(adapter).execute(
        _request(tmp_path, case=str(case_path))
    )

    assert result.passed is False
    assert "media metadata was not created" in result.error
    starts = [item for item in adapter.trace if item[0] == "start"]
    assert len(starts) == 2
    terminated = [item for item in adapter.trace if item[0] == "terminate"]
    assert terminated[0][1].startswith(sys.executable)
    assert terminated[0][3] is False
    assert "ros2 launch robot_sim_bringup" in terminated[-1][1]
    assert terminated[-1][3] is True


def test_report_renderers_share_one_normalized_model(tmp_path):
    manifest = {
        "schema": 1,
        "case": {"name": "demo", "description": "same model"},
        "launch": {"profile": "panda", "mode": "mock"},
        "scene": {"name": "debug_empty"},
        "task": {"type": "empty_motion"},
        "started_at": "2026-01-01T00:00:00Z",
        "finished_at": "2026-01-01T00:00:01Z",
        "run_dir": str(tmp_path),
        "passed": False,
        "exit_code": 1,
        "artifacts": {"metrics": str(tmp_path / "metrics.json")},
    }
    metrics = {
        "passed": False,
        "error": "boom",
        "steps": [],
        "task_events": [],
    }

    report = ReportModel.from_run(manifest, metrics)
    markdown = report.render_markdown()
    html = report.render_html()

    assert report.status == "FAIL"
    assert "demo" in markdown and "demo" in html
    assert "boom" in markdown and "boom" in html
    assert "metrics.json" in markdown and "metrics.json" in html

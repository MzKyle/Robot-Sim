from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

import pytest
import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PACKAGE_ROOT.parents[0]
REPO_ROOT = PACKAGE_ROOT.parents[2]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_scenarios"))

from robot_sim_bringup.migrate_config import migrate_mapping
from robot_sim_bringup.module_adapter import adapter_dependencies
from robot_sim_bringup.module_runner import _matches_expectation
from robot_sim_bringup.registry import resolve_profile_path, resolve_validation_case_path
from robot_sim_bringup.robot_domain.gazebo_actions import (
    detachable_joint_topics,
    detachable_joint_xacro_args,
    model_pose_from_pose_info,
)
from robot_sim_bringup.robot_domain.models import Outcome, TaskEvent
from robot_sim_bringup.run_case import (
    CommandRunner,
    FAILURE,
    run_case,
)
from robot_sim_bringup.robot_domain.reporting import ReportModel
from robot_sim_bringup.robot_domain.validation_pipeline import (
    write_effective_profile,
    write_events,
)
from robot_sim_bringup.scaffold_robot import scaffold_robot
from robot_sim_bringup.schema_validation import validate_config_schema
from robot_sim_bringup.sim_config_loader import load_sim_profile
from robot_sim_bringup.sim_launch_builder import _spawner_arguments, _spawner_nodes
from robot_sim_bringup.robot_domain.runtime_checks import (
    frequency_from_stamps,
    message_stamp_seconds,
)
from robot_sim_bringup.task_runners import get_task_runner
from robot_sim_bringup.validation_cases import load_validation_case
from robot_sim_bringup.validation_cases import collision_primitives_from_scene


def test_builtin_v3_profiles_and_cases_validate():
    profile_dirs = [
        REPO_ROOT / "examples" / "robot_arm" / "robot_sim" / "profiles",
    ]
    for path in sorted(path for directory in profile_dirs for path in directory.glob("*.yaml")):
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        validate_config_schema(raw, "sim_profile.schema.json", "sim_profile", path)

    case_dirs = [
        REPO_ROOT / "examples" / "robot_arm" / "robot_sim" / "validation_cases",
        REPO_ROOT / "integrations" / "welding" / "robot_sim" / "validation_cases",
    ]
    for path in sorted(path for directory in case_dirs for path in directory.glob("*.yaml")):
        raw = yaml.safe_load(path.read_text(encoding="utf-8"))
        validate_config_schema(raw, "validation_case.schema.json", "validation_case", path)


def test_robot_domain_loads_profile_and_case():
    profile = load_sim_profile(profile_name="panda")
    case = load_validation_case("empty_motion")

    assert profile["name"] == "panda"
    assert case["name"] == "empty_motion"
    assert case["task_type"] == "empty_motion"


def test_panda_pick_place_uses_ordered_waypoints():
    case = load_validation_case("panda_pick_place")

    media = case["artifacts"]["media"]
    assert case["moveit"]["execute"] is True
    assert case["mode"] == "full"
    assert case["task"]["pick_region"] == "pick_grasp"
    assert case["task"]["place_region"] == "place_drop"
    assert case["task"]["object"]["detachable_joint"]["require_state"] is True
    assert case["pass_criteria"]["max_object_position_error_m"] == pytest.approx(0.05)
    assert media == {
        "enabled": True,
        "source_topic": "/tabletop_pick_place/director/image",
        "screenshot": True,
        "video": True,
        "fps": 10.0,
        "required": True,
    }
    assert case["task_regions"] == [
        "pick_pregrasp",
        "pick_grasp",
        "pick_lift",
        "place_pregrasp",
        "place_drop",
        "place_retreat",
    ]
    for region in case["task_regions"]:
        assert len(case["task"]["joint_waypoints"][region]) == 7
    cube = next(scene_object for scene_object in case["scene"].objects if scene_object.name == "pick_red_cube")
    target_center = _region_center(case["scene"].regions["place_target"])
    pick_center = _region_center(case["scene"].regions["pick_grasp"])
    place_center = _region_center(case["scene"].regions["place_drop"])
    assert cube.pose[:3] == pytest.approx((0.50, 0.0, 0.45))
    assert target_center == pytest.approx((0.42, 0.16, 0.45))
    assert pick_center[:2] == pytest.approx(cube.pose[:2])
    assert place_center[:2] == pytest.approx(target_center[:2])
    actions = get_task_runner("pick_place").business_actions(case)
    assert [action["name"] for action in actions] == [
        "open_gripper",
        "move_to_pick_pregrasp",
        "move_to_pick_grasp",
        "close_gripper",
        "attach_object",
        "move_to_pick_lift",
        "move_to_place_pregrasp",
        "move_to_place_drop",
        "detach_object",
        "open_gripper",
        "move_to_place_retreat",
    ]


def test_effective_profile_injects_media_image_bridge_only_for_media_cases(tmp_path):
    case = load_validation_case("panda_pick_place")
    effective = {
        "profile": case["profile"],
        "profile_file": "",
        "profile_package": "",
        "mode": case["mode"],
        "layout": case["layout"],
        "timeout": case["timeout_sec"],
        "sensor_overrides": case["sensor_overrides"],
    }

    profile_path = write_effective_profile(case, effective, tmp_path)
    raw = yaml.safe_load(Path(profile_path).read_text(encoding="utf-8"))

    assert "validation_media" in raw["bridges"]
    bridge = raw["bridge_groups"]["validation_media"]
    assert bridge["node_name"] == "validation_media_bridge"
    assert bridge["namespace"] == ""
    assert bridge["topics"] == [
        {
            "ros_topic_name": "/tabletop_pick_place/director/image",
            "gz_topic_name": "/tabletop_pick_place/director/image",
            "ros_type_name": "sensor_msgs/msg/Image",
            "gz_type_name": "gz.msgs.Image",
            "direction": "GZ_TO_ROS",
        }
    ]


def test_builtin_registry_resolves_robot_assets():
    assert "examples/robot_arm" in str(resolve_profile_path("panda"))
    assert "examples/robot_arm" in str(resolve_validation_case_path("industrial_planning_goal"))
    assert "integrations/welding" in str(resolve_validation_case_path("weld_pre_positioning_scan_and_move"))


def test_run_case_rejects_schema4_case_with_migration_hint(tmp_path, capsys):
    case_path = tmp_path / "generic_v4.yaml"
    case_path.write_text(yaml.safe_dump({
        "schema": 4,
        "kind": "validation_case",
        "name": "generic_v4",
        "description": "Moved generic validation case.",
        "system": {"type": "ros2_pipeline"},
        "artifacts": {"rosbag": {"enabled": False}, "reports": ["md"]},
    }), encoding="utf-8")
    args = type("Args", (), {
        "case": str(case_path),
        "case_package": "",
        "output_dir": str(tmp_path),
        "profile": "",
        "profile_file": "",
        "profile_package": "",
        "scene": "",
        "scene_package": "",
        "scene_variant": "",
        "scene_param": [],
        "mode": None,
        "sensor_overrides": None,
        "timeout": None,
        "rosbag_duration": 0.0,
        "no_rosbag": True,
        "keep_sim": False,
    })()

    assert run_case(args, CommandRunner()) == FAILURE
    assert "robot_validation" in capsys.readouterr().err


def test_scaffold_robot_outputs_schema_v3_package(tmp_path):
    args = type("Args", (), {
        "package": "demo_robot_pkg",
        "robot_name": "demo_bot",
        "output": str(tmp_path),
        "planning_group": "manipulator",
        "tool_link": "tool0",
        "joint_names": ["joint_1", "joint_2", "joint_3"],
        "sensor_set": "camera,depth,lidar,imu",
        "with_gripper": "true",
    })()

    package_dir = scaffold_robot(args)
    profile_path = package_dir / "robot_sim" / "profiles" / "demo_bot.yaml"
    case_path = package_dir / "robot_sim" / "validation_cases" / "smoke_empty_motion.yaml"

    profile_raw = yaml.safe_load(profile_path.read_text(encoding="utf-8"))
    case_raw = yaml.safe_load(case_path.read_text(encoding="utf-8"))
    validate_config_schema(profile_raw, "sim_profile.schema.json", "sim_profile", profile_path)
    validate_config_schema(case_raw, "validation_case.schema.json", "validation_case", case_path)
    assert profile_raw["capabilities"]["task_families"][:2] == ["empty_motion", "obstacle_clearance"]
    assert not (package_dir / "robot_sim" / "data_sources").exists()
    assert not (package_dir / "robot_sim" / "adapters").exists()


def test_migrate_validation_case_v2_to_v3_schema():
    source = resolve_validation_case_path("empty_motion")
    raw = yaml.safe_load(source.read_text(encoding="utf-8"))
    raw["schema"] = 2

    migrated = migrate_mapping(raw, "validation_case")

    assert migrated["schema"] == 3
    validate_config_schema(migrated, "validation_case.schema.json", "validation_case", source)


def test_schema_v2_reports_migration_hint(tmp_path):
    source = resolve_validation_case_path("industrial_planning_goal")
    raw = yaml.safe_load(source.read_text(encoding="utf-8"))
    raw["schema"] = 2
    path = tmp_path / "legacy_case.yaml"
    path.write_text(yaml.safe_dump(raw), encoding="utf-8")

    with pytest.raises(RuntimeError, match="migrate_config"):
        validate_config_schema(raw, "validation_case.schema.json", "validation_case", path)


def test_adapter_registry_declares_dynamic_ros_dependencies():
    assert adapter_dependencies({"type": "tf_to_tcp_pos"}) == ["weld_interface/msg/TcpPos"]
    assert "weld_interface/srv/Scan3d" in adapter_dependencies({"type": "scan3d_service"})
    assert "std_srvs/srv/SetBool" in adapter_dependencies({"type": "loop_motion_services"})


def test_module_topic_expectation_predicates():
    assert _matches_expectation("RUNNING", {"contains": "RUN"})[0] is True
    assert _matches_expectation(0.012, {"abs_max": 0.02})[0] is True
    assert _matches_expectation(None, {"exists": True})[0] is False


def test_collision_primitives_use_explicit_lowpoly_collision_geometry():
    scene = SimpleNamespace(
        objects=[
            SimpleNamespace(
                name="decorated_fixture",
                object_type="model",
                tags=("fixture",),
                raw={
                    "static": True,
                    "collision": True,
                    "visual_only": False,
                    "pose": [0.4, 0.1, 0.2, 0.0, 0.0, 0.0],
                    "visual_geometry": {
                        "type": "mesh",
                        "uri": "model://fixture/meshes/high_detail.obj",
                        "scale": [1.0, 1.0, 1.0],
                    },
                    "collision_geometry": {
                        "type": "box",
                        "size": [0.30, 0.20, 0.10],
                    },
                },
            ),
            SimpleNamespace(
                name="decorated_station",
                object_type="model",
                tags=("fixture",),
                raw={
                    "static": True,
                    "pose": [0.7, -0.1, 0.2, 0.0, 0.0, 0.0],
                    "links": [
                        {
                            "name": "station_link",
                            "pose": [0.1, 0.0, 0.0, 0.0, 0.0, 0.0],
                            "collision": True,
                            "visual_only": False,
                            "visual_geometry": {
                                "type": "mesh",
                                "uri": "model://station/meshes/high_detail.obj",
                            },
                            "collision_geometry": {
                                "type": "cylinder",
                                "radius": 0.04,
                                "length": 0.20,
                            },
                        },
                    ],
                },
            ),
        ],
    )

    primitives = collision_primitives_from_scene(scene)

    assert [primitive["id"] for primitive in primitives] == [
        "decorated_fixture_link_collision",
        "decorated_station_station_link_collision",
    ]
    assert primitives[0]["geometry"] == {"type": "box", "size": [0.30, 0.20, 0.10]}
    assert primitives[1]["geometry"] == {"type": "cylinder", "radius": 0.04, "length": 0.20}


def test_controller_spawners_share_one_group_activation_process():
    profile = load_sim_profile(profile_name="panda")

    nodes = _spawner_nodes(
        profile,
        "/controller_manager",
        profile["control"]["controllers_file"],
        {"use_gripper": False},
    )

    assert len(nodes) == 1
    arguments = _spawner_arguments(
        profile["control"]["spawners"][:2],
        "/controller_manager",
        profile["control"]["controllers_file"],
    )
    assert arguments[:2] == ["joint_state_broadcaster", "arm_controller"]
    assert "--activate-as-group" in arguments
    assert arguments[arguments.index("--switch-timeout") + 1] == "90.0"
    assert "-t" not in arguments


def test_sensor_frequency_prefers_simulation_message_stamps():
    msg = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=12, nanosec=250_000_000))
    )

    assert message_stamp_seconds(msg) == pytest.approx(12.25)
    assert frequency_from_stamps([1.0, 1.1, 1.2]) == pytest.approx(10.0)
    assert frequency_from_stamps([1.0, 1.0]) is None


def test_detachable_joint_xacro_args_are_derived_from_case():
    case = {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"target_link": "panda_link8"},
        "task": {
            "object": {
                "model": "pick_red_cube",
                "attach_link": "panda_link8",
                "gazebo_attach_link": "panda_link7",
                "child_link": "link",
            }
        },
    }

    args = detachable_joint_xacro_args(case)

    assert args["enable_detachable_joint"] == "true"
    assert args["detachable_parent_link"] == "panda_link7"
    assert args["detachable_child_model"] == "pick_red_cube"
    assert args["detachable_attach_topic"] == "/robot_sim/panda_pick_place/pick_red_cube/grasp/attach"
    assert detachable_joint_topics(case)["detach"] == "/robot_sim/panda_pick_place/pick_red_cube/grasp/detach"


def test_model_pose_from_pose_info_accepts_missing_default_fields():
    payload = {
        "pose": [
            {"name": "ground_plane", "position": {}, "orientation": {"w": 1}},
            {"name": "pick_red_cube", "position": {"x": 1.1, "z": 0.82}},
        ]
    }

    pose = model_pose_from_pose_info(payload, "pick_red_cube")

    assert pose["position"] == {"x": 1.1, "y": 0.0, "z": 0.82}
    assert pose["orientation"] == {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0}


def test_write_events_ndjson_records_steps_task_events_and_run_status(tmp_path):
    metrics = {
        "passed": False,
        "error": "validation failed",
        "steps": [
            {
                "name": "preflight",
                "status": "PASS",
                "passed": True,
                "finished_at": "2026-07-28T01:00:00Z",
                "log": "preflight.log",
                "returncode": 0,
                "duration_sec": 0.1,
            },
        ],
        "task_events": [
            _event_mapping("attach_object", False, "missing implementation"),
        ],
        "artifacts": {},
    }
    manifest = {
        "run_dir": str(tmp_path),
        "finished_at": "2026-07-28T01:00:01Z",
        "exit_code": 1,
    }

    write_events(tmp_path, manifest, metrics)

    lines = [
        yaml.safe_load(line)
        for line in (tmp_path / "events.ndjson").read_text(encoding="utf-8").splitlines()
    ]
    assert [line["scope"] for line in lines] == ["step", "task", "run"]
    assert lines[1]["status"] == "FAIL"
    assert lines[2]["name"] == "run_finished"
    assert metrics["artifacts"]["events"] == str(tmp_path / "events.ndjson")


def test_html_report_renders_structured_dashboard_with_relative_artifact_links(tmp_path):
    manifest = {
        "case": {"name": "panda_pick_place", "description": "demo case"},
        "launch": {"profile": "panda", "mode": "full"},
        "scene": {"name": "tabletop_pick_place"},
        "task": {"type": "pick_place"},
        "started_at": "2026-07-28T01:00:00Z",
        "finished_at": "2026-07-28T01:01:00Z",
        "run_dir": str(tmp_path),
        "artifacts": {
            "metrics": str(tmp_path / "metrics.json"),
            "simulation_log": str(tmp_path / "logs" / "sim.launch.log"),
            "media_screenshot": str(tmp_path / "media" / "final.png"),
            "media_video": str(tmp_path / "media" / "pick_place.mp4"),
        },
    }
    metrics = {
        "passed": True,
        "plan_success_rate": 1.0,
        "execution_time_sec": 12.345,
        "goal_position_error_m": 0.061,
        "object_position_error_m": 0.023,
        "final_object_pose": {
            "position": [0.42, 0.16, 0.45],
            "orientation": {"w": 1.0},
        },
        "media": {
            "ok": True,
            "frame_count": 12,
            "duration_sec": 1.2,
            "screenshot": str(tmp_path / "media" / "final.png"),
            "video": str(tmp_path / "media" / "pick_place.mp4"),
        },
        "max_controller_error_rad": 0.199,
        "tf_ok": True,
        "task_event_summary": {"PASS": 2, "FAIL": 0, "SKIPPED": 0},
        "steps": [
            {"name": "preflight", "status": "PASS", "duration_sec": 0.1, "log": str(tmp_path / "logs" / "preflight.log")},
        ],
        "phases": [
            {
                "region": "pick_pregrasp",
                "success": True,
                "execution_mode": "joint_trajectory",
                "execution_time_sec": 4.2,
                "target_pose": [0.5, 0.0, 0.65],
            }
        ],
        "business_actions": [{"name": "attach_object", "type": "moveit_attach", "object": "pick_red_cube"}],
        "task_events": [_event_mapping("attach_object", True, "attached")],
        "sensor_hz": {"/camera/color/image_raw": {"hz": 30.0, "samples": 10, "ok": True}},
    }

    report = ReportModel.from_run(manifest, metrics)
    html = report.render_html()

    assert "<pre>" not in html
    assert "metric-grid" in html
    assert "Validation Phases" in html
    assert "Task Events" in html
    assert "status-pass" in html
    assert 'href="metrics.json"' in html
    assert 'href="logs/sim.launch.log"' in html
    assert "<img" in html
    assert "<video" in html
    assert "media/final.png" in html
    assert "Object Error" in html

    markdown = report.render_markdown()
    assert "Object position error" in markdown
    assert "media/pick_place.mp4" in markdown


def test_media_encoder_writes_decodable_png_and_h264_mp4(tmp_path):
    from robot_sim_bringup.robot_domain.media_capture import encode_rgb_media

    frames = [
        bytes([
            255, 0, 0, 0, 255, 0,
            0, 0, 255, 255, 255, 255,
        ]),
        bytes([
            255, 255, 0, 0, 255, 255,
            255, 0, 255, 16, 16, 16,
        ]),
        bytes([
            48, 64, 96, 96, 64, 48,
            16, 128, 240, 240, 128, 16,
        ]),
    ]

    result = encode_rgb_media(
        frames,
        width=2,
        height=2,
        output_dir=tmp_path,
        fps=2.0,
        screenshot=True,
        video=True,
    )

    assert result["ok"] is True
    assert result["frame_count"] == 3
    assert Path(result["screenshot"]).exists()
    assert Path(result["video"]).exists()

    probe = subprocess.run(
        [
            "ffprobe",
            "-v",
            "error",
            "-select_streams",
            "v:0",
            "-show_entries",
            "stream=codec_name,pix_fmt,width,height",
            "-of",
            "default=noprint_wrappers=1",
            result["video"],
        ],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    assert probe.returncode == 0
    assert "codec_name=h264" in probe.stdout
    assert "pix_fmt=yuv420p" in probe.stdout


def test_media_encoder_reports_no_frames_and_missing_ffmpeg(tmp_path, monkeypatch):
    from robot_sim_bringup.robot_domain import media_capture

    no_frames = media_capture.encode_rgb_media([], width=2, height=2, output_dir=tmp_path, fps=2.0)
    assert no_frames["ok"] is False
    assert "no camera frames" in no_frames["error"]

    monkeypatch.setattr(media_capture.shutil, "which", lambda command: None)
    no_ffmpeg = media_capture.encode_rgb_media(
        [bytes([0, 0, 0] * 4)],
        width=2,
        height=2,
        output_dir=tmp_path,
        fps=2.0,
    )
    assert no_ffmpeg["ok"] is False
    assert "ffmpeg" in no_ffmpeg["error"]


def _region_center(region):
    return tuple(
        (float(region.min_bounds[index]) + float(region.max_bounds[index])) / 2.0
        for index in range(3)
    )


def _event_mapping(name, ok, detail):
    return TaskEvent(
        name=name,
        status=Outcome.PASS if ok else Outcome.FAIL,
        ok=ok,
        detail=detail,
        message=detail,
        error="" if ok else detail,
    ).to_mapping()

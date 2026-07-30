from pathlib import Path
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
import robot_sim_bringup.robot_domain.sim_smoke_helper as smoke_helper
from robot_sim_bringup.run_case import (
    CommandRunner,
    FAILURE,
    run_case,
    _render_html_report,
    _render_markdown_report,
    _write_effective_profile,
    _write_events,
)
from robot_sim_bringup.scaffold_robot import scaffold_robot
from robot_sim_bringup.schema_validation import validate_config_schema
from robot_sim_bringup.sim_config_loader import load_sim_profile
from robot_sim_bringup.sim_launch_builder import _spawner_arguments, _spawner_nodes
from robot_sim_bringup.sim_smoke_helper import (
    _frequency_from_stamps,
    _message_stamp_seconds,
    _task_after_phase,
    _task_before_phase,
    _task_before_phases,
    _task_event,
    _task_event_summary,
    _validation_passed,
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
    target_center = smoke_helper._region_center(case["scene"].regions["place_target"])
    pick_center = smoke_helper._region_center(case["scene"].regions["pick_grasp"])
    place_center = smoke_helper._region_center(case["scene"].regions["place_drop"])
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

    profile_path = _write_effective_profile(case, effective, tmp_path)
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

    assert _message_stamp_seconds(msg) == pytest.approx(12.25)
    assert _frequency_from_stamps([1.0, 1.1, 1.2]) == pytest.approx(10.0)
    assert _frequency_from_stamps([1.0, 1.0]) is None


def test_plan_only_pick_place_skips_side_effect_task_events():
    case = {
        "task_type": "pick_place",
        "moveit": {"execute": False},
        "task_regions": ["pick_region", "place_region"],
        "task": {},
    }

    events = []
    events.extend(_task_before_phases(None, {}, case, 1.0))
    events.extend(_task_before_phase(None, {}, case, 0, "pick_region", 1.0))
    events.extend(_task_after_phase(None, {}, case, 0, "pick_region", 1.0))
    events.extend(_task_after_phase(None, {}, case, 1, "place_region", 1.0))

    by_name = {event["name"]: event for event in events}
    assert by_name["plan_only"]["status"] == "PASS"
    assert by_name["gripper_close"]["status"] == "SKIPPED"
    assert by_name["attach_object"]["status"] == "SKIPPED"
    assert by_name["detach_object"]["status"] == "SKIPPED"
    assert by_name["verify_object_pose"]["status"] == "SKIPPED"
    assert _task_event_summary(events)["SKIPPED"] == 6


def test_plan_only_conveyor_skips_command_topic_validation():
    case = {
        "task_type": "conveyor_sorting",
        "moveit": {"execute": False},
        "task_regions": ["pick_window", "sort_bin"],
        "task": {"conveyor": {}},
    }

    events = _task_before_phases(None, {}, case, 1.0)

    assert events[-1]["name"] == "start_conveyor"
    assert events[-1]["status"] == "SKIPPED"
    assert not any(event["status"] == "FAIL" for event in events)


def test_pick_place_side_effects_follow_named_regions():
    case = {
        "task_type": "pick_place",
        "moveit": {"execute": False},
        "task_regions": [
            "pick_pregrasp",
            "pick_grasp",
            "pick_lift",
            "place_drop",
            "place_retreat",
        ],
        "task": {
            "pick_region": "pick_grasp",
            "place_region": "place_drop",
        },
    }

    events = []
    for index, region in enumerate(case["task_regions"]):
        events.extend(_task_after_phase(None, {}, case, index, region, 1.0))

    assert [event["name"] for event in events] == [
        "gripper_close",
        "attach_object",
        "detach_object",
        "gripper_open",
        "verify_object_pose",
    ]


def test_execute_fixture_task_marks_unavailable_detachable_joint_failed(monkeypatch):
    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper, "_wait_for_gz_topic_subscriber_count", lambda topic, count, timeout: False)
    case = {
        "task_type": "fixture_to_pallet",
        "name": "fixture_case",
        "moveit": {"execute": True},
        "task_regions": ["fixture", "pallet"],
        "task": {"object": {"model": "pallet_and_parts", "attach_link": "tool0"}},
    }

    events = []
    events.extend(_task_after_phase(None, {}, case, 0, "fixture", 1.0))
    events.extend(_task_after_phase(None, {}, case, 1, "pallet", 1.0))

    assert [event["status"] for event in events] == ["FAIL", "FAIL", "FAIL"]
    metrics = _passing_validation_metrics(events)
    assert _validation_passed(metrics, _pass_criteria(), 1) is False
    assert "task event failed: attach_workpiece" in metrics["failures"][0]


@pytest.mark.parametrize(
    ("observed_state", "expected_status", "message"),
    [
        ("attached", "PASS", "state=attached"),
        (None, "FAIL", "state was not received"),
        ("detached", "FAIL", "state mismatch"),
    ],
)
def test_required_detachable_joint_state_uses_string_transition_sample(
    monkeypatch,
    observed_state,
    expected_status,
    message,
):
    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper, "_wait_for_gz_topic_subscriber_count", lambda topic, count, timeout: True)
    monkeypatch.setattr(smoke_helper, "_wait_for_gz_topic_publisher_count", lambda topic, count, timeout: True)
    monkeypatch.setattr(smoke_helper, "_publish_empty_and_wait_detachable_state", lambda topic, state_topic, timeout: {
        "publish": {"ok": True, "returncode": 0, "output": ""},
        "state": observed_state,
        "output": "",
    })
    case = {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "task": {
            "object": {
                "model": "pick_red_cube",
                "detachable_joint": {"require_state": True},
            }
        },
    }

    event = smoke_helper._gazebo_attach_object(case, 1.0)

    assert event["status"] == expected_status
    assert message in event["detail"]


def test_detachable_joint_state_monitor_observes_required_transition(monkeypatch):
    class Monitor:
        ready = True
        transport = "python-monitor"

        def checkpoint(self):
            return 3

        def wait_for_transition(self, after_index, timeout):
            assert after_index == 3
            return "attached"

    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper, "_wait_for_gz_topic_subscriber_count", lambda topic, count, timeout: True)
    monkeypatch.setattr(smoke_helper, "_wait_for_gz_topic_publisher_count", lambda topic, count, timeout: True)
    monkeypatch.setattr(smoke_helper, "publish_empty", lambda topic, timeout: {
        "ok": True,
        "returncode": 0,
        "output": "",
    })
    monkeypatch.setattr(
        smoke_helper,
        "_publish_empty_and_wait_detachable_state",
        lambda topic, state_topic, timeout: pytest.fail("per-command listener should not run"),
    )
    case = {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "task": {
            "object": {
                "model": "pick_red_cube",
                "detachable_joint": {"require_state": True},
            }
        },
    }

    event = smoke_helper._gazebo_attach_object(case, 1.0, state_monitor=Monitor())

    assert event["status"] == "PASS"
    assert event["data"]["state"] == "attached"
    assert event["data"]["state_transport"] == "python-monitor"


def test_detachable_joint_state_monitor_marks_ready_after_observed_state():
    condition = smoke_helper.threading.Condition()
    monitor = smoke_helper._DetachableJointStateMonitor(
        "/robot_sim/case/cube/grasp/state",
        condition,
        ["attached"],
        False,
        transport="cli-monitor",
    )

    state = monitor.wait_for_transition(0, timeout=0.1)

    assert state == "attached"
    assert monitor.ready is True


def test_prepare_detachable_joint_initial_state_allows_already_detached(monkeypatch):
    class Monitor:
        def close(self):
            pass

    monkeypatch.setattr(smoke_helper, "_detachable_joint_state_monitor_for_case", lambda case: Monitor())
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(smoke_helper, "_gazebo_detach_object", lambda case, timeout, name, state_monitor=None: _task_event(
        name,
        False,
        "Gazebo detachable joint detach state was not received on /robot_sim/case/cube/grasp/state",
        data={"topic": "/robot_sim/case/cube/grasp/detach"},
    ))
    case = {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "task": {
            "object": {
                "model": "pick_red_cube",
                "detachable_joint": {"require_state": True},
            }
        },
    }

    event = smoke_helper._prepare_detachable_joint_initial_state(case, 1.0)

    assert event["status"] == "PASS"
    assert event["name"] == "detachable_joint_prepare_detached"
    assert event["data"]["assumed_already_detached"] is True


def test_prepare_detachable_joint_initial_state_retries_until_detached(monkeypatch):
    class Monitor:
        def close(self):
            pass

    events = [
        _task_event(
            "detachable_joint_prepare_detached",
            False,
            "Gazebo detachable joint detach state was not received on /robot_sim/case/cube/grasp/state",
        ),
        _task_event(
            "detachable_joint_prepare_detached",
            False,
            "Gazebo detachable joint detach state was not received on /robot_sim/case/cube/grasp/state",
        ),
        _task_event(
            "detachable_joint_prepare_detached",
            True,
            "Gazebo detachable joint detach command published for model=pick_red_cube; state=detached",
            data={"state": "detached"},
        ),
    ]
    calls = []

    def detach(case, timeout, name, state_monitor=None):
        calls.append(name)
        return events.pop(0)

    monkeypatch.setattr(smoke_helper, "_detachable_joint_state_monitor_for_case", lambda case: Monitor())
    monkeypatch.setattr(smoke_helper, "_gazebo_detach_object", detach)
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: None)
    case = {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "task": {
            "object": {
                "model": "pick_red_cube",
                "detachable_joint": {"require_state": True},
            }
        },
    }

    event = smoke_helper._prepare_detachable_joint_initial_state(case, 1.0)

    assert event["status"] == "PASS"
    assert event["data"]["state"] == "detached"
    assert len(calls) == 3


def test_detachable_joint_state_uses_python_transport_before_cli(monkeypatch):
    def python_transport(topic, state_topic, timeout):
        return {
            "publish": {"ok": True, "returncode": 0, "output": ""},
            "state": "attached",
            "output": "attached",
            "listener_ready": True,
            "transport": "python",
        }

    def cli_fallback(topic, state_topic, timeout):
        raise AssertionError("CLI fallback should not run when Python transport is available")

    monkeypatch.setattr(
        smoke_helper,
        "_publish_empty_and_wait_detachable_state_with_python_transport",
        python_transport,
    )
    monkeypatch.setattr(
        smoke_helper,
        "_publish_empty_and_wait_detachable_state_with_cli",
        cli_fallback,
    )

    result = smoke_helper._publish_empty_and_wait_detachable_state(
        "/robot_sim/case/cube/grasp/attach",
        "/robot_sim/case/cube/grasp/state",
        timeout=2.0,
    )

    assert result["transport"] == "python"
    assert result["state"] == "attached"


def test_detachable_joint_state_cli_listener_is_ready_before_command_publish(monkeypatch):
    calls = []
    info_outputs = iter([
        "No publishers on topic [/robot_sim/case/cube/grasp/state]\n"
        "No subscribers on topic [/robot_sim/case/cube/grasp/state]\n",
        "No publishers on topic [/robot_sim/case/cube/grasp/state]\n"
        "No subscribers on topic [/robot_sim/case/cube/grasp/state]\n",
        "No publishers on topic [/robot_sim/case/cube/grasp/state]\n"
        "Subscribers [Address, Message Type]:\n"
        "  tcp://127.0.0.1:12345, google.protobuf.Message\n",
    ])

    class FakeListener:
        def communicate(self, timeout=None):
            calls.append(("communicate", timeout))
            return ('{"data":"attached"}\n', "")

        def poll(self):
            return None

        def terminate(self):
            calls.append(("terminate",))

        def kill(self):
            calls.append(("kill",))

    def fake_popen(command, **kwargs):
        calls.append(("popen", tuple(command)))
        return FakeListener()

    def fake_run(command, **kwargs):
        assert tuple(command) == ("gz", "topic", "-i", "-t", "/robot_sim/case/cube/grasp/state")
        calls.append(("topic_info",))
        return SimpleNamespace(returncode=0, stdout=next(info_outputs))

    def fake_publish_empty(topic, timeout):
        calls.append(("publish", topic))
        return {"ok": True, "returncode": 0, "output": ""}

    monkeypatch.setattr(smoke_helper.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(smoke_helper.subprocess, "run", fake_run)
    monkeypatch.setattr(smoke_helper, "publish_empty", fake_publish_empty)
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: calls.append(("sleep", seconds)))

    result = smoke_helper._publish_empty_and_wait_detachable_state_with_cli(
        "/robot_sim/case/cube/grasp/attach",
        "/robot_sim/case/cube/grasp/state",
        timeout=2.0,
    )

    assert result["listener_ready"] is True
    assert result["state"] == "attached"
    assert calls.index(("popen", ("gz", "topic", "-e", "-n", "1", "--json-output", "-t", "/robot_sim/case/cube/grasp/state"))) < calls.index(("publish", "/robot_sim/case/cube/grasp/attach"))
    assert calls.count(("topic_info",)) == 3


def test_gz_topic_subscriber_count_from_info_parses_cli_output():
    assert smoke_helper._gz_topic_subscriber_count_from_info(
        "No publishers on topic [/state]\nNo subscribers on topic [/state]\n"
    ) == 0
    assert smoke_helper._gz_topic_subscriber_count_from_info(
        "Publishers [Address, Message Type]:\n"
        "  tcp://127.0.0.1:9999, gz.msgs.StringMsg\n"
        "Subscribers [Address, Message Type]:\n"
        "  tcp://127.0.0.1:1111, google.protobuf.Message\n"
        "  tcp://127.0.0.1:2222, google.protobuf.Message\n"
    ) == 2
    assert smoke_helper._gz_topic_publisher_count_from_info(
        "Publishers [Address, Message Type]:\n"
        "  tcp://127.0.0.1:9999, gz.msgs.StringMsg\n"
        "Subscribers [Address, Message Type]:\n"
        "  tcp://127.0.0.1:1111, google.protobuf.Message\n"
    ) == 1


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


def test_verify_gazebo_object_pose_uses_place_target_region(monkeypatch):
    region = SimpleNamespace(
        min_bounds=(1.15, 0.20, 0.45),
        max_bounds=(1.15, 0.20, 0.45),
    )
    case = {
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "pass_criteria": {
            "position_tolerance_m": 0.05,
            "max_object_position_error_m": 0.05,
        },
        "task": {"object": {"model": "pick_red_cube"}},
        "scene": SimpleNamespace(
            world={"name": "tabletop_pick_place"},
            regions={"place_target": region, "place_approach": region},
        ),
    }
    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(smoke_helper, "wait_for_model_pose", lambda world, model, timeout: {
        "position": {"x": 1.15, "y": 0.2, "z": 0.45},
        "orientation": {"w": 1.0},
    })

    event = smoke_helper._verify_gazebo_object_pose(case, "place_approach", 1.0, "verify_object_pose")

    assert event["status"] == "PASS"
    assert event["data"]["region"] == "place_target"
    assert event["data"]["settled"] is True
    assert event["data"]["object_position_error_m"] == pytest.approx(0.0)


@pytest.mark.parametrize(
    ("position", "expected_status"),
    [
        ((1.20, 0.20, 0.45), "PASS"),
        ((1.201, 0.20, 0.45), "FAIL"),
    ],
)
def test_verify_gazebo_object_pose_enforces_final_object_error_threshold(monkeypatch, position, expected_status):
    region = SimpleNamespace(min_bounds=(1.15, 0.20, 0.45), max_bounds=(1.15, 0.20, 0.45))
    case = {
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "pass_criteria": {
            "position_tolerance_m": 0.05,
            "max_object_position_error_m": 0.05,
        },
        "task": {"object": {"model": "pick_red_cube", "target_region": "place_target"}},
        "scene": SimpleNamespace(world={"name": "tabletop_pick_place"}, regions={"place_target": region}),
    }
    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: None)
    monkeypatch.setattr(smoke_helper, "wait_for_model_pose", lambda world, model, timeout: {
        "position": {"x": position[0], "y": position[1], "z": position[2]},
        "orientation": {"w": 1.0},
    })

    event = smoke_helper._verify_gazebo_object_pose(case, "place_drop", 1.0, "verify_object_pose")

    assert event["status"] == expected_status
    assert event["data"]["object_position_error_m"] == pytest.approx(abs(position[0] - 1.15))


def test_verify_gazebo_object_pose_fails_when_object_never_settles(monkeypatch):
    region = SimpleNamespace(min_bounds=(0.0, 0.0, 0.45), max_bounds=(0.0, 0.0, 0.45))
    sample = {"count": 0}
    case = {
        "task_type": "pick_place",
        "moveit": {"execute": True},
        "pass_criteria": {"position_tolerance_m": 0.05, "max_object_position_error_m": 0.05},
        "task": {"object": {"model": "pick_red_cube", "target_region": "place_target"}},
        "scene": SimpleNamespace(world={"name": "tabletop_pick_place"}, regions={"place_target": region}),
    }
    monkeypatch.setattr(smoke_helper.shutil, "which", lambda command: "/usr/bin/gz" if command == "gz" else None)
    monkeypatch.setattr(smoke_helper.time, "sleep", lambda seconds: None)
    def moving_pose(world, model, timeout):
        sample["count"] += 1
        return {
            "position": {"x": sample["count"] * 0.01, "y": 0.0, "z": 0.45},
            "orientation": {"w": 1.0},
        }
    monkeypatch.setattr(smoke_helper, "wait_for_model_pose", moving_pose)

    event = smoke_helper._verify_gazebo_object_pose(case, "place_drop", 0.01, "verify_object_pose")

    assert event["status"] == "FAIL"
    assert event["data"]["settled"] is False


def test_validation_passed_ignores_skipped_task_events():
    metrics = _passing_validation_metrics([
        _task_event("side_effect", True, "plan-only", status="SKIPPED"),
    ])

    assert _validation_passed(metrics, _pass_criteria(), 1) is True
    assert metrics["failures"] == []


def test_validation_passed_distinguishes_tcp_goal_error_from_object_error():
    criteria = _pass_criteria()
    criteria["max_object_position_error_m"] = 0.05
    metrics = _passing_validation_metrics([])
    metrics.update({
        "moveit_execute": True,
        "goal_position_error_m": 0.09,
        "object_position_error_m": 0.05,
    })

    assert _validation_passed(metrics, criteria, 1) is True
    assert metrics["failures"] == []

    metrics = _passing_validation_metrics([])
    metrics.update({
        "moveit_execute": True,
        "goal_position_error_m": 0.09,
        "object_position_error_m": 0.0501,
    })

    assert _validation_passed(metrics, criteria, 1) is False
    assert "object position error 0.050 > 0.050" in metrics["failures"]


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
            _task_event("attach_object", False, "missing implementation", status="FAIL"),
        ],
        "artifacts": {},
    }
    manifest = {
        "run_dir": str(tmp_path),
        "finished_at": "2026-07-28T01:00:01Z",
        "exit_code": 1,
    }

    _write_events(tmp_path, manifest, metrics)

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
        "task_events": [_task_event("attach_object", True, "attached")],
        "sensor_hz": {"/camera/color/image_raw": {"hz": 30.0, "samples": 10, "ok": True}},
    }

    html = _render_html_report(manifest, metrics)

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

    markdown = _render_markdown_report(manifest, metrics)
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

    probe = smoke_helper.subprocess.run(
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
        stdout=smoke_helper.subprocess.PIPE,
        stderr=smoke_helper.subprocess.STDOUT,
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


def _passing_validation_metrics(task_events):
    return {
        "failures": [],
        "phases": [{"success": True}],
        "task_events": task_events,
        "moveit_error_code": 1,
        "tf_ok": True,
        "moveit_execute": False,
        "sensor_hz": {},
        "expected_topics": {},
    }


def _pass_criteria():
    return {
        "require_tf_ok": True,
        "max_goal_position_error_m": 0.1,
        "max_object_position_error_m": None,
        "min_tcp_clearance_m": 0.02,
        "max_controller_error_rad": 0.5,
    }

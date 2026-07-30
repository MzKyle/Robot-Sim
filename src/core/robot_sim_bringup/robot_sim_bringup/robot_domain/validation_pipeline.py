import argparse
from datetime import datetime, timezone
import html
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time
from types import SimpleNamespace
from typing import Any, Callable, Mapping, Protocol

import yaml

from robot_sim_bringup.common.registry import resolve_profile_path, resolve_validation_case_path
from robot_sim_bringup.robot_domain.gazebo_actions import detachable_joint_xacro_args
from robot_sim_bringup.robot_domain.models import (
    RunManifest,
    RunMetrics,
    RunResult,
    ValidationRequest,
)
from robot_sim_bringup.robot_domain.reporting import ReportModel
from robot_sim_bringup.robot_domain.task_runners import get_task_runner
from robot_sim_bringup.robot_domain.validation_cases import load_validation_case


SUCCESS = 0
FAILURE = 1


class ProcessAdapter(Protocol):
    def run(self, command, log_path, timeout=None, env=None): ...

    def popen(self, command, log_path, env=None): ...

    def terminate(self, process, sig, timeout=2.0, *, process_group=True): ...


class SubprocessProcessAdapter:
    def run(self, command, log_path, timeout=None, env=None):
        started = time.monotonic()
        with open(log_path, "w", encoding="utf-8") as handle:
            result = subprocess.run(
                command,
                stdout=handle,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=timeout,
                env=env,
                check=False,
            )
        return {
            "command": [str(item) for item in command],
            "returncode": result.returncode,
            "duration_sec": time.monotonic() - started,
            "log": str(log_path),
        }

    def popen(self, command, log_path, env=None):
        handle = open(log_path, "w", encoding="utf-8")
        process = subprocess.Popen(
            command,
            stdout=handle,
            stderr=subprocess.STDOUT,
            text=True,
            env=env,
            preexec_fn=os.setsid,
        )
        process._robot_sim_log_handle = handle
        return process

    def terminate(self, process, sig, timeout=2.0, *, process_group=True):
        _terminate_subprocess(
            process,
            sig,
            timeout=timeout,
            process_group=process_group,
        )


class ScriptedProcess:
    """In-memory process handle used by ScriptedProcessAdapter."""

    def __init__(self, name: str, trace: list[tuple[Any, ...]]):
        self.name = name
        self.trace = trace
        self.returncode = None
        self.pid = -1

    def poll(self):
        return self.returncode

    def wait(self, timeout=None):
        self.trace.append(("wait", self.name, timeout))
        if self.returncode is None:
            self.returncode = 0
        return self.returncode


class ScriptedProcessAdapter:
    """Deterministic process adapter with observable lifecycle trace."""

    def __init__(
        self,
        run_handler: Callable[..., Mapping[str, Any] | None] | None = None,
        popen_handler: Callable[..., ScriptedProcess | None] | None = None,
    ):
        self.run_handler = run_handler
        self.popen_handler = popen_handler
        self.trace: list[tuple[Any, ...]] = []

    def run(self, command, log_path, timeout=None, env=None):
        command = [str(item) for item in command]
        path = Path(log_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.trace.append(("run", tuple(command), str(path)))
        custom = (
            self.run_handler(command, path, timeout, env)
            if self.run_handler is not None
            else None
        )
        if not path.exists():
            path.write_text("", encoding="utf-8")
        result = {
            "command": command,
            "returncode": 0,
            "duration_sec": 0.0,
            "log": str(path),
        }
        if custom:
            result.update(dict(custom))
        return result

    def popen(self, command, log_path, env=None):
        command = [str(item) for item in command]
        path = Path(log_path)
        path.parent.mkdir(parents=True, exist_ok=True)
        path.touch(exist_ok=True)
        name = " ".join(command[:4])
        self.trace.append(("start", tuple(command), str(path)))
        process = (
            self.popen_handler(command, path, env)
            if self.popen_handler is not None
            else None
        )
        return process or ScriptedProcess(name, self.trace)

    def terminate(self, process, sig, timeout=2.0, *, process_group=True):
        self.trace.append(
            ("terminate", process.name, int(sig), bool(process_group))
        )
        process.returncode = 0


class ValidationPipeline:
    """Own the complete acceptance lifecycle and return one typed result."""

    def __init__(self, process_adapter: ProcessAdapter | None = None):
        self.process_adapter = process_adapter or SubprocessProcessAdapter()

    def execute(self, request: ValidationRequest) -> RunResult:
        args = SimpleNamespace(
            case=request.case,
            case_package=request.case_package,
            output_dir=str(request.output_dir),
            profile=request.profile,
            profile_file=request.profile_file,
            profile_package=request.profile_package,
            scene=request.scene,
            scene_package=request.scene_package,
            scene_variant=request.scene_variant,
            scene_param=list(request.scene_params),
            mode=request.mode,
            sensor_overrides=request.sensor_overrides,
            timeout=request.timeout,
            rosbag_duration=request.rosbag_duration,
            no_rosbag=request.no_rosbag,
            keep_sim=request.keep_sim,
        )
        try:
            return _execute_validation(args, self.process_adapter)
        except Exception as exc:
            print(f"ERROR: {exc}", file=sys.stderr)
            return RunResult(
                exit_code=FAILURE,
                passed=False,
                run_dir=None,
                manifest=None,
                metrics=None,
                error=str(exc),
            )


def _execute_validation(args, runner):
    case_path = resolve_validation_case_path(args.case, case_package=args.case_package)
    if _is_schema4_case(case_path):
        print(
            "ERROR: schema 4 generic validation has moved to the robot_validation project. "
            "Run this case with: ros2 run robot_validation run_case --case <case>",
            file=sys.stderr,
        )
        return RunResult(
            exit_code=FAILURE,
            passed=False,
            run_dir=None,
            manifest=None,
            metrics=None,
            error=(
                "schema 4 generic validation has moved to the robot_validation project"
            ),
        )

    scene_parameters = _parse_scene_params(args.scene_param)
    case = load_validation_case(
        args.case,
        case_package=args.case_package,
        scene_override=args.scene,
        scene_package=args.scene_package,
        scene_variant=args.scene_variant,
        scene_parameters=scene_parameters,
    )
    effective = _effective_launch(case, args)
    run_dir = _create_run_dir(args.output_dir, case["name"], effective["profile"])
    logs_dir = run_dir / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)
    rosbag_dir = run_dir / "rosbag"
    effective_case_file = _write_effective_case(case, effective, run_dir)
    effective["case_file"] = str(effective_case_file)
    effective["profile_file"] = str(_write_effective_profile(case, effective, run_dir))

    manifest = _initial_manifest(case, effective, args, run_dir)
    metrics = {
        "case_name": case["name"],
        "profile": effective["profile"],
        "mode": effective["mode"],
        "scene": case["scene"].name,
        "passed": False,
        "steps": [],
        "artifacts": {
            "run_dir": str(run_dir),
            "logs_dir": str(logs_dir),
            "rosbag_dir": str(rosbag_dir),
        },
        "adapter_health": [],
        "module_services": [],
        "module_topics": [],
        "module_events": [],
        "module_failures": [],
        "adapter_data_sources": [],
    }
    sim_process = None
    bag_process = None
    media_process = None
    exit_code = FAILURE
    error = ""

    try:
        _write_json(run_dir / "manifest.json", manifest)
        try:
            _preflight(effective["mode"], case)
            _record_manual_step(metrics, "preflight", True, "required commands available", None)
        except Exception as exc:
            _record_manual_step(metrics, "preflight", False, str(exc), None)
            raise

        common_args = _common_helper_args(effective)
        lint_args = _lint_args(effective)
        helper = [sys.executable, "-m", "robot_sim_bringup.robot_domain.sim_smoke_helper"]
        linter = [sys.executable, "-m", "robot_sim_bringup.robot_domain.profile_lint"]

        _run_step(metrics, runner, "profile_lint", linter + lint_args, logs_dir / "profile_lint.log", timeout=60.0)
        profile_json_log = logs_dir / "profile.json"
        _run_step(metrics, runner, "profile_summary", helper + ["profile-json", *common_args, "--with-moveit"], profile_json_log, timeout=60.0)
        profile_summary = _load_json_file(profile_json_log)

        urdf_path = run_dir / "robot.urdf"
        _run_step(metrics, runner, "render_urdf", helper + ["render-urdf", *common_args, "--output", str(urdf_path)], logs_dir / "render_urdf.log", timeout=60.0)
        _run_step(metrics, runner, "validate_urdf", ["check_urdf", str(urdf_path)], logs_dir / "check_urdf.log", timeout=30.0)

        sim_process = _start_simulation(runner, effective, logs_dir / "sim.launch.log")
        _record_manual_step(metrics, "simulation_start", True, "simulation process started", logs_dir / "sim.launch.log")

        if profile_summary.get("use_gazebo", False):
            _wait_gazebo_model(
                metrics,
                profile_summary["spawn_name"],
                effective["timeout"],
                sim_process,
                logs_dir / "gazebo_spawn.log",
            )
        else:
            _record_manual_step(metrics, "gazebo_spawn", True, "mock mode: skipped", None)

        step_timeout = effective["timeout"] + 15.0
        if _requires_detachable_joint_state(case):
            _run_step(
                metrics,
                runner,
                "detachable_joint_prepare",
                helper + [
                    "prepare-detachable-joint",
                    "--validation-case",
                    str(effective["case_file"]),
                    "--timeout",
                    str(effective["timeout"]),
                ],
                logs_dir / "detachable_joint_prepare.log",
                timeout=step_timeout,
            )
        _run_step(metrics, runner, "joint_states", helper + ["wait-joint-state", *common_args, "--timeout", str(effective["timeout"])], logs_dir / "joint_states.log", timeout=step_timeout)
        _run_step(metrics, runner, "controllers_active", helper + ["wait-controllers", *common_args, "--timeout", str(effective["timeout"])], logs_dir / "controllers_active.log", timeout=step_timeout)
        _run_step(metrics, runner, "trajectory_action", helper + ["send-trajectory", *common_args, "--timeout", str(effective["timeout"])], logs_dir / "trajectory_action.log", timeout=step_timeout)
        _run_step(metrics, runner, "sensor_hz", helper + ["check-sensors", *common_args], logs_dir / "sensor_hz.log", timeout=step_timeout)
        _run_step(metrics, runner, "tf_tree", helper + ["check-tf", *common_args, "--urdf", str(urdf_path)], logs_dir / "tf_tree.log", timeout=step_timeout)
        _run_step(metrics, runner, "moveit_plan_execute", helper + ["moveit", *common_args, "--timeout", str(effective["timeout"])], logs_dir / "moveit.log", timeout=step_timeout)

        if _media_enabled(case):
            media_process = _start_media_capture(
                runner,
                case,
                run_dir,
                logs_dir / "media_capture.log",
            )
            _record_manual_step(metrics, "media_record_start", True, "media capture process started", logs_dir / "media_capture.log")
        else:
            _record_manual_step(metrics, "media_record", True, "media disabled", None)

        validation_metrics_path = run_dir / "validation_metrics.json"
        task_runner = get_task_runner(case["task_type"])
        metrics["task_type"] = case["task_type"]
        metrics["business_actions"] = task_runner.business_actions(case)
        validation_timeout = effective["timeout"] * max(len(case.get("task_regions", [])), 1) + 45.0
        try:
            _run_step(
                metrics,
                runner,
                f"validation_case:{case['task_type']}",
                task_runner.validation_command(
                    common_args,
                    effective["case_file"],
                    validation_metrics_path,
                    effective["timeout"],
                ),
                logs_dir / "validation_case.log",
                timeout=validation_timeout,
            )
        except Exception:
            if validation_metrics_path.exists():
                validation_metrics = _load_json_file(validation_metrics_path)
                metrics.update(_validation_metrics_summary(validation_metrics))
                metrics["validation"] = validation_metrics
            raise
        else:
            validation_metrics = _load_json_file(validation_metrics_path)
            metrics.update(_validation_metrics_summary(validation_metrics))
            metrics["validation"] = validation_metrics

        if media_process is not None:
            time.sleep(0.5)
            media_metadata = _stop_media_capture(
                runner,
                media_process,
                case,
                run_dir,
            )
            media_process = None
            metrics["media"] = media_metadata
            _record_media_artifacts(metrics, media_metadata)
            _record_manual_step(
                metrics,
                "media_record_stop",
                bool(media_metadata.get("ok")),
                _media_step_message(media_metadata),
                logs_dir / "media_capture.log",
            )
            _assert_required_media(case, media_metadata)

        if case["artifacts"]["rosbag"]["enabled"] and not args.no_rosbag:
            bag_process = _record_rosbag(
                runner,
                case,
                effective,
                rosbag_dir,
                logs_dir / "rosbag.launch.log",
                args.rosbag_duration,
            )
            bag_path = rosbag_dir / case["name"]
            _record_manual_step(metrics, "rosbag_record", (bag_path / "metadata.yaml").exists(), f"rosbag: {bag_path}", logs_dir / "rosbag.launch.log")
            if not (bag_path / "metadata.yaml").exists():
                raise RuntimeError(f"rosbag metadata was not created: {bag_path / 'metadata.yaml'}")
        else:
            _record_manual_step(metrics, "rosbag_record", True, "rosbag disabled", None)

        metrics["passed"] = True
        exit_code = SUCCESS
    except Exception as exc:
        metrics["passed"] = False
        metrics["error"] = str(exc)
        error = str(exc)
        print(f"ERROR: {exc}", file=sys.stderr)
    finally:
        if media_process is not None:
            time.sleep(0.5)
            media_metadata = _stop_media_capture(
                runner,
                media_process,
                case,
                run_dir,
            )
            metrics["media"] = media_metadata
            _record_media_artifacts(metrics, media_metadata)
            _record_manual_step(
                metrics,
                "media_record_stop",
                bool(media_metadata.get("ok")),
                _media_step_message(media_metadata),
                logs_dir / "media_capture.log",
            )
        if bag_process is not None:
            runner.terminate(bag_process, signal.SIGINT)
        if sim_process is not None and not args.keep_sim:
            runner.terminate(sim_process, signal.SIGINT)

        manifest["finished_at"] = _utc_now()
        manifest["passed"] = metrics.get("passed", False)
        manifest["exit_code"] = exit_code
        _write_events(run_dir, manifest, metrics)
        manifest["artifacts"] = _artifact_manifest(run_dir)
        _write_json(run_dir / "metrics.json", metrics)
        _write_json(run_dir / "manifest.json", manifest)
        _write_reports(run_dir, manifest, metrics)
        print(f"Artifacts: {run_dir}")

    return RunResult(
        exit_code=exit_code,
        passed=bool(metrics.get("passed", False)),
        run_dir=run_dir,
        manifest=RunManifest.from_mapping(manifest),
        metrics=RunMetrics.from_mapping(metrics),
        error=error,
    )


def _effective_launch(case, args):
    profile = args.profile or case["profile"]
    profile_package = args.profile_package or case.get("profile_package", "")
    profile_file = args.profile_file or case.get("profile_file", "")
    if profile_package and not profile_file:
        profile_file = str(resolve_profile_path(profile, "", profile_package))
    return {
        "profile": profile,
        "profile_file": profile_file,
        "profile_package": profile_package,
        "mode": args.mode or case["mode"],
        "layout": case.get("layout", "single"),
        "timeout": float(args.timeout if args.timeout is not None else case.get("timeout_sec", 120.0)),
        "sensor_overrides": (
            args.sensor_overrides
            if args.sensor_overrides is not None
            else case.get("sensor_overrides", "")
        ),
        "use_gripper": case.get("task_type") == "pick_place" or bool(case.get("task", {}).get("gripper")),
    }


def _parse_scene_params(items):
    result = {}
    for item in items or []:
        if "=" not in item:
            raise RuntimeError("--scene-param must use name=value")
        name, value = item.split("=", 1)
        name = name.strip()
        if not name:
            raise RuntimeError("--scene-param contains an empty name")
        result[name] = _typed_value(value.strip())
    return result


def _typed_value(value):
    lowered = value.lower()
    if lowered in ("true", "false"):
        return lowered == "true"
    try:
        if re.fullmatch(r"[-+]?[0-9]+", value):
            return int(value)
        if re.fullmatch(r"[-+]?[0-9]*\.[0-9]+", value):
            return float(value)
    except ValueError:
        pass
    return value


def _write_effective_case(case, effective, run_dir):
    raw = dict(case.get("raw", {}))
    raw["scene"] = _scene_spec_for_yaml(case["scene_spec"])
    raw.setdefault("launch", {})
    raw["launch"]["profile"] = effective["profile"]
    raw["launch"]["profile_file"] = effective.get("profile_file", "")
    raw["launch"]["profile_package"] = effective.get("profile_package", "")
    raw["launch"]["mode"] = effective["mode"]
    raw["launch"]["layout"] = effective.get("layout", "single")
    raw["launch"]["timeout_sec"] = effective["timeout"]
    raw["launch"]["sensor_overrides"] = effective.get("sensor_overrides", "")
    path = run_dir / "effective_case.yaml"
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(raw, handle, sort_keys=False)
    return path


def _write_effective_profile(case, effective, run_dir):
    profile_path = resolve_profile_path(
        effective["profile"],
        effective.get("profile_file", ""),
        effective.get("profile_package", ""),
    )
    with profile_path.open("r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)
    if not isinstance(raw, dict):
        raise RuntimeError(f"sim_profile YAML must be a mapping: {profile_path}")
    layout_name = effective.get("layout", "single")
    layouts = raw.get("layouts", {})
    if layout_name not in layouts:
        valid = ", ".join(sorted(layouts))
        raise RuntimeError(f"profile '{effective['profile']}' missing layout '{layout_name}'. Valid layouts: {valid}")
    world_name = layouts[layout_name].get("world", layout_name)
    raw.setdefault("worlds", {})
    raw["worlds"][world_name] = {
        "scene": _scene_spec_for_yaml(case["scene_spec"]),
    }
    _configure_detachable_joint_xacro(raw, case)
    _configure_media_bridge(raw, case)
    path = run_dir / "effective_profile.yaml"
    with path.open("w", encoding="utf-8") as handle:
        yaml.safe_dump(raw, handle, sort_keys=False)
    return path


def _configure_detachable_joint_xacro(profile_raw, case):
    if str(profile_raw.get("metadata", {}).get("robot_name", "")).lower() != "panda":
        return
    args = detachable_joint_xacro_args(case)
    if not args:
        return
    profile_raw.setdefault("robot", {}).setdefault("xacro_args", {}).update(args)


def _configure_media_bridge(profile_raw, case):
    media = case.get("artifacts", {}).get("media", {})
    if not media.get("enabled"):
        return
    topic = str(media.get("source_topic", "")).strip()
    if not topic:
        return
    if not topic.startswith("/"):
        topic = "/" + topic
    bridge_name = "validation_media"
    bridges = profile_raw.setdefault("bridges", [])
    if bridge_name not in bridges:
        bridges.append(bridge_name)
    profile_raw.setdefault("bridge_groups", {})[bridge_name] = {
        "node_name": "validation_media_bridge",
        "namespace": "",
        "topics": [
            {
                "ros_topic_name": topic,
                "gz_topic_name": topic,
                "ros_type_name": "sensor_msgs/msg/Image",
                "gz_type_name": "gz.msgs.Image",
                "direction": "GZ_TO_ROS",
            }
        ],
    }


def _scene_spec_for_yaml(scene_spec):
    if scene_spec.get("name") and _looks_like_path(scene_spec["name"]):
        return str(scene_spec["name"])
    if scene_spec.get("name") and not scene_spec.get("path"):
        package_name = scene_spec.get("package") or "robot_sim_scenarios"
        path = (
            f"scenes/{scene_spec['name']}.yaml"
            if package_name == "robot_sim_scenarios"
            else f"robot_sim/scenes/{scene_spec['name']}.yaml"
        )
        scene_spec = {**scene_spec, "package": package_name, "path": path}
    result = {}
    for key in ("package", "path", "variant", "parameters"):
        value = scene_spec.get(key)
        if value not in (None, "", {}):
            result[key] = value
    return result


def _looks_like_path(value):
    path = Path(str(value)).expanduser()
    return path.exists() or path.suffix in (".yaml", ".yml") or path.parent != Path(".")


def _common_helper_args(effective):
    args = ["--profile", effective["profile"], "--mode", effective["mode"]]
    if effective["profile_file"]:
        args.extend(["--profile-file", effective["profile_file"]])
    if effective["sensor_overrides"]:
        args.extend(["--sensor-overrides", effective["sensor_overrides"]])
    return args


def _lint_args(effective):
    args = _common_helper_args(effective)
    args.append("--require-moveit")
    return args


def _preflight(mode, case=None):
    missing = [
        command
        for command in ("ros2", "xacro", "check_urdf")
        if shutil.which(command) is None
    ]
    if mode != "mock" and shutil.which("gz") is None:
        missing.append("gz")
    if case is not None and _media_enabled(case) and shutil.which("ffmpeg") is None:
        missing.append("ffmpeg")
    if missing:
        raise RuntimeError("Missing required commands: " + ", ".join(missing))


def _create_run_dir(output_dir, case_name, profile):
    parent = Path(output_dir).expanduser().resolve()
    timestamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    base = parent / f"{timestamp}_{_safe_id(case_name)}_{_safe_id(profile)}"
    candidate = base
    suffix = 1
    while candidate.exists():
        suffix += 1
        candidate = Path(f"{base}_{suffix}")
    candidate.mkdir(parents=True)
    return candidate


def _initial_manifest(case, effective, args, run_dir):
    module = dict(case.get("module", {}))
    adapters = [dict(adapter) for adapter in case.get("adapters", [])]
    return {
        "schema": 1,
        "case": {
            "name": case["name"],
            "path": case["path"],
            "description": case.get("raw", {}).get("description", ""),
        },
        "launch": effective,
        "scene": {
            "name": case["scene"].name,
            "path": str(case["scene"].path),
            "variant": case.get("scene_spec", {}).get("variant", ""),
            "parameters": case.get("scene_spec", {}).get("parameters", {}),
        },
        "task": {
            "type": case.get("task_type", ""),
            "regions": case.get("task_regions", []),
        },
        "module": module,
        "adapters": adapters,
        "external_packages": _external_packages(case, effective),
        "external_launches": _external_launches(module),
        "command": [sys.argv[0], *(sys.argv[1:] if args else [])],
        "git_commit": _git_commit(),
        "started_at": _utc_now(),
        "finished_at": None,
        "run_dir": str(run_dir),
        "passed": False,
        "exit_code": None,
        "artifacts": {},
    }


def _git_commit():
    try:
        result = subprocess.run(
            ["git", "rev-parse", "HEAD"],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            text=True,
        )
    except Exception:
        return ""
    return result.stdout.strip() if result.returncode == 0 else ""


def _run_step(metrics, runner, name, command, log_path, timeout=None):
    step = {
        "name": name,
        "passed": False,
        "status": "RUNNING",
        "started_at": _utc_now(),
        "log": str(log_path),
        "command": [str(item) for item in command],
    }
    metrics["steps"].append(step)
    try:
        result = runner.run(command, log_path, timeout=timeout)
        step.update(result)
        step["passed"] = result["returncode"] == 0
        step["status"] = _step_status(step["passed"])
        if result["returncode"] != 0:
            raise RuntimeError(f"step '{name}' failed; see {log_path}")
    except subprocess.TimeoutExpired as exc:
        step["duration_sec"] = None
        step["error"] = f"timeout after {exc.timeout}s"
        step["status"] = "FAIL"
        raise RuntimeError(f"step '{name}' timed out; see {log_path}") from exc
    finally:
        if step["status"] == "RUNNING":
            step["status"] = _step_status(step.get("passed", False))
        step["finished_at"] = _utc_now()


def _record_manual_step(metrics, name, passed, message, log_path):
    metrics["steps"].append({
        "name": name,
        "passed": bool(passed),
        "status": _step_status(passed),
        "message": message,
        "log": str(log_path) if log_path else "",
        "started_at": _utc_now(),
        "finished_at": _utc_now(),
        "returncode": 0 if passed else 1,
    })


def _start_simulation(runner, effective, log_path):
    launch_file = "distributed_local.launch.py" if effective.get("layout") == "distributed" else "sim.launch.py"
    command = [
        "ros2",
        "launch",
        "robot_sim_bringup",
        launch_file,
        f"sim_profile:={effective['profile']}",
        f"sim_mode:={effective['mode']}",
        "headless:=true",
        "rviz:=false",
        "use_moveit:=true",
    ]
    if effective.get("use_gripper"):
        command.append("use_gripper:=true")
    if effective["profile_file"]:
        command.append(f"sim_profile_file:={effective['profile_file']}")
    if effective["sensor_overrides"]:
        command.append(f"sensor_overrides:={effective['sensor_overrides']}")

    process = runner.popen(command, log_path)
    time.sleep(2.0)
    if process.poll() is not None:
        raise RuntimeError(f"simulation process exited early; see {log_path}")
    return process


def _wait_gazebo_model(metrics, model_name, timeout, sim_process, log_path):
    started = time.monotonic()
    deadline = started + timeout
    with open(log_path, "w", encoding="utf-8") as handle:
        while time.monotonic() < deadline:
            if sim_process.poll() is not None:
                handle.write("simulation process exited early\n")
                _record_manual_step(metrics, "gazebo_spawn", False, "simulation process exited early", log_path)
                raise RuntimeError(f"simulation process exited early; see {log_path}")
            result = subprocess.run(
                ["gz", "model", "--list"],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                check=False,
            )
            handle.write(result.stdout)
            models = {
                line.strip().lstrip("-").strip()
                for line in result.stdout.splitlines()
            }
            if model_name in models:
                _record_manual_step(metrics, "gazebo_spawn", True, f"model spawned: {model_name}", log_path)
                return
            time.sleep(1.0)
    _record_manual_step(metrics, "gazebo_spawn", False, f"timed out waiting for model: {model_name}", log_path)
    raise RuntimeError(f"timed out waiting for Gazebo model '{model_name}'")


def _record_rosbag(runner, case, effective, rosbag_dir, log_path, duration_sec):
    rosbag_dir.mkdir(parents=True, exist_ok=True)
    rosbag_config = case["artifacts"]["rosbag"]
    extra_topics = " ".join(rosbag_config.get("extra_topics", []))
    command = [
        "ros2",
        "launch",
        "robot_sim_bringup",
        "record_bag.launch.py",
        f"sim_profile:={effective['profile']}",
        f"sim_profile_file:={effective['profile_file']}",
        f"layout:={effective.get('layout', 'single')}",
        f"topic_group:={rosbag_config.get('topic_group', 'all')}",
        f"output_dir:={rosbag_dir}",
        f"bag_name:={case['name']}",
        f"compression:={'true' if rosbag_config.get('compression', False) else 'false'}",
    ]
    if effective["sensor_overrides"]:
        command.append(f"sensor_overrides:={effective['sensor_overrides']}")
    if extra_topics:
        command.append(f"extra_topics:={extra_topics}")
    process = runner.popen(command, log_path)
    time.sleep(max(0.0, duration_sec))
    runner.terminate(process, signal.SIGINT)
    return process


def _media_enabled(case):
    return bool(case.get("artifacts", {}).get("media", {}).get("enabled", False))


def _requires_detachable_joint_state(case):
    task = case.get("task", {})
    obj = task.get("object", {}) if isinstance(task, dict) else {}
    if not isinstance(obj, dict):
        return False
    detachable_joint = obj.get("detachable_joint", {})
    return isinstance(detachable_joint, dict) and bool(detachable_joint.get("require_state", False))


def _start_media_capture(runner, case, run_dir, log_path):
    media = case["artifacts"]["media"]
    media_dir = run_dir / "media"
    media_dir.mkdir(parents=True, exist_ok=True)
    command = [
        sys.executable,
        "-m",
        "robot_sim_bringup.robot_domain.media_capture",
        "--topic",
        str(media["source_topic"]),
        "--output-dir",
        str(media_dir),
        "--fps",
        str(float(media.get("fps", 10.0))),
    ]
    if not media.get("screenshot", True):
        command.append("--no-screenshot")
    if not media.get("video", True):
        command.append("--no-video")
    process = runner.popen(command, log_path)
    time.sleep(0.5)
    if process.poll() is not None:
        raise RuntimeError(f"media capture process exited early; see {log_path}")
    return process


def _stop_media_capture(runner, process, case, run_dir):
    if process.poll() is None:
        # Interrupt only the recorder. Its ffmpeg child must remain alive long
        # enough for StreamingMediaRecorder.close() to flush and finalize the
        # video after the recorder closes the encoder pipe.
        runner.terminate(
            process,
            signal.SIGINT,
            timeout=20.0,
            process_group=False,
        )
    handle = getattr(process, "_robot_sim_log_handle", None)
    if handle is not None and not handle.closed:
        handle.close()
    media_dir = run_dir / "media"
    metadata_path = media_dir / "metadata.json"
    if metadata_path.exists():
        try:
            metadata = _load_json_file(metadata_path)
            metadata.setdefault("metadata", str(metadata_path))
            return metadata
        except Exception as exc:
            return {
                "ok": False,
                "error": f"media metadata could not be read: {exc}",
                "metadata": str(metadata_path),
            }
    media = case.get("artifacts", {}).get("media", {})
    return {
        "ok": False,
        "error": "media metadata was not created",
        "metadata": str(metadata_path),
        "screenshot": str(media_dir / "final.png") if media.get("screenshot", True) else "",
        "video": str(media_dir / "pick_place.mp4") if media.get("video", True) else "",
        "frame_count": 0,
        "duration_sec": 0.0,
    }


def _record_media_artifacts(metrics, media_metadata):
    artifacts = metrics.setdefault("artifacts", {})
    metadata_path = media_metadata.get("metadata")
    if metadata_path:
        artifacts["media_metadata"] = str(metadata_path)
    screenshot = media_metadata.get("screenshot")
    if screenshot:
        artifacts["media_screenshot"] = str(screenshot)
    video = media_metadata.get("video")
    if video:
        artifacts["media_video"] = str(video)
    if screenshot or video or metadata_path:
        artifacts["media_dir"] = str(Path(screenshot or video or metadata_path).parent)


def _media_step_message(media_metadata):
    if media_metadata.get("ok"):
        return (
            f"frames={media_metadata.get('frame_count', 0)} "
            f"duration={media_metadata.get('duration_sec', 0.0):.2f}s"
        )
    return str(media_metadata.get("error") or "media capture failed")


def _assert_required_media(case, media_metadata):
    media = case.get("artifacts", {}).get("media", {})
    if not media.get("required", False):
        return
    if not media_metadata.get("ok"):
        raise RuntimeError(_media_step_message(media_metadata))
    missing = []
    screenshot_path = str(media_metadata.get("screenshot", ""))
    video_path = str(media_metadata.get("video", ""))
    if media.get("screenshot", True) and (not screenshot_path or not Path(screenshot_path).exists()):
        missing.append("media/final.png")
    if media.get("video", True) and (not video_path or not Path(video_path).exists()):
        missing.append("media/pick_place.mp4")
    if missing:
        raise RuntimeError("required media artifacts missing: " + ", ".join(missing))


def _terminate_subprocess(process, sig, timeout=2.0, *, process_group=True):
    if process.poll() is None:
        try:
            if process_group:
                os.killpg(os.getpgid(process.pid), sig)
            else:
                os.kill(process.pid, sig)
        except ProcessLookupError:
            pass
        if process_group:
            time.sleep(min(1.0, max(0.0, float(timeout))))
        else:
            try:
                process.wait(timeout=timeout)
            except subprocess.TimeoutExpired:
                pass
    if process.poll() is None:
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        pass
    handle = getattr(process, "_robot_sim_log_handle", None)
    if handle is not None:
        handle.close()


def _validation_metrics_summary(validation_metrics):
    return {
        "plan_success_rate": validation_metrics.get("plan_success_rate"),
        "planning_time_sec": validation_metrics.get("planning_time_sec"),
        "execution_time_sec": validation_metrics.get("execution_time_sec"),
        "goal_position_error_m": validation_metrics.get("goal_position_error_m"),
        "object_position_error_m": validation_metrics.get("object_position_error_m"),
        "object_settled": validation_metrics.get("object_settled"),
        "final_object_pose": validation_metrics.get("final_object_pose", {}),
        "min_tcp_clearance_m": validation_metrics.get("min_tcp_clearance_m"),
        "max_controller_error_rad": validation_metrics.get("max_controller_error_rad"),
        "peak_controller_error_rad": validation_metrics.get("peak_controller_error_rad"),
        "sensor_hz": validation_metrics.get("sensor_hz", {}),
        "expected_topics": validation_metrics.get("expected_topics", {}),
        "tf_ok": validation_metrics.get("tf_ok"),
        "moveit_error_code": validation_metrics.get("moveit_error_code"),
        "validation_failures": validation_metrics.get("failures", []),
        "phases": validation_metrics.get("phases", []),
        "business_actions": validation_metrics.get("business_actions", []),
        "task_events": validation_metrics.get("task_events", []),
        "task_event_summary": validation_metrics.get("task_event_summary", {}),
        "adapter_health": validation_metrics.get("adapter_health", []),
        "module_services": validation_metrics.get("module_services", []),
        "module_topics": validation_metrics.get("module_topics", []),
        "module_events": validation_metrics.get("module_events", []),
        "module_failures": validation_metrics.get("module_failures", []),
        "adapter_data_sources": validation_metrics.get("adapter_data_sources", []),
    }


def _write_reports(run_dir, manifest, metrics):
    report = ReportModel.from_run(manifest, metrics)
    (run_dir / "report.md").write_text(report.render_markdown(), encoding="utf-8")
    (run_dir / "report.html").write_text(report.render_html(), encoding="utf-8")


def _render_markdown_report(manifest, metrics):
    return ReportModel.from_run(manifest, metrics).render_markdown()

    # Legacy implementation retained temporarily for compatibility comparison.
    status = "PASS" if metrics.get("passed") else "FAIL"
    lines = [
        f"# robot_sim Validation Report: {manifest['case']['name']}",
        "",
        f"- Status: **{status}**",
        f"- Profile: `{manifest['launch']['profile']}`",
        f"- Mode: `{manifest['launch']['mode']}`",
        f"- Scene: `{manifest['scene']['name']}`",
        f"- Task: `{manifest.get('task', {}).get('type', metrics.get('task_type', ''))}`",
        f"- Started: `{manifest.get('started_at')}`",
        f"- Finished: `{manifest.get('finished_at')}`",
        f"- Run directory: `{manifest['run_dir']}`",
        "",
    ]
    if metrics.get("error"):
        lines.extend(["## Failure", "", metrics["error"], ""])

    lines.extend([
        "## Steps",
        "",
        "| Step | Status | Duration | Log |",
        "| --- | --- | ---: | --- |",
    ])
    for step in metrics.get("steps", []):
        step_status = step.get("status") or _step_status(step.get("passed"))
        duration = step.get("duration_sec")
        duration_text = f"{duration:.2f}s" if isinstance(duration, (int, float)) else ""
        lines.append(f"| {step['name']} | {step_status} | {duration_text} | `{step.get('log', '')}` |")

    lines.extend([
        "",
        "## Business Actions",
        "",
        "| Action | Type | Detail |",
        "| --- | --- | --- |",
    ])
    for action in metrics.get("business_actions", []):
        detail = ", ".join(
            f"{key}={value}"
            for key, value in action.items()
            if key not in ("name", "type")
        )
        lines.append(f"| {action.get('name', '')} | {action.get('type', '')} | `{detail}` |")

    lines.extend([
        "",
        "## Task Events",
        "",
        "| Event | Status | Detail |",
        "| --- | --- | --- |",
    ])
    for event in metrics.get("task_events", []):
        lines.append(
            f"| {event.get('name', '')} | {_event_status(event)} | `{event.get('detail', '')}` |"
        )

    if _has_module_metrics(metrics):
        lines.extend([
            "",
            "## External Module",
            "",
        ])
        failures = metrics.get("module_failures", [])
        lines.append(f"- Module failures: `{len(failures)}`")
        for failure in failures:
            lines.append(f"  - `{failure}`")
        lines.extend([
            "",
            "| Adapter | Type | Status | Log |",
            "| --- | --- | --- | --- |",
        ])
        for adapter in metrics.get("adapter_health", []):
            lines.append(
                f"| {adapter.get('name', '')} | {adapter.get('type', '')} | {adapter.get('status', '')} | `{adapter.get('log', '')}` |"
            )
        if metrics.get("adapter_data_sources"):
            lines.extend([
                "",
                "| Adapter Data Source | Policy | Frame | Image | Point Cloud |",
                "| --- | --- | --- | --- | --- |",
            ])
            for source in metrics.get("adapter_data_sources", []):
                for frame in source.get("frames", []):
                    point_cloud = _point_cloud_report_text(frame)
                    lines.append(
                        f"| {source.get('adapter', '')} | {source.get('frame_policy', '')} | "
                        f"{frame.get('data_source', '')} | `{frame.get('image_path', '')}` | `{point_cloud}` |"
                    )
        lines.extend([
            "",
            "| Service/Action | Type | OK | Duration |",
            "| --- | --- | --- | ---: |",
        ])
        for service in metrics.get("module_services", []):
            duration = service.get("duration_sec")
            duration_text = f"{duration:.2f}s" if isinstance(duration, (int, float)) else ""
            lines.append(
                f"| {service.get('name') or service.get('service', '')} | {service.get('service_type', '')} | {service.get('ok', '')} | {duration_text} |"
            )
        lines.extend([
            "",
            "| Topic | Type | Count | OK |",
            "| --- | --- | ---: | --- |",
        ])
        for topic in metrics.get("module_topics", []):
            lines.append(
                f"| `{topic.get('name', '')}` | `{topic.get('type', '')}` | {topic.get('count', '')} | {topic.get('ok', '')} |"
            )
        lines.extend([
            "",
            "| Event | Type | OK |",
            "| --- | --- | --- |",
        ])
        for event in metrics.get("module_events", []):
            lines.append(
                f"| {event.get('name', '')} | {event.get('type', '')} | {event.get('ok', '')} |"
            )

    lines.extend([
        "",
        "## Metrics",
        "",
        f"- MoveIt plan success rate: `{metrics.get('plan_success_rate', '')}`",
        f"- Planning time: `{metrics.get('planning_time_sec', '')}` sec",
        f"- Execution time: `{metrics.get('execution_time_sec', '')}` sec",
        f"- Goal position error: `{metrics.get('goal_position_error_m', '')}` m",
        f"- Object position error: `{metrics.get('object_position_error_m', '')}` m",
        f"- Final object pose: `{metrics.get('final_object_pose', {})}`",
        f"- Minimum TCP clearance: `{metrics.get('min_tcp_clearance_m', '')}` m",
        f"- Max controller error: `{metrics.get('max_controller_error_rad', '')}` rad",
        f"- TF OK: `{metrics.get('tf_ok', '')}`",
        f"- MoveIt error code: `{metrics.get('moveit_error_code', '')}`",
        "",
        "## Sensor Hz",
        "",
        "| Topic | Hz | Samples | OK |",
        "| --- | ---: | ---: | --- |",
    ])
    for topic, values in sorted(metrics.get("sensor_hz", {}).items()):
        lines.append(
            f"| `{topic}` | {values.get('hz', 0.0):.2f} | {values.get('samples', '')} | {values.get('ok', False)} |"
        )

    lines.extend([
        "",
        "## Artifacts",
        "",
        f"- Manifest: `{manifest['artifacts'].get('manifest', '')}`",
        f"- Metrics: `{manifest['artifacts'].get('metrics', '')}`",
        f"- Effective case: `{manifest['artifacts'].get('effective_case', '')}`",
        f"- Effective profile: `{manifest['artifacts'].get('effective_profile', '')}`",
        f"- Rosbag: `{manifest['artifacts'].get('rosbag', '')}`",
        f"- Media metadata: `{manifest['artifacts'].get('media_metadata', '')}`",
        f"- Final PNG: `{manifest['artifacts'].get('media_screenshot', '')}`",
        f"- Pick-place MP4: `{manifest['artifacts'].get('media_video', '')}`",
        f"- Simulation log: `{manifest['artifacts'].get('simulation_log', '')}`",
        "",
    ])
    return "\n".join(lines)


def _render_html_report(manifest, metrics):
    return ReportModel.from_run(manifest, metrics).render_html()

    # Legacy implementation retained temporarily for compatibility comparison.
    status = "PASS" if metrics.get("passed") else "FAIL"
    run_dir = Path(manifest.get("run_dir", ""))
    title = f"robot_sim Validation Report · {manifest.get('case', {}).get('name', '')}"
    cards = [
        ("Plan Success", _format_percent(metrics.get("plan_success_rate"))),
        ("Execution", _format_duration(metrics.get("execution_time_sec"))),
        ("Goal Error", _format_number(metrics.get("goal_position_error_m"), "m")),
        ("Object Error", _format_number(metrics.get("object_position_error_m"), "m")),
        ("Controller Error", _format_number(metrics.get("max_controller_error_rad"), "rad")),
        ("TF", "OK" if metrics.get("tf_ok") else ("FAIL" if metrics.get("tf_ok") is False else "n/a")),
        ("Task Events", _task_event_summary_text(metrics.get("task_event_summary", {}))),
    ]
    return "\n".join([
        "<!doctype html>",
        "<html lang=\"zh-CN\">",
        "<head>",
        "  <meta charset=\"utf-8\">",
        "  <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">",
        f"  <title>{html.escape(title)}</title>",
        "  <style>",
        _report_css(),
        "  </style>",
        "</head>",
        "<body>",
        "  <main class=\"report-shell\">",
        "    <section class=\"hero\">",
        "      <div>",
        "        <p class=\"eyebrow\">robot_sim validation report</p>",
        f"        <h1>{html.escape(manifest.get('case', {}).get('name', 'unknown'))}</h1>",
        f"        <p class=\"subtitle\">{html.escape(manifest.get('case', {}).get('description', '') or 'Simulation validation run')}</p>",
        "      </div>",
        f"      <div class=\"status-badge {_status_class(status)}\">{status}</div>",
        "    </section>",
        "    <section class=\"meta-grid\">",
        _definition_card("Profile", manifest.get("launch", {}).get("profile", "")),
        _definition_card("Mode", manifest.get("launch", {}).get("mode", "")),
        _definition_card("Scene", manifest.get("scene", {}).get("name", "")),
        _definition_card("Task", manifest.get("task", {}).get("type", metrics.get("task_type", ""))),
        _definition_card("Started", manifest.get("started_at", "")),
        _definition_card("Finished", manifest.get("finished_at", "")),
        "    </section>",
        _failure_html(metrics),
        "    <section class=\"metric-grid\">",
        *[_metric_card(label, value) for label, value in cards],
        "    </section>",
        _steps_html(metrics, run_dir),
        _phases_html(metrics),
        _business_actions_html(metrics),
        _task_events_html(metrics),
        _sensor_html(metrics),
        _media_html(manifest, metrics, run_dir),
        _artifacts_html(manifest, run_dir),
        "  </main>",
        "</body>",
        "</html>",
        "",
    ])


def _report_css():
    return """
    :root {
      color-scheme: light;
      --bg: #f4f7fb;
      --panel: #ffffff;
      --panel-soft: #f8fafc;
      --text: #122033;
      --muted: #637089;
      --line: #dbe3ee;
      --pass: #0f8a5f;
      --pass-bg: #dff8ed;
      --fail: #bf2f2f;
      --fail-bg: #ffe4e4;
      --skip: #8a6515;
      --skip-bg: #fff2c6;
      --accent: #2457d6;
      --shadow: 0 18px 48px rgba(24, 39, 75, 0.10);
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      background:
        radial-gradient(circle at 12% 0%, rgba(36, 87, 214, 0.14), transparent 28rem),
        linear-gradient(180deg, #f8fbff 0%, var(--bg) 100%);
      color: var(--text);
      font: 15px/1.55 Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    }
    a { color: var(--accent); text-decoration: none; }
    a:hover { text-decoration: underline; }
    .report-shell { width: min(1180px, calc(100% - 40px)); margin: 32px auto 56px; }
    .hero {
      display: flex; justify-content: space-between; gap: 24px; align-items: center;
      padding: 32px; border-radius: 28px; background: linear-gradient(135deg, #17213b, #244fbf);
      color: #fff; box-shadow: var(--shadow);
    }
    .eyebrow { margin: 0 0 8px; text-transform: uppercase; letter-spacing: 0.12em; font-size: 12px; opacity: 0.76; }
    h1 { margin: 0; font-size: clamp(28px, 4vw, 46px); line-height: 1.05; }
    h2 { margin: 0 0 16px; font-size: 20px; }
    .subtitle { margin: 12px 0 0; max-width: 720px; color: rgba(255,255,255,0.78); }
    .status-badge { border-radius: 999px; padding: 12px 18px; font-weight: 800; letter-spacing: 0.08em; }
    .status-pass { background: var(--pass-bg); color: var(--pass); }
    .status-fail { background: var(--fail-bg); color: var(--fail); }
    .status-skipped { background: var(--skip-bg); color: var(--skip); }
    .meta-grid, .metric-grid {
      display: grid; grid-template-columns: repeat(auto-fit, minmax(160px, 1fr)); gap: 14px; margin-top: 18px;
    }
    .card, .section {
      background: rgba(255,255,255,0.92); border: 1px solid var(--line); border-radius: 20px; box-shadow: 0 8px 28px rgba(24,39,75,0.06);
    }
    .card { padding: 16px; }
    .label { margin: 0 0 4px; color: var(--muted); font-size: 12px; text-transform: uppercase; letter-spacing: 0.08em; }
    .value { margin: 0; font-weight: 700; overflow-wrap: anywhere; }
    .metric-value { font-size: 24px; line-height: 1.1; }
    .section { margin-top: 18px; padding: 22px; overflow: hidden; }
    table { width: 100%; border-collapse: collapse; }
    th, td { padding: 10px 12px; border-bottom: 1px solid var(--line); text-align: left; vertical-align: top; }
    th { color: var(--muted); font-size: 12px; text-transform: uppercase; letter-spacing: 0.06em; background: var(--panel-soft); }
    tr:last-child td { border-bottom: 0; }
    code { background: #eef3fb; border-radius: 7px; padding: 2px 6px; }
    .pill { display: inline-flex; align-items: center; border-radius: 999px; padding: 3px 9px; font-size: 12px; font-weight: 800; }
    .muted { color: var(--muted); }
    .failure { border-color: rgba(191,47,47,0.35); background: var(--fail-bg); }
    .detail { max-width: 520px; overflow-wrap: anywhere; }
    .media-grid { display: grid; grid-template-columns: minmax(0, 1fr); gap: 14px; }
    .media-preview { width: 100%; max-height: 560px; object-fit: contain; border-radius: 14px; border: 1px solid var(--line); background: #0b1020; }
    @media (max-width: 720px) {
      .hero { align-items: flex-start; flex-direction: column; padding: 24px; }
      .section { padding: 16px; }
      table { display: block; overflow-x: auto; }
    }
    """


def _definition_card(label, value):
    return (
        "      <article class=\"card\">"
        f"<p class=\"label\">{html.escape(str(label))}</p>"
        f"<p class=\"value\">{html.escape(str(value))}</p>"
        "</article>"
    )


def _metric_card(label, value):
    return (
        "      <article class=\"card\">"
        f"<p class=\"label\">{html.escape(str(label))}</p>"
        f"<p class=\"value metric-value\">{html.escape(str(value))}</p>"
        "</article>"
    )


def _failure_html(metrics):
    failures = list(metrics.get("validation_failures", []) or [])
    if metrics.get("error"):
        failures.insert(0, str(metrics["error"]))
    if not failures:
        return ""
    rows = "".join(f"<li>{html.escape(str(failure))}</li>" for failure in failures)
    return f"<section class=\"section failure\"><h2>Failure</h2><ul>{rows}</ul></section>"


def _steps_html(metrics, run_dir):
    rows = []
    for step in metrics.get("steps", []):
        status = str(step.get("status") or _step_status(step.get("passed"))).upper()
        rows.append(
            "<tr>"
            f"<td>{html.escape(str(step.get('name', '')))}</td>"
            f"<td>{_status_pill(status)}</td>"
            f"<td>{html.escape(_format_duration(step.get('duration_sec')))}</td>"
            f"<td>{_artifact_link(step.get('log', ''), run_dir)}</td>"
            "</tr>"
        )
    return _table_section("Run Steps", ["Step", "Status", "Duration", "Log"], rows)


def _phases_html(metrics):
    rows = []
    for index, phase in enumerate(metrics.get("phases", []), start=1):
        status = "PASS" if phase.get("success") else "FAIL"
        target = phase.get("target_pose", [])
        target_text = ", ".join(_format_float(value) for value in target[:3]) if target else ""
        actual = phase.get("actual_tcp_position") or []
        actual_text = ", ".join(_format_float(value) for value in actual[:3]) if actual else ""
        rows.append(
            "<tr>"
            f"<td>{index}</td>"
            f"<td>{html.escape(str(phase.get('region') or phase.get('name') or ''))}</td>"
            f"<td>{_status_pill(status)}</td>"
            f"<td>{html.escape(str(phase.get('execution_mode') or 'moveit_pose_goal'))}</td>"
            f"<td>{html.escape(_format_duration(phase.get('execution_time_sec')))}</td>"
            f"<td><code>{html.escape(target_text)}</code></td>"
            f"<td><code>{html.escape(actual_text)}</code></td>"
            f"<td>{html.escape(_format_number(phase.get('waypoint_position_error_m'), 'm'))}</td>"
            "</tr>"
        )
    return _table_section(
        "Validation Phases",
        ["#", "Region", "Status", "Mode", "Duration", "Target xyz", "Actual TCP xyz", "Waypoint Error"],
        rows,
    )


def _business_actions_html(metrics):
    rows = []
    for action in metrics.get("business_actions", []):
        detail = ", ".join(
            f"{key}={value}"
            for key, value in action.items()
            if key not in ("name", "type")
        )
        rows.append(
            "<tr>"
            f"<td>{html.escape(str(action.get('name', '')))}</td>"
            f"<td>{html.escape(str(action.get('type', '')))}</td>"
            f"<td class=\"detail\"><code>{html.escape(detail)}</code></td>"
            "</tr>"
        )
    return _table_section("Business Actions", ["Action", "Type", "Detail"], rows)


def _task_events_html(metrics):
    rows = []
    for event in metrics.get("task_events", []):
        status = _event_status(event)
        rows.append(
            "<tr>"
            f"<td>{html.escape(str(event.get('name', '')))}</td>"
            f"<td>{_status_pill(status)}</td>"
            f"<td class=\"detail\">{html.escape(str(event.get('detail', '')))}</td>"
            "</tr>"
        )
    return _table_section("Task Events", ["Event", "Status", "Detail"], rows)


def _sensor_html(metrics):
    rows = []
    for topic, values in sorted(metrics.get("sensor_hz", {}).items()):
        rows.append(
            "<tr>"
            f"<td><code>{html.escape(str(topic))}</code></td>"
            f"<td>{html.escape(_format_number(values.get('hz'), 'Hz'))}</td>"
            f"<td>{html.escape(str(values.get('samples', '')))}</td>"
            f"<td>{_status_pill('PASS' if values.get('ok') else 'FAIL')}</td>"
            "</tr>"
        )
    return _table_section("Sensor Hz", ["Topic", "Hz", "Samples", "Status"], rows)


def _media_html(manifest, metrics, run_dir):
    media = metrics.get("media", {})
    artifacts = manifest.get("artifacts", {})
    screenshot = media.get("screenshot") or artifacts.get("media_screenshot", "")
    video = media.get("video") or artifacts.get("media_video", "")
    if not screenshot and not video and not media:
        return ""
    summary = (
        f"Frames: {html.escape(str(media.get('frame_count', '')))} · "
        f"Duration: {html.escape(_format_duration(media.get('duration_sec')))} · "
        f"Status: {html.escape('OK' if media.get('ok') else 'FAIL')}"
    )
    items = [f"<p class=\"muted\">{summary}</p>", "<div class=\"media-grid\">"]
    if screenshot:
        href = _relative_artifact_href(screenshot, run_dir)
        items.append(
            f"<img class=\"media-preview\" src=\"{html.escape(href, quote=True)}\" alt=\"Final validation frame\">"
        )
    if video:
        href = _relative_artifact_href(video, run_dir)
        items.append(
            f"<video class=\"media-preview\" controls src=\"{html.escape(href, quote=True)}\"></video>"
        )
    items.append("</div>")
    return "<section class=\"section\"><h2>Media</h2>" + "".join(items) + "</section>"


def _artifacts_html(manifest, run_dir):
    artifacts = manifest.get("artifacts", {})
    rows = []
    labels = {
        "manifest": "Manifest",
        "metrics": "Metrics",
        "events": "Events",
        "effective_case": "Effective Case",
        "effective_profile": "Effective Profile",
        "report_md": "Markdown Report",
        "robot_urdf": "Robot URDF",
        "simulation_log": "Simulation Log",
        "rosbag": "Rosbag",
        "media_metadata": "Media Metadata",
        "media_screenshot": "Final PNG",
        "media_video": "Pick-place MP4",
    }
    for key, label in labels.items():
        value = artifacts.get(key, "")
        if not value:
            continue
        rows.append(
            "<tr>"
            f"<td>{html.escape(label)}</td>"
            f"<td>{_artifact_link(value, run_dir)}</td>"
            "</tr>"
        )
    return _table_section("Artifacts", ["Artifact", "Path"], rows)


def _table_section(title, headers, rows):
    if not rows:
        return (
            f"<section class=\"section\"><h2>{html.escape(str(title))}</h2>"
            "<p class=\"muted\">No data recorded.</p></section>"
        )
    head = "".join(f"<th>{html.escape(str(header))}</th>" for header in headers)
    body = "\n".join(rows)
    return (
        f"<section class=\"section\"><h2>{html.escape(str(title))}</h2>"
        f"<table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></section>"
    )


def _status_pill(status):
    status = str(status or "").upper()
    return f"<span class=\"pill {_status_class(status)}\">{html.escape(status)}</span>"


def _status_class(status):
    status = str(status or "").upper()
    if status == "PASS":
        return "status-pass"
    if status == "SKIPPED":
        return "status-skipped"
    return "status-fail"


def _artifact_link(value, run_dir):
    value = str(value or "")
    if not value:
        return ""
    label = value
    href = _relative_artifact_href(value, run_dir)
    label = href
    return f"<a href=\"{html.escape(href, quote=True)}\"><code>{html.escape(label)}</code></a>"


def _relative_artifact_href(value, run_dir):
    href = str(value or "")
    try:
        path = Path(href)
        if path.is_absolute() and run_dir:
            return os.path.relpath(path, run_dir)
    except Exception:
        pass
    return href


def _task_event_summary_text(summary):
    if not summary:
        return "n/a"
    return " / ".join(
        f"{key} {summary.get(key, 0)}"
        for key in ("PASS", "FAIL", "SKIPPED")
        if key in summary
    )


def _format_duration(value):
    if isinstance(value, (int, float)):
        return f"{value:.2f}s"
    return ""


def _format_percent(value):
    if isinstance(value, (int, float)):
        return f"{value * 100:.0f}%"
    return "n/a"


def _format_number(value, unit=""):
    if isinstance(value, (int, float)):
        suffix = f" {unit}" if unit else ""
        return f"{value:.3f}{suffix}"
    return "n/a"


def _format_float(value):
    if isinstance(value, (int, float)):
        return f"{value:.3f}"
    return str(value)


def _artifact_manifest(run_dir):
    rosbag_entries = list((run_dir / "rosbag").glob("*/metadata.yaml"))
    rosbag = str(rosbag_entries[0].parent) if rosbag_entries else ""
    events_path = run_dir / "events.ndjson"
    media_dir = run_dir / "media"
    media_metadata = media_dir / "metadata.json"
    media_screenshot = media_dir / "final.png"
    media_video = media_dir / "pick_place.mp4"
    return {
        "manifest": str(run_dir / "manifest.json"),
        "metrics": str(run_dir / "metrics.json"),
        "events": str(events_path) if events_path.exists() else "",
        "effective_case": str(run_dir / "effective_case.yaml"),
        "effective_profile": str(run_dir / "effective_profile.yaml"),
        "report_md": str(run_dir / "report.md"),
        "report_html": str(run_dir / "report.html"),
        "robot_urdf": str(run_dir / "robot.urdf"),
        "simulation_log": str(run_dir / "logs" / "sim.launch.log"),
        "rosbag": rosbag,
        "media_metadata": str(media_metadata) if media_metadata.exists() else "",
        "media_screenshot": str(media_screenshot) if media_screenshot.exists() else "",
        "media_video": str(media_video) if media_video.exists() else "",
    }


def _external_packages(case, effective):
    packages = set()
    if effective.get("profile_package"):
        packages.add(str(effective["profile_package"]))
    module = case.get("module", {})
    launch = module.get("launch", {})
    if isinstance(launch, dict) and launch.get("package"):
        packages.add(str(launch["package"]))
    for command_spec in module.get("commands", []) if isinstance(module, dict) else []:
        if not isinstance(command_spec, dict):
            continue
        command = command_spec.get("command", [])
        if len(command) >= 3 and command[0] == "ros2" and command[1] == "run":
            packages.add(str(command[2]))
    return sorted(packages)


def _external_launches(module):
    launch = module.get("launch", {}) if isinstance(module, dict) else {}
    if not isinstance(launch, dict) or not launch.get("package") or not launch.get("file"):
        return []
    return [{
        "package": str(launch["package"]),
        "file": str(launch["file"]),
        "arguments": dict(launch.get("arguments", {})),
    }]


def _has_module_metrics(metrics):
    return any(
        metrics.get(key)
        for key in (
            "adapter_health",
            "module_services",
            "module_topics",
            "module_events",
            "module_failures",
            "adapter_data_sources",
        )
    )


def _point_cloud_report_text(frame):
    if frame.get("point_cloud_path"):
        return str(frame["point_cloud_path"])
    if frame.get("point_cloud_source") == "synthetic":
        params = frame.get("synthetic_point_cloud", {})
        return (
            "synthetic"
            f" x_span_m={params.get('x_span_m', '')}"
            f" y_span_m={params.get('y_span_m', '')}"
            f" z_m={params.get('z_m', '')}"
        )
    return str(frame.get("point_cloud_source", ""))


def _load_json_file(path):
    with open(path, "r", encoding="utf-8") as handle:
        return json.load(handle)


def _write_events(run_dir, manifest, metrics):
    path = run_dir / "events.ndjson"
    run_id = Path(manifest.get("run_dir") or run_dir).name
    metrics.setdefault("artifacts", {})["events"] = str(path)
    sequence = 0
    with open(path, "w", encoding="utf-8") as handle:
        for step in metrics.get("steps", []):
            sequence += 1
            event = {
                "run_id": run_id,
                "sequence": sequence,
                "timestamp": step.get("finished_at") or step.get("started_at") or _utc_now(),
                "scope": "step",
                "name": str(step.get("name", "")),
                "status": str(step.get("status") or _step_status(step.get("passed", False))),
                "message": str(step.get("message") or step.get("error") or ""),
                "data": {
                    "log": step.get("log", ""),
                    "returncode": step.get("returncode"),
                    "duration_sec": step.get("duration_sec"),
                },
            }
            handle.write(json.dumps(event, sort_keys=True) + "\n")
        for event in metrics.get("task_events", []):
            sequence += 1
            normalized = {
                "run_id": run_id,
                "sequence": sequence,
                "timestamp": str(event.get("timestamp") or _utc_now()),
                "scope": "task",
                "name": str(event.get("name", "")),
                "status": _event_status(event),
                "message": str(event.get("message") or event.get("detail") or ""),
                "data": dict(event.get("data", {})),
            }
            if event.get("error"):
                normalized["data"]["error"] = event["error"]
            handle.write(json.dumps(normalized, sort_keys=True) + "\n")
        sequence += 1
        handle.write(json.dumps({
            "run_id": run_id,
            "sequence": sequence,
            "timestamp": manifest.get("finished_at") or _utc_now(),
            "scope": "run",
            "name": "run_finished",
            "status": "PASS" if metrics.get("passed") else "FAIL",
            "message": str(metrics.get("error", "")),
            "data": {"exit_code": manifest.get("exit_code")},
        }, sort_keys=True) + "\n")


def _write_json(path, value):
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(value, handle, indent=2, sort_keys=True)
        handle.write("\n")


def _utc_now():
    return datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")


def _step_status(passed):
    return "PASS" if passed else "FAIL"


def _event_status(event):
    status = event.get("status")
    if status:
        return str(status).upper()
    return "PASS" if event.get("ok", True) else "FAIL"


def _safe_id(value):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value)).strip("_")


def _is_schema4_case(path):
    try:
        with Path(path).open("r", encoding="utf-8") as handle:
            raw = yaml.safe_load(handle)
    except Exception:
        return False
    return isinstance(raw, dict) and raw.get("schema") == 4 and raw.get("kind") == "validation_case"

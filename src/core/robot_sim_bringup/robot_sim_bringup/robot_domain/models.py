"""Typed internal models with deterministic legacy mapping adapters."""

from __future__ import annotations

from copy import deepcopy
from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from types import MappingProxyType
from typing import Any, Iterable, Mapping


class Outcome(str, Enum):
    PASS = "PASS"
    FAIL = "FAIL"
    SKIPPED = "SKIPPED"


def _freeze(value: Any) -> Any:
    if isinstance(value, Mapping):
        return MappingProxyType({str(key): _freeze(child) for key, child in value.items()})
    if isinstance(value, list):
        return tuple(_freeze(child) for child in value)
    if isinstance(value, tuple):
        return tuple(_freeze(child) for child in value)
    return value


def _thaw(value: Any) -> Any:
    if isinstance(value, Enum):
        return value.value
    if isinstance(value, Path):
        return str(value)
    if isinstance(value, Mapping):
        return {str(key): _thaw(child) for key, child in value.items()}
    if isinstance(value, (tuple, list)):
        return [_thaw(child) for child in value]
    return deepcopy(value)


def _mapping(value: Mapping[str, Any] | None) -> Mapping[str, Any]:
    return _freeze(dict(value or {}))


@dataclass(frozen=True)
class SimProfile:
    name: str
    path: Path
    metadata: Mapping[str, Any]
    capabilities: Mapping[str, Any]
    end_effector: Mapping[str, Any]
    robot: Mapping[str, Any]
    layouts: Mapping[str, Any]
    worlds: Mapping[str, Any]
    gazebo: Mapping[str, Any]
    control: Mapping[str, Any]
    startup_bridges: tuple[Any, ...]
    bridges: Mapping[str, Any]
    sensors: Mapping[str, Any]
    smoke: Mapping[str, Any]
    moveit: Mapping[str, Any] | None = None
    extensions: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "SimProfile":
        known = {
            "name",
            "path",
            "metadata",
            "capabilities",
            "end_effector",
            "robot",
            "layouts",
            "worlds",
            "gazebo",
            "control",
            "startup_bridges",
            "bridges",
            "sensors",
            "smoke",
            "moveit",
        }
        return cls(
            name=str(value["name"]),
            path=Path(value["path"]),
            metadata=_mapping(value.get("metadata")),
            capabilities=_mapping(value.get("capabilities")),
            end_effector=_mapping(value.get("end_effector")),
            robot=_mapping(value.get("robot")),
            layouts=_mapping(value.get("layouts")),
            worlds=_mapping(value.get("worlds")),
            gazebo=_mapping(value.get("gazebo")),
            control=_mapping(value.get("control")),
            startup_bridges=tuple(_freeze(value.get("startup_bridges", []))),
            bridges=_mapping(value.get("bridges")),
            sensors=_mapping(value.get("sensors")),
            smoke=_mapping(value.get("smoke")),
            moveit=_mapping(value["moveit"]) if "moveit" in value else None,
            extensions=_mapping({key: item for key, item in value.items() if key not in known}),
        )

    def to_mapping(self) -> dict[str, Any]:
        result = {
            "name": self.name,
            "path": str(self.path),
            "metadata": _thaw(self.metadata),
            "capabilities": _thaw(self.capabilities),
            "end_effector": _thaw(self.end_effector),
            "robot": _thaw(self.robot),
            "layouts": _thaw(self.layouts),
            "worlds": _thaw(self.worlds),
            "gazebo": _thaw(self.gazebo),
            "control": _thaw(self.control),
            "startup_bridges": _thaw(self.startup_bridges),
            "bridges": _thaw(self.bridges),
            "sensors": _thaw(self.sensors),
            "smoke": _thaw(self.smoke),
        }
        if self.moveit is not None:
            result["moveit"] = _thaw(self.moveit)
        result.update(_thaw(self.extensions))
        return result

    def to_legacy_dict(self) -> dict[str, Any]:
        return self.to_mapping()


@dataclass(frozen=True)
class ValidationCase:
    name: str
    path: Path
    profile: str
    profile_file: str
    profile_package: str
    mode: str
    layout: str
    timeout_sec: float
    scene: Any
    scene_ref: str
    scene_spec: Mapping[str, Any]
    seed: int
    sensor_overrides: str
    moveit: Mapping[str, Any]
    task_type: str
    start_region: str
    goal_region: str
    task_regions: tuple[str, ...]
    planning_scene: Mapping[str, Any]
    pass_criteria: Mapping[str, Any]
    expected_topics: tuple[Mapping[str, Any], ...]
    artifacts: Mapping[str, Any]
    module: Mapping[str, Any]
    adapters: tuple[Mapping[str, Any], ...]
    raw: Mapping[str, Any]
    launch: Mapping[str, Any]
    task: Mapping[str, Any]
    expect: Mapping[str, Any]
    extensions: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "ValidationCase":
        known = {
            "name",
            "path",
            "profile",
            "profile_file",
            "profile_package",
            "mode",
            "layout",
            "timeout_sec",
            "scene",
            "scene_ref",
            "scene_spec",
            "seed",
            "sensor_overrides",
            "moveit",
            "task_type",
            "start_region",
            "goal_region",
            "task_regions",
            "planning_scene",
            "pass_criteria",
            "expected_topics",
            "artifacts",
            "module",
            "adapters",
            "raw",
            "launch",
            "task",
            "expect",
        }
        return cls(
            name=str(value["name"]),
            path=Path(value["path"]),
            profile=str(value["profile"]),
            profile_file=str(value.get("profile_file", "")),
            profile_package=str(value.get("profile_package", "")),
            mode=str(value["mode"]),
            layout=str(value.get("layout", "single")),
            timeout_sec=float(value.get("timeout_sec", 120.0)),
            scene=value["scene"],
            scene_ref=str(value.get("scene_ref", "")),
            scene_spec=_mapping(value.get("scene_spec")),
            seed=int(value.get("seed", 1)),
            sensor_overrides=str(value.get("sensor_overrides", "")),
            moveit=_mapping(value.get("moveit")),
            task_type=str(value["task_type"]),
            start_region=str(value.get("start_region", "")),
            goal_region=str(value.get("goal_region", "")),
            task_regions=tuple(str(item) for item in value.get("task_regions", [])),
            planning_scene=_mapping(value.get("planning_scene")),
            pass_criteria=_mapping(value.get("pass_criteria")),
            expected_topics=tuple(_mapping(item) for item in value.get("expected_topics", [])),
            artifacts=_mapping(value.get("artifacts")),
            module=_mapping(value.get("module")),
            adapters=tuple(_mapping(item) for item in value.get("adapters", [])),
            raw=_mapping(value.get("raw")),
            launch=_mapping(value.get("launch")),
            task=_mapping(value.get("task")),
            expect=_mapping(value.get("expect")),
            extensions=_mapping({key: item for key, item in value.items() if key not in known}),
        )

    def to_mapping(self) -> dict[str, Any]:
        result = {
            "name": self.name,
            "path": str(self.path),
            "profile": self.profile,
            "profile_file": self.profile_file,
            "profile_package": self.profile_package,
            "mode": self.mode,
            "layout": self.layout,
            "timeout_sec": self.timeout_sec,
            "scene": self.scene,
            "scene_ref": self.scene_ref,
            "scene_spec": _thaw(self.scene_spec),
            "seed": self.seed,
            "sensor_overrides": self.sensor_overrides,
            "moveit": _thaw(self.moveit),
            "task_type": self.task_type,
            "start_region": self.start_region,
            "goal_region": self.goal_region,
            "task_regions": list(self.task_regions),
            "planning_scene": _thaw(self.planning_scene),
            "pass_criteria": _thaw(self.pass_criteria),
            "expected_topics": _thaw(self.expected_topics),
            "artifacts": _thaw(self.artifacts),
            "module": _thaw(self.module),
            "adapters": _thaw(self.adapters),
            "raw": _thaw(self.raw),
            "launch": _thaw(self.launch),
            "task": _thaw(self.task),
            "expect": _thaw(self.expect),
        }
        result.update(_thaw(self.extensions))
        return result

    def to_legacy_dict(self) -> dict[str, Any]:
        return self.to_mapping()


@dataclass(frozen=True)
class TaskEvent:
    name: str
    status: Outcome | None = None
    ok: bool | None = None
    detail: str = ""
    message: str = ""
    time: float | None = None
    timestamp: str = ""
    data: Mapping[str, Any] = field(default_factory=dict)
    error: str = ""
    skipped: bool = False
    extensions: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "TaskEvent":
        raw_status = value.get("status")
        status = Outcome(str(raw_status).upper()) if raw_status else None
        known = {
            "name",
            "status",
            "ok",
            "detail",
            "message",
            "time",
            "timestamp",
            "data",
            "error",
            "skipped",
        }
        return cls(
            name=str(value.get("name", "")),
            status=status,
            ok=bool(value["ok"]) if "ok" in value else None,
            detail=str(value.get("detail", "")),
            message=str(value.get("message", "")),
            time=(
                float(value["time"])
                if isinstance(value.get("time"), (int, float))
                else None
            ),
            timestamp=str(value.get("timestamp", "")),
            data=_mapping(value.get("data")),
            error=str(value.get("error", "")),
            skipped=bool(value.get("skipped", False)),
            extensions=_mapping({key: item for key, item in value.items() if key not in known}),
        )

    @property
    def passed(self) -> bool:
        if self.status is not None:
            return self.status != Outcome.FAIL
        return self.ok is not False

    def to_mapping(self) -> dict[str, Any]:
        result: dict[str, Any] = {"name": self.name}
        if self.status is not None:
            result["status"] = self.status.value
        if self.ok is not None:
            result["ok"] = self.ok
        if self.detail:
            result["detail"] = self.detail
        if self.message:
            result["message"] = self.message
        if self.time is not None:
            result["time"] = self.time
        if self.timestamp:
            result["timestamp"] = self.timestamp
        if self.data:
            result["data"] = _thaw(self.data)
        if self.error:
            result["error"] = self.error
        if self.skipped:
            result["skipped"] = True
        result.update(_thaw(self.extensions))
        return result


@dataclass(frozen=True)
class RunStep:
    name: str
    status: Outcome
    duration_sec: float | None = None
    log: str = ""
    returncode: int | None = None
    message: str = ""
    command: tuple[str, ...] = ()
    started_at: str = ""
    finished_at: str = ""
    extensions: Mapping[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "RunStep":
        raw_status = value.get("status")
        if raw_status:
            status = Outcome(str(raw_status).upper())
        else:
            status = Outcome.PASS if value.get("passed", False) else Outcome.FAIL
        known = {
            "name",
            "status",
            "passed",
            "duration_sec",
            "log",
            "returncode",
            "message",
            "command",
            "started_at",
            "finished_at",
        }
        return cls(
            name=str(value.get("name", "")),
            status=status,
            duration_sec=(
                float(value["duration_sec"])
                if isinstance(value.get("duration_sec"), (int, float))
                else None
            ),
            log=str(value.get("log", "")),
            returncode=value.get("returncode"),
            message=str(value.get("message", "")),
            command=tuple(str(item) for item in value.get("command", [])),
            started_at=str(value.get("started_at", "")),
            finished_at=str(value.get("finished_at", "")),
            extensions=_mapping({key: item for key, item in value.items() if key not in known}),
        )

    @property
    def passed(self) -> bool:
        return self.status != Outcome.FAIL

    def to_mapping(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "name": self.name,
            "status": self.status.value,
            "passed": self.passed,
        }
        if self.command:
            result["command"] = list(self.command)
        if self.returncode is not None:
            result["returncode"] = self.returncode
        if self.duration_sec is not None:
            result["duration_sec"] = self.duration_sec
        if self.log:
            result["log"] = self.log
        if self.message:
            result["message"] = self.message
        if self.started_at:
            result["started_at"] = self.started_at
        if self.finished_at:
            result["finished_at"] = self.finished_at
        result.update(_thaw(self.extensions))
        return result


@dataclass
class RunMetrics:
    case_name: str
    profile: str
    mode: str
    scene: str
    passed: bool = False
    steps: list[RunStep] = field(default_factory=list)
    task_events: list[TaskEvent] = field(default_factory=list)
    values: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "RunMetrics":
        known = {"case_name", "profile", "mode", "scene", "passed", "steps", "task_events"}
        return cls(
            case_name=str(value.get("case_name", "")),
            profile=str(value.get("profile", "")),
            mode=str(value.get("mode", "")),
            scene=str(value.get("scene", "")),
            passed=bool(value.get("passed", False)),
            steps=[RunStep.from_mapping(item) for item in value.get("steps", [])],
            task_events=[TaskEvent.from_mapping(item) for item in value.get("task_events", [])],
            values={key: deepcopy(item) for key, item in value.items() if key not in known},
        )

    def add_step(self, step: RunStep) -> None:
        self.steps.append(step)

    def add_task_event(self, event: TaskEvent) -> None:
        self.task_events.append(event)

    def merge(self, values: Mapping[str, Any]) -> None:
        for key, value in values.items():
            if key == "steps":
                self.steps = [RunStep.from_mapping(item) for item in value]
            elif key == "task_events":
                self.task_events = [TaskEvent.from_mapping(item) for item in value]
            elif key == "passed":
                self.passed = bool(value)
            else:
                self.values[str(key)] = deepcopy(value)

    def to_mapping(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "case_name": self.case_name,
            "profile": self.profile,
            "mode": self.mode,
            "scene": self.scene,
            "passed": self.passed,
            "steps": [step.to_mapping() for step in self.steps],
        }
        result.update(_thaw(self.values))
        if self.task_events:
            result["task_events"] = [event.to_mapping() for event in self.task_events]
        return result


@dataclass
class RunManifest:
    schema: int
    case: Mapping[str, Any]
    run_dir: Path
    started_at: str
    passed: bool = False
    finished_at: str | None = None
    exit_code: int | None = None
    launch: Mapping[str, Any] = field(default_factory=dict)
    scene: Mapping[str, Any] = field(default_factory=dict)
    task: Mapping[str, Any] = field(default_factory=dict)
    artifacts: Mapping[str, Any] = field(default_factory=dict)
    values: dict[str, Any] = field(default_factory=dict)

    @classmethod
    def from_mapping(cls, value: Mapping[str, Any]) -> "RunManifest":
        known = {
            "schema",
            "case",
            "run_dir",
            "started_at",
            "passed",
            "finished_at",
            "exit_code",
            "launch",
            "scene",
            "task",
            "artifacts",
        }
        return cls(
            schema=int(value.get("schema", 1)),
            case=_mapping(value.get("case")),
            run_dir=Path(value.get("run_dir", "")),
            started_at=str(value.get("started_at", "")),
            passed=bool(value.get("passed", False)),
            finished_at=(
                str(value["finished_at"])
                if value.get("finished_at") is not None
                else None
            ),
            exit_code=value.get("exit_code"),
            launch=_mapping(value.get("launch")),
            scene=_mapping(value.get("scene")),
            task=_mapping(value.get("task")),
            artifacts=_mapping(value.get("artifacts")),
            values={key: deepcopy(item) for key, item in value.items() if key not in known},
        )

    def to_mapping(self) -> dict[str, Any]:
        result: dict[str, Any] = {
            "schema": self.schema,
            "case": _thaw(self.case),
            "launch": _thaw(self.launch),
            "scene": _thaw(self.scene),
            "task": _thaw(self.task),
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "run_dir": str(self.run_dir),
            "passed": self.passed,
            "exit_code": self.exit_code,
            "artifacts": _thaw(self.artifacts),
        }
        result.update(_thaw(self.values))
        return result

    @property
    def case_name(self) -> str:
        return str(self.case.get("name", ""))


@dataclass(frozen=True)
class ValidationRequest:
    case: str
    case_package: str = ""
    output_dir: Path = Path("robot_sim_runs")
    profile: str = ""
    profile_file: str = ""
    profile_package: str = ""
    scene: str = ""
    scene_package: str = ""
    scene_variant: str = ""
    scene_params: tuple[str, ...] = ()
    mode: str | None = None
    sensor_overrides: str | None = None
    timeout: float | None = None
    rosbag_duration: float = 8.0
    no_rosbag: bool = False
    keep_sim: bool = False

    @classmethod
    def from_namespace(cls, args: Any) -> "ValidationRequest":
        return cls(
            case=str(args.case),
            case_package=str(args.case_package),
            output_dir=Path(args.output_dir),
            profile=str(args.profile),
            profile_file=str(args.profile_file),
            profile_package=str(args.profile_package),
            scene=str(args.scene),
            scene_package=str(args.scene_package),
            scene_variant=str(args.scene_variant),
            scene_params=tuple(str(item) for item in args.scene_param),
            mode=args.mode,
            sensor_overrides=args.sensor_overrides,
            timeout=args.timeout,
            rosbag_duration=float(args.rosbag_duration),
            no_rosbag=bool(args.no_rosbag),
            keep_sim=bool(args.keep_sim),
        )


@dataclass(frozen=True)
class RunResult:
    exit_code: int
    passed: bool
    run_dir: Path | None
    manifest: RunManifest | None
    metrics: RunMetrics | None
    error: str = ""


def task_events_from_mappings(values: Iterable[Mapping[str, Any]]) -> list[TaskEvent]:
    return [TaskEvent.from_mapping(value) for value in values]

"""Deep module for Gazebo object attachment and pose acceptance."""

from __future__ import annotations

from collections import defaultdict, deque
from datetime import datetime, timezone
import json
import math
import os
import shutil
import subprocess
import threading
import time
from typing import Any, Callable, Iterable, Mapping, Protocol

from robot_sim_bringup.robot_domain.gazebo_actions import (
    detachable_joint_topics,
    publish_empty,
    wait_for_model_pose,
)
from robot_sim_bringup.robot_domain.models import Outcome, TaskEvent, ValidationCase


class GazeboStateMonitor(Protocol):
    ready: bool
    transport: str

    def checkpoint(self) -> int: ...

    def wait_for_transition(self, after_index: int, timeout: float) -> str | None: ...

    def close(self) -> None: ...


class GazeboObjectAdapter(Protocol):
    @property
    def available(self) -> bool: ...

    def wait_for_subscribers(self, topic: str, minimum_count: int, timeout: float) -> bool: ...

    def wait_for_publishers(self, topic: str, minimum_count: int, timeout: float) -> bool: ...

    def open_state_monitor(self, topic: str) -> GazeboStateMonitor | None: ...

    def publish_empty(self, topic: str, timeout: float) -> Mapping[str, Any]: ...

    def sample_model_pose(
        self,
        world_name: str,
        model_name: str,
        timeout: float,
    ) -> Mapping[str, Any] | None: ...


class GazeboObjectInteraction:
    """Own object interaction policy behind four observable operations."""

    def __init__(
        self,
        case: ValidationCase | Mapping[str, Any],
        adapter: GazeboObjectAdapter,
        timeout: float,
        *,
        state_monitor: GazeboStateMonitor | None = None,
        sleep: Callable[[float], None] = time.sleep,
    ):
        self.case = case.to_legacy_dict() if isinstance(case, ValidationCase) else case
        self.adapter = adapter
        self.timeout = float(timeout)
        self._state_monitor = state_monitor
        self._owns_monitor = False
        self._sleep = sleep

    def __enter__(self) -> "GazeboObjectInteraction":
        self._ensure_state_monitor()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def close(self) -> None:
        if self._owns_monitor and self._state_monitor is not None:
            self._state_monitor.close()
        self._state_monitor = None
        self._owns_monitor = False

    def prepare_initial_state(self) -> TaskEvent:
        name = "detachable_joint_prepare_detached"
        if self._plan_only:
            return _skipped(
                name,
                "task.moveit.execute=false; DetachableJoint initial detach was not sent",
            )
        if not self._require_state:
            return _skipped(
                name,
                "detachable_joint.require_state=false; initial detach not required",
            )

        self._ensure_state_monitor()
        event: TaskEvent | None = None
        for attempt in range(3):
            event = self.detach(name=name)
            if event.status != Outcome.FAIL:
                return event
            if "state was not received" not in event.detail:
                return event
            if attempt < 2:
                self._sleep(0.5)

        data = dict(event.data if event is not None else {})
        data["assumed_already_detached"] = True
        return _event(
            name,
            True,
            "DetachableJoint initial detach command published; no transition observed, "
            "assuming already detached",
            data=data,
        )

    def attach(self, name: str = "attach_object") -> TaskEvent:
        return self._command("attach", name)

    def detach(self, name: str = "detach_object") -> TaskEvent:
        return self._command("detach", name)

    def verify_pose(
        self,
        region_name: str,
        name: str = "verify_object_pose",
    ) -> TaskEvent:
        if self._plan_only:
            return _skipped(
                name,
                f"task.moveit.execute=false; Gazebo object pose check for region "
                f"'{region_name}' was not run",
            )
        model = self._model
        if not model:
            return _event(
                name,
                False,
                "task.object.model is required for Gazebo pose verification",
            )
        if not self.adapter.available:
            return _event(name, False, "gz command is not available")

        target_region = self._target_region(region_name)
        try:
            region = self.case["scene"].regions[target_region]
        except KeyError:
            return _event(
                name,
                False,
                f"object target region '{target_region}' is not defined in scene",
                data={"model": model, "region": target_region},
            )

        world_name = str(self.case["scene"].world["name"])
        pose, settled, settle_samples = self._wait_for_settled_pose(
            world_name,
            model,
            min(self.timeout, 5.0),
        )
        if pose is None:
            return _event(
                name,
                False,
                f"Gazebo pose for model '{model}' was not available on world '{world_name}'",
                data={"model": model, "world": world_name, "region": target_region},
            )

        point = (
            float(pose["position"]["x"]),
            float(pose["position"]["y"]),
            float(pose["position"]["z"]),
        )
        criteria = self.case["pass_criteria"]
        tolerance = float(
            self._object.get("pose_tolerance_m", criteria["position_tolerance_m"])
        )
        center = _region_center(region)
        error = _distance(point, center)
        max_object_error = criteria.get("max_object_position_error_m")
        ok = settled and (
            error <= float(max_object_error) + 1e-9
            if max_object_error is not None
            else _point_in_region(point, region, tolerance)
        )
        detail = (
            f"model={model} target_region={target_region} "
            f"position=({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}) "
            f"object_position_error={error:.3f}m "
            f"tolerance={tolerance:.3f}m settled={settled}"
        )
        return _event(
            name,
            ok,
            detail,
            data={
                "model": model,
                "world": world_name,
                "region": target_region,
                "position": list(point),
                "orientation": dict(pose.get("orientation", {})),
                "target_position": list(center),
                "region_min": list(region.min_bounds),
                "region_max": list(region.max_bounds),
                "tolerance_m": tolerance,
                "max_object_position_error_m": max_object_error,
                "object_position_error_m": error,
                "center_error_m": error,
                "settled": settled,
                "settle_samples": settle_samples,
            },
        )

    def _command(self, action: str, name: str) -> TaskEvent:
        if self._plan_only:
            return _skipped(
                name,
                f"task.moveit.execute=false; Gazebo detachable joint {action} was not sent",
            )
        model = self._model
        if not model:
            return _event(
                name,
                False,
                "task.object.model is required for Gazebo detachable joint",
            )
        if not self.adapter.available:
            return _event(name, False, "gz command is not available")

        topics = detachable_joint_topics(self.case)
        topic = topics[action]
        state_topic = topics["state"]
        endpoint_timeout = 0.5 if self._require_state else min(self.timeout, 5.0)
        command_topic_available = self.adapter.wait_for_subscribers(
            topic,
            1,
            endpoint_timeout,
        )
        if not self._require_state and not command_topic_available:
            return _event(
                name,
                False,
                f"Gazebo detachable joint topic is not available: {topic}",
                data={"topic": topic, "model": model, "action": action},
            )
        state_topic_available = (
            self.adapter.wait_for_publishers(state_topic, 1, endpoint_timeout)
            if state_topic
            else False
        )
        if self._require_state and not state_topic:
            return _event(
                name,
                False,
                f"Gazebo detachable joint state topic is not available: {state_topic}",
                data={
                    "topic": topic,
                    "state_topic": state_topic,
                    "model": model,
                    "action": action,
                },
            )

        self._ensure_state_monitor()
        monitor = self._state_monitor if self._require_state else None
        checkpoint = monitor.checkpoint() if monitor is not None else 0
        try:
            result = dict(self.adapter.publish_empty(topic, self.timeout))
            state = (
                monitor.wait_for_transition(
                    checkpoint,
                    timeout=max(1.0, min(self.timeout, 20.0)),
                )
                if monitor is not None and result.get("ok")
                else None
            )
        except Exception as exc:
            return _event(
                name,
                False,
                f"failed to publish Gazebo detachable joint {action}: {exc}",
                data={"topic": topic, "model": model, "action": action},
            )

        if not result.get("ok"):
            return _event(
                name,
                False,
                f"Gazebo detachable joint {action} publish failed: "
                f"{result.get('output', '')}",
                data={
                    "topic": topic,
                    "model": model,
                    "action": action,
                    "returncode": result.get("returncode"),
                },
            )

        expected = "attached" if action == "attach" else "detached"
        monitor_data = {
            "command_topic_available": command_topic_available,
            "state_topic_available": state_topic_available,
            "state_listener_ready": bool(getattr(monitor, "ready", False)),
            "state_transport": getattr(monitor, "transport", None),
        }
        if self._require_state and state is None:
            return _event(
                name,
                False,
                f"Gazebo detachable joint {action} state was not received on {state_topic}",
                data={
                    "topic": topic,
                    "state_topic": state_topic,
                    "model": model,
                    "action": action,
                    **monitor_data,
                },
            )
        if state is not None and state != expected:
            return _event(
                name,
                False,
                f"Gazebo detachable joint state mismatch after {action}: "
                f"expected {expected}, got {state}",
                data={
                    "topic": topic,
                    "state_topic": state_topic,
                    "model": model,
                    "action": action,
                    "state": state,
                    **monitor_data,
                },
            )

        detail = f"Gazebo detachable joint {action} command published for model={model}"
        detail += "; state sample unavailable" if state is None else f"; state={state}"
        return _event(
            name,
            True,
            detail,
            data={
                "topic": topic,
                "state_topic": state_topic,
                "model": model,
                "action": action,
                "state": state,
                **monitor_data,
            },
        )

    def _ensure_state_monitor(self) -> None:
        if self._plan_only or not self._require_state or self._state_monitor is not None:
            return
        state_topic = detachable_joint_topics(self.case).get("state")
        if not state_topic:
            return
        self._state_monitor = self.adapter.open_state_monitor(state_topic)
        self._owns_monitor = self._state_monitor is not None

    def _wait_for_settled_pose(
        self,
        world_name: str,
        model: str,
        timeout: float,
        *,
        stable_samples: int = 3,
        max_delta_m: float = 0.002,
        sample_period_sec: float = 0.15,
    ) -> tuple[Mapping[str, Any] | None, bool, int]:
        deadline = time.monotonic() + max(0.1, float(timeout))
        last_pose = None
        last_point = None
        stable_count = 0
        sample_count = 0
        while time.monotonic() < deadline:
            remaining = max(0.0, deadline - time.monotonic())
            pose = self.adapter.sample_model_pose(
                world_name,
                model,
                min(0.5, max(0.1, remaining)),
            )
            if pose is None:
                continue
            sample_count += 1
            last_pose = pose
            point = (
                float(pose["position"]["x"]),
                float(pose["position"]["y"]),
                float(pose["position"]["z"]),
            )
            if last_point is not None and _distance(point, last_point) <= max_delta_m:
                stable_count += 1
            else:
                stable_count = 0
            if stable_count >= stable_samples:
                return pose, True, sample_count
            last_point = point
            self._sleep(min(sample_period_sec, max(0.0, deadline - time.monotonic())))
        return last_pose, False, sample_count

    @property
    def _object(self) -> Mapping[str, Any]:
        task = self.case.get("task", {})
        obj = task.get("object", {}) if isinstance(task, Mapping) else {}
        return obj if isinstance(obj, Mapping) else {}

    @property
    def _model(self) -> str:
        return str(self._object.get("model", "")).strip()

    @property
    def _plan_only(self) -> bool:
        return not bool(self.case.get("moveit", {}).get("execute", True))

    @property
    def _require_state(self) -> bool:
        config = self._object.get("detachable_joint", {})
        return bool(config.get("require_state", False)) if isinstance(config, Mapping) else False

    def _target_region(self, fallback_region_name: str) -> str:
        for key in ("target_region", "place_region", "goal_region"):
            if self._object.get(key):
                return str(self._object[key])
        if (
            self.case.get("task_type") == "pick_place"
            and "place_target" in self.case["scene"].regions
        ):
            return "place_target"
        return str(fallback_region_name)


class ProductionGazeboObjectAdapter:
    """Gazebo Harmonic transport adapter with CLI and Python subscription fallback."""

    @property
    def available(self) -> bool:
        return shutil.which("gz") is not None

    def wait_for_subscribers(self, topic: str, minimum_count: int, timeout: float) -> bool:
        return self._wait_for_endpoint(topic, "subscriber", minimum_count, timeout)

    def wait_for_publishers(self, topic: str, minimum_count: int, timeout: float) -> bool:
        return self._wait_for_endpoint(topic, "publisher", minimum_count, timeout)

    def open_state_monitor(self, topic: str) -> GazeboStateMonitor | None:
        monitor = _CliStateMonitor.create(topic, self)
        return monitor if monitor is not None else _PythonStateMonitor.create(topic, self)

    def publish_empty(self, topic: str, timeout: float) -> Mapping[str, Any]:
        return publish_empty(topic, timeout)

    def sample_model_pose(
        self,
        world_name: str,
        model_name: str,
        timeout: float,
    ) -> Mapping[str, Any] | None:
        return wait_for_model_pose(world_name, model_name, timeout)

    def endpoint_count(self, topic: str, endpoint: str, timeout: float = 1.0) -> int:
        try:
            result = subprocess.run(
                ["gz", "topic", "-i", "-t", topic],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                timeout=max(0.1, float(timeout)),
                check=False,
            )
        except (FileNotFoundError, subprocess.TimeoutExpired):
            return 0
        if result.returncode != 0:
            return 0
        return _endpoint_count_from_info(result.stdout, endpoint)

    def _wait_for_endpoint(
        self,
        topic: str,
        endpoint: str,
        minimum_count: int,
        timeout: float,
    ) -> bool:
        deadline = time.monotonic() + max(0.1, float(timeout))
        while time.monotonic() < deadline:
            if self.endpoint_count(topic, endpoint, timeout=0.5) >= int(minimum_count):
                return True
            time.sleep(0.1)
        return False


class _CliStateMonitor:
    transport = "cli-monitor"

    def __init__(
        self,
        topic: str,
        process: subprocess.Popen,
        condition: threading.Condition,
        states: list[str],
        thread: threading.Thread,
        ready: bool,
    ):
        self.topic = topic
        self.process = process
        self.condition = condition
        self.states = states
        self.thread = thread
        self.ready = ready

    @classmethod
    def create(
        cls,
        topic: str,
        adapter: ProductionGazeboObjectAdapter,
    ) -> "_CliStateMonitor | None":
        if not adapter.available:
            return None
        baseline = adapter.endpoint_count(topic, "subscriber", timeout=0.5)
        try:
            process = subprocess.Popen(
                ["gz", "topic", "-e", "--json-output", "-t", topic],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
        except Exception:
            return None
        condition = threading.Condition()
        states: list[str] = []

        def read_states() -> None:
            if process.stdout is None:
                return
            for line in process.stdout:
                state = _state_from_text(line)
                if state is None:
                    continue
                with condition:
                    states.append(state)
                    condition.notify_all()

        thread = threading.Thread(
            target=read_states,
            name="detachable_joint_state_monitor",
            daemon=True,
        )
        thread.start()
        ready = adapter.wait_for_subscribers(topic, baseline + 1, timeout=5.0)
        return cls(topic, process, condition, states, thread, ready)

    def checkpoint(self) -> int:
        with self.condition:
            return len(self.states)

    def wait_for_transition(self, after_index: int, timeout: float) -> str | None:
        deadline = time.monotonic() + max(0.1, float(timeout))
        with self.condition:
            while len(self.states) <= int(after_index):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(timeout=remaining)
            self.ready = True
            return self.states[int(after_index)]

    def close(self) -> None:
        if self.process.poll() is None:
            self.process.terminate()
            try:
                self.process.communicate(timeout=1.0)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.communicate(timeout=1.0)
        self.thread.join(timeout=1.0)


class _PythonStateMonitor:
    transport = "python-monitor"

    def __init__(
        self,
        node: Any,
        condition: threading.Condition,
        states: list[str],
        ready: bool,
    ):
        self.node = node
        self.condition = condition
        self.states = states
        self.ready = ready

    @classmethod
    def create(
        cls,
        topic: str,
        adapter: ProductionGazeboObjectAdapter,
    ) -> "_PythonStateMonitor | None":
        try:
            os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
            import gz.transport13 as gz_transport
            from gz.msgs10.stringmsg_pb2 import StringMsg
        except Exception:
            return None
        condition = threading.Condition()
        states: list[str] = []
        baseline = adapter.endpoint_count(topic, "subscriber", timeout=0.5)

        def on_state(message: Any) -> None:
            state = _state_from_payload({"data": getattr(message, "data", "")})
            if state is None:
                return
            with condition:
                states.append(state)
                condition.notify_all()

        try:
            node = gz_transport.Node()
            if not node.subscribe(StringMsg, topic, on_state):
                return None
        except Exception:
            return None
        ready = adapter.wait_for_subscribers(topic, baseline + 1, timeout=5.0)
        return cls(node, condition, states, ready)

    def checkpoint(self) -> int:
        with self.condition:
            return len(self.states)

    def wait_for_transition(self, after_index: int, timeout: float) -> str | None:
        deadline = time.monotonic() + max(0.1, float(timeout))
        with self.condition:
            while len(self.states) <= int(after_index):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self.condition.wait(timeout=remaining)
            self.ready = True
            return self.states[int(after_index)]

    def close(self) -> None:
        self.node = None


class InMemoryGazeboObjectAdapter:
    """Deterministic adapter for tests at the module interface."""

    def __init__(
        self,
        *,
        available: bool = True,
        subscribers: Mapping[str, int] | None = None,
        publishers: Mapping[str, int] | None = None,
        state_sequences: Mapping[str, Iterable[str | None]] | None = None,
        pose_sequence: Iterable[Mapping[str, Any] | None] = (),
        publish_results: Mapping[str, Iterable[Mapping[str, Any]]] | None = None,
    ):
        self._available = bool(available)
        self.subscribers = defaultdict(lambda: 1, dict(subscribers or {}))
        self.publishers = defaultdict(lambda: 1, dict(publishers or {}))
        self.state_sequences = {
            str(key): deque(values)
            for key, values in (state_sequences or {}).items()
        }
        self.pose_sequence = deque(pose_sequence)
        self.publish_results = {
            str(key): deque(values)
            for key, values in (publish_results or {}).items()
        }
        self.trace: list[tuple[Any, ...]] = []
        self._monitors: list[_InMemoryStateMonitor] = []

    @property
    def available(self) -> bool:
        self.trace.append(("available",))
        return self._available

    def wait_for_subscribers(self, topic: str, minimum_count: int, timeout: float) -> bool:
        self.trace.append(("wait_subscribers", topic, minimum_count))
        return self.subscribers[topic] >= minimum_count

    def wait_for_publishers(self, topic: str, minimum_count: int, timeout: float) -> bool:
        self.trace.append(("wait_publishers", topic, minimum_count))
        return self.publishers[topic] >= minimum_count

    def open_state_monitor(self, topic: str) -> GazeboStateMonitor:
        self.trace.append(("listen", topic))
        monitor = _InMemoryStateMonitor(topic, self.trace)
        self._monitors.append(monitor)
        return monitor

    def publish_empty(self, topic: str, timeout: float) -> Mapping[str, Any]:
        self.trace.append(("publish", topic))
        sequence = self.state_sequences.get(topic)
        state = sequence.popleft() if sequence else None
        for monitor in self._monitors:
            if state is not None:
                monitor.states.append(state)
        results = self.publish_results.get(topic)
        if results:
            return dict(results.popleft())
        return {"topic": topic, "returncode": 0, "output": "", "ok": True}

    def sample_model_pose(
        self,
        world_name: str,
        model_name: str,
        timeout: float,
    ) -> Mapping[str, Any] | None:
        self.trace.append(("sample_pose", world_name, model_name))
        return self.pose_sequence.popleft() if self.pose_sequence else None


class _InMemoryStateMonitor:
    ready = True
    transport = "memory"

    def __init__(self, topic: str, trace: list[tuple[Any, ...]]):
        self.topic = topic
        self.trace = trace
        self.states: list[str] = []

    def checkpoint(self) -> int:
        self.trace.append(("checkpoint", self.topic))
        return len(self.states)

    def wait_for_transition(self, after_index: int, timeout: float) -> str | None:
        self.trace.append(("wait_transition", self.topic, after_index))
        return self.states[after_index] if len(self.states) > after_index else None

    def close(self) -> None:
        self.trace.append(("close_listener", self.topic))


def _event(
    name: str,
    ok: bool,
    detail: str,
    *,
    status: Outcome | None = None,
    data: Mapping[str, Any] | None = None,
) -> TaskEvent:
    resolved_status = status or (Outcome.PASS if ok else Outcome.FAIL)
    epoch = time.time()
    timestamp = datetime.fromtimestamp(epoch, timezone.utc).isoformat(
        timespec="milliseconds"
    ).replace("+00:00", "Z")
    return TaskEvent(
        name=str(name),
        ok=bool(ok),
        status=resolved_status,
        detail=str(detail),
        message=str(detail),
        time=epoch,
        timestamp=timestamp,
        data=data or {},
        error="" if ok else str(detail),
        skipped=resolved_status == Outcome.SKIPPED,
    )


def _skipped(name: str, detail: str) -> TaskEvent:
    return _event(
        name,
        True,
        detail,
        status=Outcome.SKIPPED,
        data={"skipped": True, "reason": str(detail)},
    )


def _endpoint_count_from_info(text: str, endpoint: str) -> int:
    if endpoint == "publisher":
        header = "Publishers "
        empty_prefix = "No publishers"
        other_header = "Subscribers "
        other_empty_prefix = "No subscribers"
    else:
        header = "Subscribers "
        empty_prefix = "No subscribers"
        other_header = "Publishers "
        other_empty_prefix = "No publishers"
    count = 0
    in_section = False
    for line in str(text or "").splitlines():
        stripped = line.strip()
        if stripped.startswith(empty_prefix):
            return 0
        if stripped.startswith(header):
            in_section = True
            continue
        if not in_section or not stripped:
            continue
        if stripped.startswith(other_header) or stripped.startswith(other_empty_prefix):
            break
        if "," in stripped:
            count += 1
    return count


def _state_from_text(text: str) -> str | None:
    for line in str(text or "").splitlines():
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            continue
        state = _state_from_payload(payload)
        if state is not None:
            return state
    return None


def _state_from_payload(payload: Mapping[str, Any]) -> str | None:
    data = payload.get("data") if isinstance(payload, Mapping) else None
    if isinstance(data, str):
        normalized = data.strip().lower()
        if normalized in ("attached", "detached"):
            return normalized
    return None


def _distance(first: Iterable[float], second: Iterable[float]) -> float:
    return math.sqrt(sum((float(a) - float(b)) ** 2 for a, b in zip(first, second)))


def _point_in_region(point: Iterable[float], region: Any, tolerance: float) -> bool:
    return all(
        float(region.min_bounds[index]) - tolerance
        <= float(tuple(point)[index])
        <= float(region.max_bounds[index]) + tolerance
        for index in range(3)
    )


def _region_center(region: Any) -> tuple[float, float, float]:
    return tuple(
        (float(region.min_bounds[index]) + float(region.max_bounds[index])) / 2.0
        for index in range(3)
    )

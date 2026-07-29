from __future__ import annotations

import json
import re
import subprocess
import time
from typing import Any, Mapping


def detachable_joint_xacro_args(case: Mapping[str, Any]) -> dict[str, str]:
    if case.get("task_type") not in ("pick_place", "fixture_to_pallet"):
        return {}
    task = case.get("task", {})
    obj = task.get("object", {}) if isinstance(task, Mapping) else {}
    if not isinstance(obj, Mapping):
        return {}
    model = str(obj.get("model", "")).strip()
    if not model:
        return {}
    topics = detachable_joint_topics(case)
    return {
        "enable_detachable_joint": "true",
        "detachable_parent_link": str(
            obj.get("gazebo_attach_link")
            or obj.get("detachable_parent_link")
            or obj.get("attach_link")
            or case.get("moveit", {}).get("target_link", "")
        ),
        "detachable_child_model": model,
        "detachable_child_link": str(obj.get("child_link", "link")),
        "detachable_attach_topic": topics["attach"],
        "detachable_detach_topic": topics["detach"],
        "detachable_state_topic": topics["state"],
    }


def detachable_joint_topics(case: Mapping[str, Any]) -> dict[str, str]:
    task = case.get("task", {})
    obj = task.get("object", {}) if isinstance(task, Mapping) else {}
    if not isinstance(obj, Mapping):
        obj = {}
    configured = obj.get("detachable_joint", {})
    if not isinstance(configured, Mapping):
        configured = {}
    case_name = _safe_id(case.get("name", "case"))
    model = _safe_id(obj.get("model", "object"))
    base_topic = f"/robot_sim/{case_name}/{model}/grasp"
    return {
        "attach": str(configured.get("attach_topic") or f"{base_topic}/attach"),
        "detach": str(configured.get("detach_topic") or f"{base_topic}/detach"),
        "state": str(configured.get("state_topic") or f"{base_topic}/state"),
    }


def publish_empty(topic: str, timeout: float) -> dict[str, Any]:
    try:
        result = subprocess.run(
            ["gz", "topic", "-t", topic, "-m", "gz.msgs.Empty", "-p", "unused: true"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=max(0.1, min(float(timeout), 5.0)),
            check=False,
        )
    except FileNotFoundError:
        return {"topic": topic, "returncode": 127, "output": "gz command is not available", "ok": False}
    except subprocess.TimeoutExpired as exc:
        return {"topic": topic, "returncode": 124, "output": f"timeout after {exc.timeout}s", "ok": False}
    return {
        "topic": topic,
        "returncode": result.returncode,
        "output": result.stdout.strip(),
        "ok": result.returncode == 0,
    }


def topic_exists(topic: str, timeout: float) -> bool:
    try:
        result = subprocess.run(
            ["gz", "topic", "-l"],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=max(0.1, min(float(timeout), 3.0)),
            check=False,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return False
    if result.returncode != 0:
        return False
    return topic in {line.strip() for line in result.stdout.splitlines()}


def topic_json_once(topic: str, timeout: float) -> Mapping[str, Any] | None:
    try:
        result = subprocess.run(
            ["gz", "topic", "-e", "-n", "1", "--json-output", "-t", topic],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=max(0.1, float(timeout)),
            check=False,
        )
    except (FileNotFoundError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    text = result.stdout.strip()
    if not text:
        return None
    first_line = text.splitlines()[0]
    try:
        value = json.loads(first_line)
    except json.JSONDecodeError:
        return None
    return value if isinstance(value, Mapping) else None


def model_pose_from_pose_info(payload: Mapping[str, Any], model_name: str) -> dict[str, Any] | None:
    for pose in payload.get("pose", []):
        if not isinstance(pose, Mapping):
            continue
        name = str(pose.get("name", ""))
        if name != model_name and name.split("::")[-1] != model_name:
            continue
        position = pose.get("position", {})
        orientation = pose.get("orientation", {})
        if not isinstance(position, Mapping):
            position = {}
        if not isinstance(orientation, Mapping):
            orientation = {}
        return {
            "name": name,
            "position": {
                "x": float(position.get("x", 0.0)),
                "y": float(position.get("y", 0.0)),
                "z": float(position.get("z", 0.0)),
            },
            "orientation": {
                "x": float(orientation.get("x", 0.0)),
                "y": float(orientation.get("y", 0.0)),
                "z": float(orientation.get("z", 0.0)),
                "w": float(orientation.get("w", 1.0)),
            },
        }
    return None


def wait_for_model_pose(world_name: str, model_name: str, timeout: float) -> dict[str, Any] | None:
    topic = f"/world/{world_name}/pose/info"
    deadline = time.monotonic() + max(0.1, float(timeout))
    while time.monotonic() < deadline:
        payload = topic_json_once(topic, min(1.0, max(0.1, deadline - time.monotonic())))
        if payload is None:
            continue
        pose = model_pose_from_pose_info(payload, model_name)
        if pose is not None:
            return pose
    return None


def _safe_id(value: Any) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value)).strip("_") or "unnamed"

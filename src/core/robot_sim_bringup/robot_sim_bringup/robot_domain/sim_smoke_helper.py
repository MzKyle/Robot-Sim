import argparse
import json
import math
import os
import random
import shlex
import shutil
import subprocess
import sys
import threading
import time
from collections import defaultdict, deque
from datetime import datetime, timezone
from xml.etree import ElementTree as ET

import yaml

from robot_sim_bringup.robot_domain.sim_config_loader import load_sim_mode, load_sim_profile
from robot_sim_bringup.robot_domain.gazebo_object_interaction import (
    GazeboObjectInteraction,
    ProductionGazeboObjectAdapter,
)
from robot_sim_bringup.robot_domain.gazebo_actions import (
    detachable_joint_topics,
    publish_empty,
    wait_for_model_pose,
)
from robot_sim_bringup.robot_domain.task_runners import get_task_runner
from robot_sim_bringup.robot_domain.validation_cases import (
    collision_primitives_from_scene,
    load_validation_case,
    min_clearance_to_primitives,
    quaternion_from_rpy,
)


SUCCESS = 0
FAILURE = 1


def _bool_value(value, name):
    normalized = str(value).strip().lower()
    if normalized in ("true", "1", "yes", "on"):
        return True
    if normalized in ("false", "0", "no", "off", ""):
        return False
    raise RuntimeError(f"{name} must be true or false; got '{value}'")


def _bool_text(value):
    return "true" if value else "false"


def _parse_sensor_overrides(text):
    overrides = {}
    if not text:
        return overrides
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        if "=" not in item:
            raise RuntimeError("sensor overrides must use name=true or name=false")
        name, value = item.split("=", 1)
        name = name.strip()
        if not name:
            raise RuntimeError("sensor overrides contains an empty sensor name")
        overrides[name] = _bool_value(value, f"sensor_overrides.{name}")
    return overrides


def _sensor_states(profile, mode_default, overrides_text):
    sensors = {
        name: bool(mode_default and sensor.get("default_enabled", True))
        for name, sensor in profile["sensors"].items()
    }
    for name, enabled in _parse_sensor_overrides(overrides_text).items():
        if name not in profile["sensors"]:
            raise RuntimeError(
                f"sensor_overrides references unknown sensor group '{name}' "
                f"for sim_profile '{profile['name']}'"
            )
        sensors[name] = enabled
    return sensors


def _layout(profile):
    if "single" not in profile["layouts"]:
        raise RuntimeError(f"sim_profile '{profile['name']}' does not define layout 'single'")
    return profile["layouts"]["single"]


def _namespace_value(namespaces, value):
    if not value:
        return ""
    return namespaces.get(value, value)


def _absolute_name(namespace, name):
    if not name:
        return "/"
    if name.startswith("/"):
        return name
    namespace = namespace.strip("/")
    if namespace:
        return f"/{namespace}/{name}"
    return f"/{name}"


def _controller_manager_path(profile, namespace):
    manager_name = profile["control"]["controller_manager_name"]
    if manager_name.startswith("/"):
        return manager_name
    return _absolute_name(namespace, manager_name)


def _enabled_spawners(profile):
    required = profile.get("smoke", {}).get("controllers", {}).get("required")
    if required is not None:
        spawners_by_name = {
            spawner["name"]: spawner
            for spawner in profile["control"]["spawners"]
        }
        missing = [name for name in required if name not in spawners_by_name]
        if missing:
            raise RuntimeError(
                "smoke.controllers.required references unknown spawners: "
                + ", ".join(missing)
            )
        return [
            spawners_by_name[name]
            for name in required
        ]

    result = []
    for spawner in profile["control"]["spawners"]:
        if spawner.get("enabled_by"):
            continue
        result.append(spawner)
    return result


def _primary_trajectory_controller(profile):
    primary = profile.get("smoke", {}).get("controllers", {}).get("primary_trajectory")
    if primary:
        return primary

    for spawner in _enabled_spawners(profile):
        if spawner.get("type") == "joint_trajectory_controller/JointTrajectoryController":
            return spawner["name"]
    raise RuntimeError("No enabled JointTrajectoryController spawner found in sim_profile")


def _load_yaml(path):
    with open(path, "r", encoding="utf-8") as handle:
        raw = yaml.safe_load(handle)
    return raw or {}


def _controller_parameters(profile, controller_name):
    raw = _load_yaml(profile["control"]["controllers_file"])
    for key, value in raw.items():
        if key.strip("/").split("/")[-1] == controller_name:
            if isinstance(value, dict):
                return value.get("ros__parameters", {})
    return {}


def _primary_joints(profile):
    controller_name = _primary_trajectory_controller(profile)
    params = _controller_parameters(profile, controller_name)
    joints = params.get("joints", [])
    if not joints:
        raise RuntimeError(
            f"Controller '{controller_name}' does not define ros__parameters.joints"
        )
    return [str(joint) for joint in joints]


def _bridge_config_topics(profile, bridge_name, namespace):
    bridge = profile["bridges"][bridge_name]
    bridge_namespace = _namespace_value(namespace, bridge.get("namespace", ""))

    topics = []
    for item in bridge.get("topics", []):
        if not isinstance(item, dict):
            continue
        ros_topic = item.get("ros_topic_name")
        ros_type = item.get("ros_type_name")
        if not ros_topic or not ros_type:
            continue
        topics.append({
            "name": _absolute_name(bridge_namespace, str(ros_topic)),
            "type": str(ros_type),
            "bridge_group": bridge_name,
        })
    return topics


def _sensor_topics(profile, sensors, namespaces):
    topics = []
    seen = set()
    for sensor_name, enabled in sensors.items():
        if not enabled:
            continue
        bridge_name = profile["sensors"][sensor_name].get("bridge_group")
        if not bridge_name:
            continue
        for topic in _bridge_config_topics(profile, bridge_name, namespaces):
            key = (topic["name"], topic["type"])
            if key in seen:
                continue
            seen.add(key)
            topic["sensor_group"] = sensor_name
            topics.append(topic)
    return topics


def _load_context(args, require_moveit=False):
    mode = load_sim_mode(args.mode)
    profile = load_sim_profile(
        args.profile,
        args.profile_file,
        require_moveit=require_moveit,
    )
    layout = _layout(profile)
    namespaces = layout["namespaces"]
    sensors = _sensor_states(
        profile,
        bool(mode["sensors_default"]),
        args.sensor_overrides,
    )
    robot_namespace = namespaces.get("robot", "")
    primary_controller = _primary_trajectory_controller(profile)
    moveit_namespace = str(layout.get("moveit", {}).get("namespace", ""))
    return {
        "mode": mode,
        "profile": profile,
        "layout": layout,
        "namespaces": namespaces,
        "sensors": sensors,
        "robot_namespace": robot_namespace,
        "controller_manager": _controller_manager_path(profile, robot_namespace),
        "primary_controller": primary_controller,
        "primary_joints": _primary_joints(profile),
        "action_name": _absolute_name(
            robot_namespace,
            f"{primary_controller}/follow_joint_trajectory",
        ),
        "move_action": _absolute_name(moveit_namespace, "move_action"),
    }


def _shell_quote_list(values):
    return " ".join(str(value) for value in values)


def command_shell_env(args):
    context = _load_context(args, require_moveit=args.with_moveit)
    profile = context["profile"]
    layout = context["layout"]
    namespaces = context["namespaces"]
    robot_namespace = context["robot_namespace"]
    primary_controller = context["primary_controller"]
    moveit_namespace = ""
    if args.with_moveit:
        moveit_namespace = str(layout.get("moveit", {}).get("namespace", ""))

    sensor_topics = _sensor_topics(profile, context["sensors"], namespaces)
    active_controllers = [spawner["name"] for spawner in _enabled_spawners(profile)]

    values = {
        "SMOKE_PROFILE_NAME": profile["name"],
        "SMOKE_SPAWN_NAME": profile["robot"]["spawn_name"],
        "SMOKE_USE_GAZEBO": _bool_text(bool(context["mode"]["use_gazebo"])),
        "SMOKE_CONTROLLER_MANAGER": context["controller_manager"],
        "SMOKE_REQUIRED_CONTROLLERS": _shell_quote_list(active_controllers),
        "SMOKE_PRIMARY_CONTROLLER": primary_controller,
        "SMOKE_PRIMARY_JOINTS": _shell_quote_list(context["primary_joints"]),
        "SMOKE_ACTION_NAME": _absolute_name(
            robot_namespace,
            f"{primary_controller}/follow_joint_trajectory",
        ),
        "SMOKE_SENSOR_TOPICS": _shell_quote_list(topic["name"] for topic in sensor_topics),
        "SMOKE_MOVE_ACTION": _absolute_name(moveit_namespace, "move_action"),
    }
    for name, value in values.items():
        print(f"{name}={shlex.quote(str(value))}")
    return SUCCESS


def command_profile_json(args):
    context = _load_context(args, require_moveit=args.with_moveit)
    profile = context["profile"]
    sensor_topics = _sensor_topics(profile, context["sensors"], context["namespaces"])
    print(json.dumps({
        "profile": profile["name"],
        "spawn_name": profile["robot"]["spawn_name"],
        "mode": context["mode"]["name"],
        "use_gazebo": bool(context["mode"]["use_gazebo"]),
        "controller_manager": context["controller_manager"],
        "required_controllers": [
            spawner["name"] for spawner in _enabled_spawners(profile)
        ],
        "primary_controller": context["primary_controller"],
        "primary_joints": context["primary_joints"],
        "sensors": context["sensors"],
        "sensor_topics": sensor_topics,
        "smoke": profile.get("smoke", {}),
    }, indent=2, sort_keys=True))
    return SUCCESS


def command_render_urdf(args):
    context = _load_context(args)
    profile = context["profile"]
    use_gazebo = bool(context["mode"]["use_gazebo"])
    hardware_plugin = (
        profile["control"]["hardware_plugins"]["gazebo"]
        if use_gazebo
        else profile["control"]["hardware_plugins"]["mock"]
    )

    xacro_args = dict(profile["robot"].get("xacro_args", {}))
    xacro_args.update({
        "hardware_plugin": hardware_plugin,
        "controllers_file": profile["control"]["controllers_file"],
        "controller_manager_name": profile["control"]["controller_manager_name"],
        "use_gz_ros2_control": _bool_text(use_gazebo),
        "ros_namespace": context["robot_namespace"],
    })
    for group, enabled in context["sensors"].items():
        sensor = profile["sensors"][group]
        if sensor.get("xacro_arg"):
            xacro_args[sensor["xacro_arg"]] = _bool_text(enabled)

    cmd = ["xacro", profile["robot"]["xacro"]]
    cmd.extend(f"{name}:={value}" for name, value in xacro_args.items())
    result = subprocess.run(
        cmd,
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    with open(args.output, "w", encoding="utf-8") as handle:
        handle.write(result.stdout)
    return SUCCESS


def _spin_until(node, timeout, predicate):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        import rclpy

        rclpy.spin_once(node, timeout_sec=0.1)
    return predicate()


def _wait_for_joint_state(node, topics, required_joints, timeout):
    from sensor_msgs.msg import JointState

    state = {"message": None, "topic": None}
    required = set(required_joints)
    subscriptions = []

    def make_callback(topic):
        def callback(msg):
            if required.issubset(set(msg.name)):
                state["message"] = msg
                state["topic"] = topic
        return callback

    for topic in topics:
        subscriptions.append(
            node.create_subscription(JointState, topic, make_callback(topic), 10)
        )

    ok = _spin_until(node, timeout, lambda: state["message"] is not None)
    for subscription in subscriptions:
        node.destroy_subscription(subscription)

    if not ok:
        raise RuntimeError(
            "Timed out waiting for joint_states containing joints: "
            + ", ".join(required_joints)
        )
    return state["message"], state["topic"]


def _joint_state_topics(robot_namespace):
    topics = ["/joint_states"]
    if robot_namespace:
        topics.append(_absolute_name(robot_namespace, "joint_states"))
    return list(dict.fromkeys(topics))


def command_wait_joint_state(args):
    import rclpy

    context = _load_context(args)
    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_joint_state_check")
    try:
        _, topic = _wait_for_joint_state(
            node,
            _joint_state_topics(context["robot_namespace"]),
            context["primary_joints"],
            args.timeout,
        )
        print(f"joint_states OK on {topic}")
        return SUCCESS
    finally:
        node.destroy_node()
        rclpy.shutdown()


def command_wait_controllers(args):
    import rclpy
    from controller_manager_msgs.srv import ListControllers

    context = _load_context(args)
    required = [spawner["name"] for spawner in _enabled_spawners(context["profile"])]
    service_name = _absolute_name(context["controller_manager"], "list_controllers")

    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_controller_check")
    client = node.create_client(ListControllers, service_name)
    try:
        deadline = time.monotonic() + args.timeout
        last_state = {}
        while time.monotonic() < deadline:
            if not client.wait_for_service(timeout_sec=1.0):
                continue
            future = client.call_async(ListControllers.Request())
            rclpy.spin_until_future_complete(node, future, timeout_sec=2.0)
            if future.done() and future.result() is not None:
                last_state = {
                    controller.name: controller.state
                    for controller in future.result().controller
                }
                if all(last_state.get(name) == "active" for name in required):
                    print("controllers active: " + ", ".join(required))
                    return SUCCESS
            rclpy.spin_once(node, timeout_sec=0.2)
        raise RuntimeError(
            "Timed out waiting for active controllers. Last state: "
            + json.dumps(last_state, sort_keys=True)
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


def command_send_trajectory(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    context = _load_context(args)
    joints = context["primary_joints"]

    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_trajectory_check")
    action_client = ActionClient(node, FollowJointTrajectory, context["action_name"])
    try:
        joint_state, _ = _wait_for_joint_state(
            node,
            _joint_state_topics(context["robot_namespace"]),
            joints,
            args.timeout,
        )
        positions_by_name = dict(zip(joint_state.name, joint_state.position))
        positions = [float(positions_by_name[joint]) for joint in joints]

        if not action_client.wait_for_server(timeout_sec=args.timeout):
            raise RuntimeError(f"Action server not available: {context['action_name']}")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start = Duration(sec=max(1, int(args.duration)))
        goal.trajectory.points.append(point)

        send_future = action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=args.timeout)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("Trajectory goal was rejected")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
        result = result_future.result()
        if result is None:
            raise RuntimeError("Timed out waiting for trajectory action result")
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"Trajectory action failed with status {result.status}")
        if result.result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(
                "Trajectory controller returned error "
                f"{result.result.error_code}: {result.result.error_string}"
            )
        print(f"trajectory action OK: {context['action_name']}")
        return SUCCESS
    finally:
        action_client.destroy()
        node.destroy_node()
        rclpy.shutdown()


def _sensor_qos():
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=10,
        reliability=ReliabilityPolicy.BEST_EFFORT,
        durability=DurabilityPolicy.VOLATILE,
    )


def _measure_topic_hz(node, topic, type_name, timeout, min_samples):
    from rosidl_runtime_py.utilities import get_message

    msg_type = get_message(type_name)
    wall_stamps = []
    message_stamps = []

    def callback(msg):
        wall_stamps.append(time.monotonic())
        stamp = _message_stamp_seconds(msg)
        if stamp is not None:
            message_stamps.append(stamp)

    subscription = node.create_subscription(
        msg_type,
        topic,
        callback,
        _sensor_qos(),
    )
    try:
        _spin_until(node, timeout, lambda: len(wall_stamps) >= min_samples)
    finally:
        node.destroy_subscription(subscription)

    # Gazebo sensor update rates are expressed in simulation time.  Measuring
    # only wall time makes a healthy sensor fail whenever a headless CI runner
    # runs below real time.  Prefer the message header clock and retain wall time
    # for headerless messages or invalid/non-increasing stamps.
    hz = _frequency_from_stamps(message_stamps)
    if hz is None:
        hz = _frequency_from_stamps(wall_stamps)
    return (0.0 if hz is None else hz), len(wall_stamps)


def _message_stamp_seconds(msg):
    header = getattr(msg, "header", None)
    stamp = getattr(header, "stamp", None)
    if stamp is None:
        return None
    try:
        return float(stamp.sec) + float(stamp.nanosec) / 1_000_000_000.0
    except (AttributeError, TypeError, ValueError):
        return None


def _frequency_from_stamps(stamps):
    if len(stamps) < 2:
        return None
    elapsed = float(stamps[-1]) - float(stamps[0])
    if elapsed <= 0.0:
        return None
    return (len(stamps) - 1) / elapsed


def command_check_sensors(args):
    import rclpy

    context = _load_context(args)
    smoke_sensors = context["profile"].get("smoke", {}).get("sensors", {})
    topic_timeout = (
        args.topic_timeout
        if args.topic_timeout is not None
        else float(smoke_sensors.get("topic_timeout", 6.0))
    )
    min_hz = (
        args.min_hz
        if args.min_hz is not None
        else float(smoke_sensors.get("min_hz", 1.0))
    )
    min_samples = (
        args.min_samples
        if args.min_samples is not None
        else int(smoke_sensors.get("min_samples", 3))
    )
    topics = _sensor_topics(
        context["profile"],
        context["sensors"],
        context["namespaces"],
    )
    if not topics:
        print("no enabled sensor topics; skipping sensor hz check")
        return SUCCESS

    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_sensor_check")
    try:
        failures = []
        for topic in topics:
            hz, samples = _measure_topic_hz(
                node,
                topic["name"],
                topic["type"],
                topic_timeout,
                min_samples,
            )
            print(f"{topic['name']} [{topic['type']}]: {hz:.2f} Hz ({samples} samples)")
            if hz < min_hz:
                failures.append(f"{topic['name']}={hz:.2f}Hz")
        if failures:
            raise RuntimeError(
                "Sensor topic hz below threshold "
                f"{min_hz}: " + ", ".join(failures)
            )
        return SUCCESS
    finally:
        node.destroy_node()
        rclpy.shutdown()


def _urdf_links(path):
    root = ET.parse(path).getroot()
    return {
        element.attrib["name"].lstrip("/")
        for element in root.findall("link")
        if element.attrib.get("name")
    }


def _required_tf_frames(context, urdf_path):
    frames = set(_urdf_links(urdf_path))
    for group, enabled in context["sensors"].items():
        if not enabled:
            continue
        for tf_config in context["profile"]["sensors"][group].get("static_tfs", []):
            frames.add(str(tf_config["parent_frame"]).lstrip("/"))
            frames.add(str(tf_config["child_frame"]).lstrip("/"))
    for frame in context["profile"].get("smoke", {}).get("tf", {}).get("required_frames", []):
        frames.add(str(frame).lstrip("/"))
    return frames


def command_check_tf(args):
    import rclpy
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from tf2_msgs.msg import TFMessage

    context = _load_context(args)
    required = _required_tf_frames(context, args.urdf)
    edges = set()

    def add_transforms(msg):
        for transform in msg.transforms:
            parent = transform.header.frame_id.lstrip("/")
            child = transform.child_frame_id.lstrip("/")
            if parent and child:
                edges.add((parent, child))

    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_tf_check")
    tf_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=100,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
    )
    static_qos = QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=100,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )
    tf_sub = node.create_subscription(TFMessage, "/tf", add_transforms, tf_qos)
    static_sub = node.create_subscription(TFMessage, "/tf_static", add_transforms, static_qos)
    try:
        deadline = time.monotonic() + args.wait_time
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_subscription(tf_sub)
        node.destroy_subscription(static_sub)
        node.destroy_node()
        rclpy.shutdown()

    graph = defaultdict(set)
    frames_seen = set()
    for parent, child in edges:
        graph[parent].add(child)
        graph[child].add(parent)
        frames_seen.add(parent)
        frames_seen.add(child)

    missing = sorted(required - frames_seen)
    if missing:
        raise RuntimeError("TF frames missing: " + ", ".join(missing))

    start = next(iter(required), None)
    visited = set()
    if start:
        queue = deque([start])
        while queue:
            frame = queue.popleft()
            if frame in visited:
                continue
            visited.add(frame)
            queue.extend(graph[frame] - visited)

    disconnected = sorted(required - visited)
    if disconnected:
        raise RuntimeError("TF tree disconnected frames: " + ", ".join(disconnected))
    print(f"TF tree OK: {len(required)} required frames connected")
    return SUCCESS


def _srdf_group_state(srdf_path):
    root = ET.parse(srdf_path).getroot()
    groups = [group.attrib.get("name") for group in root.findall("group")]
    groups = [group for group in groups if group]
    if not groups:
        raise RuntimeError(f"No MoveIt planning group found in SRDF: {srdf_path}")
    group_name = groups[0]
    for state in root.findall("group_state"):
        if state.attrib.get("group") != group_name:
            continue
        joints = []
        positions = []
        for joint in state.findall("joint"):
            name = joint.attrib.get("name")
            value = joint.attrib.get("value")
            if name is None or value is None:
                continue
            joints.append(name)
            positions.append(float(value))
        if joints:
            return group_name, joints, positions
    return group_name, [], []


def command_moveit(args):
    import rclpy
    from action_msgs.msg import GoalStatus
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
    from rclpy.action import ActionClient

    context = _load_context(args, require_moveit=True)
    srdf_path = context["profile"]["moveit"]["arguments"]["srdf_file"]
    group_name, goal_joints, goal_positions = _srdf_group_state(srdf_path)
    if not goal_joints:
        goal_joints = context["primary_joints"]

    rclpy.init(args=None)
    node = rclpy.create_node("sim_smoke_moveit_check")
    action_client = ActionClient(node, MoveGroup, context["move_action"])
    try:
        joint_state, _ = _wait_for_joint_state(
            node,
            _joint_state_topics(context["robot_namespace"]),
            context["primary_joints"],
            args.timeout,
        )
        current = dict(zip(joint_state.name, joint_state.position))
        if not goal_positions:
            goal_positions = [float(current[joint]) for joint in goal_joints]

        if not action_client.wait_for_server(timeout_sec=args.timeout):
            raise RuntimeError(f"MoveIt action server not available: {context['move_action']}")

        constraints = Constraints()
        constraints.name = "sim_smoke_goal"
        for joint, position in zip(goal_joints, goal_positions):
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = joint
            joint_constraint.position = float(position)
            joint_constraint.tolerance_above = args.tolerance
            joint_constraint.tolerance_below = args.tolerance
            joint_constraint.weight = 1.0
            constraints.joint_constraints.append(joint_constraint)

        goal = MoveGroup.Goal()
        goal.request.group_name = group_name
        goal.request.num_planning_attempts = 5
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.2
        goal.request.max_acceleration_scaling_factor = 0.2
        goal.request.start_state.joint_state = joint_state
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = False
        goal.planning_options.look_around = False
        goal.planning_options.replan = False

        send_future = action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=args.timeout)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError("MoveIt goal was rejected")

        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future, timeout_sec=args.timeout)
        result = result_future.result()
        if result is None:
            raise RuntimeError("Timed out waiting for MoveIt result")
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"MoveIt action failed with status {result.status}")
        if result.result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(
                f"MoveIt returned error code {result.result.error_code.val}"
            )
        print(f"MoveIt plan/execute OK: group={group_name}")
        return SUCCESS
    finally:
        action_client.destroy()
        node.destroy_node()
        rclpy.shutdown()


def command_validation_case_env(args):
    case = load_validation_case(args.validation_case)
    values = {
        "VALIDATION_CASE_NAME": case["name"],
        "VALIDATION_CASE_PROFILE": case["profile"],
        "VALIDATION_CASE_PROFILE_FILE": case.get("profile_file", ""),
        "VALIDATION_CASE_MODE": case["mode"],
        "VALIDATION_CASE_LAYOUT": case.get("layout", "single"),
        "VALIDATION_CASE_TIMEOUT": case.get("timeout_sec", 120.0),
        "VALIDATION_CASE_SENSOR_OVERRIDES": case["sensor_overrides"],
    }
    for name, value in values.items():
        print(f"{name}={shlex.quote(str(value))}")
    return SUCCESS


def command_validation_case_json(args):
    case = load_validation_case(args.validation_case)
    print(json.dumps(_case_summary(case), indent=2, sort_keys=True))
    return SUCCESS


def command_prepare_detachable_joint(args):
    case = load_validation_case(args.validation_case)
    with GazeboObjectInteraction(
        case,
        ProductionGazeboObjectAdapter(),
        args.timeout,
    ) as interaction:
        event = interaction.prepare_initial_state().to_mapping()
    print(json.dumps(event, indent=2, sort_keys=True))
    if _task_event_status(event) == "FAIL":
        raise RuntimeError(event.get("detail", "DetachableJoint preparation failed"))
    return SUCCESS


def command_validate_case(args):
    metrics = {
        "case_name": str(args.validation_case),
        "passed": False,
    }
    try:
        metrics = _run_validation_case(args)
    except Exception as exc:
        metrics["error"] = str(exc)
        _write_metrics(args.metrics_output, metrics)
        raise

    _write_metrics(args.metrics_output, metrics)
    if not metrics.get("passed", False):
        raise RuntimeError(
            "Validation case failed: "
            + "; ".join(str(item) for item in metrics.get("failures", []))
        )
    print(f"validation case OK: {metrics['case_name']}")
    print(f"metrics: {args.metrics_output}")
    return SUCCESS


def _case_summary(case):
    return {
        "name": case["name"],
        "path": case["path"],
        "profile": case["profile"],
        "profile_file": case.get("profile_file", ""),
        "mode": case["mode"],
        "layout": case.get("layout", "single"),
        "timeout_sec": case.get("timeout_sec", 120.0),
        "scene": case["scene"].name,
        "scene_path": str(case["scene"].path),
        "seed": case["seed"],
        "task_type": case["task_type"],
        "task": case["task"],
        "sensor_overrides": case["sensor_overrides"],
        "moveit": case["moveit"],
        "start_region": case["start_region"],
        "goal_region": case["goal_region"],
        "planning_scene": case["planning_scene"],
        "pass_criteria": case["pass_criteria"],
        "expected_topics": case.get("expected_topics", []),
        "artifacts": case.get("artifacts", {}),
    }


def _run_validation_case(args):
    import rclpy
    from control_msgs.msg import JointTrajectoryControllerState
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import MoveItErrorCodes
    from rclpy.action import ActionClient
    from tf2_ros import Buffer, TransformListener

    case = load_validation_case(args.validation_case)
    if args.profile != case["profile"] and not args.profile_file:
        raise RuntimeError(
            f"validation case '{case['name']}' expects profile '{case['profile']}', "
            f"got '{args.profile}'"
        )
    if args.mode != case["mode"]:
        raise RuntimeError(
            f"validation case '{case['name']}' expects mode '{case['mode']}', "
            f"got '{args.mode}'"
        )

    context = _load_context(args, require_moveit=True)
    criteria = case["pass_criteria"]
    rng = random.Random(case["seed"])
    task_regions = list(case.get("task_regions") or [case["start_region"], case["goal_region"]])
    target_poses = [
        (region_name, case["scene"].sample_region(region_name, rng=rng))
        for region_name in task_regions
    ]
    collision_primitives = collision_primitives_from_scene(
        case["scene"],
        case["planning_scene"],
    )

    rclpy.init(args=None)
    node = rclpy.create_node("sim_validation_case_runner")
    tf_buffer = Buffer()
    tf_listener = TransformListener(tf_buffer, node)
    action_client = ActionClient(node, MoveGroup, context["move_action"])
    controller_state = {
        "peak_error": None,
        "latest_error": None,
        "settled_errors": None,
    }
    tcp_points = []

    def controller_state_callback(msg):
        errors = list(getattr(msg.error, "positions", []))
        if not errors:
            return
        value = max(abs(float(error)) for error in errors)
        controller_state["latest_error"] = value
        current = controller_state["peak_error"]
        controller_state["peak_error"] = value if current is None else max(current, value)
        if controller_state["settled_errors"] is not None:
            controller_state["settled_errors"].append(value)

    controller_state_topic = _absolute_name(
        context["robot_namespace"],
        f"{context['primary_controller']}/controller_state",
    )
    controller_sub = node.create_subscription(
        JointTrajectoryControllerState,
        controller_state_topic,
        controller_state_callback,
        10,
    )
    object_interaction = GazeboObjectInteraction(
        case,
        ProductionGazeboObjectAdapter(),
        args.timeout,
    )

    try:
        if not action_client.wait_for_server(timeout_sec=args.timeout):
            raise RuntimeError(f"MoveIt action server not available: {context['move_action']}")

        applied_ids = []
        if case["planning_scene"]["apply"]:
            applied_ids = _apply_scene_collision_objects(
                node,
                case,
                collision_primitives,
                args.timeout,
            )

        phase_results = []
        object_interaction.__enter__()
        task_events = _task_before_phases(node, context, case, args.timeout)
        for index, (region_name, target_pose) in enumerate(target_poses):
            task_events.extend(_task_before_phase(node, context, case, index, region_name, args.timeout))
            joint_waypoint = _joint_waypoint_for_region(case, region_name)
            if joint_waypoint:
                phase_result = _execute_joint_waypoint(
                    node,
                    context,
                    case,
                    region_name,
                    joint_waypoint,
                    target_pose,
                    args.timeout,
                    tf_buffer,
                    tcp_points,
                )
            else:
                phase_result = _execute_pose_goal(
                    node,
                    action_client,
                    context,
                    case,
                    target_pose,
                    args.timeout,
                    tf_buffer,
                    tcp_points,
                    f"{index + 1}_{region_name}",
                )
            phase_results.append(phase_result)
            if not phase_result.get("success"):
                task_events.append(_task_event(
                    "abort_after_move_failure",
                    False,
                    f"phase {index + 1} '{region_name}' move failed; skipped remaining task side effects",
                    status="FAIL",
                    data={
                        "phase": index + 1,
                        "region": region_name,
                        "moveit_error_code": phase_result.get("moveit_error_code"),
                        "status": phase_result.get("status"),
                    },
                ))
                break
            task_events.extend(_task_after_phase(
                node,
                context,
                case,
                index,
                region_name,
                args.timeout,
                object_interaction,
            ))
        settled_controller_error = _settled_controller_error(node, controller_state)

        sensor_hz = _validation_sensor_hz(node, context, criteria)
        final_point = _lookup_tf_point(
            tf_buffer,
            case["moveit"]["frame"],
            case["moveit"]["target_link"],
        )
        tf_ok = final_point is not None
        if final_point is not None:
            tcp_points.append(final_point)

        clearances = [
            min_clearance_to_primitives(point, collision_primitives)
            for point in tcp_points
        ]
        clearances = [value for value in clearances if value is not None]
        min_clearance = min(clearances) if clearances else None
        goal_pose = target_poses[-1][1]
        goal_error = (
            _distance(final_point, goal_pose[:3])
            if final_point is not None
            else None
        )
        object_metrics = _object_pose_metrics(task_events)

        metrics = {
            "case_name": case["name"],
            "task_type": case["task_type"],
            "profile": context["profile"]["name"],
            "scene": case["scene"].name,
            "seed": case["seed"],
            "business_actions": get_task_runner(case["task_type"]).business_actions(case),
            "task_events": task_events,
            "task_event_summary": _task_event_summary(task_events),
            "planning_scene": {
                "applied_collision_objects": len(applied_ids),
                "collision_object_ids": applied_ids,
            },
            "phases": phase_results,
            "start": phase_results[0],
            "goal": phase_results[-1],
            "moveit_error_code": phase_results[-1].get("moveit_error_code"),
            "plan_success_rate": (
                sum(1 for result in phase_results if result.get("success")) / float(len(phase_results))
            ),
            "planning_time_sec": (
                sum(float(result.get("planning_time_sec") or 0.0) for result in phase_results)
            ),
            "execution_time_sec": (
                sum(float(result.get("execution_time_sec") or 0.0) for result in phase_results)
            ),
            "moveit_execute": bool(case["moveit"].get("execute", True)),
            "goal_position_error_m": goal_error,
            **object_metrics,
            "min_tcp_clearance_m": min_clearance,
            "max_controller_error_rad": settled_controller_error,
            "peak_controller_error_rad": controller_state["peak_error"],
            "sensor_hz": sensor_hz,
            "expected_topics": _expected_topic_metrics(case, sensor_hz, criteria),
            "tf_ok": tf_ok,
            "passed": False,
            "failures": [],
        }
        metrics["passed"] = _validation_passed(metrics, criteria, MoveItErrorCodes.SUCCESS)
        return metrics
    finally:
        object_interaction.close()
        node.destroy_subscription(controller_sub)
        action_client.destroy()
        node.destroy_node()
        rclpy.shutdown()
        del tf_listener


def _apply_scene_collision_objects(node, case, collision_primitives, timeout):
    from moveit_msgs.msg import PlanningScene
    from moveit_msgs.srv import ApplyPlanningScene

    object_ids = [primitive["id"] for primitive in collision_primitives]
    if not object_ids:
        return []

    service_name = _absolute_name(
        str(case["moveit"].get("namespace", "")),
        "apply_planning_scene",
    )
    client = node.create_client(ApplyPlanningScene, service_name)
    if not client.wait_for_service(timeout_sec=timeout):
        raise RuntimeError(f"ApplyPlanningScene service not available: {service_name}")

    planning_scene = PlanningScene()
    planning_scene.is_diff = True
    planning_scene.world.collision_objects = [
        _collision_object_message(case["moveit"]["frame"], primitive)
        for primitive in collision_primitives
    ]
    request = ApplyPlanningScene.Request()
    request.scene = planning_scene

    attempt_timeout = min(max(timeout / 4.0, 8.0), 20.0)
    last_error = "Timed out applying validation planning scene"
    for attempt in range(3):
        future = client.call_async(request)
        response = _spin_service_future(node, future, attempt_timeout)
        if response is not None:
            if not response.success:
                raise RuntimeError("MoveIt rejected validation planning scene")
            return object_ids

        if _planning_scene_contains_objects(node, case, object_ids, attempt_timeout):
            return object_ids
        last_error = f"Timed out applying validation planning scene on attempt {attempt + 1}"

    raise RuntimeError(last_error)


def _spin_service_future(node, future, timeout):
    import rclpy

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if future.done():
            return future.result()
    return None


def _planning_scene_contains_objects(node, case, object_ids, timeout):
    from moveit_msgs.msg import PlanningSceneComponents
    from moveit_msgs.srv import GetPlanningScene

    service_name = _absolute_name(
        str(case["moveit"].get("namespace", "")),
        "get_planning_scene",
    )
    client = node.create_client(GetPlanningScene, service_name)
    if not client.wait_for_service(timeout_sec=min(timeout, 5.0)):
        return False

    request = GetPlanningScene.Request()
    request.components.components = (
        PlanningSceneComponents.WORLD_OBJECT_NAMES
        | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
    )
    future = client.call_async(request)
    response = _spin_service_future(node, future, min(timeout, 5.0))
    if response is None:
        return False
    present = {
        str(item.id)
        for item in response.scene.world.collision_objects
    }
    return set(object_ids).issubset(present)


def _collision_object_message(frame_id, primitive_info):
    from moveit_msgs.msg import CollisionObject

    obj = CollisionObject()
    obj.header.frame_id = frame_id
    obj.id = primitive_info["id"]
    obj.primitives.append(_solid_primitive_message(primitive_info["geometry"]))
    obj.primitive_poses.append(_pose_message(primitive_info["pose"]))
    obj.operation = CollisionObject.ADD
    return obj


def _solid_primitive_message(geometry):
    from shape_msgs.msg import SolidPrimitive

    primitive = SolidPrimitive()
    if geometry["type"] == "box":
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(value) for value in geometry["size"]]
        return primitive
    if geometry["type"] == "cylinder":
        primitive.type = SolidPrimitive.CYLINDER
        primitive.dimensions = [float(geometry["length"]), float(geometry["radius"])]
        return primitive
    raise RuntimeError(f"Unsupported MoveIt collision primitive: {geometry['type']}")


def _execute_pose_goal(
    node,
    action_client,
    context,
    case,
    target_pose,
    timeout,
    tf_buffer,
    tcp_points,
    phase,
):
    import rclpy
    from action_msgs.msg import GoalStatus
    from moveit_msgs.action import MoveGroup
    from moveit_msgs.msg import MoveItErrorCodes

    joint_state, _ = _wait_for_joint_state(
        node,
        _joint_state_topics(context["robot_namespace"]),
        context["primary_joints"],
        timeout,
    )
    goal = MoveGroup.Goal()
    goal.request.group_name = case["moveit"]["group"]
    goal.request.num_planning_attempts = 5
    goal.request.allowed_planning_time = case["moveit"]["planning_time_sec"]
    goal.request.max_velocity_scaling_factor = case["moveit"]["velocity_scaling"]
    goal.request.max_acceleration_scaling_factor = case["moveit"]["acceleration_scaling"]
    goal.request.start_state.joint_state = joint_state
    goal.request.start_state.is_diff = True
    goal.request.goal_constraints.append(
        _pose_constraints(case, target_pose, phase, joint_state, context["primary_joints"])
    )
    workspace = context["profile"]["worlds"][context["layout"]["world"]].get("scene", {}).get("workspace")
    if workspace:
        goal.request.workspace_parameters.header.frame_id = workspace["frame"]
        goal.request.workspace_parameters.min_corner.x = float(workspace["bounds"]["min"][0])
        goal.request.workspace_parameters.min_corner.y = float(workspace["bounds"]["min"][1])
        goal.request.workspace_parameters.min_corner.z = float(workspace["bounds"]["min"][2])
        goal.request.workspace_parameters.max_corner.x = float(workspace["bounds"]["max"][0])
        goal.request.workspace_parameters.max_corner.y = float(workspace["bounds"]["max"][1])
        goal.request.workspace_parameters.max_corner.z = float(workspace["bounds"]["max"][2])
    goal.planning_options.plan_only = not bool(case["moveit"].get("execute", True))
    goal.planning_options.look_around = False
    goal.planning_options.replan = False

    def sample_tf():
        point = _lookup_tf_point(
            tf_buffer,
            case["moveit"]["frame"],
            case["moveit"]["target_link"],
        )
        if point is not None:
            tcp_points.append(point)

    started = time.monotonic()
    send_future = action_client.send_goal_async(goal)
    _spin_until_future(node, send_future, timeout, sample_tf)
    goal_handle = send_future.result()
    if goal_handle is None or not goal_handle.accepted:
        return {
            "success": False,
            "target_pose": list(target_pose),
            "moveit_error_code": None,
            "planning_time_sec": 0.0,
            "execution_time_sec": time.monotonic() - started,
            "status": "rejected",
        }

    result_future = goal_handle.get_result_async()
    _spin_until_future(node, result_future, timeout, sample_tf)
    result = result_future.result()
    elapsed = time.monotonic() - started
    if result is None:
        return {
            "success": False,
            "target_pose": list(target_pose),
            "moveit_error_code": None,
            "planning_time_sec": 0.0,
            "execution_time_sec": elapsed,
            "status": "timeout",
        }
    error_code = result.result.error_code.val
    return {
        "success": (
            result.status == GoalStatus.STATUS_SUCCEEDED
            and error_code == MoveItErrorCodes.SUCCESS
        ),
        "target_pose": list(target_pose),
        "moveit_error_code": int(error_code),
        "planning_time_sec": float(result.result.planning_time),
        "execution_time_sec": float(elapsed),
        "status": int(result.status),
    }


def _execute_joint_waypoint(
    node,
    context,
    case,
    region_name,
    joint_waypoint,
    target_pose,
    timeout,
    tf_buffer,
    tcp_points,
):
    from moveit_msgs.msg import MoveItErrorCodes

    started = time.monotonic()
    duration_sec = float(case["moveit"].get("joint_waypoint_duration_sec", 3.0) or 3.0)
    try:
        command_result = _send_joint_positions_open_loop(
            node,
            context,
            context["primary_controller"],
            joint_waypoint,
            timeout,
            duration_sec=duration_sec,
            sample_fn=lambda: _sample_tcp_point(tf_buffer, case, tcp_points),
        )
        actual_point = _sample_tcp_point(tf_buffer, case, tcp_points)
        waypoint_error = (
            _distance(actual_point, target_pose[:3])
            if actual_point is not None
            else None
        )
        return {
            "success": True,
            "target_pose": list(target_pose),
            "waypoint_target_position": list(target_pose[:3]),
            "actual_tcp_position": list(actual_point) if actual_point is not None else None,
            "waypoint_position_error_m": waypoint_error,
            "moveit_error_code": MoveItErrorCodes.SUCCESS,
            "planning_time_sec": 0.0,
            "execution_time_sec": time.monotonic() - started,
            "status": "joint_waypoint",
            "region": str(region_name),
            "execution_mode": "joint_trajectory",
            "controller_result_status": command_result.get("result_status"),
            "controller_result_observed": command_result.get("result_observed"),
        }
    except Exception as exc:
        return {
            "success": False,
            "target_pose": list(target_pose),
            "moveit_error_code": MoveItErrorCodes.CONTROL_FAILED,
            "planning_time_sec": 0.0,
            "execution_time_sec": time.monotonic() - started,
            "status": "joint_waypoint_failed",
            "region": str(region_name),
            "execution_mode": "joint_trajectory",
            "error": str(exc),
        }


def _sample_tcp_point(tf_buffer, case, tcp_points):
    point = _lookup_tf_point(
        tf_buffer,
        case["moveit"]["frame"],
        case["moveit"]["target_link"],
    )
    if point is not None:
        tcp_points.append(point)
    return point


def _joint_waypoint_for_region(case, region_name):
    task = case.get("task", {})
    waypoints = task.get("joint_waypoints", {}) if isinstance(task, dict) else {}
    if not isinstance(waypoints, dict):
        return None
    raw = waypoints.get(str(region_name))
    if isinstance(raw, dict):
        raw = raw.get("positions")
    if raw is None:
        return None
    if not isinstance(raw, (list, tuple)):
        raise RuntimeError(f"joint_waypoints.{region_name} must be a list of joint positions")
    return [float(value) for value in raw]


def _pose_constraints(case, target_pose, phase, joint_state=None, joint_names=None):
    from moveit_msgs.msg import Constraints, JointConstraint, OrientationConstraint, PositionConstraint
    from shape_msgs.msg import SolidPrimitive

    criteria = case["pass_criteria"]
    frame_id = case["moveit"]["frame"]
    target_link = case["moveit"]["target_link"]
    tolerance = criteria["position_tolerance_m"]

    constraints = Constraints()
    constraints.name = f"{case['name']}_{phase}"

    box = SolidPrimitive()
    box.type = SolidPrimitive.BOX
    box.dimensions = [tolerance * 2.0, tolerance * 2.0, tolerance * 2.0]

    position = PositionConstraint()
    position.header.frame_id = frame_id
    position.link_name = target_link
    position.constraint_region.primitives.append(box)
    position.constraint_region.primitive_poses.append(_pose_message((
        target_pose[0],
        target_pose[1],
        target_pose[2],
        0.0,
        0.0,
        0.0,
    )))
    position.weight = 1.0
    constraints.position_constraints.append(position)

    orientation = OrientationConstraint()
    orientation.header.frame_id = frame_id
    orientation.link_name = target_link
    orientation.orientation = _orientation_message(target_pose[3:])
    orientation.absolute_x_axis_tolerance = criteria["orientation_tolerance_rad"]
    orientation.absolute_y_axis_tolerance = criteria["orientation_tolerance_rad"]
    orientation.absolute_z_axis_tolerance = criteria["orientation_tolerance_rad"]
    orientation.weight = 0.5
    constraints.orientation_constraints.append(orientation)

    joint_branch_tolerance = float(case["moveit"].get("joint_branch_tolerance_rad", 0.0) or 0.0)
    if joint_branch_tolerance > 0.0 and joint_state is not None:
        current_positions = dict(zip(joint_state.name, joint_state.position))
        for joint_name in joint_names or joint_state.name:
            if joint_name not in current_positions:
                continue
            joint_constraint = JointConstraint()
            joint_constraint.joint_name = str(joint_name)
            joint_constraint.position = float(current_positions[joint_name])
            joint_constraint.tolerance_above = joint_branch_tolerance
            joint_constraint.tolerance_below = joint_branch_tolerance
            joint_constraint.weight = 0.2
            constraints.joint_constraints.append(joint_constraint)
    return constraints


def _validation_sensor_hz(node, context, criteria):
    result = {}
    for topic in _sensor_topics(context["profile"], context["sensors"], context["namespaces"]):
        hz, samples = _measure_topic_hz(
            node,
            topic["name"],
            topic["type"],
            float(context["profile"]["smoke"]["sensors"].get("topic_timeout", 6.0)),
            int(context["profile"]["smoke"]["sensors"].get("min_samples", 3)),
        )
        result[topic["name"]] = {
            "hz": hz,
            "samples": samples,
            "type": topic["type"],
            "ok": hz >= criteria["required_sensor_min_hz"],
        }
    return result


def _expected_topic_metrics(case, sensor_hz, criteria):
    result = {}
    for topic in case.get("expected_topics", []):
        name = topic["name"]
        min_hz = float(topic.get("min_hz", criteria["required_sensor_min_hz"]))
        measured = sensor_hz.get(name, {})
        hz = measured.get("hz")
        result[name] = {
            "min_hz": min_hz,
            "hz": hz,
            "samples": measured.get("samples"),
            "ok": hz is not None and hz >= min_hz,
        }
    return result


def _object_pose_metrics(task_events):
    for event in reversed(task_events):
        if event.get("name") not in ("verify_object_pose", "verify_gazebo_pose"):
            continue
        data = event.get("data", {})
        if not isinstance(data, dict):
            continue
        result = {
            "object_position_error_m": data.get("object_position_error_m", data.get("center_error_m")),
            "object_settled": data.get("settled"),
        }
        if data.get("position") is not None:
            result["final_object_pose"] = {
                "model": data.get("model"),
                "world": data.get("world"),
                "position": data.get("position"),
                "orientation": data.get("orientation", {}),
                "target_position": data.get("target_position"),
            }
        return result
    return {
        "object_position_error_m": None,
        "object_settled": None,
    }


def _validation_passed(metrics, criteria, success_code):
    failures = metrics["failures"]
    for index, phase in enumerate(metrics.get("phases", [])):
        if not phase.get("success"):
            failures.append(f"phase {index + 1} move failed")
        if metrics.get("moveit_execute", True) and phase.get("execution_mode") == "joint_trajectory":
            waypoint_error = phase.get("waypoint_position_error_m")
            if waypoint_error is None:
                failures.append(f"phase {index + 1} waypoint position error unavailable")
            elif waypoint_error > criteria["position_tolerance_m"] + 1e-9:
                failures.append(
                    f"phase {index + 1} waypoint error "
                    f"{waypoint_error:.3f} > {criteria['position_tolerance_m']:.3f}"
                )
    failed_events = [
        event
        for event in metrics.get("task_events", [])
        if _task_event_status(event) == "FAIL"
    ]
    for event in failed_events:
        failures.append(f"task event failed: {event.get('name', 'unknown')}: {event.get('error', '')}")
    if metrics.get("moveit_error_code") != success_code:
        failures.append(f"MoveIt error code {metrics.get('moveit_error_code')}")
    if criteria["require_tf_ok"] and not metrics.get("tf_ok"):
        failures.append("TF lookup failed")

    if metrics.get("moveit_execute", True):
        goal_error = metrics.get("goal_position_error_m")
        if goal_error is None:
            failures.append("goal position error unavailable")
        elif goal_error > criteria["max_goal_position_error_m"]:
            failures.append(
                f"goal error {goal_error:.3f} > {criteria['max_goal_position_error_m']:.3f}"
            )

    max_object_error = criteria.get("max_object_position_error_m")
    if max_object_error is not None:
        object_error = metrics.get("object_position_error_m")
        if object_error is None:
            failures.append("object position error unavailable")
        elif object_error > max_object_error + 1e-9:
            failures.append(
                f"object position error {object_error:.3f} > {max_object_error:.3f}"
            )

    clearance = metrics.get("min_tcp_clearance_m")
    if clearance is not None and clearance < criteria["min_tcp_clearance_m"]:
        failures.append(
            f"TCP clearance {clearance:.3f} < {criteria['min_tcp_clearance_m']:.3f}"
        )

    controller_error = metrics.get("max_controller_error_rad")
    if (
        controller_error is not None
        and controller_error > criteria["max_controller_error_rad"]
    ):
        failures.append(
            f"controller error {controller_error:.3f} > "
            f"{criteria['max_controller_error_rad']:.3f}"
        )

    bad_topics = [
        name
        for name, hz_metrics in metrics.get("sensor_hz", {}).items()
        if not hz_metrics.get("ok", False)
    ]
    if bad_topics:
        failures.append("sensor hz below threshold: " + ", ".join(sorted(bad_topics)))

    bad_expected = [
        name
        for name, topic_metrics in metrics.get("expected_topics", {}).items()
        if not topic_metrics.get("ok", False)
    ]
    if bad_expected:
        failures.append("expected topic hz below threshold: " + ", ".join(sorted(bad_expected)))

    return not failures


def _task_before_phases(node, context, case, timeout):
    events = []
    if _is_plan_only_case(case):
        events.append(_task_event(
            "plan_only",
            True,
            "task.moveit.execute=false; motion goals are planned without execution",
            status="PASS",
            data={"moveit_execute": False},
        ))
    if case["task_type"] != "conveyor_sorting":
        return events
    conveyor = case.get("task", {}).get("conveyor", {})
    if _is_plan_only_case(case):
        events.append(_task_skipped(
            "start_conveyor",
            "task.moveit.execute=false; conveyor command was not published",
        ))
        return events
    topic = conveyor.get("command_topic")
    if not topic:
        events.append(_task_event("start_conveyor", False, "task.conveyor.command_topic is missing"))
        return events
    events.append(_publish_float64(node, topic, float(conveyor.get("speed_mps", 0.0)), timeout, "start_conveyor"))
    return events


def _task_before_phase(node, context, case, index, region_name, timeout):
    if case["task_type"] == "pick_place" and index == 0:
        if _is_plan_only_case(case):
            return [_task_skipped(
                "gripper_open",
                "task.moveit.execute=false; gripper command was not sent",
            )]
        return [_send_gripper(node, context, case, "open", timeout)]
    return []


def _task_after_phase(node, context, case, index, region_name, timeout, object_interaction=None):
    task_type = case["task_type"]
    last_index = len(case.get("task_regions", [])) - 1
    events = []
    if task_type == "pick_place" and _is_pick_place_pick_phase(case, index, region_name):
        if _is_plan_only_case(case):
            events.append(_task_skipped(
                "gripper_close",
                "task.moveit.execute=false; gripper command was not sent",
            ))
        else:
            events.append(_send_gripper(node, context, case, "close", timeout))
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "attach",
            name="attach_object",
        ))
    if task_type == "pick_place" and _is_pick_place_place_phase(case, index, region_name):
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "detach",
            name="detach_object",
        ))
        if _is_plan_only_case(case):
            events.append(_task_skipped(
                "gripper_open",
                "task.moveit.execute=false; gripper command was not sent",
            ))
        else:
            events.append(_send_gripper(node, context, case, "open", timeout))
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "verify_pose",
            region_name=region_name,
            name="verify_object_pose",
        ))
    if task_type == "fixture_to_pallet" and index == 0:
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "attach",
            name="attach_workpiece",
        ))
    if task_type == "fixture_to_pallet" and index == last_index:
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "detach",
            name="detach_workpiece",
        ))
        events.append(_interaction_event(
            case,
            timeout,
            object_interaction,
            "verify_pose",
            region_name=region_name,
            name="verify_gazebo_pose",
        ))
    if task_type == "sensor_calibration":
        events.append(_task_action_not_implemented(
            case,
            "capture_sensor_sample",
            f"sensor sample capture for region '{region_name}' is not implemented",
        ))
    if task_type == "conveyor_sorting" and index == last_index:
        events.append(_task_action_not_implemented(
            case,
            "verify_sorted_bin",
            f"sorted-bin pose verification for target region '{region_name}' is not implemented",
        ))
    return events


def _interaction_event(
    case,
    timeout,
    interaction,
    operation,
    *,
    name,
    region_name="",
):
    owns_interaction = interaction is None
    active = interaction or GazeboObjectInteraction(
        case,
        ProductionGazeboObjectAdapter(),
        timeout,
    )
    try:
        if owns_interaction:
            active.__enter__()
        if operation == "attach":
            event = active.attach(name=name)
        elif operation == "detach":
            event = active.detach(name=name)
        else:
            event = active.verify_pose(region_name, name=name)
        return event.to_mapping()
    finally:
        if owns_interaction:
            active.close()


def _send_gripper(node, context, case, state, timeout):
    task = case.get("task", {})
    task_gripper = task.get("gripper", {})
    profile_gripper = context["profile"].get("end_effector", {}).get("gripper", {})
    controller = task_gripper.get("controller") or profile_gripper.get("controller")
    if not controller:
        return _task_event(f"gripper_{state}", False, "gripper controller is not configured")
    key = "open_positions" if state == "open" else "closed_positions"
    positions = task_gripper.get(key) or profile_gripper.get(key) or []
    if not positions:
        return _task_event(f"gripper_{state}", False, f"gripper {key} is not configured")
    try:
        _send_joint_positions(node, context, controller, [float(value) for value in positions], timeout)
    except Exception as exc:
        return _task_event(f"gripper_{state}", False, str(exc))
    return _task_event(f"gripper_{state}", True, f"controller={controller}")


def _send_joint_positions(node, context, controller_name, positions, timeout, duration_sec=1.0):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    joints = _controller_parameters(context["profile"], controller_name).get("joints", [])
    if not joints:
        raise RuntimeError(f"controller '{controller_name}' does not define joints")
    if len(joints) != len(positions):
        raise RuntimeError(
            f"controller '{controller_name}' expects {len(joints)} positions, got {len(positions)}"
        )
    action_name = _absolute_name(context["robot_namespace"], f"{controller_name}/follow_joint_trajectory")
    action_client = ActionClient(node, FollowJointTrajectory, action_name)
    gripper_timeout = min(float(timeout), 10.0)
    try:
        if not action_client.wait_for_server(timeout_sec=gripper_timeout):
            raise RuntimeError(f"Action server not available: {action_name}")
        last_error = "gripper trajectory goal was not sent"
        for _ in range(3):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = [str(joint) for joint in joints]
            point = JointTrajectoryPoint()
            point.positions = positions
            duration_sec = max(0.1, float(duration_sec))
            duration_whole = int(duration_sec)
            duration_fraction = duration_sec - duration_whole
            point.time_from_start = Duration(
                sec=duration_whole,
                nanosec=int(duration_fraction * 1_000_000_000),
            )
            goal.trajectory.points.append(point)
            send_future = action_client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, send_future, timeout_sec=gripper_timeout)
            goal_handle = send_future.result()
            if goal_handle is None or not goal_handle.accepted:
                last_error = "gripper trajectory goal was rejected"
                time.sleep(0.3)
                continue
            result_future = goal_handle.get_result_async()
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=gripper_timeout)
            result = result_future.result()
            if result is None:
                last_error = "timed out waiting for gripper trajectory result"
                time.sleep(0.3)
                continue
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                return
            last_error = f"gripper trajectory failed with status {result.status}"
            time.sleep(0.3)
        raise RuntimeError(last_error)
    finally:
        action_client.destroy()


def _send_joint_positions_open_loop(
    node,
    context,
    controller_name,
    positions,
    timeout,
    duration_sec=3.0,
    sample_fn=None,
):
    import rclpy
    from action_msgs.msg import GoalStatus
    from builtin_interfaces.msg import Duration
    from control_msgs.action import FollowJointTrajectory
    from rclpy.action import ActionClient
    from trajectory_msgs.msg import JointTrajectoryPoint

    joints = _controller_parameters(context["profile"], controller_name).get("joints", [])
    if not joints:
        raise RuntimeError(f"controller '{controller_name}' does not define joints")
    if len(joints) != len(positions):
        raise RuntimeError(
            f"controller '{controller_name}' expects {len(joints)} positions, got {len(positions)}"
        )
    action_name = _absolute_name(context["robot_namespace"], f"{controller_name}/follow_joint_trajectory")
    action_client = ActionClient(node, FollowJointTrajectory, action_name)
    command_timeout = min(float(timeout), 10.0)
    duration_sec = max(0.1, float(duration_sec))
    try:
        if not action_client.wait_for_server(timeout_sec=command_timeout):
            raise RuntimeError(f"Action server not available: {action_name}")

        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = [str(joint) for joint in joints]
        point = JointTrajectoryPoint()
        point.positions = [float(position) for position in positions]
        duration_whole = int(duration_sec)
        duration_fraction = duration_sec - duration_whole
        point.time_from_start = Duration(
            sec=duration_whole,
            nanosec=int(duration_fraction * 1_000_000_000),
        )
        goal.trajectory.points.append(point)

        send_future = action_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_future, timeout_sec=command_timeout)
        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{controller_name} trajectory goal was rejected")

        result_future = goal_handle.get_result_async()
        result_observed = False
        result_status = None
        deadline = time.monotonic() + duration_sec + min(2.0, command_timeout)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if sample_fn is not None:
                sample_fn()
            if result_future.done():
                result_observed = True
                result = result_future.result()
                if result is None:
                    break
                result_status = int(result.status)
                if result.status != GoalStatus.STATUS_SUCCEEDED:
                    raise RuntimeError(f"{controller_name} trajectory failed with status {result.status}")
                break
        return {
            "result_observed": result_observed,
            "result_status": result_status,
        }
    finally:
        action_client.destroy()


def _publish_float64(node, topic, value, timeout, name):
    import rclpy
    from std_msgs.msg import Float64

    try:
        publisher = node.create_publisher(Float64, topic, 10)
        msg = Float64()
        msg.data = float(value)
        deadline = time.monotonic() + min(float(timeout), 1.0)
        while time.monotonic() < deadline:
            publisher.publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_publisher(publisher)
        return _task_event(name, True, f"{topic}={value}")
    except Exception as exc:
        return _task_event(name, False, str(exc))


def _is_pick_place_pick_phase(case, index, region_name):
    pick_region = str(case.get("task", {}).get("pick_region", ""))
    if pick_region:
        return str(region_name) == pick_region
    return int(index) == 0


def _is_pick_place_place_phase(case, index, region_name):
    place_region = str(case.get("task", {}).get("place_region", ""))
    if place_region:
        return str(region_name) == place_region
    return int(index) == len(case.get("task_regions", [])) - 1


def _gazebo_attach_object(case, timeout, name="attach_object", state_monitor=None):
    return _gazebo_detachable_joint_command(case, "attach", timeout, name, state_monitor=state_monitor)


def _gazebo_detach_object(case, timeout, name="detach_object", state_monitor=None):
    return _gazebo_detachable_joint_command(case, "detach", timeout, name, state_monitor=state_monitor)


def _detachable_joint_state_monitor_for_case(case):
    if _is_plan_only_case(case):
        return None
    obj = _task_object(case)
    detachable_config = obj.get("detachable_joint", {})
    if not isinstance(detachable_config, dict):
        detachable_config = {}
    if not bool(detachable_config.get("require_state", False)):
        return None
    state_topic = detachable_joint_topics(case).get("state")
    if not state_topic:
        return None
    return _DetachableJointStateMonitor.create(state_topic)


def _prepare_detachable_joint_initial_state(case, timeout):
    if _is_plan_only_case(case):
        return _task_skipped(
            "detachable_joint_prepare_detached",
            "task.moveit.execute=false; DetachableJoint initial detach was not sent",
        )
    obj = _task_object(case)
    detachable_config = obj.get("detachable_joint", {})
    if not isinstance(detachable_config, dict):
        detachable_config = {}
    if not bool(detachable_config.get("require_state", False)):
        return _task_skipped(
            "detachable_joint_prepare_detached",
            "detachable_joint.require_state=false; initial detach not required",
        )
    monitor = _detachable_joint_state_monitor_for_case(case)
    event = None
    try:
        for attempt in range(3):
            event = _gazebo_detach_object(
                case,
                timeout,
                "detachable_joint_prepare_detached",
                state_monitor=monitor,
            )
            if _task_event_status(event) != "FAIL":
                return event
            if not _detachable_joint_state_was_not_received(event):
                return event
            if attempt < 2:
                time.sleep(0.5)
    finally:
        if monitor is not None:
            monitor.close()
    if (
        event is not None
        and _task_event_status(event) == "FAIL"
        and _detachable_joint_state_was_not_received(event)
    ):
        data = dict(event.get("data", {}))
        data["assumed_already_detached"] = True
        return _task_event(
            "detachable_joint_prepare_detached",
            True,
            "DetachableJoint initial detach command published; no transition observed, assuming already detached",
            data=data,
        )
    return event


def _detachable_joint_state_was_not_received(event):
    return "state was not received" in str((event or {}).get("detail", ""))


class _DetachableJointStateMonitor:
    def __init__(
        self,
        state_topic,
        condition,
        states,
        ready,
        *,
        transport,
        node=None,
        process=None,
        thread=None,
    ):
        self.state_topic = state_topic
        self._condition = condition
        self._states = states
        self.ready = ready
        self.transport = transport
        self._node = node
        self._process = process
        self._thread = thread

    @classmethod
    def create(cls, state_topic):
        monitor = cls._create_cli(state_topic)
        if monitor is not None:
            return monitor
        return cls._create_python_transport(state_topic)

    @classmethod
    def _create_cli(cls, state_topic):
        if shutil.which("gz") is None:
            return None
        condition = threading.Condition()
        states = []
        baseline_subscribers = _gz_topic_subscriber_count(state_topic, timeout=0.5)
        try:
            process = subprocess.Popen(
                ["gz", "topic", "-e", "--json-output", "-t", state_topic],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
                bufsize=1,
            )
        except Exception:
            return None

        def _read_states():
            stream = process.stdout
            if stream is None:
                return
            for line in stream:
                state = _detachable_joint_state_from_text(line)
                if state is None:
                    continue
                with condition:
                    states.append(state)
                    condition.notify_all()

        thread = threading.Thread(target=_read_states, name="detachable_joint_state_monitor", daemon=True)
        thread.start()
        ready = _wait_for_gz_topic_subscriber_count(
            state_topic,
            baseline_subscribers + 1,
            timeout=5.0,
        )
        return cls(
            state_topic,
            condition,
            states,
            ready,
            transport="cli-monitor",
            process=process,
            thread=thread,
        )

    @classmethod
    def _create_python_transport(cls, state_topic):
        try:
            os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
            import gz.transport13 as gz_transport
            from gz.msgs10.stringmsg_pb2 import StringMsg
        except Exception:
            return None

        condition = threading.Condition()
        states = []
        baseline_subscribers = _gz_topic_subscriber_count(state_topic, timeout=0.5)

        def _on_state(message):
            state = _detachable_joint_state_from_payload({"data": getattr(message, "data", "")})
            if state is None:
                return
            with condition:
                states.append(state)
                condition.notify_all()

        try:
            node = gz_transport.Node()
            if not node.subscribe(StringMsg, state_topic, _on_state):
                return None
        except Exception:
            return None

        ready = _wait_for_gz_topic_subscriber_count(
            state_topic,
            baseline_subscribers + 1,
            timeout=5.0,
        )
        return cls(
            state_topic,
            condition,
            states,
            ready,
            transport="python-monitor",
            node=node,
        )

    def checkpoint(self):
        with self._condition:
            return len(self._states)

    def wait_for_transition(self, after_index, timeout):
        deadline = time.monotonic() + max(0.1, float(timeout))
        with self._condition:
            while len(self._states) <= int(after_index):
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                self._condition.wait(timeout=remaining)
            self.ready = True
            return self._states[int(after_index)]

    def close(self):
        process = self._process
        if process is None:
            return
        if process.poll() is None:
            process.terminate()
            try:
                process.communicate(timeout=1.0)
            except subprocess.TimeoutExpired:
                process.kill()
                process.communicate(timeout=1.0)
        if self._thread is not None:
            self._thread.join(timeout=1.0)


def _gazebo_detachable_joint_command(case, action, timeout, name, state_monitor=None):
    if _is_plan_only_case(case):
        return _task_skipped(
            name,
            f"task.moveit.execute=false; Gazebo detachable joint {action} was not sent",
        )
    obj = _task_object(case)
    model = str(obj.get("model", "")).strip()
    if not model:
        return _task_event(name, False, "task.object.model is required for Gazebo detachable joint")
    if shutil.which("gz") is None:
        return _task_event(name, False, "gz command is not available")

    topics = detachable_joint_topics(case)
    topic = topics[action]
    state_topic = topics["state"]
    detachable_config = obj.get("detachable_joint", {})
    if not isinstance(detachable_config, dict):
        detachable_config = {}
    require_state = bool(detachable_config.get("require_state", False))
    endpoint_timeout = 0.5 if require_state else min(float(timeout), 5.0)
    command_topic_available = _wait_for_gz_topic_subscriber_count(
        topic,
        1,
        timeout=endpoint_timeout,
    )
    if not require_state and not command_topic_available:
        return _task_event(
            name,
            False,
            f"Gazebo detachable joint topic is not available: {topic}",
            data={"topic": topic, "model": model, "action": action},
        )
    state_topic_available = (
        _wait_for_gz_topic_publisher_count(state_topic, 1, timeout=endpoint_timeout)
        if state_topic
        else False
    )
    if require_state and not state_topic:
        return _task_event(
            name,
            False,
            f"Gazebo detachable joint state topic is not available: {state_topic}",
            data={"topic": topic, "state_topic": state_topic, "model": model, "action": action},
        )
    try:
        if state_monitor is not None and require_state:
            checkpoint = state_monitor.checkpoint()
            result = publish_empty(topic, timeout)
            transition = {
                "publish": result,
                "state": state_monitor.wait_for_transition(
                    checkpoint,
                    timeout=max(1.0, min(float(timeout), 20.0)),
                ) if result["ok"] else None,
                "output": "",
                "listener_ready": bool(getattr(state_monitor, "ready", False)),
                "transport": getattr(state_monitor, "transport", "monitor"),
            }
        else:
            transition = (
                _publish_empty_and_wait_detachable_state(topic, state_topic, timeout)
                if require_state and state_topic
                else {"publish": publish_empty(topic, timeout), "state": None, "output": ""}
            )
        result = transition["publish"]
    except Exception as exc:
        return _task_event(
            name,
            False,
            f"failed to publish Gazebo detachable joint {action}: {exc}",
            data={"topic": topic, "model": model, "action": action},
        )
    if not result["ok"]:
        return _task_event(
            name,
            False,
            f"Gazebo detachable joint {action} publish failed: {result['output']}",
            data={"topic": topic, "model": model, "action": action, "returncode": result["returncode"]},
        )

    state = transition.get("state")
    expected = "attached" if action == "attach" else "detached"
    if require_state and state is None:
        return _task_event(
            name,
            False,
            f"Gazebo detachable joint {action} state was not received on {state_topic}",
            data={
                "topic": topic,
                "state_topic": state_topic,
                "model": model,
                "action": action,
                "command_topic_available": command_topic_available,
                "state_topic_available": state_topic_available,
                "state_listener_ready": transition.get("listener_ready"),
                "state_transport": transition.get("transport"),
            },
        )
    if state is not None and state != expected:
        return _task_event(
            name,
            False,
            f"Gazebo detachable joint state mismatch after {action}: expected {expected}, got {state}",
            data={
                "topic": topic,
                "state_topic": state_topic,
                "model": model,
                "action": action,
                "state": state,
                "command_topic_available": command_topic_available,
                "state_topic_available": state_topic_available,
                "state_listener_ready": transition.get("listener_ready"),
                "state_transport": transition.get("transport"),
            },
        )

    detail = f"Gazebo detachable joint {action} command published for model={model}"
    if state is None:
        detail += "; state sample unavailable"
    else:
        detail += f"; state={state}"
    return _task_event(
        name,
        True,
        detail,
        data={
            "topic": topic,
            "state_topic": state_topic,
            "model": model,
            "action": action,
            "state": state,
            "command_topic_available": command_topic_available,
            "state_topic_available": state_topic_available,
            "state_listener_ready": transition.get("listener_ready"),
            "state_transport": transition.get("transport"),
        },
    )


def _publish_empty_and_wait_detachable_state(topic, state_topic, timeout):
    transition = _publish_empty_and_wait_detachable_state_with_python_transport(
        topic,
        state_topic,
        timeout,
    )
    if transition is not None:
        return transition
    return _publish_empty_and_wait_detachable_state_with_cli(topic, state_topic, timeout)


def _publish_empty_and_wait_detachable_state_with_python_transport(topic, state_topic, timeout):
    wait_timeout = max(1.0, min(float(timeout), 20.0))
    try:
        os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
        import gz.transport13 as gz_transport
        from gz.msgs10.stringmsg_pb2 import StringMsg
    except Exception:
        return None

    observed = []
    observed_event = threading.Event()
    baseline_subscribers = _gz_topic_subscriber_count(state_topic, timeout=0.5)

    def _on_state(message):
        state = _detachable_joint_state_from_payload({"data": getattr(message, "data", "")})
        if state is not None:
            observed.append(state)
            observed_event.set()

    try:
        node = gz_transport.Node()
        if not node.subscribe(StringMsg, state_topic, _on_state):
            return None
    except Exception:
        return None

    listener_ready = _wait_for_gz_topic_subscriber_count(
        state_topic,
        baseline_subscribers + 1,
        timeout=min(wait_timeout, 5.0),
    )
    if listener_ready:
        time.sleep(0.1)
    else:
        time.sleep(0.25)
    publish_result = publish_empty(topic, timeout)
    if publish_result["ok"]:
        observed_event.wait(wait_timeout)
    return {
        "publish": publish_result,
        "state": observed[0] if observed else None,
        "output": "\n".join(observed),
        "listener_ready": listener_ready,
        "transport": "python",
    }


def _publish_empty_and_wait_detachable_state_with_cli(topic, state_topic, timeout):
    wait_timeout = max(1.0, min(float(timeout), 20.0))
    baseline_subscribers = _gz_topic_subscriber_count(state_topic, timeout=0.5)
    listener = subprocess.Popen(
        ["gz", "topic", "-e", "-n", "1", "--json-output", "-t", state_topic],
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    listener_ready = _wait_for_gz_topic_subscriber_count(
        state_topic,
        baseline_subscribers + 1,
        timeout=min(wait_timeout, 5.0),
    )
    if listener_ready:
        time.sleep(0.1)
    else:
        time.sleep(0.25)
    publish_result = publish_empty(topic, timeout)
    output = ""
    state = None
    if publish_result["ok"]:
        try:
            output, _ = listener.communicate(timeout=wait_timeout)
        except subprocess.TimeoutExpired:
            listener.terminate()
            try:
                output, _ = listener.communicate(timeout=0.5)
            except subprocess.TimeoutExpired:
                listener.kill()
                output, _ = listener.communicate(timeout=0.5)
        state = _detachable_joint_state_from_text(output)
    elif listener.poll() is None:
        listener.terminate()
        try:
            output, _ = listener.communicate(timeout=0.5)
        except subprocess.TimeoutExpired:
            listener.kill()
            output, _ = listener.communicate(timeout=0.5)
    return {
        "publish": publish_result,
        "state": state,
        "output": output,
        "listener_ready": listener_ready,
        "transport": "cli",
    }


def _wait_for_gz_topic_subscriber_count(topic, minimum_count, timeout):
    deadline = time.monotonic() + max(0.1, float(timeout))
    while time.monotonic() < deadline:
        if _gz_topic_subscriber_count(topic, timeout=0.5) >= int(minimum_count):
            return True
        time.sleep(0.1)
    return False


def _wait_for_gz_topic_publisher_count(topic, minimum_count, timeout):
    deadline = time.monotonic() + max(0.1, float(timeout))
    while time.monotonic() < deadline:
        if _gz_topic_publisher_count(topic, timeout=0.5) >= int(minimum_count):
            return True
        time.sleep(0.1)
    return False


def _gz_topic_subscriber_count(topic, timeout=1.0):
    return _gz_topic_endpoint_count(topic, "subscriber", timeout=timeout)


def _gz_topic_publisher_count(topic, timeout=1.0):
    return _gz_topic_endpoint_count(topic, "publisher", timeout=timeout)


def _gz_topic_endpoint_count(topic, endpoint, timeout=1.0):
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
    if endpoint == "publisher":
        return _gz_topic_publisher_count_from_info(result.stdout)
    return _gz_topic_subscriber_count_from_info(result.stdout)


def _gz_topic_subscriber_count_from_info(text):
    return _gz_topic_endpoint_count_from_info(
        text,
        header="Subscribers ",
        empty_prefix="No subscribers",
        other_header="Publishers ",
        other_empty_prefix="No publishers",
    )


def _gz_topic_publisher_count_from_info(text):
    return _gz_topic_endpoint_count_from_info(
        text,
        header="Publishers ",
        empty_prefix="No publishers",
        other_header="Subscribers ",
        other_empty_prefix="No subscribers",
    )


def _gz_topic_endpoint_count_from_info(
    text,
    *,
    header,
    empty_prefix,
    other_header,
    other_empty_prefix,
):
    lines = [line.rstrip() for line in str(text or "").splitlines()]
    count = 0
    in_section = False
    for line in lines:
        stripped = line.strip()
        if stripped.startswith(empty_prefix):
            return 0
        if stripped.startswith(header):
            in_section = True
            continue
        if not in_section:
            continue
        if not stripped:
            continue
        if stripped.startswith(other_header) or stripped.startswith(other_empty_prefix):
            break
        if "," in stripped:
            count += 1
    return count


def _detachable_joint_state_from_text(text):
    for line in str(text or "").splitlines():
        try:
            payload = json.loads(line)
        except json.JSONDecodeError:
            continue
        state = _detachable_joint_state_from_payload(payload)
        if state is not None:
            return state
    return None


def _detachable_joint_state_from_payload(payload):
    if not isinstance(payload, dict):
        return None
    data = payload.get("data")
    if isinstance(data, str):
        normalized = data.strip().lower()
        if normalized in ("attached", "detached"):
            return normalized
    return None


def _verify_gazebo_object_pose(case, region_name, timeout, name):
    if _is_plan_only_case(case):
        return _task_skipped(
            name,
            f"task.moveit.execute=false; Gazebo object pose check for region '{region_name}' was not run",
        )
    obj = _task_object(case)
    model = str(obj.get("model", "")).strip()
    if not model:
        return _task_event(name, False, "task.object.model is required for Gazebo pose verification")
    if shutil.which("gz") is None:
        return _task_event(name, False, "gz command is not available")

    target_region = _object_target_region(case, region_name)
    try:
        region = case["scene"].regions[target_region]
    except KeyError:
        return _task_event(
            name,
            False,
            f"object target region '{target_region}' is not defined in scene",
            data={"model": model, "region": target_region},
        )

    world_name = str(case["scene"].world["name"])
    pose, settled, settle_samples = _wait_for_settled_model_pose(
        world_name,
        model,
        min(float(timeout), 5.0),
    )
    if pose is None:
        return _task_event(
            name,
            False,
            f"Gazebo pose for model '{model}' was not available on world '{world_name}'",
            data={"model": model, "world": world_name, "region": target_region},
        )

    point = (
        pose["position"]["x"],
        pose["position"]["y"],
        pose["position"]["z"],
    )
    tolerance = float(obj.get("pose_tolerance_m", case["pass_criteria"]["position_tolerance_m"]))
    center = _region_center(region)
    error = _distance(point, center)
    max_object_error = case["pass_criteria"].get("max_object_position_error_m")
    ok = settled and (
        error <= max_object_error + 1e-9
        if max_object_error is not None
        else _point_in_region(point, region, tolerance)
    )
    detail = (
        f"model={model} target_region={target_region} "
        f"position=({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}) "
        f"object_position_error={error:.3f}m "
        f"tolerance={tolerance:.3f}m settled={settled}"
    )
    return _task_event(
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


def _wait_for_settled_model_pose(
    world_name,
    model,
    timeout,
    *,
    stable_samples=3,
    max_delta_m=0.002,
    sample_period_sec=0.15,
):
    deadline = time.monotonic() + max(0.1, float(timeout))
    last_pose = None
    last_point = None
    stable_count = 0
    sample_count = 0
    while time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        pose = wait_for_model_pose(world_name, model, min(0.5, max(0.1, remaining)))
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
        time.sleep(min(sample_period_sec, max(0.0, deadline - time.monotonic())))
    return last_pose, False, sample_count


def _task_object(case):
    task = case.get("task", {})
    obj = task.get("object", {}) if isinstance(task, dict) else {}
    return obj if isinstance(obj, dict) else {}


def _object_target_region(case, fallback_region_name):
    obj = _task_object(case)
    for key in ("target_region", "place_region", "goal_region"):
        if obj.get(key):
            return str(obj[key])
    if case.get("task_type") == "pick_place" and "place_target" in case["scene"].regions:
        return "place_target"
    return str(fallback_region_name)


def _point_in_region(point, region, tolerance):
    return all(
        float(region.min_bounds[index]) - tolerance
        <= float(point[index])
        <= float(region.max_bounds[index]) + tolerance
        for index in range(3)
    )


def _region_center(region):
    return tuple(
        (float(region.min_bounds[index]) + float(region.max_bounds[index])) / 2.0
        for index in range(3)
    )


def _is_plan_only_case(case):
    return not bool(case.get("moveit", {}).get("execute", True))


def _task_skipped(name, detail):
    return _task_event(
        name,
        True,
        detail,
        status="SKIPPED",
        data={"skipped": True, "reason": str(detail)},
    )


def _task_action_not_implemented(case, name, detail):
    if _is_plan_only_case(case):
        return _task_skipped(
            name,
            f"task.moveit.execute=false; skipped because {detail}",
        )
    return _task_event(name, False, detail, status="FAIL")


def _task_event(name, ok, detail, status=None, data=None):
    status = str(status or ("PASS" if ok else "FAIL")).upper()
    timestamp = time.time()
    event = {
        "name": str(name),
        "ok": bool(ok),
        "status": status,
        "detail": str(detail),
        "message": str(detail),
        "time": timestamp,
        "timestamp": _timestamp_from_epoch(timestamp),
    }
    if data:
        event["data"] = dict(data)
    if status == "SKIPPED":
        event["skipped"] = True
    if not ok:
        event["error"] = str(detail)
    return event


def _task_event_status(event):
    status = event.get("status")
    if status:
        return str(status).upper()
    return "PASS" if event.get("ok", True) else "FAIL"


def _task_event_summary(events):
    summary = {"PASS": 0, "FAIL": 0, "SKIPPED": 0}
    for event in events:
        status = _task_event_status(event)
        summary[status] = summary.get(status, 0) + 1
    return summary


def _timestamp_from_epoch(timestamp):
    return (
        datetime.fromtimestamp(float(timestamp), timezone.utc)
        .isoformat(timespec="milliseconds")
        .replace("+00:00", "Z")
    )


def _spin_until_future(node, future, timeout, sample_fn):
    import rclpy

    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        sample_fn()
        if future.done():
            return future.result()
    raise RuntimeError("Timed out waiting for asynchronous validation operation")


def _settled_controller_error(node, controller_state, settle_sec=1.0):
    import rclpy

    controller_state["settled_errors"] = []
    deadline = time.monotonic() + settle_sec
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    settled_errors = controller_state["settled_errors"]
    controller_state["settled_errors"] = None
    if settled_errors:
        return max(settled_errors)
    return controller_state["latest_error"]


def _lookup_tf_point(tf_buffer, frame_id, target_link):
    import rclpy

    try:
        transform = tf_buffer.lookup_transform(
            frame_id,
            target_link,
            rclpy.time.Time(),
        )
    except Exception:
        return None
    translation = transform.transform.translation
    return (float(translation.x), float(translation.y), float(translation.z))


def _pose_message(pose):
    from geometry_msgs.msg import Pose

    msg = Pose()
    msg.position.x = float(pose[0])
    msg.position.y = float(pose[1])
    msg.position.z = float(pose[2])
    msg.orientation = _orientation_message(pose[3:])
    return msg


def _orientation_message(rpy):
    from geometry_msgs.msg import Quaternion

    q = quaternion_from_rpy(*rpy)
    msg = Quaternion()
    msg.x = q[0]
    msg.y = q[1]
    msg.z = q[2]
    msg.w = q[3]
    return msg


def _distance(first, second):
    return math.sqrt(
        sum((float(first[index]) - float(second[index])) ** 2 for index in range(3))
    )


def _write_metrics(path, metrics):
    if not path:
        return
    with open(path, "w", encoding="utf-8") as handle:
        json.dump(metrics, handle, indent=2, sort_keys=True)
        handle.write("\n")


def _add_common_args(parser):
    parser.add_argument("--profile", default="panda")
    parser.add_argument("--profile-file", default="")
    parser.add_argument("--mode", default="full", choices=("full", "light", "mock"))
    parser.add_argument("--sensor-overrides", default="")


def build_parser():
    parser = argparse.ArgumentParser(description="robot_sim smoke test helper")
    subparsers = parser.add_subparsers(dest="command", required=True)

    shell_env = subparsers.add_parser("shell-env")
    _add_common_args(shell_env)
    shell_env.add_argument("--with-moveit", action="store_true")
    shell_env.set_defaults(func=command_shell_env)

    profile_json = subparsers.add_parser("profile-json")
    _add_common_args(profile_json)
    profile_json.add_argument("--with-moveit", action="store_true")
    profile_json.set_defaults(func=command_profile_json)

    render_urdf = subparsers.add_parser("render-urdf")
    _add_common_args(render_urdf)
    render_urdf.add_argument("--output", required=True)
    render_urdf.set_defaults(func=command_render_urdf)

    wait_joint_state = subparsers.add_parser("wait-joint-state")
    _add_common_args(wait_joint_state)
    wait_joint_state.add_argument("--timeout", type=float, default=60.0)
    wait_joint_state.set_defaults(func=command_wait_joint_state)

    wait_controllers = subparsers.add_parser("wait-controllers")
    _add_common_args(wait_controllers)
    wait_controllers.add_argument("--timeout", type=float, default=60.0)
    wait_controllers.set_defaults(func=command_wait_controllers)

    send_trajectory = subparsers.add_parser("send-trajectory")
    _add_common_args(send_trajectory)
    send_trajectory.add_argument("--timeout", type=float, default=60.0)
    send_trajectory.add_argument("--duration", type=float, default=1.0)
    send_trajectory.set_defaults(func=command_send_trajectory)

    check_sensors = subparsers.add_parser("check-sensors")
    _add_common_args(check_sensors)
    check_sensors.add_argument("--topic-timeout", type=float, default=None)
    check_sensors.add_argument("--min-hz", type=float, default=None)
    check_sensors.add_argument("--min-samples", type=int, default=None)
    check_sensors.set_defaults(func=command_check_sensors)

    check_tf = subparsers.add_parser("check-tf")
    _add_common_args(check_tf)
    check_tf.add_argument("--urdf", required=True)
    check_tf.add_argument("--wait-time", type=float, default=5.0)
    check_tf.set_defaults(func=command_check_tf)

    moveit = subparsers.add_parser("moveit")
    _add_common_args(moveit)
    moveit.add_argument("--timeout", type=float, default=90.0)
    moveit.add_argument("--tolerance", type=float, default=0.02)
    moveit.set_defaults(func=command_moveit)

    validation_case_env = subparsers.add_parser("validation-case-env")
    validation_case_env.add_argument("--validation-case", required=True)
    validation_case_env.set_defaults(func=command_validation_case_env)

    validation_case_json = subparsers.add_parser("validation-case-json")
    validation_case_json.add_argument("--validation-case", required=True)
    validation_case_json.set_defaults(func=command_validation_case_json)

    prepare_detachable = subparsers.add_parser("prepare-detachable-joint")
    prepare_detachable.add_argument("--validation-case", required=True)
    prepare_detachable.add_argument("--timeout", type=float, default=120.0)
    prepare_detachable.set_defaults(func=command_prepare_detachable_joint)

    validate_case = subparsers.add_parser("validate-case")
    _add_common_args(validate_case)
    validate_case.add_argument("--validation-case", required=True)
    validate_case.add_argument("--metrics-output", required=True)
    validate_case.add_argument("--timeout", type=float, default=120.0)
    validate_case.set_defaults(func=command_validate_case)

    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return FAILURE


if __name__ == "__main__":
    sys.exit(main())

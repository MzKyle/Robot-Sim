from pathlib import Path
import sys
from types import SimpleNamespace

import pytest


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SRC_ROOT = PACKAGE_ROOT.parents[0]
sys.path.insert(0, str(PACKAGE_ROOT))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_scenarios"))
sys.path.insert(0, str(SRC_ROOT / "robot_sim_config"))

from robot_sim_bringup.robot_domain.gazebo_actions import detachable_joint_topics
from robot_sim_bringup.robot_domain.gazebo_object_interaction import (
    GazeboObjectInteraction,
    InMemoryGazeboObjectAdapter,
)
from robot_sim_bringup.robot_domain.models import Outcome


def _case(*, execute=True, require_state=True, max_error=0.05):
    target = SimpleNamespace(
        min_bounds=(1.15, 0.20, 0.45),
        max_bounds=(1.15, 0.20, 0.45),
    )
    return {
        "name": "panda_pick_place",
        "task_type": "pick_place",
        "moveit": {"execute": execute},
        "pass_criteria": {
            "position_tolerance_m": 0.05,
            "max_object_position_error_m": max_error,
        },
        "task": {
            "object": {
                "model": "pick_red_cube",
                "target_region": "place_target",
                "detachable_joint": {"require_state": require_state},
            }
        },
        "scene": SimpleNamespace(
            world={"name": "tabletop_pick_place"},
            regions={
                "place_target": target,
                "fallback": SimpleNamespace(
                    min_bounds=(9.0, 9.0, 9.0),
                    max_bounds=(9.0, 9.0, 9.0),
                ),
            },
        ),
    }


def _pose(x=1.15, y=0.20, z=0.45):
    return {
        "position": {"x": x, "y": y, "z": z},
        "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    }


def test_attach_and_detach_observe_listener_before_commands():
    case = _case()
    topics = detachable_joint_topics(case)
    adapter = InMemoryGazeboObjectAdapter(
        state_sequences={
            topics["attach"]: ["attached"],
            topics["detach"]: ["detached"],
        }
    )

    with GazeboObjectInteraction(case, adapter, 1.0, sleep=lambda _: None) as interaction:
        attached = interaction.attach()
        detached = interaction.detach()

    assert attached.status == Outcome.PASS
    assert detached.status == Outcome.PASS
    assert attached.data["state"] == "attached"
    assert detached.data["state"] == "detached"
    listen_index = adapter.trace.index(("listen", topics["state"]))
    attach_index = adapter.trace.index(("publish", topics["attach"]))
    detach_index = adapter.trace.index(("publish", topics["detach"]))
    assert listen_index < attach_index < detach_index
    assert adapter.trace[-1] == ("close_listener", topics["state"])


@pytest.mark.parametrize(
    ("state", "message"),
    [
        (None, "state was not received"),
        ("detached", "state mismatch"),
    ],
)
def test_required_state_missing_or_mismatched_is_observable(state, message):
    case = _case()
    topics = detachable_joint_topics(case)
    adapter = InMemoryGazeboObjectAdapter(
        state_sequences={topics["attach"]: [state]}
    )

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        event = interaction.attach()

    assert event.status == Outcome.FAIL
    assert message in event.detail


def test_initial_detach_retries_three_times_then_assumes_already_detached():
    case = _case()
    topics = detachable_joint_topics(case)
    adapter = InMemoryGazeboObjectAdapter(
        state_sequences={topics["detach"]: [None, None, None]}
    )

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        event = interaction.prepare_initial_state()

    assert event.status == Outcome.PASS
    assert event.data["assumed_already_detached"] is True
    assert adapter.trace.count(("publish", topics["detach"])) == 3


def test_initial_detach_returns_third_observed_transition():
    case = _case()
    topics = detachable_joint_topics(case)
    adapter = InMemoryGazeboObjectAdapter(
        state_sequences={topics["detach"]: [None, None, "detached"]}
    )

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        event = interaction.prepare_initial_state()

    assert event.status == Outcome.PASS
    assert event.data["state"] == "detached"
    assert adapter.trace.count(("publish", topics["detach"])) == 3


def test_plan_only_skips_all_object_side_effects():
    case = _case(execute=False)
    adapter = InMemoryGazeboObjectAdapter()

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        events = [
            interaction.prepare_initial_state(),
            interaction.attach(),
            interaction.detach(),
            interaction.verify_pose("fallback"),
        ]

    assert [event.status for event in events] == [Outcome.SKIPPED] * 4
    assert not [item for item in adapter.trace if item[0] in ("listen", "publish", "sample_pose")]


def test_non_required_state_still_requires_command_endpoint():
    case = _case(require_state=False)
    topics = detachable_joint_topics(case)
    adapter = InMemoryGazeboObjectAdapter(subscribers={topics["attach"]: 0})

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        event = interaction.attach()

    assert event.status == Outcome.FAIL
    assert topics["attach"] in event.detail


@pytest.mark.parametrize(
    ("x", "expected"),
    [
        (1.20, Outcome.PASS),
        (1.201, Outcome.FAIL),
    ],
)
def test_pose_verification_uses_target_region_and_error_threshold(x, expected):
    case = _case(max_error=0.05)
    adapter = InMemoryGazeboObjectAdapter(pose_sequence=[_pose(x)] * 4)

    with GazeboObjectInteraction(case, adapter, 1.0, sleep=lambda _: None) as interaction:
        event = interaction.verify_pose("fallback")

    assert event.status == expected
    assert event.data["region"] == "place_target"
    assert event.data["settled"] is True
    assert event.data["settle_samples"] == 4
    assert event.data["object_position_error_m"] == pytest.approx(abs(x - 1.15))


def test_pose_verification_fails_if_pose_never_stabilizes():
    case = _case()
    adapter = InMemoryGazeboObjectAdapter(
        pose_sequence=[_pose(1.15 + index * 0.01) for index in range(12)]
    )

    with GazeboObjectInteraction(case, adapter, 0.01, sleep=lambda _: None) as interaction:
        event = interaction.verify_pose("place_target")

    assert event.status == Outcome.FAIL
    assert event.data["settled"] is False

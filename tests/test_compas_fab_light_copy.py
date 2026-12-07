"""The mirror's planner keeps a light copy of each state it is set to (`with_light_copy`), not compas_fab's deep one.

The verdicts must be those of compas_fab's own copy, and nothing changed on a state after it was set may reach the
state the client keeps, nor the other way round. The scenes are those of `test_compas_fab_tool_pairs`: Cindy with
AT3L and AT3R, a small box held by her left flange, Alice's Grip beside it.
"""

from __future__ import annotations

from contextlib import contextmanager
from typing import Iterator

import numpy as np
import pytest
from compas.geometry import Frame
from compas_fab.backends import CollisionCheckError
from compas_fab.robots import RobotCellState
from test_compas_fab_tool_pairs import ALICE, CINDY, GRIP_BESIDE, _held_at, _scene, mirrors, models  # noqa: F401

from scaffolding_assembly_core.mirrors.compas_fab import CompasFabMirror, light_copy, with_light_copy
from scaffolding_assembly_core.scene import Scene

NAMES = ("left_joint1", "left_joint2")


def _holding(models) -> Scene:  # noqa: F811
    """Cindy holds bars/B1 on her left flange, where Alice's Grip stands."""
    return _scene(models, GRIP_BESIDE, bodies=(_held_at(models, "bars/B1", GRIP_BESIDE),))


@pytest.fixture
def mirror(models, mirrors) -> CompasFabMirror:  # noqa: F811
    """Cindy's mirror, synced to `_holding`."""
    made = mirrors[CINDY]
    made.sync(_holding(models))
    return made


@contextmanager
def compas_fabs_own_copy(mirror: CompasFabMirror) -> Iterator[None]:
    """Inside, the planner copies each state in full, as compas_fab does: the mirror's own way is taken off."""
    del mirror.planner.set_robot_cell_state
    try:
        yield
    finally:
        with_light_copy(mirror.planner)


def test_the_light_copy_equals_compas_fabs_and_shares_only_frames(mirror):
    """Equal to compas_fab's copy; every state, list and configuration is a new object, every Frame the same one."""
    state = mirror.state
    light = light_copy(state)
    assert type(light) is RobotCellState and light == state.copy()
    assert light.robot_configuration is not state.robot_configuration
    assert light.robot_base_frame is state.robot_base_frame
    assert light.tool_states is not state.tool_states and light.rigid_body_states is not state.rigid_body_states
    for ours, theirs in ((light.tool_states, state.tool_states), (light.rigid_body_states, state.rigid_body_states)):
        assert list(ours) == list(theirs)
        for name, part in theirs.items():
            assert ours[name] is not part
            for key, value in part.__data__.items():
                same = getattr(ours[name], key) is value
                # ? Frames are shared; a list or a configuration is new; names, flags and None are the same anyway.
                assert same == (isinstance(value, Frame) or value is None or isinstance(value, (str, bool))), key
    assert state.tool_states[ALICE].configuration is not None, "another robot's joints: a configuration to copy"


def test_the_pairs_are_those_of_compas_fabs_own_copy(mirror):
    """200 postures of the left arm, free and colliding: the same pairs as with compas_fab's deep copy of each."""
    samples = np.random.default_rng(0).uniform((-1.0, -3.0), (1.0, 3.0), size=(200, 2))
    postures = [{name: float(value) for name, value in zip(NAMES, values)} for values in samples]
    light = [mirror.collisions(joints, full_report=True) for joints in postures]
    with compas_fabs_own_copy(mirror):
        deep = [mirror.collisions(joints, full_report=True) for joints in postures]
    assert light == deep
    assert 5 < sum(pairs == [] for pairs in light) < 195
    assert any((ALICE, "bars/B1") in pairs for pairs in light), "the held body against the other robot"
    assert any("tools/cindy/AT3L" in pair for pairs in light for pair in pairs), "a mounted tool"


def test_no_check_copies_a_state_in_full(mirror, models, monkeypatch):  # noqa: F811
    """`collisions`, `sync` and the lent planner's check and set never call compas_fab's copy."""
    state = mirror.state

    def refuse(*args, **kwargs):
        raise AssertionError("a state was copied in full")

    monkeypatch.setattr(RobotCellState, "copy", refuse)
    mirror.collisions({"left_joint1": 0.5}, full_report=True)
    with mirror.lend() as planner:
        planner.set_robot_cell_state(state)
        try:
            planner.check_collision(mirror.state_at({"left_joint1": 0.0}))
        except CollisionCheckError:
            pass
    mirror.sync(_holding(models))


def test_checks_leave_the_synced_state_as_it_was(mirror):
    """After free and colliding checks, also on the lent planner, the synced state equals its copy from before."""
    before = mirror.state.copy()
    joints = dict(mirror.state.robot_configuration.items())
    assert mirror.collisions(full_report=True) != []
    assert mirror.collisions({"left_joint1": 1.0}) == []
    with mirror.lend() as planner:
        with pytest.raises(CollisionCheckError):
            planner.check_collision(mirror.state_at({"left_joint1": 0.0}))
    assert mirror.state == before
    assert dict(mirror.state.robot_configuration.items()) == joints
    kept = mirror.client.robot_cell_state
    assert kept is not mirror.state and type(kept) is RobotCellState
    held = "bars/B1"
    assert kept.rigid_body_states[held] is not mirror.state.rigid_body_states[held]
    assert kept.rigid_body_states[held].attachment_frame is mirror.state.rigid_body_states[held].attachment_frame, \
        "only the frames are shared: nothing copied them on the way"
    assert kept.robot_configuration["left_joint1"] == 0.0, "the client keeps the state checked last"


def test_a_change_after_setting_never_reaches_the_other_state(mirror):
    """A flag, a touch list or a joint changed on the state set, or on the one the client keeps, stays there."""
    state = mirror.state_at({"left_joint1": 1.0})
    mirror.planner.set_robot_cell_state(state)
    kept = mirror.client.robot_cell_state
    # * On the state that was set: the client's copy, which the checks read, keeps what it was given.
    state.tool_states["tools/cindy/AT3L"].is_hidden = True
    state.rigid_body_states["bars/B1"].touch_bodies.append(ALICE)
    state.robot_configuration["left_joint1"] = 0.0
    assert not kept.tool_states["tools/cindy/AT3L"].is_hidden
    assert ALICE not in kept.rigid_body_states["bars/B1"].touch_bodies
    assert kept.robot_configuration["left_joint1"] == 1.0
    # * On the kept state, as a borrower might: the state that was set, here sharing the synced one's parts, stays.
    kept.tool_states[ALICE].is_hidden = True
    kept.rigid_body_states["bars/B1"].attached_to_link = None
    kept.tool_states[ALICE].configuration["left_joint1"] = 2.0
    assert not mirror.state.tool_states[ALICE].is_hidden
    assert mirror.state.rigid_body_states["bars/B1"].attached_to_link == "left_tool0"
    assert mirror.state.tool_states[ALICE].configuration["left_joint1"] == 0.0

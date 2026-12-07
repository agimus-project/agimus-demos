"""Order of the force / position weight hand-over of the deburring stage.

Engaging: the force weight is fully up before the position weight starts to
go down. Releasing: the force reference is zero before the position weight
goes back up, and the position weight is fully up before the force weight
starts to go down.
"""

import numpy as np
import pinocchio as pin
import pytest

from agimus_demo_07_tiago_pro_deburring_ported.planner.trajectory_generators.metal_deburring_trajectory import (
    TiagoMetalDeburringPathGenerator,
)

DT = 0.01


def make_generator(**overrides) -> TiagoMetalDeburringPathGenerator:
    model = pin.Model()
    model.addJoint(0, pin.JointModelRZ(), pin.SE3.Identity(), "j")
    params = dict(
        robot_model=model,
        ocp_dt=DT,
        force_gain_ramp_time=1.0,
        position_gain_ramp_time=0.5,
        contact_force=1.0,
        deburring_time=2.0,
        deburring_force=8.0,
        force_rate_up=2.5,
        force_rate_down=0.5,
        release_hold_time=1.0,
        release_backoff_time=1.5,
        settle_time=2.0,
        tool_frame_id="tool",
        measurement_frame_id="ft",
    )
    params.update(overrides)
    return TiagoMetalDeburringPathGenerator(**params)


@pytest.fixture
def profile():
    return make_generator().compute_profile()


def test_lengths_match_path(profile):
    force, force_gain, position_gain, backoff = profile
    gen = make_generator()
    path = gen.get_path(np.zeros(1), pin.SE3.Identity())
    assert (
        len(force) == len(force_gain) == len(position_gain) == len(backoff) == len(path)
    )


def test_bounds_and_endpoints(profile):
    force, force_gain, position_gain, _ = profile
    for scale in (force_gain, position_gain):
        assert np.all(scale >= 0.0) and np.all(scale <= 1.0)
    # Starts on position tracking only, ends on position tracking only.
    assert force_gain[0] == 0.0 and position_gain[0] == 1.0
    assert force_gain[-1] == 0.0 and position_gain[-1] == 1.0
    assert force[0] == 0.0 and force[-1] == 0.0
    # Pure force tracking at the deburring force.
    deburring = force == force.max()
    assert np.all(force_gain[deburring] == 1.0)
    assert np.all(position_gain[deburring] == 0.0)


def test_engage_force_weight_up_before_position_down(profile):
    _, force_gain, position_gain, _ = profile
    first_position_drop = np.argmax(position_gain < 1.0)
    # The force weight is fully up before the position weight starts to drop.
    assert np.all(force_gain[first_position_drop - 1 :][:1] == 1.0)
    assert np.all(position_gain[: np.argmax(force_gain == 1.0) + 1] == 1.0)
    # Position weight reaches zero before the force rises above contact_force.
    first_position_zero = np.argmax(position_gain == 0.0)
    force, _, _, _ = profile
    assert np.all(force[:first_position_zero] <= 1.0 + 1e-12)


def test_release_force_down_then_position_up_then_force_weight_down(profile):
    force, force_gain, position_gain, _ = profile
    last_force = len(force) - 1 - np.argmax(force[::-1] > 0.0)
    last_position_zero = len(position_gain) - 1 - np.argmax(position_gain[::-1] == 0.0)
    first_force_gain_drop = len(force_gain) - 1 - np.argmax(force_gain[::-1] == 1.0) + 1
    # 1. force reference released before the position weight goes back up.
    assert last_force < last_position_zero
    # 2. position weight fully back up before the force weight starts to drop.
    assert np.all(position_gain[first_force_gain_drop:] == 1.0)
    assert np.all(force_gain[last_position_zero:first_force_gain_drop] == 1.0)
    # 3. force reference stays zero during both weight ramps.
    assert np.all(force[last_position_zero:] == 0.0)


def test_position_released_only_under_full_force_weight(profile):
    """The tool is never left with neither tracking: wherever the position
    weight is reduced, the force weight is fully up."""
    _, force_gain, position_gain, _ = profile
    assert np.all(force_gain[position_gain < 1.0] == 1.0)


def test_zero_position_ramp_time_steps_at_full_force_weight():
    _, force_gain, position_gain, _ = make_generator(
        position_gain_ramp_time=0.0
    ).compute_profile()
    assert len(np.flatnonzero(np.diff(position_gain))) == 2  # one step down, one up
    assert np.all(force_gain[position_gain < 1.0] == 1.0)


def test_release_contact_off_at_the_anchor_then_slow_backoff(profile):
    """Releasing: the position reference is anchored at the measured pose
    (backoff 0) from the moment the position weight comes back until the
    contact model is off (force weight 0); only then the tool is moved back,
    smoothly, in free space."""
    force, force_gain, position_gain, backoff = profile
    anchored = ~np.isnan(backoff)
    first = np.argmax(anchored)
    assert np.all(anchored[first:])
    # Anchoring starts when the position weight starts coming back.
    # (first sample of the position up ramp, still 0, then rising).
    assert position_gain[first - 1] == 0.0 and position_gain[first] == 0.0
    assert position_gain[first + 1] > 0.0
    assert np.all(force[first:] == 0.0)
    moving = np.flatnonzero(backoff > 0.0)
    # No motion requested while the contact model can be on.
    assert np.all(force_gain[moving] == 0.0)
    assert np.all(backoff[first : moving[0]] == 0.0)
    assert np.all(force_gain[moving[0] - 1 :] == 0.0)
    # Smooth, monotonic, ends fully backed off.
    b = backoff[first:]
    assert np.all(np.diff(b) >= 0.0) and b[-1] == 1.0
    assert np.max(np.diff(b)) < 2.0 / (1.5 / DT)  # quintic peak slope 1.875
    # Starts and ends at rest.
    assert np.diff(b)[moving[0] - first] < 1e-4


def test_no_backoff_time_steps_after_contact_off():
    _, force_gain, _, backoff = make_generator(
        release_backoff_time=0.0
    ).compute_profile()
    step = np.flatnonzero(np.diff(np.nan_to_num(backoff, nan=-1.0)) > 0.5)[-1] + 1
    assert backoff[step] == 1.0 and np.all(force_gain[step:] == 0.0)
    assert backoff[step - 1] == 0.0  # contact model still possibly on: at the anchor

import numpy as np
import pytest

from grasp_detector_fast.debug import draw_debug
from grasp_detector_fast.sim_camera import SCENARIOS, make_frame
from grasp_detector_fast.tracking import GraspTracker, TrackingConfig
from grasp_detector_fast.vision import observe


def sample(name, elapsed=1.5):
    bgr, depth, _ = make_frame(name, elapsed, 120, 80)
    return observe(bgr, depth)


@pytest.mark.parametrize('scenario', SCENARIOS)
def test_full_scenario(scenario):
    tracker = GraspTracker()
    statuses = []
    for i in range(52):
        bgr, z, lifted = make_frame(scenario, i / 15, 120, 80)
        decision = tracker.update(observe(bgr, z), lifted)
        statuses.append(decision.status)
    assert set(statuses[:15]) == {'UNKNOWN'}
    if scenario in ('red', 'blue', 'mixed'):
        assert statuses[15:19] == ['UNKNOWN'] * 4
        assert statuses[19:] == ['GRASPED'] * (len(statuses) - 19)
    elif scenario == 'drop':
        assert statuses[25] == 'GRASPED' and statuses[-1] == 'DROPPED'
    elif scenario in ('miss', 'far_color'):
        assert statuses[-1] == 'NOT_GRASPED' and 'GRASPED' not in statuses
    else:
        assert set(statuses) == {'UNKNOWN'}


def test_drop_latch_and_next_pick():
    t = GraspTracker(TrackingConfig(2, 2))
    red, far = sample('red'), sample('miss')
    for _ in range(2):
        t.update(red, True)
    assert t.update(far, True).status == 'UNKNOWN'
    assert t.update(far, True).status == 'DROPPED'
    assert t.update(red, True).status == 'DROPPED'
    assert t.update(red, False).status == 'UNKNOWN'
    assert t.update(red, True).status == 'UNKNOWN'
    assert t.update(red, True).status == 'GRASPED'


def test_invalid_and_color_change_cannot_extend_confirmation():
    t = GraspTracker(TrackingConfig(2, 2))
    red, blue, invalid = sample('red'), sample('blue'), sample('invalid_depth')
    for obs in (blue, red, invalid, red):
        assert t.update(obs, True).status == 'UNKNOWN'
    assert t.update(red, True).status == 'GRASPED'
    assert t.update(invalid, True).status == 'UNKNOWN'
    assert t.update(blue, True).reason == 'object_changed'
    assert t.update(blue, True).status == 'UNKNOWN'


def test_debug_does_not_overwrite_sensor_pixels():
    bgr, z, _ = make_frame('mixed', 1.5)
    old = bgr.copy()
    obs = observe(bgr, z)
    decision = GraspTracker().update(obs, True)
    out = draw_debug(bgr, obs, decision)
    assert np.array_equal(old, bgr) and not np.array_equal(out, old)


def test_zero_frames_invalid():
    with pytest.raises(ValueError):
        TrackingConfig(confirm_frames=0)

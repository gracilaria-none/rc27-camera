"""Pick feedback, persistence and revisit decisions, without ROS or hardware."""
import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from robocon_map_v4.grasp import Grasp
from robocon_map_v4.memory import Memory
from robocon_map_v4.placement import Placement
from robocon_map_v4.session import Session

BASE = Path(__file__).resolve().parents[1] / 'config'
CFG = yaml.safe_load((BASE / 'system.yaml').read_text())
FIELD = yaml.safe_load((BASE / 'field.yaml').read_text())
TOWER = [24, 2.8, 2.8, 1.1, .95, 4, 2, 1]
PAIR = [20, 2.8, 2.8, .95, .95]
CUBE = [2, 2.8, 2.8, .775, .95]


@pytest.fixture
def memory():
    return Memory(Session(FIELD, CFG, 'R1'), Placement(FIELD))


def seed(m, *rows, start=1.):
    for n in range(3):
        m.update(start+n*.05, list(rows))
    return m.snapshot(start+.1)[0]


def test_repeated_success_and_interrupted_messages(memory):
    g = Grasp(CFG)
    objs = seed(memory, TOWER)
    assert g.select(1.11, objs, ident=1)
    assert g.feedback('NOT_GRASPED', 1.12, True) is None
    assert g.feedback('GRASPED', 1.14, True) == 'picked'
    ok, left, _ = memory.pick(1.14, g.target)
    assert ok and left['layers'] == ['blue', 'red'] and left['code'] == 20
    assert left['z'] == pytest.approx(.95)
    for index, state in enumerate(['GRASPED', 'UNKNOWN', 'GRASPED', 'GRASPED']):
        assert not g.feedback(state, 1.15+index*.01, True)
    assert not g.select(1.2, objs, ident=1)
    assert not g.state(2.2)['held'] and g.locked
    assert not g.feedback('GRASPED', 2.3, True)
    assert g.feedback('DROPPED', 2.4, True) == 'dropped'
    assert not g.feedback('DROPPED', 2.5, True)
    assert g.state(2.5)['drop_pending'] and not g.state(2.5)['held']
    g.release()
    assert not g.locked and not g.state(2.6)['target_id']
    assert not g.feedback('GRASPED', 2.61, True)


def test_conflicting_feedback_after_timeout_does_not_invent_drop_or_pick(memory):
    g = Grasp(CFG)
    assert g.select(1.11, seed(memory, TOWER), ident=1)
    assert g.feedback('GRASPED', 1.12, True) == 'picked'
    assert memory.pick(1.12, g.target)[0]
    assert g.state(2.)['status'] == 'UNKNOWN'
    assert not g.feedback('NOT_GRASPED', 2.1, True)
    assert '冲突' in g.message and not g.pending and not g.state(2.1)['held']
    assert not g.feedback('GRASPED', 2.2, True)
    assert '恢复' in g.message and g.state(2.2)['held']
    assert memory.known[1]['kind'] == 'stack'
    assert [e['action'] for e in memory.events] == ['added', 'picked']


def test_release_after_miss_forgets_old_target_but_preserves_new_selection(memory):
    g = Grasp(CFG)
    objects = seed(memory, CUBE, [1, 3., 2.8, .775, .9])
    assert g.select(1.11, objects, ident=1)
    assert g.feedback('NOT_GRASPED', 1.12, True) is None
    g.feedback('UNKNOWN', 1.13, True)
    g.release()
    assert not g.target and not g.manual
    assert g.select(1.14, objects, ident=2)
    g.release()
    assert g.target['id'] == 2 and not g.feedback('GRASPED', 1.15, True)
    g.lifted = True
    assert g.feedback('GRASPED', 1.16, True) == 'picked'
    g.reset_map()
    assert g.locked and not g.feedback('GRASPED', 1.17, True)
    g.release()
    assert not g.locked and not g.target


@pytest.mark.parametrize('row,left_code', [(TOWER, 20), (PAIR, 2), (CUBE, None),
                                            ([3, 2.8, 2.8, .7, .9], None),
                                            ([25, 2.8, 2.8, 1.1, .9], 0)])
def test_remove_one_layer_and_reinspect(memory, row, left_code):
    original = seed(memory, row)[0]
    ok, left, _ = memory.pick(1.15, original)
    assert ok
    for n in range(10):
        memory.update(1.16+n*.05, [row], lambda o: True)
    tracks = memory.snapshot(1.7)[0]
    if left_code is None:
        assert not tracks
    else:
        assert left['code'] == left_code and len(tracks) == 1
        assert tracks[0]['id'] == 1 and tracks[0]['code'] == left_code
        assert tracks[0]['last_seen'] == pytest.approx(1.1)
        if row[0] == 25:
            assert tracks[0]['layers'] == ['unknown', 'unknown']
    updated = seed(memory, row, start=2.1)
    assert len(updated) == 1 and updated[0]['code'] == row[0]


def test_no_second_removal_when_camera_precedes_pick_result(memory):
    original = seed(memory, TOWER)[0]
    seed(memory, PAIR, start=1.2)
    assert not memory.pick(1.35, original)[0]
    assert memory.known[1]['kind'] == 'stack'


def test_target_selection_and_freshness(memory):
    objects = seed(memory, CUBE, [1, 3., 2.8, .775, .9])
    g = Grasp(CFG)
    assert not g.select(1.1, objects, point=(2.9, 2.8))
    assert not g.select(1.1, objects, point=(math.nan, 1.))
    assert not g.select(1.1, objects, ident=999)
    assert not g.select(2.1, memory.snapshot(2.1)[0], ident=1)
    assert g.select(1.1, objects, ident=1)
    assert g.feedback('GRASPED', 10., True) is None
    assert g.state(10.)['target_id'] == 0
    g = Grasp(dict(CFG, grasp_xy_base=[.8, 0.]))
    g.auto(1.1, objects, [2.8, 2., 0., math.pi/2])
    assert g.target['id'] == 1
    assert not g.feedback('GRASPED', 1.2, False)


def test_only_consecutive_unobstructed_misses_remove(memory):
    seed(memory, CUBE, [1, 5.5, 8.2, .775, .9])
    for t in [1.15, 1.2, 1.25, 1.3, 1.35]:
        memory.update(t, [], lambda o: True)
    memory.update(1.4, [], lambda o: False)
    for t in [1.45, 1.5, 1.55, 1.6, 1.65]:
        memory.update(t, [], lambda o: True)
    assert len(memory.known) == 2
    for t in [10., 10.05, 10.10, 10.15, 10.20]:
        memory.update(t, [], lambda o: o['id'] == 1)
    assert len(memory.known) == 2
    memory.update(10.25, [], lambda o: o['id'] == 1)
    assert list(memory.known) == [2] and memory.events[-1]['action'] == 'removed'
    seed(memory, CUBE, start=11.)
    assert list(memory.known) == [2, 3]


def test_changes_need_repeated_evidence_and_keep_ids(memory):
    seed(memory, CUBE)
    red = [1, 2.8, 2.8, .775, .9]
    memory.update(1.2, [red])
    memory.update(1.25, [red])
    memory.update(1.3, [CUBE])
    assert memory.known[1]['code'] == 2
    for i, row in enumerate([red, PAIR, TOWER, CUBE]):
        seed(memory, row, start=1.4+i*.2)
        assert list(memory.known) == [1] and memory.known[1]['code'] == row[0]
    assert [e['action'] for e in memory.events] == ['added'] + ['changed']*4


def test_camera_transform_round_trip(memory):
    engine = memory.engine
    engine.begin(1., [2, 3, .6], math.pi*.7, [0, 0, 0, 1], [0, 0, 9.81])
    xyz, rpy = [.3, -.1, .5], [12, 35, 60]
    p = [.1, .2, 1.8]
    origin, rot = engine.camera_frame(1., xyz, rpy)
    projected = engine.project(1., [[1, *p, .9]], xyz, rpy)[0][1:4]
    assert np.allclose(rot.T @ (np.array(projected)-origin), p)

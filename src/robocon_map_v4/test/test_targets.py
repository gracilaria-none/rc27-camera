"""Check layer metadata, projection, track association and published statistics."""
from pathlib import Path
import json

import pytest
import yaml

from _field_core_v4 import Engine
from robocon_map_v4.inputs import json_rows, matrix_rows
from robocon_map_v4.placement import Placement
from robocon_map_v4.targets import snapshot

BASE = Path(__file__).resolve().parents[1] / 'config'
CFG = yaml.safe_load((BASE / 'system.yaml').read_text())
RULES = Placement(yaml.safe_load((BASE / 'field.yaml').read_text()))


def engine():
    e = Engine([0., 0., 0.], .14, 3)
    e.begin(1., [1.8, 2.8, .6], 0., [0., 0., 0., 1.], [0., 0., 9.81])
    return e


def read(e, *targets):
    doc = dict(stamp=dict(sec=1, nanosec=0), objects=[], unknown_objects=[])
    for i, target in enumerate(targets):
        bucket = 'unknown_objects' if target.get('color') == 'unknown' else 'objects'
        doc[bucket].append(dict(centroid=[0, 0, 1.+i*.5], confidence=.95, **target))
    t, rows = json_rows(json.dumps(doc), CFG)
    return e.project(t, rows, [0, 0, 0], [0, 0, 0])


@pytest.mark.parametrize('code,kind,layers', [
    (0, 'unknown', []), (1, 'cube', ['red']), (2, 'cube', ['blue']),
    (3, 'cap', ['mixed']), (20, 'stack', ['blue', 'red']),
    (21, 'stack', ['red', 'blue']), (22, 'stack', ['blue', 'blue']),
    (23, 'stack', ['red', 'red']), (24, 'tower', ['unknown', 'unknown', 'red']),
    (25, 'tower', ['unknown', 'unknown', 'blue']),
])
def test_matrix_does_not_invent_layer_colors(code, kind, layers):
    e = engine()
    rows = matrix_rows([code, 1., 0.], CFG)
    e.update(1., rows)
    targets, counts = snapshot(e.objects(1.), RULES, True)
    assert targets[0]['kind'] == kind and targets[0]['layers'] == layers
    assert not targets[0]['current'] and sum(counts.values()) == 0


def test_layers_are_attached_to_tracks_after_reordering_and_shape_change():
    e = engine()
    frame = read(e, dict(stack=dict(type='red-tower', layers=['blue', 'red'])),
                 dict(color='unknown', stack=dict(type='unknown-stack', layers=['red', 'unknown'])))
    for t in (1., 1.1, 1.2):
        e.update(t, frame)
        frame.reverse()
    objects, counts = snapshot(e.objects(1.2), RULES, True)
    assert objects[0]['layers'] == ['blue', 'red', 'red']
    assert objects[1]['kind'] == 'stack' and objects[1]['layers'] == ['red', 'unknown']
    assert counts == dict(inside=1, overlap=0, outside=1, unknown=0)
    e.update(1.3, read(e, dict(color='unknown', stack=dict(type='unknown-tower',
                                                            layers=['red', 'blue']))))
    updated = snapshot(e.objects(1.3), RULES, True)[0][0]
    assert updated['id'] == objects[0]['id'] and updated['code'] == 0
    assert updated['kind'] == 'tower' and updated['layers'] == ['red', 'blue', 'unknown']
    for t, active in [(1.3, False), (2.1, True)]:
        old, counts = snapshot(e.objects(t), RULES, active)
        assert len(old) == 2 and not any(counts.values()) and not any(o['current'] for o in old)


def test_unknown_color_and_unknown_geometry_have_separate_meanings():
    e = engine()
    e.update(1., read(e, dict(color='unknown', size_matches=['red', 'blue']),
                      dict(color='unknown', size_matches=['mixed']),
                      dict(color='unknown', shape='unknown')))
    a, b, c = snapshot(e.objects(1.), RULES, True)[0]
    assert (a['kind'], b['kind'], c['kind']) == ('cube', 'cap', 'unknown')
    assert (a['placement'], b['placement'], c['placement']) == ('inside', 'outside', 'unknown')


def test_off_field_detections_are_not_silently_dropped():
    e = engine()
    e.update(1., e.project(1., [[2, 3., 0., 1., .9]], [0, 0, 0], [0, 0, 0]))
    target = snapshot(e.objects(1.), RULES, True)[0][0]
    assert target['y'] < 0 and target['placement'] == 'outside'

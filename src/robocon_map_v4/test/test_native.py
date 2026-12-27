"""Protect the public ROS schemas and native fast paths against silent drift."""
import json
from pathlib import Path
import random

import pytest
import yaml

from _field_core_v4 import Decoder, Engine, Writer
from robocon_map_v4.inputs import CODES, COLORS, describe, json_rows
from robocon_map_v4.targets import snapshot
from robocon_map_v4.placement import Placement

BASE = Path(__file__).resolve().parents[1] / 'config'
RULES = Placement(yaml.safe_load((BASE/'field.yaml').read_text()))
CFG = yaml.safe_load((BASE/'system.yaml').read_text())


def test_native_records_follow_reference_with_guards_and_reclassification():
    e = Engine([0., 0., 0.], .14, 3)
    rng = random.Random(527)
    before = None
    for i in range(80):
        t = 10.+i*.05
        code = [1, 2, 20, 24, 3, 25, 0][i//12]
        rows = [[code, 2.875 + rng.uniform(-.02,.02), 2.8, .5, .95, 4, 1, 2],
                [2, 7.8, 5.3, .25, .88]]
        if i==22:
            e.set_layers(1, 1, .2, [0.,0.,0.])
        if i==48:
            e.erase_track(2)
        if i==60:
            e.reset(False)
        e.update(t, rows if i%5 else [], 3, .35)
        for offset in [0., .19, 1.2]:
            at = t+offset
            for active in (True, False):
                expected, counts = snapshot(e.objects(at), RULES, active)
                for o in expected:
                    o['last_seen'] = at - o['age']
                assert e.snapshot(at, active, RULES.index, describe) == (expected, counts)
        if i==4:
            before = e.snapshot(t, True, RULES.index, describe)[0][0]
    assert before['code']==1 and before['layers']==['red'] and before['hits']==4


def test_json_packet_shared_fields_and_escaping():
    w = Writer()
    common = dict(stamp=1.234567890123457, text='塔"\\\n\x00测试 🟥', coords=[-0., 1e-22, True, None])
    all_rows = [{'id': i, 'confirmed': bool(i%2)} for i in range(6)]
    a, b = w.packets(common, {'view': []}, {'valid': True}, all_rows)
    assert json.loads(a) == dict(common, view=[], objects=all_rows)
    assert json.loads(b) == dict(common, valid=True, objects=all_rows[1::2])
    assert json.loads(w.encode(common)) == common
    assert json.loads(w.encode({'huge': 1e300}))['huge'] == 1e300


@pytest.mark.parametrize('color,tag', [('red',''),('blue',''),('mixed','')]+[('red',x) for x in CODES])
def test_fast_camera_agrees_with_reference(color,tag):
    decoder = Decoder(CODES, COLORS, '', 4.)
    obj = dict(centroid=[.14618374820101234,-.1,1.8956321479802018], color=color, confidence=.95,
               stack={'type':tag, 'layers':['blue','red']})
    doc = dict(stamp={'sec':1798257352,'nanosec':123456789},frame_id='optical',status='ok',
               intrinsics=dict(width=640,height=480,fx=460.,fy=460.,cx=319.5,cy=239.5),
               objects=[obj,dict(obj, confidence=.08),dict(obj, centroid=[0,0,-1])])
    t,batch,_ = decoder.decode(json.dumps(doc))
    assert (t,batch.rows) == json_rows(doc,CFG)
    assert decoder.decode(json.dumps(dict(doc,unknown_objects=[obj]))) is None
    assert decoder.decode(json.dumps(dict(doc,status='not_enough_depth'))) is None


@pytest.mark.parametrize('text', ['[]', '{}', 'null', '{', '{"status": "ok", "stamp": 42}',
                                  '{"status":"ok","stamp":{"sec":0,"nanosec":1},"intrinsics":{}}'])
def test_bad_or_legacy_input_goes_through_normal_validation(text):
    assert Decoder(CODES,COLORS,'',4.).decode(text) is None


def test_native_imu_does_not_mutate_rejected_samples():
    e = Engine([0., 0., 0.], .14, 3)
    e.begin(1., [0., 0., 0.], 0., [0., 0., 0., 1.], [0., 0., 9.81])
    before = e.pose()
    for w in (.8, 1.2, float('nan')):
        result = e.running_sample(1.01, 0., 0., 0., w, 1., 0., 9.81,
                                  0., 0., 0., 1., .8, False, False)
        assert result is None and e.pose() == before
    assert not e.quiet_samples()


def test_duplicate_fields_delegate_to_legacy_decoder():
    payload = ('{"status":"ok","stamp":{"sec":1,"nanosec":0},'
               '"intrinsics":{"width":640,"height":480,"fx":400,"fy":400,"cx":320,"cy":240},'
               '"objects":[],"objects":[{"centroid":[0,0,1],"confidence":1,"color":"red"}]}')
    assert Decoder(CODES, COLORS, '', 4.).decode(payload) is None
    assert json_rows(payload, CFG)[1] == [[1, 0, 0, 1, 1.]]


def test_conflicting_pair_keeps_stable_assignment():
    e = Engine([0., 0., 0.], .14, 1)
    e.update(1., [[1, 0., 0., .1, 1.], [1, .2, 0., .1, 1.]])
    e.update(1.1, [[1, .1, 0., .1, 1.]])
    rows, _ = e.snapshot(1.1, True, RULES.index, describe)
    assert [row['hits'] for row in rows] == [2, 1]
    assert rows[0]['x'] == pytest.approx(.045)

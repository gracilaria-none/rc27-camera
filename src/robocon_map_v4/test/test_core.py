import json
import math
from pathlib import Path

import pytest
from robocon_map_v4.mapper import config
from robocon_map_v4.session import Session
from robocon_map_v4.inputs import json_rows, matrix_rows

BASE = Path(__file__).resolve().parents[1]/'config'
CFG = config(BASE/'system.yaml')
FIELD = config(BASE/'field.yaml')
Q = [0,0,0,1]
G = [0,0,9.81]
ZERO = [0,0,0]


def setup_session():
    s = Session(FIELD,CFG,'R1')
    for i in range(101):
        s.imu(i*.01,Q,G,ZERO)
    assert s.state=='standby' and not s.trail
    s.command('start',1.)
    assert s.state=='running'
    return s


def test_start_after_carry():
    s = Session(FIELD,CFG,'B2')
    for i in range(101):
        s.imu(i*.01,Q,G,[0,0,.4])
    s.command('start',1.)
    assert s.state=='calibrating'
    for i in range(1,110):
        s.imu(1+i*.01,[0,0,1,0],[0,0,-9.83],ZERO)
    assert s.engine.pose()==pytest.approx([9.85,.35,0,math.pi/2,0,0])


def test_imu_gap_pause_and_recovery():
    s=setup_session()
    s.command('pause',1)
    s.command('resume',1)
    assert s.state=='running'
    s.check(1.3)
    assert s.state=='lost'
    s.command('select B3',1.3)
    s.command('retry',1.3)
    for i in range(101):
        s.imu(1.31+i*.01,Q,G,ZERO)
    assert s.engine.pose()[2]==.6
    s.command('reset',2.4)
    assert s.state=='standby'


def test_interpolated_pose_and_correction():
    s=setup_session()
    s.imu(1.1,[0,0,2**-.5,2**-.5],G,[0,0,1])
    p=s.engine.project(1.05,[[1,0,0,.4,1]],[0,0,.5],ZERO)[0]
    assert p[1:4]==pytest.approx([.35-.4/2**.5,.35+.4/2**.5,.5])
    s.engine.correct(1.1,[2,3,.6],0)
    p=s.engine.project(1.1,[[1,.25,.4,1,1]],[.2,0,.5],ZERO)[0]
    assert p[1:4]==pytest.approx([3.2,2.75,.7])
    with pytest.raises(IndexError):
        s.engine.project(1.,[],ZERO,ZERO)


def test_zupt():
    s=setup_session()
    for i in range(1,41):
        s.imu(1+i*.01,Q,[1,0,9.81],ZERO)
    assert s.engine.pose()[5]==pytest.approx(.395)
    s.stop_until=2
    s.imu(1.41,Q,G,ZERO)
    assert s.engine.pose()[5]==0


def test_inputs():
    doc=dict(stamp={'sec':5,'nanosec':100000000},objects=[
        dict(centroid=[0,0,1],confidence=.9,stack={'type':'blue-tower'}),
        dict(centroid=[0,0,-1],confidence=.9,color='red')])
    assert json_rows(json.dumps(doc),CFG)==(5.1,[[25,0,0,1,.9]])
    cfg=dict(CFG,matrix_degrees=True,matrix_height_delta_m=-.75)
    assert matrix_rows([2,1.25,90],cfg)[0]==pytest.approx([2,0,.75,1,.55])
    with pytest.raises(ValueError):
        matrix_rows([1,2],cfg)


def test_tracks_and_retry():
    s=setup_session()
    for t in [1,1.1,1.2]:
        s.engine.update(t,[[1,1,1,.175,.9],[1,1.1,1,.175,.9]])
    assert len(s.engine.objects(1.3))==2
    assert all(a[-1] for a in s.engine.objects(1.3))
    s.command('retry',1.3)
    assert len(s.engine.objects(10))==2
    s.command('reset',10)
    assert not s.engine.objects(10)

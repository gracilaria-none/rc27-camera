"""The area demo must use the tracked measurements without relocating the robot."""
import json
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml

from robocon_map_v4.session import Session
from robocon_map_v4.simulation import Simulation


BASE = Path(__file__).resolve().parents[1] / 'config'


@pytest.mark.parametrize('source', ['detections', 'matrix'])
def test_toggle_examples(source):
    cfg = yaml.safe_load((BASE / 'system.yaml').read_text())
    field = yaml.safe_load((BASE / 'field.yaml').read_text())
    cfg.update(matrix_height_delta_m=-.25, matrix_degrees=True, matrix_reference_deg=17.)
    session = Session(field, cfg, 'B3')
    node = SimpleNamespace(cfg=cfg, session=session, source=source, frames=0, now=lambda: 1.)
    node.update_map = lambda t, rows, visible: session.engine.update(t, rows)
    sim = Simulation(node)
    sim.control('demo')
    assert not sim.showcase
    for i in range(101):
        session.imu(i * .01, [0, 0, 0, 1], [0, 0, 9.81], [0, 0, 0])
    session.command('start', 1.)
    sim.control('start')
    pose, trail = session.engine.pose(), list(session.trail)
    session.engine.update(1., [[2, 1., 1., .175, .9]])
    sim.control('demo')
    assert sim.showcase and not session.engine.objects(1.)
    for i in range(cfg['min_hits']):
        sim.t = 1.05 + .05 * i
        sim.observe()
    rows = session.engine.objects(sim.t)
    assert sorted(row[1] for row in rows) == [0, 0, 1, 2, 3, 20, 21, 24, 25]
    assert all(row[-1] for row in rows)
    assert node.frames == cfg['min_hits']
    assert rows[0][2:4] == pytest.approx(field['sites'][0])
    assert rows[1][2] == pytest.approx(field['sites'][1][0] + .14)
    assert rows[2][2] == pytest.approx(field['sites'][2][0] - .74)
    sim.control('demo')
    assert not sim.showcase and not session.engine.objects(sim.t)
    assert session.engine.pose() == pose and list(session.trail) == trail
    sim.control('demo')
    session.command('reset', sim.t)
    sim.control('reset')
    assert not sim.showcase


@pytest.fixture
def simulator():
    cfg = yaml.safe_load((BASE / 'system.yaml').read_text())
    field = yaml.safe_load((BASE / 'field.yaml').read_text())
    session = Session(field, cfg, 'R1')
    node = SimpleNamespace(cfg=cfg, session=session, source='detections', frames=0, now=lambda: 1.)
    def capture(t, rows, visible):
        node.rows = rows
        node.visible = visible
    node.update_map = capture
    node.detections = lambda msg: setattr(node, 'doc', json.loads(msg.data))
    return Simulation(node)


def test_simulated_picks_and_drop_change_observations(simulator):
    sim = simulator
    sim.showcase = True
    sim.observe()
    tower = sim.node.rows[3]
    assert tower[0] == 24
    target = dict(x=tower[1], y=tower[2])
    sim.picked(target, dict(code=20, kind='stack', layers=['blue', 'red']))
    sim.observe()
    assert sim.node.rows[3][0] == 20
    assert sim.node.rows[3][3] == pytest.approx(tower[3]-.15)
    sim.picked(target, dict(code=2, kind='cube', layers=['blue']))
    sim.observe()
    assert sim.node.rows[3][0] == 2
    sim.picked(target, None)
    sim.observe()
    assert len(sim.node.rows) == 8 and sim.node.visible(target)
    assert not sim.node.visible(dict(x=0., y=0.))
    assert sim.drop('mixed') is not None
    sim.observe()
    assert len(sim.node.rows) == 9 and sim.node.rows[-1][0] == 3


@pytest.mark.parametrize('showcase', [False, True])
def test_scene_edit_reversible_without_resurrecting_picks(simulator, showcase):
    sim = simulator
    sim.showcase = showcase
    before = set(sim.scene)
    sim.change()
    assert set(sim.scene) != before
    assert any(obj.code == 23 for obj in sim.scene)
    sim.change()
    assert set(sim.scene) == before
    sim.change()
    changed = next(obj for obj in sim.scene if obj.code == (2 if showcase else 20))
    sim.picked(dict(x=changed.x, y=changed.y), None)
    sim.change()
    assert not any((obj.x, obj.y) == (changed.x, changed.y) for obj in sim.scene)


def test_driving_scene_uses_calibrated_optical_rows(simulator):
    sim = simulator
    sim.observe()
    doc = sim.node.doc
    assert doc['status'] == 'ok' and doc['intrinsics']['fx'] == 400.
    assert doc['image'] == dict(width=640, height=480)
    assert len(doc['objects']) == 4
    sim.change()
    sim.observe()
    assert any(o['stack']['type'] == 'red-red' for o in sim.node.doc['objects'])
    assert not any(o['color'] == 'red' and not o['stack']['type'] for o in sim.node.doc['objects'])
    assert sim.drop('mixed') is not None
    sim.observe()
    assert len(sim.node.doc['objects']) == 5

"""Test nominal dimensions, field boundaries and measurement tolerance."""
from pathlib import Path

import pytest
import yaml

from robocon_map_v4.placement import Placement


FIELD = yaml.safe_load((Path(__file__).resolve().parents[1] / 'config' / 'field.yaml')
                       .read_text(encoding='utf-8'))


def test_site_centres_and_labels():
    rules = Placement(FIELD)
    l1 = [(x, y) for y in (2.8, 8.2) for x in (2.8, 5.5, 8.2)]
    l2 = [(x, y) for y in (4.25, 6.75) for x in (4.25, 6.75)]
    expected = [(f'L1-{i:02d}', x, y) for i, (x, y) in enumerate(l1, 1)]
    expected += [(f'L2-{i:02d}', x, y) for i, (x, y) in enumerate(l2, 1)]
    assert [(s.name, s.x, s.y) for s in rules.sites] == expected
    for name, x, y in expected:
        assert rules.evaluate(x, y, 'tower') == dict(
            placement='inside', site=name, margin_m=.075, estimated=True)


@pytest.mark.parametrize('kind,limit', [('cube', .075), ('cap', .15),
                                        ('stack', .075), ('tower', .075)])
def test_inside_and_straddling_at_edges_and_corners(kind, limit):
    rules = Placement(FIELD)
    for site in rules.sites:
        for dx, dy in ((1, 0), (0, -1), (-1, 1), (1, -1)):
            def at(distance):
                return rules.evaluate(site.x + dx * distance, site.y + dy * distance, kind)
            assert at(limit)['placement'] == 'inside'
            assert at(limit)['margin_m'] == 0
            assert at(limit + .001)['placement'] == 'overlap'
            assert at(limit + .001)['margin_m'] == pytest.approx(-.001)
            # The centre is outside the square, but the footprint still overlaps.
            assert at(.30)['placement'] == 'overlap'
            assert at(.30)['site'] == site.name
            assert at(.50 - limit)['placement'] == 'outside'
            assert at(.50 - limit)['site'] == ''


def test_outside_and_unknown():
    rules = Placement(FIELD)
    assert rules.evaluate(5.5, 5.5, 'cube')['placement'] == 'outside'
    for x, y, kind in [(2.8, 2.8, 'unknown'), (float('nan'), 1., 'cube'),
                       (0., float('inf'), 'cap')]:
        assert rules.evaluate(x, y, kind) == dict(
            placement='unknown', site='', margin_m=None, estimated=True)


def test_calibrated_site_dimensions_and_tolerance():
    field = dict(sites=[[2., 3.]], placement=dict(
        site_size_m=.6, cube_size_m=.4, cap_size_m=.15, tolerance_m=.01))
    rules = Placement(field)
    assert rules.sites[0].size == .6
    assert rules.evaluate(2.11, 3., 'stack')['placement'] == 'inside'
    assert rules.evaluate(2.11, 3., 'stack')['margin_m'] == -.01
    assert rules.evaluate(2.111, 3., 'stack')['placement'] == 'overlap'
    assert rules.evaluate(2.2, 3., 'cap')['placement'] == 'inside'
    assert rules.evaluate(2.2, 3., 'tower')['placement'] == 'overlap'


@pytest.mark.parametrize('changes', [
    dict(sites=[]), dict(sites=[[0, float('nan')]]), dict(placement={'site_size_m': 0}),
    dict(placement={'tolerance_m': -.01}), dict(placement={'cap_size_m': float('inf')})])
def test_invalid_geometry(changes):
    with pytest.raises(ValueError):
        Placement(dict(FIELD, **changes))

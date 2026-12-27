"""Only repeated clear views, not blind spots, can retire a tracked object."""
from types import SimpleNamespace

import numpy as np
import pytest

from robocon_map_v4.visibility import View, depth_metres


# Camera points north (+Y), right is east (+X), up is vertical (+Z).
R = np.array([[1., 0., 0.], [0., 0., 1.], [0., -1., 0.]])
ORIGIN = [5., 1., .6]
CAL = dict(width=640, height=480, fx=520., fy=520., cx=319.5, cy=239.5)
DOC = dict(intrinsics=CAL, objects=[], status='ok')
CUBE = dict(x=5., y=3., z=.175, kind='cube')


def view(cfg=None, depth=None, **doc):
    return View(ORIGIN, R, cfg or {}, dict(DOC, **doc), depth)


def test_visibility_uses_map_orientation_and_full_object_extent():
    v = view()
    assert v.valid and v.visible(CUBE)
    assert len(v.polygon) >= 4 and all(y > 1 for _, y in v.polygon)
    for change in (dict(y=0.), dict(y=1.15), dict(y=4.1), dict(z=2.),
                   dict(x=6.1), dict(y=float('nan'))):
        assert not v.visible(dict(CUBE, **change))
    # Spin camera to look east. The former target is now outside the view.
    east = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
    rotated = View(ORIGIN, east, {}, DOC)
    assert not rotated.visible(CUBE)
    assert rotated.visible(dict(CUBE, x=7., y=1.))
    assert view().visible(dict(CUBE, kind='tower', z=.5))
    assert not view({'max_range': 1.8}).visible(CUBE)


@pytest.mark.parametrize('invalid', [
    dict(status='not_enough_depth'), dict(status='no_support_plane'), dict(status=None),
    dict(intrinsics={}), dict(intrinsics=dict(CAL, fx=0)), dict(intrinsics=dict(CAL, fy=np.nan)),
    dict(image=dict(width=320, height=240)), dict(objects=[dict(centroid=[1, 0, -1])]),
])
def test_unhealthy_frame_cannot_clear(invalid):
    v = view(**invalid)
    assert not v.valid and not v.visible(CUBE)


def test_nearer_detections_cover_old_position():
    candidate = dict(centroid=[0., .21, 1.], bbox=[241, 265, 158, 189])
    assert not view(objects=[candidate]).visible(CUBE)
    assert not view(unknown_objects=[candidate]).visible(CUBE)
    assert not view(objects=[dict(centroid=[0., .21, 1.])]).visible(CUBE)
    assert view(objects=[dict(centroid=[-.5, .21, 1.])]).visible(CUBE)
    assert view(objects=[dict(centroid=[0., .5, 2.7])]).visible(CUBE)
    assert not view({'view_max_objects': 1}, objects=[candidate]).valid


def test_background_required_if_depth_available():
    assert not view({'require_depth': True}).valid
    assert not view(depth=np.zeros((240, 320))).valid
    depth = np.full((480, 640), 2.5, np.float32)
    assert view({'require_depth': True}, depth=depth).visible(CUBE)
    for val in (0., np.nan, np.inf, 65.535, 1.1, 2.02):
        depth[326:375, 298:341] = val
        assert not view(depth=depth).visible(CUBE)


@pytest.mark.parametrize('fmt,primitive,values', [
    ('16UC1', 'u2', [[1200, 1600, 20], [1700, 65535, 9]]),
    ('32FC1', 'f4', [[1.2, 1.6, 20], [1.7, np.nan, 9]]),
])
@pytest.mark.parametrize('order', ['<', '>'])
def test_depth_units_saturation_and_padding(fmt, primitive, values, order):
    buf = np.array(values, dtype=order+primitive)
    msg = SimpleNamespace(encoding=fmt, height=2, width=2, step=buf.strides[0],
                          data=buf.tobytes(), is_bigendian=order == '>')
    np.testing.assert_allclose(depth_metres(msg), [[1.2, 1.6], [1.7, np.nan]], rtol=1e-6)
    msg.data = msg.data[:-1]
    with pytest.raises(ValueError):
        depth_metres(msg)



def test_small_cap_in_foreground_does_not_hide_a_stack_above_it():
    sim = dict(CAL, fx=400., fy=400.)
    foreground = dict(centroid=[.68, .45, 1.8], color='mixed')
    v = view(intrinsics=sim, objects=[foreground])
    assert v.visible(dict(x=5.95, y=3.47, z=.40, kind='stack'))

@pytest.mark.parametrize('fmt,primitive,unit', [('16UC1', 'u2', 1000), ('32FC1', 'f4', 1)])
@pytest.mark.parametrize('endian', ['<','>'])
def test_sparse_depth_agrees_with_full_image(fmt, primitive, unit, endian):
    from robocon_map_v4.visibility import depth_view
    samples = np.full((480,645), 2.5*unit, dtype=endian+primitive)
    msg = SimpleNamespace(encoding=fmt, width=640, height=480, step=samples.strides[0],
                          is_bigendian=endian=='>')
    rng = np.random.default_rng(12)
    for i in range(20):
        patch = samples[325:375,290:350]
        patch[:] = 2.5*unit
        patch[rng.random(patch.shape)<i/100] = 65535 if unit==1000 else np.nan
        msg.data = samples.tobytes()
        borrowed = depth_view(msg)
        reference = depth_metres(msg)
        assert view(depth=borrowed).visible(CUBE) == view(depth=reference).visible(CUBE)
        assert borrowed.raw.nbytes < len(msg.data) and not borrowed.raw.flags.owndata


def test_cached_view_refreshes_every_frame_and_never_reuses_visibility():
    from robocon_map_v4.visibility import GeometryCache
    cache = GeometryCache()
    o = np.asarray(ORIGIN)
    a = View(o, R, {}, DOC, lambda: np.full((480,640),2.8), cache)
    b = View(o, R, {}, DOC, lambda: np.zeros((480,640)), cache)
    assert a.geometry is b.geometry and a.visible(CUBE) and not b.visible(CUBE)
    c = View(o+.01, R, {}, DOC, cache=cache)
    assert c.geometry is not b.geometry

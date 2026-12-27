"""Decode the camera's optical observations and preserve per-layer colors."""
import json
import math

CODES = {s: i+20 for i, s in enumerate(
    ('blue-red', 'red-blue', 'blue-blue', 'red-red', 'red-tower', 'blue-tower'))}
COLORS = {'red': 1, 'blue': 2, 'mixed': 3}
NAMES = {0: '未知', 1: '红单块', 2: '蓝单块', 3: '双色塔顶', 20: '蓝红叠放',
         21: '红蓝叠放', 22: '蓝蓝叠放', 23: '红红叠放', 24: '红塔', 25: '蓝塔'}
STACKS = {code: name.split('-') for name, code in CODES.items() if code < 24}
SHAPES = ('unknown', 'cube', 'cap', 'stack', 'tower')
COLOR_NAMES = ('unknown', 'red', 'blue', 'mixed')


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


def _detail(obj, stack, code):
    """Optional trailing numeric columns for shapes/colors not encoded by code."""
    tag = stack.get('type', '')
    layers = stack.get('layers', [])
    shape = 'unknown'
    if tag == 'unknown-stack':
        shape = 'stack'
    elif tag == 'unknown-tower' or code in (24, 25):
        if code and not layers:
            return []
        shape = 'tower'
    elif not code and not tag and obj.get('shape', 'cube') == 'cube':
        matches = set(obj.get('size_matches', []))
        if matches == {'mixed'}:
            shape = 'cap'
        elif matches and matches <= {'red', 'blue'}:
            shape = 'cube'
    if shape == 'unknown':
        return []
    pair = [COLORS.get(c, 0) for c in layers[:2]]
    return [SHAPES.index(shape), *(pair + [0, 0])[:2]]


def describe(code, shape_id, bottom, middle):
    """Return kind, display name and colors in bottom-to-top order."""
    if code in (1, 2, 3):
        return ('cap' if code == 3 else 'cube'), NAMES[code], [COLOR_NAMES[code]]
    if code in STACKS:
        return 'stack', NAMES[code], STACKS[code]
    kind = 'tower' if code in (24, 25) else SHAPES[int(shape_id)]
    layers = [COLOR_NAMES[int(bottom)], COLOR_NAMES[int(middle)]]
    if kind == 'tower':
        top = {24: 'red', 25: 'blue'}.get(code, 'unknown')
        return kind, NAMES[code] if code else '未定色塔', layers + [top]
    if kind == 'stack':
        return kind, '未定色叠放', layers
    if kind in ('cube', 'cap'):
        return kind, '未定色单块' if kind == 'cube' else '未定色塔顶', ['unknown']
    return 'unknown', '未知目标', []


def json_rows(data, cfg):
    doc = json.loads(data) if isinstance(data, str) else data
    ts = doc['stamp']
    t = ts['sec'] + ts['nanosec']*1e-9
    if not math.isfinite(t) or (cfg['camera_frame'] and cfg['camera_frame'] != doc['frame_id']):
        raise ValueError('frame_id or time')
    rows = []
    for obj in doc['objects'] + doc.get('unknown_objects', []):
        stack = obj.get('stack') or {}
        tag = stack.get('type', '')
        code = CODES.get(tag, 0) if tag else COLORS.get(obj.get('color'), 0)
        x, y, z = obj['centroid']
        score = float(obj['confidence'])
        if (all(map(math.isfinite, (x, y, z, score))) and z > 0 and
                math.hypot(x, y, z) <= cfg['max_range'] and .1 <= score <= 1):
            rows.append([code, x, y, z, score, *_detail(obj, stack, code)])
    return t, rows


def matrix_rows(data, cfg):
    if len(data) % 3:
        raise ValueError('expected N x 3')
    rows = []
    dh = cfg['matrix_height_delta_m']
    for i in range(0, len(data), 3):
        code, d, angle = data[i:i+3]
        if not (code in NAMES and abs(dh) < d <= cfg['max_range'] and math.isfinite(angle)):
            continue
        a = math.radians(angle) if cfg['matrix_degrees'] else angle
        a += math.radians(cfg['matrix_reference_deg'])
        r = math.sqrt(d*d-dh*dh)
        rows.append([code, r*math.cos(a), -dh, r*math.sin(a), .55])
    return rows

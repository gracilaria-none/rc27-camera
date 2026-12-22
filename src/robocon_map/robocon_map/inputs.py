"""Canonical observation [code, optical_x, optical_y, optical_z, score]."""
import json
import math

CODES = {s: i+20 for i,s in enumerate(
    ('blue-red','red-blue','blue-blue','red-red','red-tower','blue-tower'))}
COLORS = {'red':1,'blue':2,'mixed':3}
NAMES = {0:'未知',1:'红箱',2:'蓝箱',3:'双色塔顶',20:'蓝红',21:'红蓝',
         22:'蓝蓝',23:'红红',24:'红塔',25:'蓝塔'}


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec*1e-9


def json_rows(data, cfg):
    doc = json.loads(data)
    ts = doc['stamp']
    t = ts['sec'] + ts['nanosec']*1e-9
    if not math.isfinite(t) or (cfg['camera_frame'] and cfg['camera_frame'] != doc['frame_id']):
        raise ValueError('frame_id or time')
    rows = []
    for o in doc['objects'] + doc.get('unknown_objects', []):
        kind = o.get('stack',{}).get('type','')
        code = CODES.get(kind,0) if kind else COLORS.get(o['color'],0)
        x,y,z = o['centroid']
        score = float(o['confidence'])
        if (all(map(math.isfinite,(x,y,z,score))) and z>0 and
                math.hypot(x,y,z)<=cfg['max_range'] and .1<=score<=1):
            rows.append([code,x,y,z,score])
    return t, rows


def matrix_rows(data, cfg):
    if len(data)%3:
        raise ValueError('expected N x 3')
    rows = []
    dh = cfg['matrix_height_delta_m']
    for i in range(0,len(data),3):
        code,d,angle = data[i:i+3]
        if not (code in NAMES and abs(dh)<d<=cfg['max_range'] and math.isfinite(angle)):
            continue
        a = (math.radians(angle) if cfg['matrix_degrees'] else angle)
        a += math.radians(cfg['matrix_reference_deg'])
        r = math.sqrt(d*d-dh*dh)
        rows.append([code, r*math.cos(a), -dh, r*math.sin(a), .55])
    return rows

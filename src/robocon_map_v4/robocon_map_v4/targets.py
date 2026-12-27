"""Construct a single consistent snapshot for the map, table and ROS outputs."""
from .inputs import describe


def snapshot(rows, placement, active):
    objects = []
    counts = dict(inside=0, overlap=0, outside=0, unknown=0)
    for row in rows:
        ident, code, x, y, z, confidence, age, shape, bottom, middle, hits, confirmed = row
        kind, name, layers = describe(int(code), shape, bottom, middle)
        current = active and bool(confirmed) and age <= .6
        target = dict(id=int(ident), code=int(code), x=x, y=y, z=z, confidence=confidence,
                      age=age, hits=int(hits), confirmed=bool(confirmed), current=current,
                      kind=kind, name=name, layers=layers)
        target.update(placement.evaluate(x, y, kind))
        objects.append(target)
        if current:
            counts[target['placement']] += 1
    return objects, counts
